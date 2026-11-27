#!/usr/bin/env python3
"""Launch Isaac Sim plus the ROS navigation/perception contract."""
from __future__ import annotations

import os
import shlex
import shutil
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration


def _isaac_process_env() -> dict:
    """Isaac's ROS bridge is Python 3.11. The sourced Humble is Python 3.10.

    Leaving /opt/ros on PYTHONPATH makes the bridge load the system rclpy and
    then fail looking for a 3.11 extension. The external isaac_ros_bridge node
    keeps the system environment; only the simulator process is rewritten.
    """
    bridge = os.path.expanduser("~/isaacsim/exts/isaacsim.ros2.bridge/humble")
    override = os.environ.get("ISAAC_ROS_BRIDGE", "")
    if override:
        bridge = override

    def strip_system_ros(value: str) -> str:
        return ":".join(
            part for part in value.split(":") if part and not part.startswith("/opt/ros/")
        )

    python_path = strip_system_ros(os.environ.get("PYTHONPATH", ""))
    rclpy_path = os.path.join(bridge, "rclpy")
    if os.path.isdir(rclpy_path):
        python_path = rclpy_path + ((":" + python_path) if python_path else "")
    library_path = strip_system_ros(os.environ.get("LD_LIBRARY_PATH", ""))
    bridge_lib = os.path.join(bridge, "lib")
    if os.path.isdir(bridge_lib):
        library_path = bridge_lib + ((":" + library_path) if library_path else "")
    return {
        "ROS_DISTRO": "humble",
        "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp",
        "PYTHONPATH": python_path,
        "LD_LIBRARY_PATH": library_path,
    }


def _setup(context, *_args, **_kwargs):
    profile = LaunchConfiguration("profile").perform(context)
    view = LaunchConfiguration("view").perform(context)
    headless = LaunchConfiguration("headless").perform(context)
    package_share = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    # Installed layout is <prefix>/share/tank_isaac plus <prefix>/lib/tank_isaac.
    script = os.path.join(os.path.dirname(os.path.dirname(package_share)),
                          "lib", "tank_isaac", "isaac_sim.py")
    # In a source launch, use the package script directly.
    source_script = os.path.join(package_share, "scripts", "isaac_sim.py")
    if os.path.isfile(source_script):
        script = source_script
    isaac_python = os.environ.get("ISAAC_SIM_PYTHON", os.path.expanduser("~/isaacsim/python.sh"))
    if shutil.which(isaac_python) is None and not os.path.isfile(isaac_python):
        return [LogInfo(msg=f"[tank_isaac] Isaac launcher not found: {isaac_python}")]
    args = [isaac_python, script]
    if headless.lower() in ("true", "1", "yes"):
        args.append("--headless")
    if view == "webrtc":
        args.append("--webrtc")
    stage = LaunchConfiguration("stage").perform(context)
    if stage:
        args.extend(["--stage", stage])
    domain = LaunchConfiguration("ros_domain_id").perform(context)
    panel_on = LaunchConfiguration("panel").perform(context).lower() in ("true", "1", "yes")
    panel_port = LaunchConfiguration("panel_port").perform(context)
    foxglove_on = LaunchConfiguration("foxglove").perform(context).strip().lower() in ("true", "1", "yes", "on")
    kit_log = os.environ.get("TANK_ISAAC_LOG", "/tmp/tank_isaac_kit.log")
    # Kit writes thousands of lines. Keep them in a file; the terminal only
    # shows lines this script prefixes with tank_isaac:.
    quoted = " ".join(shlex.quote(part) for part in args)
    isaac_cmd = (
        "set -o pipefail; "
        + quoted
        + " 2>&1 | tee "
        + shlex.quote(kit_log)
        + " | grep --line-buffered -E '^tank_isaac:'"
    )
    actions = [
        SetEnvironmentVariable("ROS_DOMAIN_ID", domain),
        SetEnvironmentVariable("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp"),
        SetEnvironmentVariable("RCUTILS_LOGGING_SEVERITY_THRESHOLD", "WARN"),
        LogInfo(msg=(
            "[tank_isaac] nodes: isaac_sim, isaac_ros_bridge"
            + (", control_panel" if panel_on else "")
            + ", odom_mux, robot_state_publisher"
            + (", rgbd_odometry, rtabmap" if profile in ("mapping", "localization") else "")
            + (", nav2" if profile in ("ground_truth", "localization") else "")
            + (", foxglove_bridge" if foxglove_on else "")
        )),
        LogInfo(msg=(
            f"[tank_isaac] profile={profile} view={view} ROS_DOMAIN_ID={domain}"
            + (f"  Foxglove ws://<ip>:8765" if foxglove_on else "")
            + (f"  panel http://<ip>:{panel_port}" if panel_on else "")
            + ("  WebRTC client -> <ip>:49100 (address printed when the stream starts)" if view == "webrtc" else "")
        )),
        LogInfo(msg=f"[tank_isaac] Isaac Kit log: {kit_log}"),
        ExecuteProcess(cmd=["bash", "-c", isaac_cmd], output="screen", additional_env=_isaac_process_env()),
        Node(package="tank_isaac", executable="isaac_ros_bridge.py", output="log",
             parameters=[os.path.join(package_share, "config", "isaac.yaml")]),
    ]
    if panel_on:
        actions.append(Node(package="tank_isaac", executable="control_panel.py", output="log",
                            parameters=[{"port": int(panel_port),
                                         "max_vx": 0.6, "max_vy": 0.6, "max_wz": 1.5}]))
    # odom_mux is the only /odom publisher. VO goes to /odom_vo.
    slam_args = {
        "ground_truth": {"slam": "false", "odom_source": "wheels", "localization": "false"},
        "mapping": {"slam": "true", "odom_source": "vo", "localization": "false"},
        "localization": {"slam": "true", "odom_source": "vo", "localization": "true"},
    }.get(profile)
    if slam_args is None:
        actions.append(LogInfo(msg=f"[tank_isaac] unknown profile '{profile}'"))
        slam_args = {"slam": "false", "odom_source": "wheels", "localization": "false"}
    try:
        slam_share = get_package_share_directory("tank_slam")
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(slam_share, "launch", "slam.launch.py")),
            launch_arguments={
                "use_sim_time": "true",
                "rsp": "true",
                "joints": "false",
                "start_odom_mux": "true",
                "output": "log",
                "database": LaunchConfiguration("database").perform(context),
                **slam_args,
            }.items()))
    except PackageNotFoundError:
        actions.append(LogInfo(msg="[tank_isaac] tank_slam is not installed; mapping pipeline skipped"))
    if foxglove_on:
        try:
            viz_share = get_package_share_directory("tank_viz")
            get_package_share_directory("foxglove_bridge")
            actions.append(Node(
                package="foxglove_bridge",
                executable="foxglove_bridge",
                name="foxglove_bridge",
                output="log",
                parameters=[os.path.join(viz_share, "config", "foxglove_local.yaml")],
            ))
        except PackageNotFoundError:
            actions.append(LogInfo(msg="[tank_isaac] foxglove_bridge is not installed; viewer skipped"))
    if profile in ("ground_truth", "localization"):
        try:
            nav_share = get_package_share_directory("nav2_bringup")
        except PackageNotFoundError:
            actions.append(LogInfo(msg="[tank_isaac] nav2_bringup is not installed; navigation skipped"))
        else:
            nav_params = os.path.join(package_share, "config", "nav2_params.yaml")
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(nav_share, "launch", "navigation_launch.py")),
                launch_arguments={"params_file": nav_params, "use_sim_time": "true",
                                  "autostart": "true", "use_composition": "False"}.items()))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("profile", default_value="ground_truth",
                              description="ground_truth|mapping|localization"),
        DeclareLaunchArgument("view", default_value="local", description="local|webrtc"),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("stage", default_value=""),
        DeclareLaunchArgument("ros_domain_id", default_value="43"),
        DeclareLaunchArgument("database", default_value="", description="RTAB-Map database for localization"),
        DeclareLaunchArgument("foxglove", default_value="true"),
        DeclareLaunchArgument("panel", default_value="true", description="web joystick panel"),
        DeclareLaunchArgument("panel_port", default_value="8780"),
        OpaqueFunction(function=_setup),
    ])
