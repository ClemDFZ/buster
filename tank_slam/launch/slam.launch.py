#!/usr/bin/env python3
"""odom_mux + RTAB-Map. VO is published on /odom_vo; only odom_mux publishes /odom."""
from __future__ import annotations

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _truthy(value: str) -> bool:
    return value.strip().lower() in ("1", "true", "yes", "on")


def _setup(context, *_args, **_kwargs):
    share = get_package_share_directory("tank_slam")
    use_sim = _truthy(LaunchConfiguration("use_sim_time").perform(context))
    odom_source = LaunchConfiguration("odom_source").perform(context).strip().lower()
    if odom_source not in ("wheels", "vo", "fuse", "auto"):
        odom_source = "wheels"
    localization = _truthy(LaunchConfiguration("localization").perform(context))
    slam = _truthy(LaunchConfiguration("slam").perform(context)) or localization
    database = LaunchConfiguration("database").perform(context).strip()
    start_mux = _truthy(LaunchConfiguration("start_odom_mux").perform(context))
    start_vo = _truthy(LaunchConfiguration("start_vo").perform(context))
    delete_db = _truthy(LaunchConfiguration("delete_db").perform(context))
    start_rsp = _truthy(LaunchConfiguration("rsp").perform(context))
    start_joints = _truthy(LaunchConfiguration("joints").perform(context))
    sim_params = {"use_sim_time": use_sim}
    output = LaunchConfiguration("output").perform(context).strip() or "screen"
    if output not in ("screen", "log", "both"):
        output = "screen"

    actions = [
        LogInfo(
            msg=f"[tank_slam] slam={slam} localization={localization} "
            f"odom_source={odom_source} use_sim_time={use_sim}"
        )
    ]

    if start_mux:
        try:
            base_share = get_package_share_directory("tank_base")
        except PackageNotFoundError:
            actions.append(LogInfo(msg="[tank_slam] tank_base is not installed; odom_mux skipped"))
        else:
            actions.append(
                Node(
                    package="tank_base",
                    executable="odom_mux",
                    name="odom_mux",
                    output=output,
                    parameters=[
                        os.path.join(base_share, "config", "odom_mux.yaml"),
                        {"mode": odom_source, "publish_tf": True, **sim_params},
                    ],
                )
            )

    robot_desc = ""
    if start_rsp or start_joints:
        try:
            desc_share = get_package_share_directory("tank_description")
            urdf_path = os.path.join(desc_share, "urdf", "tank.urdf")
            with open(urdf_path, encoding="utf-8") as handle:
                robot_desc = handle.read()
        except (PackageNotFoundError, OSError) as exc:
            actions.append(LogInfo(msg=f"[tank_slam] URDF unavailable: {exc}"))

    if start_joints and robot_desc:
        try:
            viz_share = get_package_share_directory("tank_viz")
        except PackageNotFoundError:
            actions.append(LogInfo(msg="[tank_slam] tank_viz is not installed; joint aggregator skipped"))
        else:
            actions.append(
                Node(
                    package="tank_viz",
                    executable="joint_state_aggregator",
                    name="joint_state_aggregator",
                    output=output,
                    parameters=[
                        os.path.join(viz_share, "config", "viz.yaml"),
                        sim_params,
                    ],
                )
            )

    if start_rsp and robot_desc:
        actions.append(
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output=output,
                parameters=[{"robot_description": robot_desc, **sim_params}],
            )
        )

    if not slam:
        return actions

    try:
        get_package_share_directory("rtabmap_odom")
        get_package_share_directory("rtabmap_slam")
    except PackageNotFoundError:
        actions.append(
            LogInfo(msg="[tank_slam] rtabmap_odom/rtabmap_slam are not installed; SLAM skipped")
        )
        return actions

    yaml_path = os.path.join(share, "config", "rtabmap_d4xx.yaml")
    image_remaps = [
        ("rgb/image", "/camera/camera/color/image_raw"),
        ("depth/image", "/camera/camera/depth/image_rect_raw"),
        ("rgb/camera_info", "/camera/camera/color/camera_info"),
    ]
    if start_vo:
        actions.append(
            Node(
                package="rtabmap_odom",
                executable="rgbd_odometry",
                name="rgbd_odometry",
                output=output,
                parameters=[yaml_path, sim_params],
                remappings=image_remaps + [("odom", "/odom_vo")],
            )
        )
    rtab_params = {
        **sim_params,
        "Mem/IncrementalMemory": "false" if localization else "true",
        "Mem/InitWMWithAllNodes": "true" if localization else "false",
    }
    if database:
        rtab_params["database_path"] = database
    actions.append(
        Node(
            package="rtabmap_slam",
            executable="rtabmap",
            name="rtabmap",
            output=output,
            parameters=[yaml_path, rtab_params],
            arguments=["-d"] if delete_db else [],
            remappings=image_remaps + [("odom", "/odom")],
        )
    )
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument(
                "odom_source",
                default_value="wheels",
                description="wheels|vo|fuse|auto — odom_mux mode",
            ),
            DeclareLaunchArgument("localization", default_value="false"),
            DeclareLaunchArgument("slam", default_value="true"),
            DeclareLaunchArgument("database", default_value=""),
            DeclareLaunchArgument("start_odom_mux", default_value="true"),
            DeclareLaunchArgument(
                "start_vo",
                default_value="true",
                description="Start rgbd_odometry on /odom_vo. False when the VO stack already did.",
            ),
            DeclareLaunchArgument(
                "delete_db",
                default_value="false",
                description="Pass -d so rtabmap wipes its database on start",
            ),
            DeclareLaunchArgument("rsp", default_value="true"),
            DeclareLaunchArgument(
                "output",
                default_value="screen",
                description="screen|log|both — where odom_mux, rsp and RTAB-Map write",
            ),
            DeclareLaunchArgument(
                "joints",
                default_value="false",
                description="Start joint_state_aggregator (replay of pantilt + wheel omega)",
            ),
            OpaqueFunction(function=_setup),
        ]
    )
