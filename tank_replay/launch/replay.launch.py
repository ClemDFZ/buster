#!/usr/bin/env python3
"""Play a tank bag on a simulated clock and rebuild the live sensor contract."""
from __future__ import annotations

import os
from pathlib import Path

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _truthy(value: str) -> bool:
    return value.strip().lower() in ("1", "true", "yes", "on")


def _read_recorded_topics(bag: Path) -> list:
    """Prefer the recorder sidecar, then meta.yaml inside the bag."""
    for candidate in (Path(str(bag) + ".meta.yaml"), bag / "meta.yaml"):
        if not candidate.is_file():
            continue
        try:
            data = yaml.safe_load(candidate.read_text(encoding="utf-8")) or {}
        except Exception:
            continue
        topics = data.get("topics") or []
        if topics:
            return [str(topic) for topic in topics]
    meta = bag / "metadata.yaml"
    if not meta.is_file():
        return []
    try:
        data = yaml.safe_load(meta.read_text(encoding="utf-8")) or {}
    except Exception:
        return []
    info = data.get("rosbag2_bagfile_information") or {}
    names = []
    for entry in info.get("topics_with_message_count") or []:
        name = ((entry.get("topic_metadata") or {}).get("name")) or ""
        if name:
            names.append(name)
    return names


def _setup(context, *_args, **_kwargs):
    bag = os.path.expanduser(LaunchConfiguration("bag").perform(context).strip())
    if not bag:
        return [LogInfo(msg="[tank_replay] set bag:=/path/to/bag")]
    bag_path = Path(bag)
    if not bag_path.is_dir():
        return [LogInfo(msg=f"[tank_replay] bag directory not found: {bag}")]

    rate = LaunchConfiguration("rate").perform(context).strip() or "1.0"
    offset = LaunchConfiguration("start_offset").perform(context).strip() or "0.0"
    slam = LaunchConfiguration("slam").perform(context)
    odom_source = LaunchConfiguration("odom_source").perform(context)
    foxglove = _truthy(LaunchConfiguration("foxglove").perform(context))

    recorded = _read_recorded_topics(bag_path)
    play_topics = [topic for topic in recorded if topic not in ("/tf", "/tf_static")]
    actions = [
        LogInfo(
            msg=f"[tank_replay] bag={bag} rate={rate} offset={offset}s "
            f"topics={len(play_topics) or 'all'}"
        )
    ]
    play_cmd = [
        "ros2", "bag", "play", bag,
        "--clock",
        "--rate", rate,
        "--start-offset", offset,
    ]
    if play_topics:
        play_cmd.extend(["--topics", *play_topics])
    actions.append(ExecuteProcess(cmd=play_cmd, output="screen"))

    for topic in play_topics:
        if topic.endswith("/compressedDepth"):
            transport = "compressedDepth"
            raw = topic[: -len("/compressedDepth")]
        elif topic.endswith("/compressed"):
            transport = "compressed"
            raw = topic[: -len("/compressed")]
        else:
            continue
        actions.append(
            Node(
                package="image_transport",
                executable="republish",
                name="decompress_" + raw.strip("/").replace("/", "_")[:48],
                output="screen",
                arguments=[transport, "raw"],
                remappings=[
                    ("in/" + transport, topic),
                    ("out", raw),
                ],
                parameters=[{"use_sim_time": True}],
            )
        )

    try:
        get_package_share_directory("depth_image_proc")
    except PackageNotFoundError:
        actions.append(
            LogInfo(
                msg="[tank_replay] depth_image_proc is not installed; "
                "point cloud will not be rebuilt (apt install ros-humble-depth-image-proc)"
            )
        )
    else:
        actions.append(
            Node(
                package="depth_image_proc",
                executable="point_cloud_xyzrgb_node",
                name="points_from_depth",
                output="screen",
                parameters=[{"use_sim_time": True}],
                remappings=[
                    ("rgb/image_rect_color", "/camera/camera/color/image_raw"),
                    ("rgb/camera_info", "/camera/camera/color/camera_info"),
                    ("depth_registered/image_rect", "/camera/camera/depth/image_rect_raw"),
                    ("depth_registered/points", "/camera/camera/depth/color/points"),
                ],
            )
        )

    try:
        slam_share = get_package_share_directory("tank_slam")
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(slam_share, "launch", "slam.launch.py")),
                launch_arguments={
                    "use_sim_time": "true",
                    "odom_source": odom_source,
                    "slam": slam,
                    "joints": "true",
                    "rsp": "true",
                    "start_odom_mux": "true",
                }.items(),
            )
        )
    except PackageNotFoundError:
        actions.append(LogInfo(msg="[tank_replay] tank_slam is not installed"))

    if foxglove:
        try:
            viz_share = get_package_share_directory("tank_viz")
        except PackageNotFoundError:
            actions.append(LogInfo(msg="[tank_replay] tank_viz is not installed; Foxglove skipped"))
        else:
            try:
                get_package_share_directory("foxglove_bridge")
            except PackageNotFoundError:
                actions.append(
                    LogInfo(
                        msg="[tank_replay] foxglove_bridge is not installed; viewer skipped "
                        "(apt install ros-humble-foxglove-bridge)"
                    )
                )
            else:
                actions.append(
                    Node(
                        package="foxglove_bridge",
                        executable="foxglove_bridge",
                        name="foxglove_bridge",
                        output="screen",
                        parameters=[
                            os.path.join(viz_share, "config", "foxglove_local.yaml"),
                            {"use_sim_time": True},
                        ],
                    )
                )
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("bag", default_value="", description="Directory of an MCAP bag"),
            DeclareLaunchArgument("rate", default_value="1.0"),
            DeclareLaunchArgument("start_offset", default_value="0.0"),
            DeclareLaunchArgument("slam", default_value="true"),
            DeclareLaunchArgument("odom_source", default_value="wheels"),
            DeclareLaunchArgument("foxglove", default_value="true"),
            OpaqueFunction(function=_setup),
        ]
    )
