#!/usr/bin/env python3
"""Record a real-robot bag. Optionally bring up the base read-only and the turret."""
from __future__ import annotations

import os
from datetime import datetime
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from tank_record.profiles import bag_directory, bag_storage_id, load_profiles, sanitize_label


def _truthy(value: str) -> bool:
    return value.strip().lower() in ("1", "true", "yes", "on")


def _node_running(name: str) -> bool:
    """True when a ROS node process with this name is already up."""
    needle = f"__node:={name}".encode()
    try:
        entries = list(Path("/proc").iterdir())
    except OSError:
        return False
    for entry in entries:
        if not entry.name.isdigit():
            continue
        try:
            cmd = (entry / "cmdline").read_bytes()
        except OSError:
            continue
        if needle in cmd:
            return True
    return False


def _safe_name(topic: str) -> str:
    return topic.strip("/").replace("/", "_")[:48]


def _setup(context, *_args, **_kwargs):
    share = get_package_share_directory("tank_record")
    profiles = load_profiles(os.path.join(share, "config", "profiles.yaml"))
    profile_name = LaunchConfiguration("profile").perform(context).strip() or "default"
    if profile_name not in profiles:
        profile_name = "default"
    profile = profiles[profile_name]
    topics = list(profile.get("record") or [])
    label = sanitize_label(LaunchConfiguration("label").perform(context))
    note = LaunchConfiguration("note").perform(context)
    root = os.path.expanduser(LaunchConfiguration("output_dir").perform(context))
    os.makedirs(root, exist_ok=True)
    bag_dir = str(bag_directory(root, label, datetime.now()))
    storage = bag_storage_id()

    actions = [
        LogInfo(
            msg=f"[tank_record] profile={profile_name} storage={storage} bag={bag_dir} "
            f"({profile.get('note', '')})"
        ),
    ]
    if storage != "mcap":
        actions.append(
            LogInfo(
                msg="[tank_record] MCAP plugin missing "
                "(sudo apt install ros-humble-rosbag2-storage-mcap); using sqlite3"
            )
        )
    bag_now = _truthy(LaunchConfiguration("bag").perform(context))
    drive_enable = _truthy(LaunchConfiguration("drive_enable").perform(context))
    if not bag_now:
        actions.append(
            LogInfo(msg="[tank_record] bag waiting for /record/bag_start")
        )
    actions.append(
        Node(
            package="tank_record",
            executable="record_meta",
            name="record_meta",
            output="screen",
            parameters=[
                {
                    "bag_dir": bag_dir,
                    "label": label,
                    "profile": profile_name,
                    "note": note,
                    "topics": topics,
                    "storage": storage,
                    "autostart": bag_now,
                    "drive_enable": drive_enable,
                }
            ],
        )
    )

    for spec in profile.get("compress") or []:
        topic = str(spec.get("topic") or "")
        transport = str(spec.get("transport") or "compressed")
        max_hz = float(spec.get("max_hz") or 0.0)
        if not topic:
            continue
        source = topic
        if max_hz > 0.0:
            throttled = topic + "_throttle"
            actions.append(
                Node(
                    package="tank_record",
                    executable="image_throttle",
                    name="throttle_" + _safe_name(topic),
                    output="screen",
                    parameters=[
                        {
                            "in_topic": topic,
                            "out_topic": throttled,
                            "max_hz": max_hz,
                        }
                    ],
                )
            )
            source = throttled
        out_suffix = "/compressedDepth" if transport == "compressedDepth" else "/compressed"
        actions.append(
            Node(
                package="tank_record",
                executable="image_compress",
                name="compress_" + _safe_name(topic),
                output="screen",
                parameters=[
                    {
                        "in_topic": source,
                        "out_topic": topic + out_suffix,
                        "transport": transport,
                    }
                ],
            )
        )

    if _truthy(LaunchConfiguration("bringup").perform(context)):
        if _node_running("mega_bridge"):
            actions.append(
                LogInfo(msg="[tank_record] mega_bridge already running, leaving base up")
            )
        else:
            try:
                base_share = get_package_share_directory("tank_base")
                actions.append(
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            os.path.join(base_share, "launch", "tank_base.launch.py")
                        ),
                        launch_arguments={
                            "drive_enable": "true" if drive_enable else "false",
                            "publish_tf": "true",
                        }.items(),
                    )
                )
            except PackageNotFoundError:
                actions.append(LogInfo(msg="[tank_record] tank_base is not installed"))
        if _node_running("pantilt_bridge"):
            actions.append(
                LogInfo(msg="[tank_record] pantilt_bridge already running, leaving pantilt up")
            )
        else:
            try:
                pantilt_share = get_package_share_directory("tank_pantilt")
                actions.append(
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            os.path.join(pantilt_share, "launch", "pantilt.launch.py")
                        ),
                    )
                )
            except PackageNotFoundError:
                actions.append(LogInfo(msg="[tank_record] tank_pantilt is not installed"))
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("label", default_value="manual"),
            DeclareLaunchArgument("profile", default_value="default"),
            DeclareLaunchArgument("note", default_value=""),
            DeclareLaunchArgument("output_dir", default_value="~/tank_bags"),
            DeclareLaunchArgument(
                "bringup",
                default_value="true",
                description="Start tank_base and tank_pantilt",
            ),
            DeclareLaunchArgument(
                "bag",
                default_value="true",
                description="Start rosbag immediately. False: wait for /record/bag_start",
            ),
            DeclareLaunchArgument(
                "drive_enable",
                default_value="false",
                description="True: Mega follows /cmd_vel (USB slave). False: radio keeps the wheels",
            ),
            OpaqueFunction(function=_setup),
        ]
    )
