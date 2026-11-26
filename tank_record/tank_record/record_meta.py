#!/usr/bin/env python3
"""Write bag meta.yaml and a live ~/tank_bags/current.json while recording."""
from __future__ import annotations

import json
import os
import socket
import subprocess
import time
from pathlib import Path

import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, Imu, JointState
from std_msgs.msg import Float32MultiArray
from tf2_msgs.msg import TFMessage

TOPIC_TYPES = {
    "/imu/data_raw": (Imu, qos_profile_sensor_data),
    "/odom_wheel": (Odometry, 10),
    "/wheel/odom": (Odometry, 10),
    "/mega/wheel_omega": (Float32MultiArray, 10),
    "/pantilt/joint_states": (JointState, 10),
    "/tf_static": (TFMessage, 10),
}


def _type_for(topic: str):
    if topic in TOPIC_TYPES:
        return TOPIC_TYPES[topic]
    if topic.endswith("/camera_info"):
        return CameraInfo, qos_profile_sensor_data
    if topic.endswith("/compressed") or topic.endswith("/compressedDepth"):
        return CompressedImage, qos_profile_sensor_data
    if "image" in topic:
        return Image, qos_profile_sensor_data
    return None


def _atomic_write(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(text, encoding="utf-8")
    tmp.replace(path)


def _git_sha() -> str:
    candidates = [
        Path.home() / "clem_ws" / "buster_ws" / "src",
        Path.home() / "tank_ws" / "src",
        Path(__file__).resolve().parents[2],
    ]
    for candidate in candidates:
        if not candidate.is_dir():
            continue
        try:
            return subprocess.check_output(
                ["git", "-C", str(candidate), "rev-parse", "HEAD"],
                text=True,
                stderr=subprocess.DEVNULL,
            ).strip()
        except (OSError, subprocess.CalledProcessError):
            continue
    return "unknown"


def _urdf_sha256() -> str:
    import hashlib

    candidates = []
    try:
        from ament_index_python.packages import get_package_share_directory

        candidates.append(
            Path(get_package_share_directory("tank_description")) / "urdf" / "tank.urdf"
        )
    except Exception:
        pass
    candidates.append(
        Path.home() / "clem_ws" / "buster_ws" / "src" / "tank_description" / "urdf" / "tank.urdf"
    )
    for path in candidates:
        if path.is_file():
            return hashlib.sha256(path.read_bytes()).hexdigest()
    return "missing"


class RecordMeta(Node):
    def __init__(self) -> None:
        super().__init__("record_meta")
        self.declare_parameter("bag_dir", "")
        self.declare_parameter("label", "run")
        self.declare_parameter("profile", "default")
        self.declare_parameter("note", "")
        self.declare_parameter("topics", [""])

        self._bag_dir = Path(str(self.get_parameter("bag_dir").value)).expanduser()
        self._label = str(self.get_parameter("label").value)
        self._profile = str(self.get_parameter("profile").value)
        self._note = str(self.get_parameter("note").value)
        topics = list(self.get_parameter("topics").get_parameter_value().string_array_value)
        self._topics = [topic for topic in topics if topic]
        self._started = time.strftime("%Y-%m-%dT%H:%M:%S")
        self._counts = {topic: 0 for topic in self._topics}
        self._window = {topic: 0 for topic in self._topics}
        self._hz = {topic: 0.0 for topic in self._topics}
        self._meta_written = False
        self._window_t = time.monotonic()

        for topic in self._topics:
            kind = _type_for(topic)
            if kind is None:
                continue
            msg_type, qos = kind
            self.create_subscription(msg_type, topic, self._on_msg(topic), qos)

        self._write_meta(ended=None)
        self._write_status(active=True)
        self.create_timer(1.0, self._tick)
        self.get_logger().info(f"[record] bag {self._bag_dir} profile={self._profile}")

    def _on_msg(self, topic: str):
        def _cb(_msg) -> None:
            self._counts[topic] = self._counts.get(topic, 0) + 1
            self._window[topic] = self._window.get(topic, 0) + 1

        return _cb

    def _dir_bytes(self) -> int:
        if not self._bag_dir.is_dir():
            return 0
        total = 0
        for path in self._bag_dir.rglob("*"):
            if path.is_file():
                try:
                    total += path.stat().st_size
                except OSError:
                    continue
        return total

    def _meta(self, ended: str | None) -> dict:
        return {
            "label": self._label,
            "profile": self._profile,
            "note": self._note,
            "started": self._started,
            "ended": ended,
            "git_sha": _git_sha(),
            "urdf_sha256": _urdf_sha256(),
            "hostname": socket.gethostname(),
            "bag_dir": str(self._bag_dir),
            "topics": self._topics,
            "drive_enable": False,
        }

    def _write_meta(self, ended: str | None) -> None:
        text = yaml.safe_dump(self._meta(ended), sort_keys=False)
        sidecar = Path(str(self._bag_dir) + ".meta.yaml")
        _atomic_write(sidecar, text)
        if self._bag_dir.is_dir():
            _atomic_write(self._bag_dir / "meta.yaml", text)
            self._meta_written = True

    def _write_status(self, active: bool) -> None:
        rates = {
            topic: {"hz": round(self._hz.get(topic, 0.0), 2), "count": self._counts.get(topic, 0)}
            for topic in self._topics
        }
        payload = {
            "active": active,
            "path": str(self._bag_dir),
            "label": self._label,
            "profile": self._profile,
            "note": self._note,
            "started": self._started,
            "bytes": self._dir_bytes(),
            "topics": rates,
        }
        root = Path(os.environ.get("TANK_BAGS", str(Path.home() / "tank_bags")))
        _atomic_write(root / "current.json", json.dumps(payload))

    def _tick(self) -> None:
        now = time.monotonic()
        dt = max(1e-3, now - self._window_t)
        self._window_t = now
        for topic, count in list(self._window.items()):
            self._hz[topic] = count / dt
            self._window[topic] = 0
        if not self._meta_written:
            self._write_meta(ended=None)
        self._write_status(active=True)

    def destroy_node(self) -> bool:
        ended = time.strftime("%Y-%m-%dT%H:%M:%S")
        try:
            self._write_meta(ended=ended)
            self._write_status(active=False)
        except Exception as exc:
            self.get_logger().warn(f"[record] meta flush failed: {exc}")
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RecordMeta()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
