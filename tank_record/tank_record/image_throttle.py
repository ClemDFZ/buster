#!/usr/bin/env python3
"""Republish sensor_msgs/Image at a maximum rate.

Stands in for topic_tools/throttle, which is not installed on this image.
"""
from __future__ import annotations

import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class ImageThrottle(Node):
    def __init__(self) -> None:
        super().__init__("image_throttle")
        self.declare_parameter("in_topic", "")
        self.declare_parameter("out_topic", "")
        self.declare_parameter("max_hz", 15.0)
        src = str(self.get_parameter("in_topic").value).strip()
        dst = str(self.get_parameter("out_topic").value).strip()
        hz = float(self.get_parameter("max_hz").value)
        self._period = (1.0 / hz) if hz > 0.0 else 0.0
        self._last = 0.0
        if not src or not dst:
            raise RuntimeError("image_throttle needs in_topic and out_topic")
        self._pub = self.create_publisher(Image, dst, qos_profile_sensor_data)
        self.create_subscription(Image, src, self._on_image, qos_profile_sensor_data)
        self.get_logger().info(f"[throttle] {src} -> {dst} @ {hz:.1f} Hz")

    def _on_image(self, msg: Image) -> None:
        now = time.monotonic()
        if self._period > 0.0 and (now - self._last) < self._period:
            return
        self._last = now
        self._pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ImageThrottle()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
