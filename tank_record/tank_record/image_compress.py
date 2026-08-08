#!/usr/bin/env python3
"""JPEG / compressedDepth republish without the image_transport plugins.

Those plugins are not installed here, and image_transport republish aborts
the record launch when it cannot load them.
"""
from __future__ import annotations

import struct

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image


class ImageCompress(Node):
    def __init__(self) -> None:
        super().__init__("image_compress")
        self.declare_parameter("in_topic", "")
        self.declare_parameter("out_topic", "")
        self.declare_parameter("transport", "compressed")
        self.declare_parameter("jpeg_quality", 80)
        src = str(self.get_parameter("in_topic").value).strip()
        dst = str(self.get_parameter("out_topic").value).strip()
        self._transport = str(self.get_parameter("transport").value).strip()
        self._quality = int(self.get_parameter("jpeg_quality").value)
        if not src or not dst:
            raise RuntimeError("image_compress needs in_topic and out_topic")
        self._pub = self.create_publisher(CompressedImage, dst, 10)
        self.create_subscription(Image, src, self._on_image, qos_profile_sensor_data)
        self.get_logger().info(f"[compress] {src} -> {dst} ({self._transport})")

    def _on_image(self, msg: Image) -> None:
        if self._transport == "compressedDepth":
            payload, fmt = self._depth(msg)
        else:
            payload, fmt = self._jpeg(msg)
        if payload is None:
            return
        out = CompressedImage()
        out.header = msg.header
        out.format = fmt
        out.data = payload
        self._pub.publish(out)

    def _jpeg(self, msg: Image):
        enc = msg.encoding.lower()
        if enc == "rgb8":
            bgr = cv2.cvtColor(self._pixels(msg, np.uint8, 3), cv2.COLOR_RGB2BGR)
            src_enc = "rgb8"
        elif enc == "bgr8":
            bgr = self._pixels(msg, np.uint8, 3)
            src_enc = "bgr8"
        elif enc == "mono8":
            bgr = self._pixels(msg, np.uint8, 1)
            src_enc = "mono8"
        else:
            self.get_logger().warn(f"jpeg skip encoding {msg.encoding}", throttle_duration_sec=5.0)
            return None, ""
        ok, buf = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), self._quality])
        if not ok:
            return None, ""
        return buf.tobytes(), f"{src_enc}; jpeg compressed {src_enc}"

    def _depth(self, msg: Image):
        enc = msg.encoding.lower()
        if enc not in ("16uc1", "mono16"):
            self.get_logger().warn(f"depth skip encoding {msg.encoding}", throttle_duration_sec=5.0)
            return None, ""
        depth = self._pixels(msg, np.uint16, 1)
        ok, png = cv2.imencode(".png", depth, [int(cv2.IMWRITE_PNG_COMPRESSION), 3])
        if not ok:
            return None, ""
        # compressed_depth_image_transport ConfigHeader: format, quant, quant_a
        header = struct.pack("<iff", 0, 1.0, 0.0)
        return header + png.tobytes(), "16UC1; compressedDepth"

    @staticmethod
    def _pixels(msg: Image, dtype, channels: int):
        item = np.dtype(dtype).itemsize
        row = msg.step // item
        raw = np.frombuffer(msg.data, dtype=dtype)
        if channels == 1:
            arr = raw.reshape(msg.height, row)[:, : msg.width]
        else:
            arr = raw.reshape(msg.height, row)[:, : msg.width * channels]
            arr = arr.reshape(msg.height, msg.width, channels)
        return np.ascontiguousarray(arr)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ImageCompress()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
