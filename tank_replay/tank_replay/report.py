#!/usr/bin/env python3
"""Duration, rate, gaps and IMU/camera skew for a tank bag."""
from __future__ import annotations

import argparse
from pathlib import Path
from typing import Dict, List, Optional

import yaml


def summarize_metadata(path: Path) -> dict:
    """Read rosbag2 metadata.yaml. `path` may be the bag dir or the yaml file."""
    bag = path if path.is_dir() else path.parent
    meta_path = bag / "metadata.yaml"
    if not meta_path.is_file():
        raise FileNotFoundError(meta_path)
    data = yaml.safe_load(meta_path.read_text(encoding="utf-8")) or {}
    info = data.get("rosbag2_bagfile_information") or data
    duration_ns = int((info.get("duration") or {}).get("nanoseconds") or 0)
    duration_s = duration_ns / 1e9 if duration_ns else 0.0
    topics = []
    for entry in info.get("topics_with_message_count") or []:
        meta = entry.get("topic_metadata") or {}
        count = int(entry.get("message_count") or 0)
        topics.append(
            {
                "name": meta.get("name") or "",
                "type": meta.get("type") or "",
                "count": count,
                "hz": (count / duration_s) if duration_s > 0 else 0.0,
            }
        )
    return {
        "bag": str(bag),
        "duration_s": duration_s,
        "message_count": int(info.get("message_count") or 0),
        "storage": info.get("storage_identifier") or "",
        "topics": topics,
    }


def _median(values: List[float]) -> Optional[float]:
    if not values:
        return None
    ordered = sorted(values)
    mid = len(ordered) // 2
    if len(ordered) % 2:
        return ordered[mid]
    return 0.5 * (ordered[mid - 1] + ordered[mid])


def _header_ns(data: bytes, type_name: str) -> Optional[int]:
    try:
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message

        msg = deserialize_message(data, get_message(type_name))
        stamp = msg.header.stamp
        return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
    except Exception:
        return None


def inspect_timing(
    bag: Path,
    imu_topic: str,
    camera_topics: List[str],
    gap_factor: float = 3.0,
) -> dict:
    """Gaps and IMU-to-camera skew. Falls back quietly when rosbag2_py is missing."""
    try:
        from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
    except ImportError:
        return {"available": False, "reason": "rosbag2_py is not installed"}

    storage = "sqlite3"
    meta = summarize_metadata(bag)
    if meta.get("storage"):
        storage = str(meta["storage"])
    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id=storage),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    wanted = {imu_topic, *camera_topics}
    prev: Dict[str, int] = {}
    intervals: Dict[str, List[float]] = {name: [] for name in wanted}
    last_imu: Optional[int] = None
    skews: Dict[str, List[float]] = {name: [] for name in camera_topics}

    while reader.has_next():
        topic, data, bag_ns = reader.read_next()
        if topic not in wanted:
            continue
        stamp = _header_ns(data, types.get(topic, "")) or int(bag_ns)
        if topic in prev:
            intervals[topic].append((stamp - prev[topic]) / 1e9)
        prev[topic] = stamp
        if topic == imu_topic:
            last_imu = stamp
        elif last_imu is not None and topic in skews:
            skews[topic].append((stamp - last_imu) / 1e9)

    gaps = {}
    for topic, dts in intervals.items():
        med = _median(dts)
        if med is None or med <= 0:
            gaps[topic] = {"median_dt_s": med, "gaps": 0}
            continue
        limit = gap_factor * med
        gaps[topic] = {
            "median_dt_s": med,
            "gaps": sum(1 for dt in dts if dt > limit),
            "max_dt_s": max(dts) if dts else 0.0,
        }
    skew = {}
    for topic, deltas in skews.items():
        if not deltas:
            continue
        abs_d = [abs(value) for value in deltas]
        skew[topic] = {
            "median_s": _median(deltas),
            "median_abs_s": _median(abs_d),
            "max_abs_s": max(abs_d),
            "samples": len(deltas),
        }
    return {"available": True, "gaps": gaps, "imu_skew": skew}


def _fmt_hz(value: float) -> str:
    return f"{value:6.2f} Hz"


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Report rates, gaps and camera/IMU skew")
    parser.add_argument("bag", help="Bag directory (MCAP)")
    parser.add_argument("--imu", default="/imu/data_raw")
    parser.add_argument(
        "--cameras",
        nargs="*",
        default=[
            "/camera/camera/color/image_raw/compressed",
            "/csi_cam/image_raw/compressed",
            "/camera/camera/color/image_raw",
            "/csi_cam/image_raw",
        ],
    )
    args = parser.parse_args(argv)
    bag = Path(args.bag).expanduser()
    summary = summarize_metadata(bag)
    print(f"bag: {summary['bag']}")
    print(f"duration: {summary['duration_s']:.2f} s  messages: {summary['message_count']}  storage: {summary['storage']}")
    print("topics:")
    names = set()
    for topic in summary["topics"]:
        names.add(topic["name"])
        print(f"  {_fmt_hz(topic['hz'])}  {topic['count']:8d}  {topic['name']}")

    cameras = [topic for topic in args.cameras if topic in names]
    timing = inspect_timing(bag if bag.is_dir() else bag.parent, args.imu, cameras)
    if not timing.get("available"):
        print(f"timing: skipped ({timing.get('reason')})")
        return 0
    print("gaps (dt > 3x median):")
    for topic, info in sorted((timing.get("gaps") or {}).items()):
        med = info.get("median_dt_s")
        med_s = f"{med:.4f}s" if med is not None else "n/a"
        print(f"  {topic}: median {med_s}  gaps {info.get('gaps', 0)}  max {info.get('max_dt_s', 0):.3f}s")
    print(f"skew vs {args.imu} (header stamp, camera minus imu):")
    skew = timing.get("imu_skew") or {}
    if not skew:
        print("  no overlapping camera messages")
    for topic, info in skew.items():
        print(
            f"  {topic}: median {info['median_s']*1e3:.1f} ms  "
            f"|median| {info['median_abs_s']*1e3:.1f} ms  "
            f"max {info['max_abs_s']*1e3:.1f} ms  n={info['samples']}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
