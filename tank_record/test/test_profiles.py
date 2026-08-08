from datetime import datetime
from pathlib import Path

from tank_record.profiles import (
    bag_directory,
    bag_record_command,
    bag_storage_id,
    decompress_pairs,
    load_profiles,
    playback_topics,
    sanitize_label,
)

ROOT = Path(__file__).resolve().parents[1]


def test_default_profile_skips_rebuilt_topics():
    profiles = load_profiles(ROOT / "config" / "profiles.yaml")
    topics = profiles["default"]["record"]
    assert "/odom" not in topics
    assert "/tf" not in topics
    assert "/tf_static" in topics
    assert not any("points" in topic for topic in topics)
    assert "/csi_cam/image_raw/compressed" in topics
    assert "/camera/camera/depth/image_rect_raw/compressedDepth" in topics
    assert profiles["raw"]["compress"] == []


def test_playback_and_decompress():
    topics = [
        "/csi_cam/image_raw/compressed",
        "/camera/camera/depth/image_rect_raw/compressedDepth",
        "/imu/data_raw",
        "/tf_static",
    ]
    assert playback_topics(topics) == topics[:3]
    pairs = decompress_pairs(topics)
    assert pairs[0] == (
        "/csi_cam/image_raw/compressed",
        "/csi_cam/image_raw",
        "compressed",
    )
    assert pairs[1][2] == "compressedDepth"
    assert pairs[1][1] == "/camera/camera/depth/image_rect_raw"


def test_storage_id_is_known():
    assert bag_storage_id() in ("mcap", "sqlite3")


def test_bag_directory_name():
    when = datetime(2026, 11, 24, 15, 4, 5)
    path = bag_directory("/tmp/bags", "loop A", when)
    assert path.name == "20261124_150405_loop-A"
    assert sanitize_label("  ") == "run"


def test_bag_record_command():
    cmd = bag_record_command("mcap", "/tmp/bags/run", ["/imu/data_raw", "/odom_wheel"])
    assert cmd[:6] == ["ros2", "bag", "record", "-s", "mcap", "-o"]
    assert cmd[6] == "/tmp/bags/run"
    assert cmd[7:] == ["/imu/data_raw", "/odom_wheel"]
