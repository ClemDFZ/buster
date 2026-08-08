"""Bag profile helpers. No ROS imports, so unit tests can load them directly."""
from __future__ import annotations

import re
from datetime import datetime
from pathlib import Path
from typing import Iterable, List, Sequence, Tuple

SKIP_ON_PLAY = {"/tf", "/tf_static"}


def bag_storage_id() -> str:
    """Prefer MCAP. This Humble image often only has the sqlite3 plugin."""
    import subprocess

    try:
        out = subprocess.check_output(
            ["ros2", "bag", "record", "-h"],
            text=True,
            stderr=subprocess.STDOUT,
        )
    except (OSError, subprocess.CalledProcessError) as exc:
        out = getattr(exc, "output", "") or ""
    if "mcap" in out:
        return "mcap"
    return "sqlite3"


def sanitize_label(label: str) -> str:
    cleaned = re.sub(r"[^A-Za-z0-9_-]+", "-", (label or "").strip())
    cleaned = cleaned.strip("-") or "run"
    return cleaned[:40]


def bag_record_command(storage: str, bag_dir: str, topics: Sequence[str]) -> List[str]:
    """ros2 bag record argv. The output directory must not exist yet."""
    return ["ros2", "bag", "record", "-s", storage, "-o", str(bag_dir), *list(topics)]


def bag_directory(root: Path | str, label: str, when: datetime | None = None) -> Path:
    when = when or datetime.now()
    name = when.strftime("%Y%m%d_%H%M%S") + "_" + sanitize_label(label)
    return Path(root) / name


def load_profiles(path: Path | str) -> dict:
    import yaml

    data = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
    profiles = data.get("profiles") or {}
    if not isinstance(profiles, dict) or not profiles:
        raise ValueError(f"no profiles in {path}")
    for name, profile in profiles.items():
        topics = profile.get("record") or []
        if "/odom" in topics:
            raise ValueError(f"profile {name} must not record /odom (rebuilt on replay)")
        if "/tf" in topics:
            raise ValueError(f"profile {name} must not record /tf")
        if any("points" in str(topic) for topic in topics):
            raise ValueError(f"profile {name} must not record the point cloud")
    return profiles


def playback_topics(record_topics: Sequence[str]) -> List[str]:
    """Topics to pass to ros2 bag play. Static TF is owned by robot_state_publisher."""
    return [topic for topic in record_topics if topic not in SKIP_ON_PLAY]


def decompress_pairs(record_topics: Iterable[str]) -> List[Tuple[str, str, str]]:
    """Return (compressed_topic, raw_topic, transport) for image_transport republish."""
    pairs: List[Tuple[str, str, str]] = []
    for topic in record_topics:
        if topic.endswith("/compressedDepth"):
            raw = topic[: -len("/compressedDepth")]
            pairs.append((topic, raw, "compressedDepth"))
        elif topic.endswith("/compressed"):
            raw = topic[: -len("/compressed")]
            pairs.append((topic, raw, "compressed"))
    return pairs
