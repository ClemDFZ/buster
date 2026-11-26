from pathlib import Path

import yaml

from tank_replay.report import summarize_metadata


def test_summarize_metadata(tmp_path: Path):
    bag = tmp_path / "run"
    bag.mkdir()
    payload = {
        "rosbag2_bagfile_information": {
            "duration": {"nanoseconds": 2_000_000_000},
            "message_count": 100,
            "storage_identifier": "mcap",
            "topics_with_message_count": [
                {
                    "topic_metadata": {
                        "name": "/imu/data_raw",
                        "type": "sensor_msgs/msg/Imu",
                    },
                    "message_count": 100,
                }
            ],
        }
    }
    (bag / "metadata.yaml").write_text(yaml.safe_dump(payload), encoding="utf-8")
    summary = summarize_metadata(bag)
    assert summary["duration_s"] == 2.0
    assert summary["topics"][0]["hz"] == 50.0
    assert summary["storage"] == "mcap"
