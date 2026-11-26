#!/usr/bin/env python3
"""Static smoke check for the installed Tank Isaac contract."""
from pathlib import Path
import xml.etree.ElementTree as ET


def main() -> int:
    root = Path(__file__).resolve().parents[1]
    urdf = root.parent / "tank_description" / "urdf" / "tank.urdf"
    if not urdf.is_file():
        print(f"missing tank_description URDF: {urdf}")
        return 2
    robot = ET.parse(urdf).getroot()
    names = {j.get("name") for j in robot.findall("joint")}
    required = {
        "FR_wheel_joint", "FL_joint", "RR_joint", "RL_joint", "pan_joint", "tilt_joint",
        "camera_link_joint", "camera_color_optical_joint", "camera_depth_optical_joint",
    }
    missing = sorted(required - names)
    if missing:
        print("missing joints:", ", ".join(missing))
        return 1
    print(f"tank_isaac contract OK: {len(robot.findall('link'))} links, {len(names)} joints")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
