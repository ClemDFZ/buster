import os
from glob import glob

from setuptools import setup

package_name = "tank_replay"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="user",
    maintainer_email="user@todo.todo",
    description="Replay a recorded tank bag into the live SLAM pipeline.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "bag_report = tank_replay.report:main",
        ],
    },
)
