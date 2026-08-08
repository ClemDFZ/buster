import os
from glob import glob

from setuptools import setup

package_name = "tank_record"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="user",
    maintainer_email="user@todo.todo",
    description="Record the real tank sensors to an MCAP bag.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "record_meta = tank_record.record_meta:main",
            "image_throttle = tank_record.image_throttle:main",
            "image_compress = tank_record.image_compress:main",
        ],
    },
)
