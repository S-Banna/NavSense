from glob import glob
from setuptools import find_packages, setup

package_name = "navsense_fusion"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test", "test.*"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="NavSense",
    maintainer_email="noreply@example.com",
    description="Replay NavSense sessions and fuse wheel/IMU odometry for RTAB-Map.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "session_replay = navsense_fusion.session_replay:main",
            "wheel_odometry = navsense_fusion.wheel_odometry:main",
        ],
    },
)
