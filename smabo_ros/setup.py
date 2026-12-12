import os
from glob import glob

from setuptools import find_packages, setup

package_name = "smabo_ros"

setup(
    name=package_name,
    version="0.2.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages",
         ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="smabo",
    maintainer_email="daigaku.robot@gmail.com",
    description="smabo nodes: odometry, MoveIt servo bridge, camera, Nav / mode managers.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "odom_node = smabo_ros.odom_node:main",
            "servo_trajectory_bridge = smabo_ros.servo_trajectory_bridge:main",
            "webrtc_camera_node = smabo_ros.webrtc_camera_node:main",
            "robot_model_server = smabo_ros.robot_model_server:main",
            "nav_manager = smabo_ros.nav_manager:main",
            "mode_manager = smabo_ros.mode_manager:main",
            "protocol_node = smabo_ros.protocol_node:main",
            "restamp_relay = smabo_ros.restamp_relay:main",
            "vio_odom_node = smabo_ros.vio_odom_node:main",
        ],
    },
)
