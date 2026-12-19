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
    description="smabo nodes: odometry, MoveIt servo bridge, camera, Nav manager, stack monitor.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "odom_node = smabo_ros.odom_node:main",
            "servo_trajectory_bridge = smabo_ros.servo_trajectory_bridge:main",
            "webrtc_camera_node = smabo_ros.webrtc_camera_node:main",
            "robot_model_server = smabo_ros.robot_model_server:main",
            "nav_manager = smabo_ros.nav_manager:main",
            "robot_manager = smabo_ros.robot_manager:main",
            "stack_runner = smabo_ros.stack_runner:main",
            "ui_server = smabo_ros.ui_server:main",
            "llm_tools = smabo_ros.llm_tools:main",
        ],
    },
)
