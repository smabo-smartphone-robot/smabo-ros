import os
from glob import glob

from setuptools import find_packages, setup

package_name = "smabo_ros_bridge"

setup(
    name=package_name,
    version="0.4.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="smabo",
    maintainer_email="daigaku.robot@gmail.com",
    description="smabo-app's server <-> ROS 2",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "server_bridge = smabo_ros_bridge.server_bridge_node:main",
            "rosbridge = smabo_ros_bridge.rosbridge:main",
            "mdns = smabo_ros_bridge.mdns_node:main",
        ],
    },
)
