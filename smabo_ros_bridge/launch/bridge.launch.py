"""Connect smabo-ros to smabo-app's hub on the phone.

  ros2 launch smabo_ros_bridge bridge.launch.py hub_url:=ws://192.168.1.20:9090/
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("hub_url", default_value="", description="ws://<phone>:9090/"),
        Node(
            package="smabo_ros_bridge",
            executable="hub_bridge",
            name="hub_bridge",
            output="screen",
            parameters=[{"hub_url": LaunchConfiguration("hub_url")}],
        ),
    ])
