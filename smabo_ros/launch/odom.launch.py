from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="smabo_ros",
            executable="odom_node",
            name="odom",
            output="screen",
            parameters=[{
                "publish_tf": True,
                "input_topic": "server/odom",
                "output_topic": "odom",
            }],
        ),
    ])
