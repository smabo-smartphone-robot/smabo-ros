"""odom_node: /odom in ROS time + tf.

  source  (app) app: the /odom the server hands out (server/odom; smabo-mcu
          integrates its own), re-stamped |
          ros: integrate the wheels' /joint_states here (when that /odom is not sent outside)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("source", default_value="app"),
        Node(
            package="smabo_ros",
            executable="odom_node",
            name="odom",
            output="screen",
            parameters=[{
                "source": LaunchConfiguration("source"),
                "publish_tf": True,
                "input_topic": "server/odom",
                "joint_topic": "joint_states",
                "robot_topic": "mobile_robot_info",
                "output_topic": "odom",
            }],
        ),
    ])
