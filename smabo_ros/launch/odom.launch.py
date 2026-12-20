"""odom_node: /odom in ROS time + tf.

  source  (app) app: smabo-app's /odom (server/odom), re-stamped |
          ros: integrate /wheel_vels here (smabo-app's "Compute odometry" off,
          or its /odom not sent outside)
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
                "wheel_topic": "wheel_vels",
                "robot_topic": "mobile_robot_info",
                "output_topic": "odom",
            }],
        ),
    ])
