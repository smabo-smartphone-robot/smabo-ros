"""Camera: webrtc_camera_node (the phone's camera as /camera/image_raw).

smabo-app sends its camera over WebRTC; the signalling (/webrtc/offer,
/webrtc/answer, /webrtc/ice_candidate) comes through the phone's server and
smabo_ros_bridge. This node terminates the video and publishes
sensor_msgs/Image on /camera/image_raw (with /camera/camera_info), for your own image processing in ROS.
The basic image processing (faces, colours, ArUco, QR) runs in smabo-app.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from smabo_ros import robot_config


def generate_launch_description():
    capture_fps = ParameterValue(LaunchConfiguration("capture_fps"), value_type=float)
    return LaunchDescription([
        DeclareLaunchArgument("capture_fps", default_value="30.0",
                              description="frames per second published on /camera/image_raw (1-30)"),
        Node(
            package="smabo_ros",
            executable="webrtc_camera_node",
            name="webrtc_camera",
            output="screen",
            parameters=[{
                "image_topic": "camera/image_raw",
                # kept where the uploaded robot packages are (on the host, with docker compose)
                "camera_info_url": "file://" + os.path.join(robot_config.user_dir(), "camera_info", "phone.yaml"),
                "capture_fps": capture_fps,
            }],
        ),
    ])
