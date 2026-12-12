"""Visual-inertial odometry from the phone: OpenVINS + vio_odom_node.

  phone camera (/camera/image_raw, from webrtc_camera) ─┐
  phone IMU    (/imu/data, 100 Hz)                     ─┴─> ov_msckf (OpenVINS)
      -> /ov_msckf/odomimu -> vio_odom_node -> vio/odom ─┐
  phone IMU    (/imu/data, yaw rate)                     ─┴─> ekf_vio (robot_localization)
      -> /odom + TF odom -> base_link

The EKF (config/ekf_vio.yaml) keeps /odom and the TF going while OpenVINS has
no pose: with zero-velocity updates it publishes none until the robot first
moves, and Nav2 needs odom -> base_link to start. ekf:=false: vio_odom_node
publishes /odom and the TF itself (nothing until the first VIO pose).

For a robot without wheel encoders (smabo-sim --model mobile, or TT motors):
it replaces odom_node's wheel odometry, so do not run both on encoders.

OpenVINS (GPL-3.0) is not part of this repository: the image builds it from
upstream, unmodified (docker/Dockerfile), and it runs as its own node.

Arguments:
  config     folder with estimator_config.yaml + kalibr_*.yaml, or a name under
             smabo_navigation/config/openvins (default: sim, smabo-sim's phone)
  verbosity  OpenVINS log level: ALL, DEBUG, INFO, WARNING, ERROR, SILENT (INFO)
  imu_xyz / imu_rpy  the phone's IMU in base_link (default: the front holder);
             also published as base_link -> imu_link for the EKF
  ekf        (true) fuse VIO with the phone's IMU in robot_localization
  cmd_in     Nav2's velocity commands, passed on to /cmd_vel only while VIO is
             alive (nav.launch.py sets nav/cmd_vel). Empty (default): no guard.
  dither     (0.3) with cmd_in: scale the passed commands by 1 +/- dither in turn,
             so the robot never drives at a constant speed and the VIO scale
             stays observable (vio_odom_node). 0: off.
  dither_period  (2.0) seconds for one up + down of the dither
  z_limit    (0.08) m: when OpenVINS' height moves by more within z_window
             seconds, its filter has gone wrong: vio_odom_node stops the robot,
             cancels the goals and ends OpenVINS, which is respawned. 0: off.
  z_window   (20.0) seconds for z_limit (a slow drift of a working OpenVINS,
             a few cm over a long drive, does not count)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PI_2 = "1.5707963267948966"


def _nodes(context):
    config = LaunchConfiguration("config").perform(context)
    if not os.path.isdir(config):
        config = os.path.join(get_package_share_directory("smabo_navigation"), "config", "openvins", config)
    estimator = os.path.join(config, "estimator_config.yaml")
    if not os.path.isfile(estimator):
        raise RuntimeError(f"vio.launch.py: no estimator_config.yaml in {config}")
    floats = lambda name: [float(v) for v in LaunchConfiguration(name).perform(context).split(",")]  # noqa: E731
    ekf = LaunchConfiguration("ekf").perform(context).lower() in ("true", "1")
    xyz, rpy = floats("imu_xyz"), floats("imu_rpy")
    vio_odom = {"imu_xyz": xyz, "imu_rpy": rpy, "cmd_in": LaunchConfiguration("cmd_in").perform(context),
                "dither": float(LaunchConfiguration("dither").perform(context)),
                "dither_period": float(LaunchConfiguration("dither_period").perform(context)),
                "z_limit": float(LaunchConfiguration("z_limit").perform(context)),
                "z_window": float(LaunchConfiguration("z_window").perform(context)),
                "restart_cmd": ["pkill", "-f", "lib/ov_msckf/run_subscribe_msckf"]}
    if ekf:
        vio_odom.update({"odom_topic": "vio/odom", "publish_tf": False, "fused_topic": "/odom"})
    nodes = [
        Node(
            package="ov_msckf",
            executable="run_subscribe_msckf",
            namespace="ov_msckf",
            output="screen",
            # OpenVINS exits when its filter breaks (negative covariance; seen in
            # smabo-sim after sensor stalls and on driving off fast from a still
            # start), and vio_odom_node ends it when its height jumps (z_limit);
            # vio_odom_node keeps /odom continuous across restarts
            respawn=True,
            respawn_delay=1.0,
            parameters=[{
                "config_path": estimator,
                "verbosity": LaunchConfiguration("verbosity"),
                "use_stereo": False,
                "max_cameras": 1,
                "publish_global_to_imu_tf": False,     # vio_odom_node publishes odom -> base_link
                "publish_calibration_tf": False,
            }],
        ),
        Node(
            package="smabo_ros",
            executable="vio_odom_node",
            name="vio_odom",
            output="screen",
            parameters=[vio_odom],
        ),
    ]
    if ekf:
        nodes += [
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="imu_link_tf",
                arguments=["--frame-id", "base_link", "--child-frame-id", "imu_link",
                           "--x", str(xyz[0]), "--y", str(xyz[1]), "--z", str(xyz[2]),
                           "--roll", str(rpy[0]), "--pitch", str(rpy[1]), "--yaw", str(rpy[2])],
            ),
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_vio",
                output="screen",
                parameters=[os.path.join(get_package_share_directory("smabo_navigation"), "config", "ekf_vio.yaml")],
                remappings=[("odometry/filtered", "/odom")],
            ),
        ]
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value="sim"),
        DeclareLaunchArgument("verbosity", default_value="INFO"),
        DeclareLaunchArgument("imu_xyz", default_value="0.058,0.0,0.05"),
        DeclareLaunchArgument("imu_rpy", default_value=f"0.0,{PI_2},0.0"),
        DeclareLaunchArgument("ekf", default_value="true"),
        DeclareLaunchArgument("cmd_in", default_value=""),
        DeclareLaunchArgument("dither", default_value="0.3"),
        DeclareLaunchArgument("dither_period", default_value="2.0"),
        DeclareLaunchArgument("z_limit", default_value="0.08"),
        DeclareLaunchArgument("z_window", default_value="20.0"),
        OpaqueFunction(function=_nodes),
    ])
