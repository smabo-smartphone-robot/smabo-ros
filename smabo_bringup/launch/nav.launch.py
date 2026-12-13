"""The navigation stack: Nav2 servers + nav_manager.

Started and stopped by mode_manager (smabo-ros's control screen's Navigation tab), which also
switches robot_state_publisher to the mobile-base URDF first. Can be run by
hand on top of bringup.launch.py too.

nav_manager runs either SLAM (mapping; Cartographer by default) or
map_server+AMCL (navigation) and switches between them on request from smabo-ros's control screen.
With odom:=vio the phone's visual-inertial odometry replaces the wheels and
there is no nav_manager (see below).

Arguments:
  slam      (false) start in mapping mode (SLAM) even when a map is given.
  slam_backend  (cartographer) SLAM for mapping mode: cartographer | slam_toolbox.
            slam_toolbox does not correct turning in place.
  map       map to start AMCL on: a yaml path or the name of a saved map. Empty
            (default): start in mapping mode (AMCL on an empty map cannot localize).
  maps_dir  where maps are saved / listed (default: $SMABO_MAPS_DIR, else ~/smabo-maps).
  odom      (wheel) wheel: odometry from the encoders (odom_node, bringup), SLAM / AMCL
            by nav_manager. vio: odometry from the phone's camera + IMU (OpenVINS,
            smabo_navigation vio.launch.py, fused with the phone's IMU by
            robot_localization) for a robot without encoders or LiDAR:
            no SLAM or AMCL; map -> odom is fixed, so goals are relative to where
            the robot started, on ``map`` (a yaml path) if given, else on an empty map.
            Nav2 drives through vio_odom_node, which stops the robot and cancels
            the goal when VIO is lost.
  arm / hand / breadboard / mount  accepted (mode_manager passes the model) but unused.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, SetRemap


def generate_launch_description():
    navigation = get_package_share_directory("smabo_navigation")
    nav2_params = os.path.join(navigation, "config", "nav2_params.yaml")
    empty_map = os.path.join(navigation, "maps", "empty_map.yaml")

    def map_or_default():
        # an empty map:= (mode_manager passes the bringup value through) means the default
        m = LaunchConfiguration("map")
        return PythonExpression(["'", m, "' or '", empty_map, "'"])

    vio = PythonExpression(["'", LaunchConfiguration("odom"), "' == 'vio'"])
    nav2_args = {"params_file": nav2_params, "autostart": "true"}

    def nav2():
        return PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("nav2_bringup"), "launch", "navigation_launch.py"))

    return LaunchDescription([
        DeclareLaunchArgument("odom", default_value="wheel"),
        DeclareLaunchArgument("slam", default_value="false"),
        DeclareLaunchArgument("map", default_value=""),
        DeclareLaunchArgument("maps_dir", default_value=""),
        # SLAM for mapping mode: cartographer (tracks turning in place) or slam_toolbox
        DeclareLaunchArgument("slam_backend", default_value="cartographer"),
        *[DeclareLaunchArgument(k, default_value="") for k in ("arm", "hand", "breadboard", "mount")],

        IncludeLaunchDescription(nav2(), condition=UnlessCondition(vio),
                                 launch_arguments=nav2_args.items()),
        # --- odom:=vio: phone visual-inertial odometry, map -> odom fixed ---
        # Nav2's drive commands (the velocity smoother's output and the recovery
        # behaviours') go to nav/cmd_vel, and vio_odom_node passes them on to
        # /cmd_vel only while VIO is alive: without odometry Nav2 would keep
        # driving on its last pose. Node-targeted remaps leave the controller ->
        # smoother topic (cmd_vel_nav) alone.
        GroupAction(condition=IfCondition(vio), actions=[
            SetRemap(src="velocity_smoother:cmd_vel_smoothed", dst="nav/cmd_vel"),
            SetRemap(src="behavior_server:cmd_vel", dst="nav/cmd_vel"),
            IncludeLaunchDescription(nav2(), launch_arguments=nav2_args.items()),
        ]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(navigation, "launch", "vio.launch.py")),
            condition=IfCondition(vio),
            launch_arguments={"cmd_in": "nav/cmd_vel"}.items(),
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="map_to_odom",
            arguments=["--frame-id", "map", "--child-frame-id", "odom"],
            condition=IfCondition(vio),
        ),
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            parameters=[{"yaml_filename": map_or_default()}],
            condition=IfCondition(vio),
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_vio_map",
            output="screen",
            parameters=[{"autostart": True, "node_names": ["map_server"]}],
            condition=IfCondition(vio),
        ),
        Node(
            condition=UnlessCondition(vio),
            package="smabo_ros",
            executable="nav_manager",
            name="nav_manager",
            output="screen",
            parameters=[{
                "initial_mode": PythonExpression(
                    ["'mapping' if '", LaunchConfiguration("slam"), "' == 'true' or not '",
                     LaunchConfiguration("map"), "' else 'navigation'"]),
                "initial_map": map_or_default(),
                "maps_dir": LaunchConfiguration("maps_dir"),
                "nav2_params": nav2_params,
                "slam_backend": LaunchConfiguration("slam_backend"),
                "slam_params": os.path.join(navigation, "config", "slam_toolbox.yaml"),
            }],
        ),
    ])
