"""Bring up the smabo ROS 2 graph.

Composes, in one place:
  - robot_state_publisher (smabo_description)         → static TF + URDF
  - odom_node (smabo_ros)                       → /odom in ROS time + tf (smabo-app's, or
                                                        computed here: odom_source)
  - hub_bridge (smabo_ros_bridge)                     → smabo-app's hub on the phone <-> ROS 2
                                                        (the robot's topics in, /cmd_vel etc. out)
  - prefix relays (smabo_ros)                   → /web,/esp32,/app -> canonical
  - rosbridge_suite                                   → WS<->ROS2 for smabo-web's Nav / Motion Plan
  - mode_manager (smabo_ros)                    → starts / stops one of these on request
                                                        from smabo-web (Navigation / Motion Plan
                                                        tabs), switching the URDF to its robot:
      nav   nav.launch.py: Nav2 servers + nav_manager → /odom,/scan -> /cmd_vel; nav_manager
                                                        switches SLAM (build a map) / AMCL (saved
                                                        map) at runtime from smabo-web's Nav tab
      plan  plan.launch.py: MoveIt2 move_group +
            servo_trajectory_bridge                   → arm planning -> /servo/command
  - robot_model_server (smabo_ros)              → URDF / SRDF / meshes for smabo-web (/smabo/get_file)
  - webrtc_camera (smabo_ros)                   → the phone's camera -> /camera/image_raw
                                                        (image processing itself runs in smabo-app;
                                                        /camera/image_raw and /speech/audio are there
                                                        for your own nodes)

Arguments:
  mode         (none)  start this mode right away: none | nav | plan. Either way
               smabo-web can start / stop / switch them later.
  sim          (false) plan mode: simulate the arm: servo_trajectory_bridge publishes
               /joint_states from commands (no ESP32 needed for MoveIt).
  slam         (false) nav mode: start in mapping mode (SLAM, Cartographer) even when a map
               is given. Either way, the Nav tab switches between building a map,
               saving it and navigating on a saved one without restarting.
  map          map to start AMCL on: a yaml path or the name of a saved map. Empty
               (default): nav mode starts by building a map (SLAM), since AMCL has
               nothing to localize against. For smabo-sim maps/sim_room.yaml is its
               world exported as a map.
  odom         (wheel) nav mode's odometry: wheel (encoders, odom_node) | vio (the
               phone's camera + IMU through OpenVINS, for TT motors without encoders
               or LiDAR; smabo_navigation vio.launch.py). With vio, nav runs on the
               TT-motor robot, navigating from where it started (no map, no SLAM).
  odom_source  (app) where the wheel odometry comes from: app (smabo-app's /odom,
               re-stamped in ROS time) | ros (integrated here from /wheel_vel; for
               when smabo-app's "Compute odometry" is off or its /odom is not sent
               outside: turn on "Wheel speeds (/wheel_vel)" there).
  maps_dir     where maps are saved / listed (default: $SMABO_MAPS_DIR, else
               ~/smabo-maps; docker-compose mounts the host's ~/smabo-maps).
  hub_url      ws://<phone>:9090/ of smabo-app's hub. Empty (default): no bridge,
               so no robot topics (smabo-ros always reaches the robot through
               smabo-app).
  use_camera   (true)  start webrtc_camera (/camera/image_raw).
  use_rosbridge(true)  start rosbridge_suite.
  rosbridge_port (9090).
  use_mdns     (true)  publish this PC as <mdns_name>.local for smabo-web's
               Navigation / Motion Plan tabs (with rosbridge). Docker Desktop
               cannot: run tools/announce_mdns.sh on the Mac.
  mdns_name    (smabo-ros).
  arm / hand / breadboard (true|false), mount (none|tt_motor|dg01d_e|neck)
               robot configuration published until a mode starts (each mode
               then publishes its own robot; see mode_manager.MODELS).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim = LaunchConfiguration("sim")
    slam = LaunchConfiguration("slam")
    use_camera = LaunchConfiguration("use_camera")
    hub_url = LaunchConfiguration("hub_url")
    use_rosbridge = LaunchConfiguration("use_rosbridge")
    rosbridge_port = LaunchConfiguration("rosbridge_port")
    model_args = {k: LaunchConfiguration(k) for k in ("arm", "hand", "breadboard", "mount")}

    nodes_pkg = get_package_share_directory("smabo_ros")
    description = get_package_share_directory("smabo_description")
    bringup = get_package_share_directory("smabo_bringup")
    ros_bridge = get_package_share_directory("smabo_ros_bridge")

    return LaunchDescription([
        DeclareLaunchArgument("sim", default_value="false"),
        DeclareLaunchArgument("slam", default_value="false"),
        DeclareLaunchArgument("mode", default_value="none"),
        DeclareLaunchArgument("use_camera", default_value="true"),
        DeclareLaunchArgument("hub_url", default_value=""),
        DeclareLaunchArgument("use_rosbridge", default_value="true"),
        DeclareLaunchArgument("rosbridge_port", default_value="9090"),
        DeclareLaunchArgument("use_mdns", default_value="true"),
        DeclareLaunchArgument("mdns_name", default_value="smabo-ros"),
        DeclareLaunchArgument("map", default_value=""),
        DeclareLaunchArgument("maps_dir", default_value=""),
        DeclareLaunchArgument("odom", default_value="wheel"),
        DeclareLaunchArgument("odom_source", default_value="app"),
        DeclareLaunchArgument("arm", default_value="true"),
        DeclareLaunchArgument("hand", default_value="false"),
        DeclareLaunchArgument("breadboard", default_value="false"),
        DeclareLaunchArgument("mount", default_value="none"),

        # --- robot model / TF ---
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(description, "launch", "description.launch.py")
            ),
            launch_arguments=model_args.items(),
        ),

        # --- odometry: /odom in ROS time + tf (smabo-app's, or from /wheel_vel here) ---
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nodes_pkg, "launch", "odom.launch.py")
            ),
            launch_arguments={"source": LaunchConfiguration("odom_source")}.items(),
        ),

        # --- the phone's hub <-> ROS 2 ---
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ros_bridge, "launch", "bridge.launch.py")
            ),
            launch_arguments={"hub_url": hub_url}.items(),
            condition=IfCondition(PythonExpression(["'", hub_url, "' != ''"])),
        ),

        # --- prefix relays: /web,/esp32,/app -> canonical ---
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nodes_pkg, "launch", "relays.launch.py")
            ),
        ),

        # --- rosbridge: WS <-> ROS2 ---
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup, "launch", "rosbridge.launch.py")
            ),
            launch_arguments={"port": rosbridge_port}.items(),
            condition=IfCondition(use_rosbridge),
        ),

        # --- <mdns_name>.local -> this PC, so smabo-web finds rosbridge by name ---
        Node(
            package="smabo_ros_bridge",
            executable="mdns",
            name="mdns",
            output="screen",
            parameters=[{"name": LaunchConfiguration("mdns_name"),
                         "port": ParameterValue(rosbridge_port, value_type=int),
                         "hub_url": hub_url}],
            condition=IfCondition(PythonExpression(
                ["'", use_rosbridge, "' == 'true' and '", LaunchConfiguration("use_mdns"), "' == 'true'"])),
        ),

        # --- mode manager: starts / stops nav (nav.launch.py) or plan (plan.launch.py)
        #     on request from smabo-web, switching the URDF to that mode's robot ---
        Node(
            package="smabo_ros",
            executable="mode_manager",
            name="mode_manager",
            output="screen",
            parameters=[{
                "initial_mode": LaunchConfiguration("mode"),
                "slam": ParameterValue(slam, value_type=bool),
                "map": LaunchConfiguration("map"),
                "maps_dir": LaunchConfiguration("maps_dir"),
                "sim": ParameterValue(sim, value_type=bool),
                "odom": LaunchConfiguration("odom"),
            }],
        ),

        # --- protocol check (/server/info for clients, /hello from them) ---
        Node(
            package="smabo_ros",
            executable="protocol_node",
            name="protocol_node",
            output="screen",
            condition=IfCondition(use_rosbridge),
        ),

        # --- robot model server (URDF / SRDF / meshes over rosbridge for smabo-web) ---
        Node(
            package="smabo_ros",
            executable="robot_model_server",
            name="robot_model_server",
            output="screen",
            condition=IfCondition(use_rosbridge),
        ),

        # --- camera: the phone's WebRTC video -> /camera/image_raw ---
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nodes_pkg, "launch", "camera.launch.py")
            ),
            condition=IfCondition(use_camera),
        ),
    ])
