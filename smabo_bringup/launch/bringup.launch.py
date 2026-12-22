"""Bring up smabo-ros's core (the core container): what runs for every robot.

Navigation (nav.launch.py: Nav2 + SLAM / AMCL) and motion planning (plan.launch.py:
MoveIt2) run in their own containers next to this one, each on the robot model it
uses (smabo_ros robot_config: base, mobile, arm, or a file), started and stopped on
its own from smabo-ros's control screen (robot_manager here, stack_runner there);
see docker-compose.yml. The URDF is the running stacks' models merged; at start
it is SMABO_ROBOT's, and the stacks that model has start with it.

Composes, in one place:
  - robot_state_publisher (smabo_description)         → the (merged) model's URDF + static TF
  - odom_node (smabo_ros)                             → /odom in ROS time + tf (smabo-app's, or
                                                        computed here: odom_source)
  - server_bridge (smabo_ros_bridge)                     → smabo-app's server on the phone <-> ROS 2
                                                        (the robot's topics in, /cmd_vel etc. out)
  - rosbridge_suite                                   → WS<->ROS2 for smabo-ros's own control screen
  - ui_server (smabo_ros)                             → smabo-ros's own control screen (Navigation / Motion
                                                        Plan) on http://<this PC>:<ui_port>/
  - robot_manager (smabo_ros)                         → starts / stops nav and plan, merges their models' URDF
                                                        (/robot/start_stack ..., /robot/state)
  - robot_model_server (smabo_ros)                    → URDF / SRDF / meshes for the screen (/smabo/get_file)
  - webrtc_camera (smabo_ros)                         → the phone's camera -> /camera/image_raw
                                                        (image processing itself runs in smabo-app;
                                                        /camera/image_raw and /speech/audio are there
                                                        for your own nodes)

Arguments:
  robot        the robot configuration (default: $SMABO_ROBOT, else base).
  odom_source  (app) where the wheel odometry comes from: app (smabo-app's /odom,
               re-stamped in ROS time) | ros (integrated here from /wheel_vels; for
               when smabo-app's "Compute odometry" is off or its /odom is not sent
               outside: turn on "Wheel speeds (/wheel_vels)" there).
  server_url      ws://<phone>:9090 of smabo-app's server (default: $SMABO_SERVER_URL).
               Empty: no bridge, so no robot topics (smabo-ros always reaches the
               robot through smabo-app).
  use_camera   (true)  start webrtc_camera (/camera/image_raw).
  use_rosbridge(true)  start rosbridge_suite.
  rosbridge_port (9090).
  use_ui       (true)  serve smabo-ros's own control screen (ui_server, with rosbridge).
  ui_port      (9091)  its port: open http://<this PC's address>:<ui_port>/ in a browser.
  use_mdns     (true)  publish this PC as <mdns_name>.local (optional: the screen is
               also reached by this PC's address). Docker Desktop cannot: run
               tools/announce_mdns.sh on the Mac.
  mdns_name    (smabo-ros).
"""


import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from smabo_ros import robot_config


def _robot_model(context):
    """robot_state_publisher with the robot configuration's URDF."""
    cfg = robot_config.load(LaunchConfiguration("robot").perform(context) or None)
    on = [s for s, used in robot_config.stacks(cfg).items() if used]
    description = get_package_share_directory("smabo_description")
    return [
        LogInfo(msg=f"robot {cfg['name']}: stacks {', '.join(on) or 'none'}"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(description, "launch", "description.launch.py")),
            launch_arguments=robot_config.xacro_args(cfg).items(),
        ),
    ]


def _include(share: str, name: str, condition=None, **args):
    """Another launch file, ``<share>/launch/<name>``, with its arguments."""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", name)),
        launch_arguments=args.items(), condition=condition)


def _node(package: str, executable: str, **kw):
    """A node named as its executable, printing to the screen."""
    return Node(package=package, executable=executable, name=executable, output="screen", **kw)


def _both(a, b):
    """True when both launch arguments are "true"."""
    return IfCondition(PythonExpression(["'", a, "' == 'true' and '", b, "' == 'true'"]))


def generate_launch_description():
    use_camera = LaunchConfiguration("use_camera")
    server_url = LaunchConfiguration("server_url")
    use_rosbridge = LaunchConfiguration("use_rosbridge")
    rosbridge_port = LaunchConfiguration("rosbridge_port")
    with_server = IfCondition(PythonExpression(["'", server_url, "' != ''"]))   # a server_url is given

    nodes_pkg = get_package_share_directory("smabo_ros")
    bringup = get_package_share_directory("smabo_bringup")
    ros_bridge = get_package_share_directory("smabo_ros_bridge")

    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value=EnvironmentVariable("SMABO_ROBOT", default_value="")),
        DeclareLaunchArgument("use_camera", default_value="true"),
        DeclareLaunchArgument("server_url", default_value=EnvironmentVariable("SMABO_SERVER_URL", default_value="")),
        DeclareLaunchArgument("use_rosbridge", default_value="true"),
        DeclareLaunchArgument("rosbridge_port", default_value="9090"),
        DeclareLaunchArgument("use_ui", default_value="true"),
        DeclareLaunchArgument("ui_port", default_value="9091"),
        DeclareLaunchArgument("use_mdns", default_value="true"),
        DeclareLaunchArgument("mdns_name", default_value="smabo-ros"),
        DeclareLaunchArgument("odom_source", default_value="app"),

        # --- robot model / TF: the robot configuration's URDF ---
        OpaqueFunction(function=_robot_model),

        # --- odometry: /odom in ROS time + tf (smabo-app's, or from /wheel_vels here) ---
        _include(nodes_pkg, "odom.launch.py", source=LaunchConfiguration("odom_source")),

        # --- the phone's server <-> ROS 2 ---
        _include(ros_bridge, "bridge.launch.py", condition=with_server, server_url=server_url),

        # --- tools for the server's LLM: Nav2 and MoveIt2 ---
        _node("smabo_ros", "llm_tools", condition=with_server),

        # --- rosbridge: WS <-> ROS2 ---
        _include(bringup, "rosbridge.launch.py", condition=IfCondition(use_rosbridge), port=rosbridge_port),

        # --- smabo-ros's own control screen (Navigation / Motion Plan), next to rosbridge ---
        _node("smabo_ros", "ui_server",
              parameters=[{"port": ParameterValue(LaunchConfiguration("ui_port"), value_type=int)}],
              condition=_both(use_rosbridge, LaunchConfiguration("use_ui"))),

        # --- <mdns_name>.local -> this PC (optional) ---
        _node("smabo_ros_bridge", "mdns",
              parameters=[{"name": LaunchConfiguration("mdns_name"),
                           "port": ParameterValue(rosbridge_port, value_type=int),
                           "server_url": server_url}],
              condition=_both(use_rosbridge, LaunchConfiguration("use_mdns"))),

        # --- the robot model in use, switched from the screen (/robot/set_model ..., /robot/state) ---
        _node("smabo_ros", "robot_manager", parameters=[{"robot": LaunchConfiguration("robot")}]),

        # --- robot model server (URDF / SRDF / meshes over rosbridge for the screen) ---
        _node("smabo_ros", "robot_model_server", condition=IfCondition(use_rosbridge)),

        # --- camera: the phone's WebRTC video -> /camera/image_raw ---
        _include(nodes_pkg, "camera.launch.py", condition=IfCondition(use_camera)),
    ])
