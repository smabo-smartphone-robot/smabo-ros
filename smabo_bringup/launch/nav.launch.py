"""The navigation stack (the nav container): Nav2 servers + nav_manager.

Runs with a robot model (smabo_ros robot_config) that has the mobile base with
encoders and the lidar (e.g. mobile); otherwise it says so and exits. In the nav
container, stack_runner starts it with the model navigation uses when it is
started from the screen (and restarts it when that model changes). The core container (bringup.launch.py) publishes the URDF, /odom
and /scan.

With a robot package uploaded from the screen (smabo_ros robot_package), Nav2 and
SLAM run on the package's nav2_params.yaml and its Cartographer .lua (preferred) or
slam_toolbox .yaml.

nav_manager runs either SLAM (mapping; Cartographer by default) or
map_server+AMCL (navigation) and switches between them on request from
smabo-ros's control screen (its Navigation tab; nav_manager's services).

Arguments:
  robot     the robot model (default: $SMABO_ROBOT, else base).
  limits    what the connected robot can do (smabo_ros robot_limits, JSON; stack_runner
            passes it): smabo's own nav2_params.yaml is kept within it. Empty: as it is.
  slam      (false) start in mapping mode (SLAM).
  slam_backend  (cartographer) SLAM for mapping mode: cartographer | slam_toolbox.
            slam_toolbox does not correct turning in place.
  map       map to start AMCL on: a yaml path or the name of a saved map
            (default: $SMABO_MAP). Empty, without slam: start with neither
            (start SLAM or navigation from the screen).
  maps_dir  where maps are saved / listed (default: $SMABO_MAPS_DIR, else ~/smabo-maps).
"""

import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node

from smabo_ros import robot_config, robot_limits, robot_package_launch


def initial_mode(slam: str, map_: str) -> str:
    if slam.lower() in ("true", "1"):
        return "mapping"
    return "navigation" if map_ else "off"


def _read(path: str) -> dict:
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def _written(params: dict) -> str:
    path = os.path.join(tempfile.mkdtemp(prefix="smabo_nav_"), "nav2_params.yaml")
    with open(path, "w", encoding="utf-8") as f:
        yaml.safe_dump(params, f)
    return path


def _launch_setup(context):
    cfg = robot_config.load(LaunchConfiguration("robot").perform(context) or None)
    if not robot_config.stacks(cfg)["nav"]:
        return [LogInfo(msg=f"robot {cfg['name']} has no mobile base with a lidar: "
                            "navigation does not run (pick a model with it, e.g. mobile)")]
    navigation = get_package_share_directory("smabo_navigation")
    nav2_params = os.path.join(navigation, "config", "nav2_params.yaml")
    slam_params = os.path.join(navigation, "config", "slam_toolbox.yaml")
    slam_backend = LaunchConfiguration("slam_backend").perform(context)
    cartographer_config = ""
    what = "navigation"
    if "package" in cfg:
        pkg = cfg["package"]
        nav2_params = _written(robot_package_launch.with_nav2_extra(
            _read(robot_package_launch.path_of(pkg, "nav2_params")), _read(nav2_params)))
        cartographer_config = robot_package_launch.path_of(pkg, "cartographer") or ""
        slam_params = robot_package_launch.path_of(pkg, "slam_toolbox") or ""
        slam_backend = "cartographer" if cartographer_config else "slam_toolbox"
        what = f"navigation (uploaded package; SLAM: {slam_backend})"
    else:
        limits = robot_limits.loads(LaunchConfiguration("limits").perform(context))
        if limits:   # the connected robot's speeds and size
            nav2_params = _written(robot_limits.fit_nav2(_read(nav2_params), limits))
            what += f" within the robot's limits {limits.get('mobile_robot')}"
    map_ = LaunchConfiguration("map").perform(context)
    return [
        LogInfo(msg=f"robot {cfg['name']}: {what}"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("nav2_bringup"), "launch", "navigation_launch.py")),
            launch_arguments={"params_file": nav2_params, "autostart": "true"}.items(),
        ),
        Node(
            package="smabo_ros",
            executable="nav_manager",
            name="nav_manager",
            output="screen",
            parameters=[{
                "initial_mode": initial_mode(LaunchConfiguration("slam").perform(context), map_),
                "initial_map": map_,
                "maps_dir": LaunchConfiguration("maps_dir"),
                "nav2_params": nav2_params,
                "slam_backend": slam_backend,
                "slam_params": slam_params,
                "cartographer_config": cartographer_config,
            }],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value=EnvironmentVariable("SMABO_ROBOT", default_value="")),
        DeclareLaunchArgument("limits", default_value=""),
        DeclareLaunchArgument("slam", default_value="false"),
        DeclareLaunchArgument("map", default_value=EnvironmentVariable("SMABO_MAP", default_value="")),
        DeclareLaunchArgument("maps_dir", default_value=""),
        # SLAM for mapping mode: cartographer (tracks turning in place) or slam_toolbox
        DeclareLaunchArgument("slam_backend", default_value="cartographer"),
        OpaqueFunction(function=_launch_setup),
    ])
