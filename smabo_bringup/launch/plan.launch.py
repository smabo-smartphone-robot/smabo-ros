"""The motion-planning stack (the plan container): MoveIt2 move_group + servo_trajectory_bridge.

Runs with a robot model (smabo_ros robot_config) that has an arm (e.g. arm);
otherwise it says so and exits. In the plan container, stack_runner starts it with
the model motion planning uses when it is started from the screen (and restarts it
when that model changes). move_group reads the
model's URDF and SRDF; the core container (bringup.launch.py) publishes the same URDF.
With a robot package uploaded from the screen (smabo_ros robot_package), move_group
runs on the package's own URDF, SRDF, kinematics, joint limits and controllers, and
servo_trajectory_bridge serves its controllers; a package marked ``connection: driver``
(an arm with its own ROS 2 driver) is served by that driver, and the bridge is not started.

Arguments:
  robot  the robot model (default: $SMABO_ROBOT, else base).
  limits what the connected robot can do (smabo_ros robot_limits, JSON; stack_runner
         passes it): the arm's joint ranges and speeds. Empty: those of the files.
  sim    simulate the arm: servo_trajectory_bridge publishes /joint_states from
         commands (no smabo-mcu or driver needed for MoveIt). Default: $SMABO_PLAN_SIM, else false.
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node

from smabo_ros import robot_config, robot_package_check, robot_package_launch


def _package_nodes(cfg: dict, sim: bool) -> list:
    """move_group for an uploaded plan package, and the servo bridge unless the arm has
    its own driver (simulated, the bridge stands in for that too)."""
    pkg = cfg["package"]
    ompl_path = os.path.join(get_package_share_directory("smabo_moveit_config"), "config",
                             "ompl_planning.yaml")
    with open(ompl_path, encoding="utf-8") as f:
        smabo_ompl = yaml.safe_load(f)
    params = robot_package_launch.moveit_params(pkg, cfg["name"], smabo_ompl)
    ctrls = robot_package_launch.controllers(pkg)
    joints = robot_package_check.movable(robot_package_check.urdf_info(params["robot_description"]))
    actions = robot_package_launch.action_names(pkg)
    bridged = sim or pkg["connection"] == "servo"
    nodes = [
        LogInfo(msg=f"robot {cfg['name']}: motion planning (uploaded package; controllers "
                    f"{', '.join(c['name'] for c in ctrls)}"
                    + ("" if bridged else f"; its own driver serves {', '.join(actions)}") + ")"),
        Node(package="moveit_ros_move_group", executable="move_group", output="screen",
             parameters=[params]),
    ]
    if bridged:
        nodes.append(Node(package="smabo_ros", executable="servo_trajectory_bridge",
                          name="servo_trajectory_bridge", output="screen",
                          parameters=[{"simulate": sim, "joints": joints, "action_names": actions}]))
    return nodes


def _launch_setup(context):
    cfg = robot_config.load(LaunchConfiguration("robot").perform(context) or None)
    if not robot_config.stacks(cfg)["plan"]:
        return [LogInfo(msg=f"robot {cfg['name']} has no arm: motion planning does not run "
                            "(pick a model with it, e.g. arm)")]
    sim = LaunchConfiguration("sim").perform(context).strip().lower() in ("true", "1", "yes")
    if "package" in cfg:
        return _package_nodes(cfg, sim)
    moveit = get_package_share_directory("smabo_moveit_config")
    return [
        LogInfo(msg=f"robot {cfg['name']}: motion planning"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(moveit, "launch", "move_group.launch.py")),
            launch_arguments={**robot_config.xacro_args(cfg),
                              "limits": LaunchConfiguration("limits").perform(context)}.items(),
        ),
        # MoveIt FollowJointTrajectory -> /joint_trajectory
        Node(
            package="smabo_ros",
            executable="servo_trajectory_bridge",
            name="servo_trajectory_bridge",
            output="screen",
            parameters=[{"simulate": sim}],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value=EnvironmentVariable("SMABO_ROBOT", default_value="")),
        DeclareLaunchArgument("limits", default_value=""),
        DeclareLaunchArgument("sim", default_value=EnvironmentVariable("SMABO_PLAN_SIM", default_value="false")),
        OpaqueFunction(function=_launch_setup),
    ])
