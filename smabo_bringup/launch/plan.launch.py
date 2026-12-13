"""The motion-planning stack (the plan container): MoveIt2 move_group + servo_trajectory_bridge.

Runs with a robot model (smabo_ros robot_config) that has an arm (e.g. arm);
otherwise it says so and exits. In the plan container, stack_runner starts it with
the model motion planning uses when it is started from the screen (and restarts it
when that model changes). move_group reads the
model's URDF and SRDF; the core container (bringup.launch.py) publishes the same URDF.

Arguments:
  robot  the robot model (default: $SMABO_ROBOT, else base).
  sim    simulate the arm: servo_trajectory_bridge publishes /joint_states from
         commands (no ESP32 needed for MoveIt). Default: $SMABO_PLAN_SIM, else false.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node

from smabo_ros import robot_config


def _launch_setup(context):
    cfg = robot_config.load(LaunchConfiguration("robot").perform(context) or None)
    if not robot_config.stacks(cfg)["plan"]:
        return [LogInfo(msg=f"robot {cfg['name']} has no arm: motion planning does not run "
                            "(pick a model with it, e.g. arm)")]
    moveit = get_package_share_directory("smabo_moveit_config")
    sim = LaunchConfiguration("sim").perform(context).strip().lower() in ("true", "1", "yes")
    return [
        LogInfo(msg=f"robot {cfg['name']}: motion planning"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(moveit, "launch", "move_group.launch.py")),
            launch_arguments=robot_config.xacro_args(cfg).items(),
        ),
        # MoveIt FollowJointTrajectory -> /servo/command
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
        DeclareLaunchArgument("sim", default_value=EnvironmentVariable("SMABO_PLAN_SIM", default_value="false")),
        OpaqueFunction(function=_launch_setup),
    ])
