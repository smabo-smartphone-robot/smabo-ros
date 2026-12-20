"""MoveIt execution endpoint for the smabo servo arm.

Exposes one ``control_msgs/FollowJointTrajectory`` action server per MoveIt
controller in moveit_controllers.yaml (``action_names``: smabo's arm and gripper, or
an uploaded package's controllers) and republishes each planned
trajectory on ``/joint_trajectory`` as ``trajectory_msgs/JointTrajectory`` — which
is exactly the shape smabo-esp32 expects over rosbridge (see design.md §4-5 and
smabo-web ``Arm.tsx``).  The ESP32 does the time-based following itself; this node
forwards the trajectory and watches /joint_states. A goal succeeds when every joint is
at its last point (within ``goal_tolerance``) by the trajectory's end plus
``goal_time_tolerance``, and is aborted otherwise (GOAL_TOLERANCE_VIOLATED), or at once
when it names a joint the robot does not have (INVALID_JOINTS). The goal's own
tolerances, when given, come before the parameters (trajectory_goal.py).

With ``simulate:=true`` (no real robot) the node also publishes ``/joint_states``
from the commanded points, giving MoveIt a current robot state to plan from.
Leave it ``false`` on hardware, where the ESP32 publishes ``/joint_states``.
"""

import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from smabo_ros import trajectory_goal

# All servo joints from smabo-esp32 config (used only for the simulated
# /joint_states stream so MoveIt has a complete state).
_ALL_JOINTS = [
    "arm_joint_1", "arm_joint_2", "arm_joint_3", "arm_joint_4",
    "head_pan", "left_hand", "right_hand",
]


_FRESH_S = 1.0   # a joint position older than this does not count


def _dur_to_sec(d: Duration) -> float:
    return d.sec + d.nanosec * 1e-9


class ServoTrajectoryBridge(Node):
    def __init__(self) -> None:
        super().__init__("servo_trajectory_bridge")

        self.declare_parameter("action_names", [
            "smabo_arm_controller/follow_joint_trajectory",
            "smabo_gripper_controller/follow_joint_trajectory",
        ])
        # the joints of the simulated /joint_states (empty: smabo's servos); plan.launch.py
        # passes an uploaded package's movable joints
        self.declare_parameter("joints", [""])
        self.declare_parameter("command_topic", "/joint_trajectory")
        self.declare_parameter("simulate", False)
        self.declare_parameter("joint_states_rate", 20.0)
        self.declare_parameter("goal_tolerance", 0.05)        # rad
        self.declare_parameter("goal_time_tolerance", 2.0)    # s after the trajectory's end

        action_names = list(self.get_parameter("action_names").value)
        command_topic = self.get_parameter("command_topic").value
        self._simulate = bool(self.get_parameter("simulate").value)
        self._tolerance = float(self.get_parameter("goal_tolerance").value)
        self._time_tolerance = float(self.get_parameter("goal_time_tolerance").value)
        self._lock = threading.Lock()
        self._actual: dict[str, tuple[float, float]] = {}   # joint -> (rad, when it came)
        self._heard = threading.Event()   # the first /joint_states came

        # Reentrant group so the /joint_states timer keeps firing while a goal
        # is executing (the execute callback sleeps through the trajectory).
        self._cb_group = ReentrantCallbackGroup()

        self._cmd_pub = self.create_publisher(JointTrajectory, command_topic, 10)

        self.create_subscription(JointState, "/joint_states", self._on_joint_states,
                                 qos_profile_sensor_data, callback_group=self._cb_group)

        self._servers = [
            ActionServer(
                self,
                FollowJointTrajectory,
                name,
                execute_callback=self._execute,
                goal_callback=lambda _g: GoalResponse.ACCEPT,
                cancel_callback=lambda _g: CancelResponse.ACCEPT,
                callback_group=self._cb_group,
            )
            for name in action_names
        ]

        # Simulated joint state (only published when simulate:=true).
        joints = [j for j in self.get_parameter("joints").value if j] or _ALL_JOINTS
        self._positions = {j: 0.0 for j in joints}
        if self._simulate:
            self._js_pub = self.create_publisher(JointState, "/joint_states", 10)
            rate = float(self.get_parameter("joint_states_rate").value) or 20.0
            self.create_timer(
                1.0 / rate, self._publish_joint_states, callback_group=self._cb_group
            )

        self.get_logger().info(
            f"servo_trajectory_bridge ready (actions={action_names}, "
            f"command='{command_topic}', simulate={self._simulate})"
        )

    def _publish_joint_states(self) -> None:
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(self._positions.keys())
        js.position = list(self._positions.values())
        self._js_pub.publish(js)

    def _on_joint_states(self, msg: JointState) -> None:
        now = time.monotonic()
        with self._lock:
            self._actual.update((n, (p, now)) for n, p in zip(msg.name, msg.position))
        self._heard.set()

    def _read(self, joints) -> dict[str, float]:
        """Where the joints are now; one not heard of lately is left out."""
        oldest = time.monotonic() - _FRESH_S
        with self._lock:
            return {j: self._actual[j][0] for j in joints
                    if j in self._actual and self._actual[j][1] >= oldest}

    def _wait_connected(self) -> None:
        """Just after the start, the first /joint_states may still be on its way, and a
        trajectory sent before hub_bridge has found this node would be lost."""
        end = time.monotonic() + self._time_tolerance
        while time.monotonic() < end and not (
                self._heard.is_set() and (self._simulate or self._cmd_pub.get_subscription_count())):
            time.sleep(0.02)

    def _execute(self, goal_handle):
        traj: JointTrajectory = goal_handle.request.trajectory
        names = list(traj.joint_names)
        times = [_dur_to_sec(p.time_from_start) for p in traj.points]
        result = FollowJointTrajectory.Result()

        self._wait_connected()
        with self._lock:
            known = set(self._actual)
        bad = trajectory_goal.invalid(
            names, [(list(p.positions), t) for p, t in zip(traj.points, times)],
            known | (set(self._positions) if self._simulate else set()))
        if bad:
            result.error_code, result.error_string = bad
            self.get_logger().error(f"goal refused: {result.error_string}")
            goal_handle.abort()
            return result

        goal = dict(zip(names, traj.points[-1].positions))
        tolerance = trajectory_goal.tolerances(
            names, {t.name: t.position for t in goal_handle.request.goal_tolerance}, self._tolerance)
        deadline = times[-1] + (_dur_to_sec(goal_handle.request.goal_time_tolerance) or self._time_tolerance)

        # Forward the whole trajectory to the ESP32 (it time-follows the points).
        self._cmd_pub.publish(traj)
        self.get_logger().info(
            f"forwarded trajectory: {len(names)} joints, "
            f"{len(traj.points)} points -> {self.get_parameter('command_topic').value}"
        )

        start = time.monotonic()
        idx = 0   # the points whose time has come
        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                # The ESP32 has the whole trajectory and would follow it to the end:
                # the point it has reached replaces the rest
                hold = JointTrajectory(joint_names=names)
                hold.points = [JointTrajectoryPoint(positions=traj.points[max(idx - 1, 0)].positions)]
                self._cmd_pub.publish(hold)
                goal_handle.canceled()
                return result

            elapsed = time.monotonic() - start
            while idx < len(traj.points) and times[idx] <= elapsed:
                if self._simulate:
                    self._positions.update(zip(names, traj.points[idx].positions))
                idx += 1

            actual = self._read(names)
            self._publish_feedback(goal_handle, names, traj.points[min(idx, len(traj.points) - 1)], actual)
            if idx == len(traj.points):
                off = trajectory_goal.off_goal(goal, actual, tolerance)
                if not off:
                    goal_handle.succeed()
                    return result   # error_code 0: SUCCESSFUL
                if elapsed >= deadline:
                    result.error_code = trajectory_goal.GOAL_TOLERANCE_VIOLATED
                    result.error_string = trajectory_goal.why(off, tolerance)
                    self.get_logger().error(f"the arm did not get there: {result.error_string}")
                    goal_handle.abort()
                    return result
            time.sleep(0.02)
        goal_handle.abort()
        return result

    def _publish_feedback(self, goal_handle, names, desired: JointTrajectoryPoint, actual: dict) -> None:
        feedback = FollowJointTrajectory.Feedback()
        feedback.header.stamp = self.get_clock().now().to_msg()
        feedback.joint_names = names
        feedback.desired = desired
        if len(actual) == len(names):
            feedback.actual.positions = [actual[j] for j in names]
            feedback.error.positions = [d - actual[j] for j, d in zip(names, desired.positions)]
        goal_handle.publish_feedback(feedback)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ServoTrajectoryBridge()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
