"""Tools for the LLM in smabo-app's server (and for MCP clients of it): Nav2 and MoveIt2.

Offered while the stack they need runs:

  Nav2 on a saved map   where_am_i, remember_place, go_to_place, go_to_position
  MoveIt2               move_arm_to_pose (the poses the robot model's SRDF names)

The list goes to hub_bridge on ``/smabo/tools`` (latched); the bridge adds it to
what other nodes register on ``/tools`` and sends both to the server. A call comes
on ``/tool/call`` and is answered on ``/tool/result`` with the same id.

The server decides whether a tool that moves the robot may be called (its LLM
settings), lets one run at a time, and sends ``/tool/cancel`` when it must end;
that cancels the Nav2 / MoveIt goal here. So does losing the server
(``/smabo/hub_connected``).
"""

from __future__ import annotations

import json
import math

import rclpy
from action_msgs.msg import GoalStatus
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener

from . import llm_tool_defs as defs

ARM_SPEED = 0.3       # of the joints' limits
JOINT_TOLERANCE = 0.02   # rad


class LlmTools(Node):
    def __init__(self) -> None:
        super().__init__("llm_tools")
        self._nav = {"mode": "", "map": "", "maps_dir": ""}
        self._running: dict[str, bool] = {}        # stack -> ready (robot_manager)
        self._poses: dict[str, dict] = {}
        self._places: dict[str, dict] = {}
        self._sent = None
        # calls that move the robot: id -> {"handle": goal handle or None, "cancel": reason or None, "arm": bool}
        self._active: dict[str, dict] = {}

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._tools_pub = self.create_publisher(String, "/smabo/tools", latched)
        self._result_pub = self.create_publisher(String, "/tool/result", 10)
        self.create_subscription(String, "/tool/call", self._on_call, 10)
        self.create_subscription(String, "/tool/cancel", self._on_cancel, 10)
        self.create_subscription(Bool, "/smabo/hub_connected", self._on_hub, latched)
        self.create_subscription(String, "/robot/state", self._on_robot_state, latched)
        self.create_subscription(String, "/nav/state", self._on_nav_state, latched)
        self.create_subscription(String, "/robot_description_semantic", self._on_srdf, latched)
        self._tf = Buffer(cache_time=Duration(seconds=10))
        self._tf_listener = TransformListener(self._tf, self)
        self._nav_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self._arm_client = ActionClient(self, MoveGroup, "/move_action")
        # move_group does not take a cancel while it runs a trajectory; this is how
        # RViz's Stop button stops it
        self._arm_stop_pub = self.create_publisher(String, "/trajectory_execution_event", 10)
        self.create_timer(0.1, self._stop_arm)
        self._offer()

    # ── which tools there are now ────────────────────────────────────────────
    @property
    def _nav_ready(self) -> bool:
        return bool(self._running.get("nav") and self._nav["mode"] == "navigation" and self._nav["map"])

    def _offer(self) -> None:
        tools = []
        if self._nav_ready:
            tools += defs.nav_tools(sorted(self._places))
        if self._running.get("plan"):
            tools += defs.arm_tools(sorted(self._poses))
        text = json.dumps(tools, ensure_ascii=False)
        if text != self._sent:
            self._sent = text
            self._tools_pub.publish(String(data=text))
            self.get_logger().info("tools: " + (", ".join(t["name"] for t in tools) or "none"))

    def _on_robot_state(self, msg: String) -> None:
        stacks = (_json(msg.data) or {}).get("stacks") or {}
        running = {s: bool(v.get("running")) for s, v in stacks.items() if isinstance(v, dict)}
        if running != self._running:
            self._running = running
            self._offer()

    def _on_nav_state(self, msg: String) -> None:
        s = _json(msg.data) or {}
        nav = {k: str(s.get(k) or "") for k in ("mode", "map", "maps_dir")}
        if nav != self._nav:
            self._nav = nav
            self._read_places()
            self._offer()

    def _read_places(self) -> None:
        try:
            self._places = defs.load_places(self._nav["maps_dir"], self._nav["map"]) if self._nav["map"] else {}
        except ValueError:                 # a map started from a path, with a name we do not keep places for
            self._places = {}

    def _on_srdf(self, msg: String) -> None:
        self._poses = defs.srdf_poses(msg.data)
        self._offer()

    # ── calls ────────────────────────────────────────────────────────────────
    def _answer(self, call_id: str, status: str, reason: str | None = None, content: str | None = None) -> None:
        self._active.pop(call_id, None)
        self._result_pub.publish(String(data=defs.result(call_id, status, reason, content)))

    def _on_call(self, msg: String) -> None:
        call = _json(msg.data) or {}
        call_id, name, args = call.get("id"), call.get("name"), call.get("args") or {}
        run = {"where_am_i": self._where, "remember_place": self._remember, "go_to_place": self._go_to_place,
               "go_to_position": self._go_to_position, "move_arm_to_pose": self._arm}.get(name)
        if not isinstance(call_id, str) or run is None:
            return                         # another node's tool
        if name == "move_arm_to_pose" and not self._running.get("plan"):
            return self._answer(call_id, "rejected", "MoveIt is not running")
        if name != "move_arm_to_pose" and not self._nav_ready:
            return self._answer(call_id, "rejected", "Nav2 is not running on a saved map")
        try:
            run(call_id, args)
        except Exception as e:  # noqa: BLE001  (the LLM hears why, the node lives on)
            self.get_logger().error(f"{name}: {e!r}")
            self._answer(call_id, "aborted", f"{type(e).__name__}: {e}")

    def _pose(self):
        """(x, y, yaw) on the map, or None while the robot does not know where it is."""
        try:
            t = self._tf.lookup_transform("map", "base_link", Time()).transform
        except Exception:  # noqa: BLE001  (tf2's several exceptions)
            return None
        return t.translation.x, t.translation.y, defs.yaw_of(t.rotation)

    _LOST = "the robot does not know where it is on the map (set its initial pose on the control screen)"

    def _where(self, call_id: str, _args: dict) -> None:
        p = self._pose()
        if p is None:
            return self._answer(call_id, "aborted", self._LOST)
        near = {n: round(math.hypot(q["x"] - p[0], q["y"] - p[1]), 2) for n, q in self._places.items()}
        self._answer(call_id, "succeeded", content=json.dumps({
            "map": self._nav["map"], "x_m": round(p[0], 2), "y_m": round(p[1], 2),
            "heading_deg": round(math.degrees(p[2])), "places_distance_m": near}, ensure_ascii=False))

    def _remember(self, call_id: str, args: dict) -> None:
        p = self._pose()
        if p is None:
            return self._answer(call_id, "aborted", self._LOST)
        try:
            self._places = defs.save_place(self._nav["maps_dir"], self._nav["map"], str(args.get("name", "")), *p)
        except ValueError as e:
            return self._answer(call_id, "rejected", str(e))
        self._answer(call_id, "succeeded", content=f"remembered {str(args['name']).strip()}")
        self._offer()                      # go_to_place now knows it

    def _go_to_place(self, call_id: str, args: dict) -> None:
        place = self._places.get(str(args.get("name", "")))
        if place is None:
            return self._answer(call_id, "rejected", "no such place")
        self._navigate(call_id, place["x"], place["y"], place["yaw"])

    def _go_to_position(self, call_id: str, args: dict) -> None:
        x, y = float(args["x_m"]), float(args["y_m"])
        p = self._pose()
        yaw = math.radians(float(args["heading_deg"])) if "heading_deg" in args else (
            math.atan2(y - p[1], x - p[0]) if p else 0.0)
        self._navigate(call_id, x, y, yaw)

    def _navigate(self, call_id: str, x: float, y: float, yaw: float) -> None:
        if self._pose() is None:
            return self._answer(call_id, "aborted", self._LOST)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)

        def done(status: int, _result) -> None:
            p = self._pose()
            at = f"; it is at x={p[0]:.2f}, y={p[1]:.2f}" if p else ""
            if status == GoalStatus.STATUS_SUCCEEDED:
                self._answer(call_id, "succeeded", content="arrived" + at)
            else:
                self._answer(call_id, "aborted", "Nav2 could not get there" + at)
        self._start(call_id, self._nav_client, goal, done)

    def _arm(self, call_id: str, args: dict) -> None:
        pose = self._poses.get(str(args.get("pose", "")))
        if pose is None:
            return self._answer(call_id, "rejected", "no such pose")
        goal = MoveGroup.Goal()
        r = goal.request
        r.group_name = pose["group"]
        r.allowed_planning_time = 5.0
        r.num_planning_attempts = 5
        r.max_velocity_scaling_factor = r.max_acceleration_scaling_factor = ARM_SPEED
        r.start_state.is_diff = True       # from where it is now
        r.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=j, position=v, tolerance_above=JOINT_TOLERANCE,
                            tolerance_below=JOINT_TOLERANCE, weight=1.0) for j, v in pose["joints"].items()])]
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True

        def done(status: int, res) -> None:
            code = res.error_code.val
            if status == GoalStatus.STATUS_SUCCEEDED and code == MoveItErrorCodes.SUCCESS:
                self._answer(call_id, "succeeded")
            else:
                self._answer(call_id, "aborted", f"MoveIt could not do it (error {code})")
        self._start(call_id, self._arm_client, goal, done)

    # ── goals ────────────────────────────────────────────────────────────────
    def _start(self, call_id: str, client: ActionClient, goal, done) -> None:
        if not client.server_is_ready():
            return self._answer(call_id, "aborted", "its ROS 2 action is not there yet; try again in a moment")
        call = self._active[call_id] = {"handle": None, "cancel": None, "arm": client is self._arm_client}

        def accepted(future) -> None:
            handle = future.result()
            if not handle.accepted:
                return self._answer(call_id, "rejected", "ROS 2 did not take the goal")
            call["handle"] = handle
            handle.get_result_async().add_done_callback(finished)
            if call["cancel"]:             # cancelled before it was taken
                handle.cancel_goal_async()

        def finished(future) -> None:
            if call["cancel"]:
                return self._answer(call_id, "aborted", call["cancel"])
            done(future.result().status, future.result().result)
        client.send_goal_async(goal).add_done_callback(accepted)

    def _cancel(self, call_id: str, reason: str) -> None:
        call = self._active.get(call_id)
        if call is None or call["cancel"]:
            return
        call["cancel"] = reason
        self.get_logger().info(f"cancelling {call_id}: {reason}")
        if call["handle"] is not None:
            call["handle"].cancel_goal_async()
        self._stop_arm()

    def _stop_arm(self) -> None:
        """Again and again until the goal ends: cancelled while planning, it would still start."""
        if any(c["arm"] and c["cancel"] for c in self._active.values()):
            self._arm_stop_pub.publish(String(data="stop"))

    def _on_cancel(self, msg: String) -> None:
        c = _json(msg.data) or {}
        self._cancel(str(c.get("id")), str(c.get("reason") or "cancelled"))

    def _on_hub(self, msg: Bool) -> None:
        if not msg.data:
            for call_id in list(self._active):
                self._cancel(call_id, "the server went away")


def _json(text: str) -> dict | None:
    try:
        d = json.loads(text)
    except ValueError:
        return None
    return d if isinstance(d, dict) else None


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LlmTools()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
