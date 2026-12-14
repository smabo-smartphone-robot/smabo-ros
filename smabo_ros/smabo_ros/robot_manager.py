"""Robot manager: start and stop navigation / motion planning, each on its own robot model.

Each stack (nav: Nav2 with the mobile base, plan: MoveIt2 with the arm) runs in its
own container, which stays up; the stack_runner there starts and stops it to follow
/robot/state. Each stack has the robot model it uses (robot_config: a name in
smabo_description/robots/ or a file; default nav: mobile, plan: arm) and is
started and stopped on its own from smabo-ros's control screen: starting one never
stops the other, so either or both run (a mobile manipulator: both on one model
that has both).

robot_state_publisher's URDF is the running stacks' models merged
(robot_config.merge: e.g. mobile's base and lidar + arm's arm); with none running,
the start-up model (``robot`` / $SMABO_ROBOT, default base). At start-up the
stacks that model has are started with it.

  /robot/command  std_msgs/String, JSON:
      {"op": "start", "stack": "nav"} / {"op": "stop", "stack": "nav"}
      {"op": "assign", "stack": "plan", "robot": "arm"}   the model a stack uses
                                                          (restarts it if running)
      {"op": "reload", "stack": "plan"}                   read its model's files again
                                                          (a package uploaded again):
                                                          new URDF, restarts it if running
  /robot/state    std_msgs/String, JSON (latched; on change and every second):
      {"robot": "mobile + arm", "model": {xacro args of the URDF, or {"package": name}},
       "robots": [{"name", "source", "stacks": {"nav": bool, "plan": bool}}],
       "stacks": {"nav": {"robot": "mobile", "enabled": true, "available": true,
                          "running": true}, "plan": {...}},
       "busy": false, "message": "", "error": ""}

stacks.<s>.robot: the model it uses; enabled: started from the screen (its
stack_runner runs it); available: its container's stack_runner is up; running: it
is ready (Nav2's bt_navigator, MoveIt's move_group).
"""

from __future__ import annotations

import json
import os
import threading

import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from smabo_interfaces.srv import GetConfig

from . import robot_config, robot_package

# a node that is up once the stack is ready to use
READY_NODE = {"nav": "bt_navigator", "plan": "move_group"}
# the stack_runner of each stack's container
RUNNER_NODE = {s: f"{s}_runner" for s in robot_config.STACKS}
DEFAULT_ASSIGN = {"nav": "mobile", "plan": "arm"}


def robot_state(cfg: dict | None, robots: list[dict], assign: dict[str, str],
                enabled: dict[str, bool], node_names: set[str], busy: bool = False,
                message: str = "", error: str = "",
                warnings: dict[str, list[str]] | None = None,
                revs: dict[str, int] | None = None) -> dict:
    """/robot/state's content; ``cfg`` is the merged model robot_state_publisher has."""
    return {
        "robot": cfg["name"] if cfg else "",
        "model": ({"package": cfg["name"]} if "package" in cfg
                  else robot_config.xacro_args(cfg)) if cfg else {},
        "robots": robots,
        "stacks": {s: {"robot": assign[s],
                       "enabled": bool(enabled[s]),
                       "available": RUNNER_NODE[s] in node_names,
                       "running": READY_NODE[s] in node_names,
                       "warnings": (warnings or {}).get(s, []),
                       "rev": (revs or {}).get(s, 0)}
                   for s in robot_config.STACKS},
        "busy": busy,
        "message": message,
        "error": error,
    }


def plan_warnings(arm_joints: dict | None, esp32_cfg: dict | None) -> list[str]:
    """plan's warnings: an uploaded package's joints against the ESP32's servos (when
    both are known). Planning still runs (the arm may be simulated, or the ESP32 not
    connected yet)."""
    if not arm_joints or not esp32_cfg:
        return []
    return robot_package.check_servos(arm_joints, esp32_cfg)


def shown_warnings(cfg: dict | None, assign: dict[str, str], enabled: dict[str, bool]) -> dict:
    """A stack whose model is not the URDF in use (another stack runs an uploaded package,
    whose URDF is the whole robot) gets a warning."""
    out: dict[str, list[str]] = {}
    if not cfg or "package" not in cfg:
        return out
    for s in robot_config.STACKS:
        if enabled.get(s) and assign.get(s) != cfg.get("source"):
            out[s] = [f"the URDF in use is the uploaded {cfg['name']}'s, not this model's"]
    return out


def check_assign(stack: str, source: str) -> dict:
    """The configuration for ``source`` if ``stack`` can use it (ConfigError otherwise)."""
    if stack not in robot_config.STACKS:
        raise robot_config.ConfigError(f"no stack {stack!r}")
    cfg = robot_config.load(source)
    if not robot_config.stacks(cfg)[stack]:
        what = "the mobile base with the lidar" if stack == "nav" else "an arm"
        raise robot_config.ConfigError(f"{cfg['name']} does not have {what}")
    return cfg


def model_key(cfg: dict) -> tuple:
    """What the URDF depends on: the body's xacro args, or the uploaded package."""
    if "package" in cfg:
        try:
            mtime = os.path.getmtime(cfg["source"])
        except OSError:
            mtime = 0.0
        return ("package", cfg["source"], mtime)
    return (sorted(robot_config.xacro_args(cfg).items()),)


def merged(assign: dict[str, str], enabled: dict[str, bool], fallback: dict) -> dict:
    """The URDF's configuration: the enabled stacks' models merged (nav's first)."""
    return robot_config.merge([robot_config.load(assign[s]) for s in robot_config.STACKS
                               if enabled[s]], fallback)


class RobotManager(Node):
    def __init__(self) -> None:
        super().__init__("robot_manager")
        self.declare_parameter("robot", "")       # the model at start-up (empty: $SMABO_ROBOT)
        self.declare_parameter("nav_robot", "")   # empty: $SMABO_NAV_ROBOT, else mobile
        self.declare_parameter("plan_robot", "")  # empty: $SMABO_PLAN_ROBOT, else arm
        self.declare_parameter("rsp_node", "robot_state_publisher")
        self.declare_parameter("esp32_config_topic", "esp32/config")
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self._lock = threading.Lock()
        self._busy = False
        self._message = ""
        self._error = ""
        self._assign: dict[str, str] = {}
        for s in robot_config.STACKS:
            self._assign[s] = (p(f"{s}_robot") or os.environ.get(f"SMABO_{s.upper()}_ROBOT", "")
                               or DEFAULT_ASSIGN[s])
        self._enabled = {s: False for s in robot_config.STACKS}
        self._revs = {s: 0 for s in robot_config.STACKS}   # bumped by reload: restarts the stack
        start = p("robot") or os.environ.get("SMABO_ROBOT", "") or robot_config.DEFAULT
        self._fallback = {"name": robot_config.DEFAULT, "mount": "none", "arm": None,
                          "breadboard": False, "hand": False}
        try:
            first = robot_config.load(start)
            self._fallback = first
            # the stacks the start-up model has run on it right away
            for s, has in robot_config.stacks(first).items():
                if has:
                    self._assign[s], self._enabled[s] = start, True
        except robot_config.ConfigError as e:
            self._error = str(e)
            self.get_logger().error(self._error)
        # robot_state_publisher starts with the start-up model's URDF (bringup.launch.py),
        # which is what merged() gives here
        self._cfg = self._merged_or_none()
        self._robots = self._list()
        self._esp32_cfg: dict | None = None
        self._arm_joints: tuple[tuple, dict | None] = ((), None)   # (model key, joints)
        group = ReentrantCallbackGroup()
        self._rsp = self.create_client(SetParameters, f"/{p('rsp_node')}/set_parameters",
                                       callback_group=group)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub = self.create_publisher(String, "robot/state", latched)
        self.create_subscription(String, "robot/command", self._on_command, 10,
                                 callback_group=group)
        # the ESP32's settings (from smabo-app's hub): its servos for the arm's joints
        self.create_subscription(String, p("esp32_config_topic"), self._on_esp32_config, 10,
                                 callback_group=group)
        # ... or asked for (the topic only comes when the ESP32 connects or changes)
        self._esp32_get = self.create_client(GetConfig, "/smabo/esp32/get_config",
                                             callback_group=group)
        self.create_timer(10.0, self._ask_esp32_config, callback_group=group)
        self.create_timer(1.0, self._publish, callback_group=group)
        self._publish()
        self.get_logger().info(
            "robot " + (self._cfg["name"] if self._cfg else "?") + "; " + ", ".join(
                f"{s} uses {self._assign[s]} ({'on' if self._enabled[s] else 'off'})"
                for s in robot_config.STACKS))

    def _merged_or_none(self) -> dict | None:
        try:
            return merged(self._assign, self._enabled, self._fallback)
        except robot_config.ConfigError as e:
            self._error = str(e)
            return None

    def _list(self) -> list[dict]:
        try:
            return robot_config.list_robots()
        except Exception as e:   # noqa: BLE001  (no smabo_description: nothing to list)
            self.get_logger().warning(f"cannot list robot models: {e}")
            return []

    def _on_esp32_config(self, msg: String) -> None:
        try:
            cfg = json.loads(msg.data)
        except (TypeError, ValueError):
            return
        if isinstance(cfg, dict):
            with self._lock:
                self._esp32_cfg = cfg

    def _ask_esp32_config(self) -> None:
        """While plan runs and no ESP32 settings came yet, ask the bridge for them."""
        if self._esp32_cfg is not None or not self._enabled.get("plan"):
            return
        if not self._esp32_get.service_is_ready():
            return
        future = self._esp32_get.call_async(GetConfig.Request())

        def done(f):
            res = f.result()
            if res is not None and res.ok:
                self._on_esp32_config(String(data=res.json))
        future.add_done_callback(done)

    def _plan_arm_joints(self) -> dict | None:
        """An uploaded plan package's controller joints and ranges (cached per file)."""
        try:
            cfg = robot_config.load(self._assign["plan"])
        except robot_config.ConfigError:
            return None
        if "package" not in cfg:
            return None
        key = model_key(cfg)
        if self._arm_joints[0] != key:
            joints = None
            try:
                joints = robot_package.plan_joint_ranges(cfg["package"], cfg["name"])
            except Exception as e:   # noqa: BLE001  (a broken package: plan's own start reports it)
                self.get_logger().warning(f"cannot read the plan model's joints: {e}")
            self._arm_joints = (key, joints)
        return self._arm_joints[1]

    def _publish(self) -> None:
        joints = self._plan_arm_joints() if self._enabled.get("plan") else None
        robots = self._list()   # arms uploaded from the screen join the choices right away
        with self._lock:
            self._robots = robots
            warnings = shown_warnings(self._cfg, self._assign, self._enabled)
            warnings["plan"] = warnings.get("plan", []) + plan_warnings(joints, self._esp32_cfg)
            state = robot_state(self._cfg, self._robots, self._assign, self._enabled,
                                set(self.get_node_names()), self._busy, self._message,
                                self._error, warnings, dict(self._revs))
        self._pub.publish(String(data=json.dumps(state, ensure_ascii=False)))

    def _say(self, message: str = "", error: str = "") -> None:
        with self._lock:
            self._message, self._error = message, error
        if error:
            self.get_logger().warning(error)
        self._publish()

    def _on_command(self, msg: String) -> None:
        try:
            cmd = json.loads(msg.data)
            op, stack = cmd["op"], str(cmd.get("stack", ""))
        except (ValueError, KeyError, TypeError, AttributeError):
            self._say(error=f"bad command: {msg.data[:80]}")
            return
        if stack not in robot_config.STACKS:
            self._say(error=f"no stack {stack!r}")
            return
        assign, enabled = dict(self._assign), dict(self._enabled)
        reload = False
        try:
            if op == "reload":
                check_assign(stack, assign[stack])
                reload = True
            elif op == "start":
                check_assign(stack, assign[stack])
                enabled[stack] = True
            elif op == "stop":
                enabled[stack] = False
            elif op == "assign":
                source = str(cmd.get("robot", ""))
                check_assign(stack, source)
                assign[stack] = source
            else:
                self._say(error=f"unknown op {op!r}")
                return
        except robot_config.ConfigError as e:
            self._say(error=str(e))
            return
        self._apply(assign, enabled, f"{op} {stack}", reload=stack if reload else None)

    def _apply(self, assign: dict[str, str], enabled: dict[str, bool], what: str,
               reload: str | None = None) -> None:
        """Take on these models / enabled stacks: robot_state_publisher gets the merged
        URDF first if it changes, then the stack_runners follow /robot/state."""
        with self._lock:
            if self._busy:
                busy = True
            else:
                busy, self._busy = False, True
        if busy:
            self._say(error="still changing the robot model")
            return
        try:
            cfg = merged(assign, enabled, self._fallback)
            if reload or self._cfg is None or model_key(cfg) != model_key(self._cfg):
                self._say(message=f"{what}: new URDF ({cfg['name']})…")
                self._set_robot_description(robot_config.build_urdf(cfg))
            with self._lock:
                self._cfg, self._assign, self._enabled = cfg, assign, enabled
                if reload:
                    self._revs[reload] += 1
                    self._arm_joints = ((), None)
                self._robots = self._list()
            self.get_logger().info(f"{what}; robot {cfg['name']}")
            self._say(message=what)
        except (robot_config.ConfigError, RuntimeError) as e:
            self._say(error=str(e))
        finally:
            with self._lock:
                self._busy = False
            self._publish()

    def _set_robot_description(self, urdf: str) -> None:
        if not self._rsp.wait_for_service(timeout_sec=5.0):
            raise RuntimeError("robot_state_publisher is not up")
        req = SetParameters.Request()
        req.parameters = [Parameter(
            name="robot_description",
            value=ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=urdf))]
        done = threading.Event()
        future = self._rsp.call_async(req)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(10.0):
            raise RuntimeError("robot_state_publisher did not answer")
        result = future.result()
        if not result or not all(r.successful for r in result.results):
            reason = result.results[0].reason if result and result.results else ""
            raise RuntimeError(f"robot_state_publisher refused the URDF {reason}".strip())


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RobotManager()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
