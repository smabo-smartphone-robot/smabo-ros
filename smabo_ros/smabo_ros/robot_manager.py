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
      any of them may carry an "id": /robot/state's result says what became of it
  /robot/state    std_msgs/String, JSON (latched; on change and every second):
      {"robot": "mobile + arm", "model": {xacro args of the URDF, or {"package": name}},
       "robots": [{"name", "source", "stacks": {"nav": bool, "plan": bool}}],
       "stacks": {"nav": {"robot": "mobile", "enabled": true, "available": true,
                          "running": true}, "plan": {...}},
       "limits": {"base": {...}, "joints": {...}},
       "busy": false, "message": "", "error": "",
       "result": {"id", "status", "reason"?} | null}   (command_result.py)

  /robot/driver   std_msgs/String, JSON (latched): the base or the arm, of the models
                  nav and plan use (running or not), that has its own ROS 2 driver;
                  hub_bridge makes it a device of smabo-app's server:
      {"base": {"max_linear", "max_angular"} | null, "joints": [...], "controllers": [...]}

limits: what the connected robot can do (robot_limits; {} until /base and /joints
came). For smabo's own models the URDF follows its joint ranges, and a stack starts
with it; /robot/<stack>/limits (latched, from its stack_runner) says what it started
with, and a difference gives a warning.

result: for the last command with an id. succeeded means the state above is as it asked;
a stack that was started still has to come up (running).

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

from . import robot_config, robot_limits, robot_package
from .command_result import ABORTED, ACCEPTED, REJECTED, SUCCEEDED, command_id, result

# a node that is up once the stack is ready to use
READY_NODE = {"nav": "bt_navigator", "plan": "move_group"}
# the stack_runner of each stack's container
RUNNER_NODE = {s: f"{s}_runner" for s in robot_config.STACKS}
DRIVER_CMD = "/robot/cmd_vel"   # what a base's own driver listens on (hub_bridge publishes it)
DEFAULT_ASSIGN = {"nav": "mobile", "plan": "arm"}


def robot_state(cfg: dict | None, robots: list[dict], assign: dict[str, str],
                enabled: dict[str, bool], node_names: set[str], busy: bool = False,
                message: str = "", error: str = "",
                warnings: dict[str, list[str]] | None = None,
                revs: dict[str, int] | None = None, limits: dict | None = None,
                outcome: dict | None = None) -> dict:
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
        "limits": limits or {},
        "busy": busy,
        "message": message,
        "error": error,
        "result": outcome,
    }


def plan_warnings(arm: dict | None, joints: list[dict] | None, served: set[str] = frozenset(),
                  running: bool = False) -> list[str]:
    """plan's warnings for an uploaded package's arm ({"connection", "joints", "actions"}).
    Planning still runs (the arm may be simulated, or not connected yet).

    On smabo's servos: its joints against the robot's (``joints``, None: not known yet).
    With its own driver: while plan runs, the actions nobody serves (not in ``served``)."""
    if not arm:
        return []
    if arm["connection"] == "driver":
        return [f"no driver serves {a} yet: start the arm's ROS 2 driver"
                for a in arm["actions"] if running and a not in served]
    return robot_package.check_joints(arm["joints"], joints) if joints is not None else []


def nav_warnings(nav: dict | None, base: dict | None, driven: bool) -> list[str]:
    """nav's warnings: ``nav`` {"connection", "linear", "angular"} (how fast Nav2 may drive)
    against the robot's ``base`` (/base; None: not known yet), or, with its own driver,
    whether one takes the commands (``driven``)."""
    if not nav:
        return []
    if nav["connection"] == "driver":
        return [] if driven else [f"no driver takes {DRIVER_CMD} yet: start the base's ROS 2 driver"]
    out = []
    for key, limit, unit, param in (("linear", "max_linear", "m/s", "max_vel_x"),
                                    ("angular", "max_angular", "rad/s", "max_vel_theta")):
        want, have = nav[key], (base or {}).get(limit)
        if want is not None and isinstance(have, (int, float)) and want > have + 1e-6:
            out.append(f"Nav2 may drive at {want:g} {unit}, but the robot's limit is {have:g} {unit}:"
                       f" lower {param} in nav2_params.yaml")
    return out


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


def model_key(cfg: dict, limits: dict | None = None) -> tuple:
    """What the URDF depends on: the body's xacro args and the robot's joint limits, or
    the uploaded package."""
    if "package" in cfg:
        try:
            mtime = os.path.getmtime(cfg["source"])
        except OSError:
            mtime = 0.0
        return ("package", cfg["source"], mtime)
    return (sorted(robot_config.xacro_args(cfg).items()),
            robot_limits.dumps(robot_limits.for_stack(limits or {}, "plan")))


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
        self.declare_parameter("joints_topic", "joints")
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self._lock = threading.Lock()
        self._busy = False
        self._changing = threading.Lock()   # held while robot_state_publisher gets a URDF
        self._message = ""
        self._error = ""
        self._result: dict | None = None    # of the last command with an id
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
        self._joints: list[dict] | None = None   # the robot's, from smabo-app
        self._base: dict | None = None           # the robot's /base
        self._limits: dict = {}                  # robot_limits of the two
        self._urdf_limits: dict = {}             # those in robot_state_publisher's URDF
        self._used: dict[str, dict] = {}         # stack -> those it was started with
        self._urdf_retry = 0                     # publishes until the URDF is tried again
        self._read: dict[str, tuple[tuple, dict | None]] = {}   # stack -> (model key, what it has)
        self._driver = ""
        group = ReentrantCallbackGroup()
        self._rsp = self.create_client(SetParameters, f"/{p('rsp_node')}/set_parameters",
                                       callback_group=group)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub = self.create_publisher(String, "robot/state", latched)
        self.create_subscription(String, "robot/command", self._on_command, 10,
                                 callback_group=group)
        # the robot's joints (smabo-app's, latched by hub_bridge), to check the arm's against
        self.create_subscription(String, p("joints_topic"), self._on_joints, latched,
                                 callback_group=group)
        self.create_subscription(String, "base", self._on_base, latched, callback_group=group)
        for s in robot_config.STACKS:
            self.create_subscription(String, f"robot/{s}/limits",
                                     lambda msg, s=s: self._on_used(s, msg), latched,
                                     callback_group=group)
        self._driver_pub = self.create_publisher(String, "robot/driver", latched)
        self.create_timer(1.0, self._tick, callback_group=group)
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

    def _on_joints(self, msg: String) -> None:
        try:
            joints = json.loads(msg.data)["joints"]
        except (TypeError, ValueError, KeyError):
            return
        if isinstance(joints, list):
            with self._lock:
                self._joints = joints
                self._limits = robot_limits.limits(self._base, self._joints)

    def _on_base(self, msg: String) -> None:
        try:
            base = json.loads(msg.data)
        except (TypeError, ValueError):
            return
        with self._lock:
            self._base = base if isinstance(base, dict) else None
            self._limits = robot_limits.limits(self._base, self._joints)

    def _on_used(self, stack: str, msg: String) -> None:
        with self._lock:
            self._used[stack] = robot_limits.loads(msg.data)

    def _follow_limits(self) -> None:
        """The URDF gets the robot's joint ranges once they are known, and when they change."""
        if self._cfg is None or "package" in self._cfg or self._busy:
            return
        if model_key(self._cfg, self._limits) == model_key(self._cfg, self._urdf_limits):
            return
        if self._urdf_retry > 0:       # it did not work just now
            self._urdf_retry -= 1
            return
        self._urdf_retry = 10
        if not self._changing.acquire(blocking=False):
            return
        try:
            cfg, limits = self._cfg, self._limits
            self._set_robot_description(robot_config.build_urdf(cfg, limits))
            self._urdf_limits = limits
            self._urdf_retry = 0
            self.get_logger().info("the URDF has the robot's joint limits")
        except RuntimeError as e:
            self.get_logger().warning(f"the robot's joint limits are not in the URDF: {e}")
        finally:
            self._changing.release()

    def _model(self, stack: str) -> dict | None:
        """What the model ``stack`` uses has, for the warnings and /robot/driver (cached per file)."""
        try:
            cfg = robot_config.load(self._assign[stack])
        except robot_config.ConfigError:
            return None
        key = model_key(cfg)
        if self._read.get(stack, ((), None))[0] != key:
            has = None
            try:
                has = self._plan_arm(cfg) if stack == "plan" else self._nav_base(cfg)
            except Exception as e:   # noqa: BLE001  (a broken package: the stack's own start reports it)
                self.get_logger().warning(f"cannot read the {stack} model: {e}")
            self._read[stack] = (key, has)
        return self._read[stack][1]

    @staticmethod
    def _plan_arm(cfg: dict) -> dict | None:
        """An uploaded plan package's arm: its connection, the controllers' joints with
        their ranges and the controllers' actions."""
        if "package" not in cfg:
            return None
        pkg = cfg["package"]
        return {"connection": pkg["connection"],
                "joints": robot_package.plan_joint_ranges(pkg, cfg["name"]),
                "actions": robot_package.action_names(pkg),
                "driver": (robot_package.driver_arm(pkg, cfg["name"])
                           if pkg["connection"] == "driver" else None)}

    @staticmethod
    def _nav_base(cfg: dict) -> dict:
        """How fast Nav2 may drive, and what moves the base. smabo's own model keeps to the
        robot's limits by itself (robot_limits)."""
        if "package" not in cfg:
            return {"connection": "servo", "linear": None, "angular": None}
        linear, angular = robot_package.nav_speeds(robot_package.path_of(cfg["package"], "nav2_params"))
        return {"connection": cfg["package"]["connection"], "linear": linear, "angular": angular}

    def _tell_driver(self, nav: dict | None, arm: dict | None) -> None:
        own = (arm or {}).get("driver") or {"joints": [], "controllers": []}
        base = None
        if nav and nav["connection"] == "driver":
            base = {k: v for k, v in (("max_linear", nav["linear"]), ("max_angular", nav["angular"]))
                    if v is not None}
            base["on"] = True
        text = json.dumps({"base": base, **own})
        if text != self._driver:
            self._driver = text
            self._driver_pub.publish(String(data=text))

    def _served(self, arm: dict | None) -> set[str]:
        """Which of the arm's actions a node serves (only the server publishes the status)."""
        return {a for a in (arm or {}).get("actions", [])
                if self.count_publishers(f"/{a}/_action/status") > 0}

    def _tick(self) -> None:
        self._follow_limits()
        self._publish()

    def _publish(self) -> None:
        nav, arm = self._model("nav"), self._model("plan")
        self._tell_driver(nav, arm)
        if not self._enabled.get("plan"):
            arm = None
        if not self._enabled.get("nav"):
            nav = None
        driven = self.count_subscribers(DRIVER_CMD) > 0
        served = self._served(arm)
        nodes = set(self.get_node_names())
        robots = self._list()   # arms uploaded from the screen join the choices right away
        with self._lock:
            self._robots = robots
            warnings = shown_warnings(self._cfg, self._assign, self._enabled)
            warnings["plan"] = warnings.get("plan", []) + plan_warnings(
                arm, self._joints, served, running=READY_NODE["plan"] in nodes)
            warnings["nav"] = warnings.get("nav", []) + nav_warnings(nav, self._base, driven)
            for s in robot_config.STACKS:
                if self._enabled[s] and READY_NODE[s] in nodes and not self._own(s):
                    warnings[s] = warnings.get(s, []) + robot_limits.changed(
                        self._used.get(s), self._limits, s)
            state = robot_state(self._cfg, self._robots, self._assign, self._enabled,
                                nodes, self._busy, self._message,
                                self._error, warnings, dict(self._revs), self._limits, self._result)
        self._pub.publish(String(data=json.dumps(state, ensure_ascii=False)))

    def _own(self, stack: str) -> bool:
        """Whether ``stack`` runs an uploaded package."""
        try:
            return "package" in robot_config.load(self._assign[stack])
        except robot_config.ConfigError:
            return False

    def _say(self, message: str = "", error: str = "", outcome: dict | None = None) -> None:
        with self._lock:
            self._message, self._error = message, error
            if outcome:
                self._result = outcome
        if error:
            self.get_logger().warning(error)
        self._publish()

    def _reject(self, cid: str | None, why: str) -> None:
        self._say(error=why, outcome=result(cid, REJECTED, why) if cid else None)

    def _on_command(self, msg: String) -> None:
        cmd = None
        try:
            cmd = json.loads(msg.data)
            op, stack = cmd["op"], str(cmd.get("stack", ""))
        except (ValueError, KeyError, TypeError, AttributeError):
            self._reject(command_id(cmd), f"bad command: {msg.data[:80]}")
            return
        cid = command_id(cmd)
        if stack not in robot_config.STACKS:
            self._reject(cid, f"no stack {stack!r}")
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
                self._reject(cid, f"unknown op {op!r}")
                return
        except robot_config.ConfigError as e:
            self._reject(cid, str(e))
            return
        self._apply(assign, enabled, f"{op} {stack}", reload=stack if reload else None, cid=cid)

    def _apply(self, assign: dict[str, str], enabled: dict[str, bool], what: str,
               reload: str | None = None, cid: str | None = None) -> None:
        """Take on these models / enabled stacks: robot_state_publisher gets the merged
        URDF first if it changes, then the stack_runners follow /robot/state."""
        with self._lock:
            if self._busy:
                busy = True
            else:
                busy, self._busy = False, True
                if cid:
                    self._result = result(cid, ACCEPTED)
        if busy:
            self._reject(cid, "still changing the robot model")
            return
        if cid:
            self._publish()
        why = "it failed"             # unless it gets through below
        self._changing.acquire()      # _follow_limits may be at it: it takes a second or so
        try:
            cfg = merged(assign, enabled, self._fallback)
            limits = self._limits
            if (reload or self._cfg is None
                    or model_key(cfg, limits) != model_key(self._cfg, self._urdf_limits)):
                self._say(message=f"{what}: new URDF ({cfg['name']})…")
                self._set_robot_description(robot_config.build_urdf(cfg, limits))
                self._urdf_limits = limits
                self._urdf_retry = 0
            with self._lock:
                self._cfg, self._assign, self._enabled = cfg, assign, enabled
                if reload:
                    self._revs[reload] += 1
                    self._read.pop(reload, None)
                self._robots = self._list()
            self.get_logger().info(f"{what}; robot {cfg['name']}")
            self._say(message=what)
            why = ""
        except (robot_config.ConfigError, RuntimeError) as e:
            why = str(e)
            self._say(error=why)
        finally:
            self._changing.release()
            with self._lock:
                self._busy = False
                if cid:
                    self._result = result(cid, ABORTED if why else SUCCEEDED, why)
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
