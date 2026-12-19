"""hub_bridge: smabo-app's hub (on the phone) <-> ROS 2.

Like Kachaka's ROS 2 bridge on a PC: the robot stays usable on its own (the
phone is the hub), and this node joins it as one more client to bring the
robot into ROS 2 for Nav2 and MoveIt 2.

  hub  --(/scan, /wheel_vel, /joint_states, /imu/data, /speech/audio, /webrtc/offer ...)-->
       ROS under the same names (the devices' stamps moved onto ROS time, clock_sync.py)
  ROS  --(/cmd_vel, /servo/command, /look_at, /speech/say, /webrtc/answer ...)-->
       hub as /ext/<topic>

routing.py says which topic goes where. Messages are converted with
rosbridge_library, the same code rosbridge_server uses.

Also, so that ROS 2 reaches everything:
  actions   /smabo/say (smabo_interfaces/action/Say),
            /smabo/set_expression (SetExpression): a goal goes to the phone as
            /speech/say …, and the phone's result ends the action
            (commands.py). Cancelling is not supported: the phone cannot stop
            mid-utterance on request.
  services  /smabo/esp32/get_config, /smabo/esp32/set_config,
            /smabo/esp32/set_mode, /smabo/phone/get_config,
            /smabo/phone/set_config (GetConfig / SetConfig): through the hub's
            HTTP relay to the device's REST API, as smabo-web does.
  topics    copies of smabo-web's and smabo-app's commands, as
            /observed/web/cmd_vel … (see routing.py)
            /smabo/hub_connected (std_msgs/Bool, latched): connected to the hub
  LLM tools /tools (any node's) and /smabo/tools (llm_tools') go to the hub as
            one list, again on every connection: the hub keeps one list per
            connection, and this node is one for all of ROS

  own driver  a base or an arm with its own ROS 2 driver (/robot/driver, from
            robot_manager) joins the hub as one more device, in a second
            connection (device_link.py): /cmd_vel from the hub goes to the base's
            driver on /robot/cmd_vel, /servo/command to the arm's actions; its
            /odom and /joint_states go to the hub. While the driver is not there,
            neither is the device. Nav2's /cmd_vel takes the same way as for an
            ESP32: to the hub, and back to the device that drives.

Parameters:
  hub_url   ws://<phone>:9090/  (smabo-app's Settings shows the address)
  retry_s   seconds between connection attempts (default 2)
"""

import asyncio
import json
import threading
import time
import urllib.error
import urllib.request
import uuid

import rclpy
from control_msgs.action import FollowJointTrajectory, GripperCommand
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient, ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosbridge_library.internal import message_conversion, ros_loader
from smabo_interfaces.action import Say, SetExpression
from smabo_interfaces.srv import GetConfig, SetConfig
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from tornado.websocket import websocket_connect
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from . import clock_sync, commands, device_link, routing

# command name -> (action type, action name, goal field)
ACTIONS = {
    "say": (Say, "smabo/say", "text"),
    "expression": (SetExpression, "smabo/set_expression", "name"),
}
# service name -> (type, device, method, REST path)
SERVICES = {
    "smabo/esp32/get_config": (GetConfig, "esp32", "GET", "config"),
    "smabo/esp32/set_config": (SetConfig, "esp32", "POST", "config"),
    "smabo/esp32/set_mode": (SetConfig, "esp32", "POST", "mode"),
    "smabo/phone/get_config": (GetConfig, "app", "GET", "config"),
    "smabo/phone/set_config": (SetConfig, "app", "POST", "config"),
}
HTTP_TIMEOUT_S = 8.0   # the hub gives the device 5 s
DRIVER_CMD = "/robot/cmd_vel"   # the base's own driver listens here
STATE_EVERY_S = 0.05   # /odom and /joint_states of a driver, to the hub


class HubBridge(Node):
    def __init__(self) -> None:
        super().__init__("hub_bridge")
        self.declare_parameter("hub_url", "")
        self.declare_parameter("retry_s", 2.0)
        self._url = self.get_parameter("hub_url").value
        self._retry = float(self.get_parameter("retry_s").value)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._inbound = routing.inbound_table()
        self._echo = routing.EchoGuard(routing.both_ways())
        self._pubs = {}
        for topic, (ros_topic, msg_type) in self._inbound.items():
            depth = latched if topic in routing.LATCHED else clock_sync.DEPTH.get(topic, 10)
            self._pubs[topic] = (self.create_publisher(ros_loader.get_message_class(msg_type), ros_topic, depth),
                                 msg_type)
        # one clock map per device (the ESP32's clock is not the phone's)
        self._clocks = {dev: clock_sync.ClockSync() for dev in set(clock_sync.RESTAMP.values())}
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        for topic, msg_type in routing.outbound_table().items():
            self.create_subscription(ros_loader.get_message_class(msg_type), topic,
                                     lambda m, t=topic: self._to_hub(t, m), qos)

        self._connected_pub = self.create_publisher(Bool, "/smabo/hub_connected", latched)
        self._connected_pub.publish(Bool(data=False))
        self._tools = commands.ToolLists()
        self.create_subscription(String, "/smabo/tools",
                                 lambda m: self._send_tools("/smabo/tools", m.data), latched)

        self._commands = commands.Commands()
        group = ReentrantCallbackGroup()   # actions wait for the phone; keep the rest running
        self._actions = [
            ActionServer(self, action_type, action_name,
                         lambda gh, n=name, f=field: self._execute(gh, n, f), callback_group=group)
            for name, (action_type, action_name, field) in ACTIONS.items()]
        self._services = [
            self.create_service(srv_type, srv_name,
                                lambda req, res, d=device, m=method, p=path: self._rest(req, res, d, m, p),
                                callback_group=group)
            for srv_name, (srv_type, device, method, path) in SERVICES.items()]

        self._loop = asyncio.new_event_loop()
        self._ws = None
        self._connected = False
        self._program = uuid.uuid4().hex
        self._own = OwnDriver(self, group, latched)
        if not self._url:
            self.get_logger().error("hub_url is not set (e.g. hub_url:=ws://192.168.1.20:9090/)")
            return
        threading.Thread(target=self._run_loop, daemon=True).start()

    # ── WebSocket side (its own asyncio thread) ──────────────────────────────
    def _run_loop(self) -> None:
        asyncio.set_event_loop(self._loop)
        self._loop.create_task(self._own.connect_forever())
        self._loop.run_until_complete(self._connect_forever())

    async def _connect_forever(self) -> None:
        while rclpy.ok():
            try:
                self._ws = await websocket_connect(self._url, ping_interval=5, max_message_size=10_000_000)
            except Exception as e:  # unreachable phone, refused, DNS
                self.get_logger().warning(f"hub {self._url}: {e}", throttle_duration_sec=30.0)
                await asyncio.sleep(self._retry)
                continue
            self.get_logger().info(f"connected to the hub at {self._url}")
            for frame in routing.first_frames(self._program):
                await self._ws.write_message(json.dumps(frame))
            self._connected = True
            self._connected_pub.publish(Bool(data=True))
            if self._tools.any:            # the hub forgot them when we left
                self._tell_tools()
            while True:
                text = await self._ws.read_message()
                if text is None:
                    break
                if isinstance(text, str):
                    self._from_hub(text)
            self._connected = False
            self._own.allowed = False
            self._connected_pub.publish(Bool(data=False))
            code = self._ws.close_code
            self._ws = None
            self.get_logger().warning(f"disconnected from the hub (code {code}); retrying")
            await asyncio.sleep(self._retry)

    def _from_hub(self, text: str) -> None:
        parsed = routing.parse(text)
        if parsed is None:
            return
        topic, msg = parsed
        if self._commands.is_result(topic):
            self._commands.on_result(msg)   # an action waiting for it ends; it still goes into ROS
        if topic == "/server/info":
            info = routing.server_info(msg)
            # an older server would send the driver's own data back to us
            self._own.allowed = bool(info and info.get("devices"))
            if info and info.get("protocol") != routing.PROTOCOL_VERSION:
                self.get_logger().warning(f"the server speaks protocol {info.get('protocol')}, "
                                          f"this bridge {routing.PROTOCOL_VERSION}")
            return
        entry = self._pubs.get(topic)
        if entry is None:
            return
        pub, msg_type = entry
        device = clock_sync.RESTAMP.get(topic)
        if device:
            arrival = self.get_clock().now().nanoseconds * 1e-9
            msg = clock_sync.restamp(msg, self._clocks[device], arrival)
        try:
            inst = ros_loader.get_message_instance(msg_type)
            message_conversion.populate_instance(msg, inst)
        except Exception as e:  # a field of the wrong shape
            self.get_logger().warning(f"{topic}: {e}", throttle_duration_sec=10.0)
            return
        if self._echo.tracks(topic):
            # as it will be heard back: with the fields the server left out
            self._echo.came_in(topic, message_conversion.extract_values(inst))
        pub.publish(inst)

    # ── ROS side ─────────────────────────────────────────────────────────────
    def _send_tools(self, source: str, data: str) -> None:
        if not self._tools.put(source, data):
            self.get_logger().warning(f"{source}: data is not a JSON array of tools; ignored")
            return
        self._tell_tools()

    def _tell_tools(self) -> None:
        if self._send(routing.publish_frame("/tools", {"data": self._tools.merged()})):
            self._tools.sent()

    def _to_hub(self, topic: str, ros_msg) -> None:
        if topic == "/tools":
            self._send_tools(topic, ros_msg.data)
            return
        if not self._connected or self._ws is None:
            return
        values = message_conversion.extract_values(ros_msg)
        if self._echo.is_echo(topic, values):
            return  # the server's own message, just put into ROS by us
        self._send(routing.publish_frame(topic, values))

    def _send(self, frame: dict) -> bool:
        ws = self._ws
        if not self._connected or ws is None:
            return False
        text = json.dumps(frame, ensure_ascii=False)
        self._loop.call_soon_threadsafe(lambda: ws.write_message(text))
        return True

    # ── actions: commands with a result ──────────────────────────────────────
    def _execute(self, goal_handle, name: str, field: str):
        action_type = ACTIONS[name][0]
        result = action_type.Result()
        gid, frame = self._commands.goal(name, {field: getattr(goal_handle.request, field)})
        if not self._send(frame):
            self._commands.drop(gid)
            result.status, result.reason = commands.ABORTED, "not_connected"
            goal_handle.abort()
            return result

        def accepted():
            fb = action_type.Feedback()
            fb.state = commands.ACCEPTED
            goal_handle.publish_feedback(fb)

        result.status, result.reason = self._commands.wait(gid, commands.timeout_for(name), accepted)
        if result.status == commands.SUCCEEDED:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    # ── services: the devices' settings over the hub's HTTP relay ────────────
    def _rest(self, request, response, device: str, method: str, path: str):
        body = None
        if method == "POST":
            try:
                body = json.dumps(commands.check_json_object(request.json)).encode()
            except ValueError as e:
                response.ok, response.message = False, f"bad json: {e}"
                return response
        try:
            url = commands.device_url(self._url, device, path)
            req = urllib.request.Request(url, data=body, method=method,
                                         headers={"Content-Type": "application/json"})
            with urllib.request.urlopen(req, timeout=HTTP_TIMEOUT_S) as r:
                text = r.read().decode("utf-8", "replace")
            response.ok = True
        except urllib.error.HTTPError as e:
            text = e.read().decode("utf-8", "replace")
            response.ok = False
        except (urllib.error.URLError, OSError, ValueError) as e:
            response.ok, response.message = False, str(e)
            return response
        if hasattr(response, "json"):
            response.json = text if response.ok else ""
        response.message = "" if response.ok and hasattr(response, "json") else text
        return response


class OwnDriver:
    """The device link of a base or an arm with its own ROS 2 driver (device_link.py)."""

    def __init__(self, node: HubBridge, group, latched) -> None:
        self._node = node
        self._lock = threading.Lock()
        self.allowed = False          # the hub takes several devices
        self._driver: dict = {}       # /robot/driver
        self._now: dict | None = None  # the part whose driver is there
        self._joins = 0               # goes up when the link has to join again
        self._ws = None
        self._base: device_link.BaseLink | None = None
        self._arm: device_link.ArmLink | None = None
        self._clients: dict[str, ActionClient] = {}
        self._goals: dict[str, object] = {}
        self._odom_at = 0.0
        self._odom_sent = self._joints_sent = 0.0
        self._pub = node.create_publisher(Twist, DRIVER_CMD, 10)
        node.create_subscription(String, "/robot/driver", self._on_driver, latched, callback_group=group)
        node.create_subscription(Odometry, "/odom", self._on_odom, 10, callback_group=group)
        node.create_subscription(JointState, "/joint_states", self._on_joints, 10, callback_group=group)
        node.create_timer(0.05, self._tick, callback_group=group)
        node.create_timer(1.0, self._look, callback_group=group)

    # ── is the driver there? ─────────────────────────────────────────────────
    def _on_driver(self, msg: String) -> None:
        try:
            driver = json.loads(msg.data)
        except ValueError:
            return
        self._driver = driver if isinstance(driver, dict) else {}
        for c in self._driver.get("controllers") or []:
            if c["action"] not in self._clients:
                kind = GripperCommand if c["type"] == "GripperCommand" else FollowJointTrajectory
                self._clients[c["action"]] = ActionClient(self._node, kind, f"/{c['action']}")
        self._look()

    def _look(self) -> None:
        """What can be moved now; when it changed, join again and say so."""
        now = None
        if self._driver:
            actions = {c["action"] for c in self._driver.get("controllers") or []}
            now = device_link.ready(
                self._driver, self._node.count_subscribers(DRIVER_CMD) > 0,
                bool(self._odom_at), {a for a in actions if self._clients[a].server_is_ready()})
        if now == self._now:
            return
        before = self._now
        adds = device_link.only_adds(before, now)
        if not adds:
            self._release()
        with self._lock:
            self._now = now
            if not adds or self._base is None:
                self._base = device_link.BaseLink(now["base"]) if now and now["base"] else None
            if not adds or before["joints"] != now["joints"]:
                self._arm = device_link.ArmLink(now) if now and now["joints"] else None
            if not adds:
                self._joins += 1
        self._node.get_logger().info("own driver: " + ("not there" if now is None else ", ".join(
            (["the base"] if now["base"] else []) + [j["name"] for j in now["joints"]])))
        if adds:
            for f in device_link.robot_frames(now):
                self._write(f)
        else:
            self._close()

    def _close(self) -> None:
        ws = self._ws
        if ws is not None:
            self._node._loop.call_soon_threadsafe(ws.close)

    def _release(self) -> None:
        """Nobody commands any more: stop what this link started."""
        with self._lock:
            stop = self._base is not None and self._base.lost()
            if self._arm is not None:
                self._arm.lost()
            goals, self._goals = self._goals, {}
        if stop:
            self._pub.publish(Twist())
        for g in goals.values():
            g.cancel_goal_async()

    # ── the hub's side (the asyncio thread) ──────────────────────────────────
    async def connect_forever(self) -> None:
        while rclpy.ok():
            joins = self._joins
            if self._now is None or not self.allowed:
                await asyncio.sleep(0.2)
                continue
            try:
                ws = await websocket_connect(self._node._url, ping_interval=5)
            except Exception:  # the bridge's own connection reports it
                await asyncio.sleep(self._node._retry)
                continue
            try:
                self._ws = ws   # first: what changes from here on is written by _look
                for f in device_link.first_frames(self._now or {}, routing.CLIENT, routing.VERSION,
                                                  self._node._program):
                    await ws.write_message(json.dumps(f))
                while self._joins == joins and self.allowed:
                    text = await ws.read_message()
                    if text is None:
                        break
                    parsed = routing.parse(text) if isinstance(text, str) else None
                    if parsed:
                        self._from_hub(*parsed)
            except Exception as e:
                self._node.get_logger().warning(f"own driver's connection: {e}")
            self._ws = None
            ws.close()
            self._release()
            await asyncio.sleep(0.1)

    def _from_hub(self, topic: str, msg: dict) -> None:
        with self._lock:
            if topic == "/cmd_vel" and self._base is not None:
                v, w = self._base.command(msg, time.monotonic())
                t = Twist()
                t.linear.x, t.angular.z = v, w
                self._pub.publish(t)
            elif topic == "/servo/command" and self._arm is not None:
                self._arm.command(msg)

    def _send(self, topic: str, msg: dict) -> None:
        self._write(device_link.frame(topic, msg))

    def _write(self, frame: dict) -> None:
        ws = self._ws
        if ws is not None:
            text = json.dumps(frame)
            self._node._loop.call_soon_threadsafe(lambda: ws.write_message(text))

    # ── the driver's side ────────────────────────────────────────────────────
    def _tick(self) -> None:
        now = time.monotonic()
        with self._lock:
            if self._base is not None and self._base.overdue(now):
                self._pub.publish(Twist())
            goals = self._arm.due(now) if self._arm is not None else []
        for g in goals:
            self._start(g)

    def _start(self, g: dict) -> None:
        if g["type"] == "GripperCommand":
            goal = GripperCommand.Goal()
            goal.command.position = g["positions"][0]
        else:
            point = JointTrajectoryPoint(positions=g["positions"])
            point.time_from_start.sec = int(g["seconds"])
            point.time_from_start.nanosec = int(g["seconds"] % 1 * 1e9)
            goal = FollowJointTrajectory.Goal(
                trajectory=JointTrajectory(joint_names=g["joints"], points=[point]))
        arm = self._arm

        def accepted(future):
            handle = future.result()
            if handle is None or not handle.accepted:
                self._node.get_logger().warning(f"{g['action']}: the driver refused the goal",
                                                throttle_duration_sec=5.0)
                return
            with self._lock:
                here = self._arm is arm and self._ws is not None
                if here:
                    self._goals[g["action"]] = handle
            if not here:   # the hub went away while it was being asked
                handle.cancel_goal_async()

        self._clients[g["action"]].send_goal_async(goal).add_done_callback(accepted)

    def _on_odom(self, msg: Odometry) -> None:
        self._odom_at = time.monotonic()
        if self._base is not None and self._odom_at - self._odom_sent >= STATE_EVERY_S:
            self._odom_sent = self._odom_at
            self._send("/odom", message_conversion.extract_values(msg))

    def _on_joints(self, msg: JointState) -> None:
        with self._lock:
            mine = self._arm.joint_states(msg.name, msg.position) if self._arm is not None else None
        now = time.monotonic()
        if mine and now - self._joints_sent >= STATE_EVERY_S:
            self._joints_sent = now
            stamp = message_conversion.extract_values(msg.header)
            self._send("/joint_states", {"header": stamp, **mine})


def main() -> None:
    rclpy.init()
    node = HubBridge()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
