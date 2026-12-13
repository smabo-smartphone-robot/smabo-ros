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

Parameters:
  hub_url   ws://<phone>:9090/  (smabo-app's Settings shows the address)
  retry_s   seconds between connection attempts (default 2)
"""

import asyncio
import json
import threading
import urllib.error
import urllib.request

import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosbridge_library.internal import message_conversion, ros_loader
from smabo_interfaces.action import Say, SetExpression
from smabo_interfaces.srv import GetConfig, SetConfig
from tornado.websocket import websocket_connect

from . import clock_sync, commands, routing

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


class HubBridge(Node):
    def __init__(self) -> None:
        super().__init__("hub_bridge")
        self.declare_parameter("hub_url", "")
        self.declare_parameter("retry_s", 2.0)
        self._url = self.get_parameter("hub_url").value
        self._retry = float(self.get_parameter("retry_s").value)

        self._inbound = routing.inbound_table()
        self._echo = routing.EchoGuard(routing.both_ways())
        self._pubs = {}
        for topic, (ros_topic, msg_type) in self._inbound.items():
            depth = clock_sync.DEPTH.get(topic, 10)
            self._pubs[topic] = (self.create_publisher(ros_loader.get_message_class(msg_type), ros_topic, depth),
                                 msg_type)
        # one clock map per device (the ESP32's clock is not the phone's)
        self._clocks = {dev: clock_sync.ClockSync() for dev in set(clock_sync.RESTAMP.values())}
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        for topic, msg_type in routing.outbound_table().items():
            self.create_subscription(ros_loader.get_message_class(msg_type), topic,
                                     lambda m, t=topic: self._to_hub(t, m), qos)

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
        if not self._url:
            self.get_logger().error("hub_url is not set (e.g. hub_url:=ws://192.168.1.20:9090/)")
            return
        threading.Thread(target=self._run_loop, daemon=True).start()

    # ── WebSocket side (its own asyncio thread) ──────────────────────────────
    def _run_loop(self) -> None:
        asyncio.set_event_loop(self._loop)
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
            for frame in routing.first_frames():
                await self._ws.write_message(json.dumps(frame))
            self._connected = True
            while True:
                text = await self._ws.read_message()
                if text is None:
                    break
                if isinstance(text, str):
                    self._from_hub(text)
            self._connected = False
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
        self._echo.came_in(topic, msg)
        pub.publish(inst)

    # ── ROS side ─────────────────────────────────────────────────────────────
    def _to_hub(self, topic: str, ros_msg) -> None:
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
