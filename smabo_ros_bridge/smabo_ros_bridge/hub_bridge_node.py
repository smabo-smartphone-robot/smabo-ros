"""hub_bridge: smabo-app's hub (on the phone) <-> ROS 2.

Like Kachaka's ROS 2 bridge on a PC: the robot stays usable on its own (the
phone is the hub), and this node joins it as one more client to bring the
robot into ROS 2 for Nav2 and MoveIt 2.

  hub  --(/scan, /wheel_vel, /joint_states, /imu/data, /speech/audio, /webrtc/offer ...)-->
       ROS as /esp32/<topic>, /app/<topic>   (relays.launch.py makes the canonical names)
  ROS  --(/cmd_vel, /servo/command, /look_at, /speech/say, /webrtc/answer ...)-->
       hub as /ext/<topic>

routing.py says which topic goes where. Messages are converted with
rosbridge_library, the same code rosbridge_server uses, so the JSON is exactly
what the devices exchanged with rosbridge before.

Parameters:
  hub_url   ws://<phone>:9090/  (smabo-app's Settings shows the address)
  retry_s   seconds between connection attempts (default 2)
"""

import asyncio
import json
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosbridge_library.internal import message_conversion, ros_loader
from tornado.websocket import websocket_connect

from . import routing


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
            self._pubs[topic] = (self.create_publisher(ros_loader.get_message_class(msg_type), ros_topic, 10),
                                 msg_type)
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        for topic, msg_type in routing.outbound_table().items():
            self.create_subscription(ros_loader.get_message_class(msg_type), topic,
                                     lambda m, t=topic: self._to_hub(t, m), qos)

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
            return  # the server's own message, back from relays.launch.py
        text = json.dumps(routing.publish_frame(topic, values))
        ws = self._ws
        self._loop.call_soon_threadsafe(lambda: ws.write_message(text))


def main() -> None:
    rclpy.init()
    node = HubBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
