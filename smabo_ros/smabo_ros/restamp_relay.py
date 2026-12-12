"""Relay prefixed ESP32 topics to their canonical names, re-stamped with ROS time.

smabo-esp32 stamps its messages with ``ticks_ms`` (milliseconds since boot): it
has no clock in common with the ROS host. A plain ``topic_tools relay`` passes
that stamp through, and the ROS graph then sees data from "1970 + uptime":
MoveIt rejects every execution ("couldn't receive full current joint state
within 1s") and AMCL / slam_toolbox drop the scans.

This node subscribes to ``<prefix><topic>`` and republishes on ``<topic>`` with
``header.stamp`` turned into ROS time. Stamping with the arrival time is not
good enough: over Wi-Fi most messages arrive within a few ms, but some are held
back for up to a second, and a scan stamped that late is a scan taken somewhere
else while the robot turns. So the ESP32's clock is mapped onto ROS time
(:class:`ClockSync`: the offset seen on the fastest recent message) and each
message keeps the time it was taken.

A LaserScan's stamp is the start of the revolution and its rays are in the order
they were measured (``time_increment`` apart), so Cartographer can undo the
smear of a scan taken while turning. One node handles every topic given in
``relays`` as ``"src:dst:type"`` strings.

``streams`` (same format) are high-rate sensor streams from another device
(smabo-app's 100 Hz IMU, stamped by the phone with the time it was measured, on
the phone's clock). Each gets a ClockSync of its own, as the phone's clock is
not the ESP32's: the stamps land on ROS time the same way webrtc_camera_node
puts the phone's camera frames there, so visual-inertial odometry sees both on
one clock however far the phone's clock is from the host's. They also get a
deep queue: a plain ``topic_tools relay`` lost about three quarters of
/imu/data with Nav2 running (rosbridge hands messages over in bursts), which
starves visual-inertial odometry; this relay kept all of them.
"""

from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from sensor_msgs.msg import Imu, JointState, LaserScan

# message types with a std_msgs/Header that this relay knows
TYPES = {
    "sensor_msgs/msg/JointState": JointState,
    "sensor_msgs/msg/LaserScan": LaserScan,
    "sensor_msgs/msg/Imu": Imu,
}

STREAM_DEPTH = 200   # 2 s of a 100 Hz IMU: rosbridge delivers in bursts


def parse_relay(spec: str) -> tuple[str, str, str]:
    """``"/esp32/scan:/scan:sensor_msgs/msg/LaserScan"`` -> (src, dst, type)."""
    src, dst, msg_type = spec.split(":", 2)
    if msg_type not in TYPES:
        raise ValueError(f"restamp_relay: unsupported type {msg_type!r} for {src}")
    return src, dst, msg_type


class ClockSync:
    """Maps a device's clock onto the host's, from when its messages arrive.

    ``arrival - sent`` is the clock offset plus the transport delay; its minimum
    over the last ``window`` seconds is the offset plus the shortest delay, and
    ``sent + that`` is when the message was sent, in host time, give or take that
    shortest delay (a few ms). A device that restarts (its clock starts again
    from 0) shows up as a jump of more than ``jump`` seconds: start over.
    """

    def __init__(self, window: float = 30.0, jump: float = 5.0) -> None:
        self.window = window
        self.jump = jump
        self._q: deque[tuple[float, float]] = deque()   # (arrival, offset), offsets increasing

    @property
    def offset(self) -> float | None:
        return self._q[0][1] if self._q else None

    def to_host(self, sent: float, arrival: float) -> float:
        """Host time of device time ``sent`` (of a message that arrived at ``arrival``)."""
        d = arrival - sent
        if self._q and d - self._q[0][1] > self.jump:
            self._q.clear()                       # the device clock was reset
        while self._q and self._q[-1][1] >= d:
            self._q.pop()                         # never the minimum again
        self._q.append((arrival, d))
        while self._q[0][0] < arrival - self.window:
            self._q.popleft()
        return sent + self._q[0][1]


def to_sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class RestampRelay(Node):
    def __init__(self) -> None:
        super().__init__("restamp_relay")
        self.declare_parameter("relays", [""])
        self.declare_parameter("streams", [""])
        specs = [s for s in self.get_parameter("relays").value if s]
        self._sync = ClockSync()   # all relayed topics come from the ESP32 (not _clock: rclpy uses it)
        self._keep = []
        for spec in specs:
            src, dst, msg_type = parse_relay(spec)
            cls = TYPES[msg_type]
            # reliable, like the plain relay: it matches both reliable and
            # best-effort (sensor data) subscribers
            pub = self.create_publisher(cls, dst, 10)
            self._keep.append(self.create_subscription(cls, src, self._forward(pub, self._sync), 10))
            self.get_logger().info(f"restamp {src} -> {dst} ({msg_type})")
        for spec in (s for s in self.get_parameter("streams").value if s):
            src, dst, msg_type = parse_relay(spec)
            cls = TYPES[msg_type]
            pub = self.create_publisher(cls, dst, STREAM_DEPTH)
            sub = self.create_subscription(cls, src, self._forward(pub, ClockSync()), STREAM_DEPTH)
            self._keep.append(sub)
            self.get_logger().info(f"restamp {src} -> {dst} ({msg_type}, own clock)")

    def _forward(self, pub, sync: ClockSync):
        def cb(msg) -> None:
            arrival = self.get_clock().now().nanoseconds * 1e-9
            taken = to_sec(msg.header.stamp)
            # a scan is sent once its revolution is over: sync on that moment
            sent = taken + (msg.scan_time if isinstance(msg, LaserScan) else 0.0)
            t = sync.to_host(sent, arrival) - (sent - taken)
            msg.header.stamp = Time(nanoseconds=int(t * 1e9)).to_msg()
            pub.publish(msg)
        return cb


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RestampRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
