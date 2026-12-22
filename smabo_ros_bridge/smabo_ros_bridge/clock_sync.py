"""Devices' stamps onto the host's clock: pure logic, no ROS (tested without ROS).

smabo-mcu stamps its messages with ``ticks_ms`` (milliseconds since boot): it
has no clock in common with the ROS host. Passed through, the ROS graph sees
data from "1970 + uptime": MoveIt rejects every execution ("couldn't receive
full current joint state within 1s") and AMCL / slam_toolbox drop the scans.

Stamping with the arrival time is not good enough: over Wi-Fi most messages
arrive within a few ms, but some are held back for up to a second, and a scan
stamped that late is a scan taken somewhere else while the robot turns. So the
device's clock is mapped onto the host's (:class:`ClockSync`: the offset seen on
the fastest recent message) and each message keeps the time it was taken.

A LaserScan's stamp is the start of the revolution and its rays are in the order
they were measured (``time_increment`` apart), so Cartographer can undo the
smear of a scan taken while turning.

The phone's 100 Hz IMU is stamped on the phone's clock, which is not the
smabo-mcu's: it gets a ClockSync of its own, and lands on ROS time the same way
webrtc_camera_node puts the phone's camera frames there, so visual-inertial
odometry sees both on one clock.
"""

from collections import deque

# server topic -> whose clock its header stamp is on
RESTAMP = {"/joint_states": "mcu", "/scan": "mcu", "/imu/data": "app"}
# high-rate streams get a deep queue: the server hands messages over in bursts
DEPTH = {"/imu/data": 200}   # 2 s of a 100 Hz IMU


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


def restamp(msg: dict, sync: ClockSync, arrival: float) -> dict:
    """[msg] (rosbridge JSON with a ``header``) with its stamp moved onto the host's clock."""
    header = msg.get("header")
    if not isinstance(header, dict):
        return msg
    stamp = header.get("stamp")
    if not isinstance(stamp, dict):
        return msg
    taken = float(stamp.get("sec", 0)) + float(stamp.get("nanosec", 0)) * 1e-9
    # a scan is sent once its revolution is over: sync on that moment
    scan_time = msg.get("scan_time")
    sent = taken + (float(scan_time) if isinstance(scan_time, (int, float)) else 0.0)
    t = sync.to_host(sent, arrival) - (sent - taken)
    sec = int(t // 1)
    nanosec = min(int(round((t - sec) * 1e9)), 999_999_999)
    return {**msg, "header": {**header, "stamp": {"sec": sec, "nanosec": nanosec}}}
