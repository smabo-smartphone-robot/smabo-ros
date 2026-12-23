"""What the bridge sends where: pure logic, no ROS (tested without ROS).

The server in the phone (smabo-app, packages/smabo_server) speaks a rosbridge v2
JSON subset. The bridge is one of the programs connected to it; topics have the
same names both ways.

Into ROS, each topic goes out under its canonical name (``/scan``,
``/imu/data`` ...); smabo-mcu's and the phone's stamps are moved onto the
host's clock on the way (clock_sync.py).

The commands the robot and the phone were given (``/cmd_vel``,
``/speech/say`` ..., whoever sent them; never the bridge's own, which the
server does not send back) go into ROS under ``/observed/...``
(``/observed/cmd_vel``), only to be seen: never under the canonical names the
robot obeys, so a ROS node does not obey them a second time.

Out of ROS, the canonical topics the robot obeys (``/cmd_vel`` from Nav2,
``/joint_trajectory`` from MoveIt, ``/webrtc/answer`` from webrtc_camera_node ...)
go to the server under the same names.
"""

import json
import math
import time
from urllib.parse import urlsplit, urlunsplit

from .protocol_gen import PROTOCOL_VERSION
from .protocol_gen import PUBLISH as _PUBLISH
from .protocol_gen import SUBSCRIBE as _SUBSCRIBE

PUBLISH, SUBSCRIBE = _PUBLISH["ros"], _SUBSCRIBE["ros"]

CLIENT = "smabo-ros-bridge"
VERSION = "0.4.0"  # keep in step with setup.py / package.xml

# Made by the server itself, not by a device. /server/info is only logged.
SERVER_ONLY = frozenset({"/server/info"})

# Made by the server and put into ROS under another name. /odom: smabo-app's
# odometry; odom_node re-stamps it in ROS time as /odom and publishes the
# odom -> base_link tf (or, with odom_source:=ros, integrates the wheels' /joint_states itself).
SERVER_TOPICS = {"/odom": "/server/odom"}

# Commands to the robot and the phone, read from the server: into ROS under
# OBSERVED_PREFIX + the topic, to be seen only.
READ_COMMANDS = frozenset({"/cmd_vel", "/joint_trajectory", "/joint_command", "/speech/say",
                           "/robot_face/expression", "/robot_face/look_at"})
OBSERVED_PREFIX = "/observed"

# Sent once and on change: kept in ROS for nodes that start later (latched).
LATCHED = frozenset({"/joint_info", "/mobile_robot_info", "/sensor_info"})

# How long a message put into ROS counts as ours when it comes back.
ECHO_S = 2.0


def inbound_table() -> dict[str, tuple[str, str]]:
    """canonical topic from the server -> (ROS topic, message type)."""
    out = {}
    for topic, msg_type in SUBSCRIBE.items():
        if topic in SERVER_ONLY:
            continue
        if topic in READ_COMMANDS:
            out[topic] = (OBSERVED_PREFIX + topic, msg_type)
        else:
            out[topic] = (SERVER_TOPICS.get(topic, topic), msg_type)
    return out


def outbound_table() -> dict[str, str]:
    """ROS topic -> message type, sent to the server under the same name."""
    return {t: ty for t, ty in PUBLISH.items() if t != "/hello"}


def first_frames() -> list[dict]:
    """What the bridge sends right after connecting.

    The subscribes ask for what the bridge reads (the server sends nothing
    else), the advertises say what it sends, and /hello gives its name and the
    protocol number.
    """
    frames = [{"op": "subscribe", "topic": t, "type": ty} for t, ty in SUBSCRIBE.items()]
    frames.append({"op": "advertise", "topic": "/hello", "type": PUBLISH["/hello"]})
    for topic, msg_type in outbound_table().items():
        frames.append({"op": "advertise", "topic": topic, "type": msg_type})
    frames.append(publish_frame("/hello", {"protocol": PROTOCOL_VERSION, "client": CLIENT, "version": VERSION}))
    return frames


def publish_frame(topic: str, msg: dict) -> dict:
    return {"op": "publish", "topic": topic, "msg": msg}


def server_url(url: str) -> str:
    """The address given (with or without ``ws://``) as the server's WebSocket."""
    u = urlsplit(url if "://" in url else f"ws://{url}")
    return urlunsplit((u.scheme, u.netloc, "", "", ""))


def parse(text: str) -> tuple[str, dict] | None:
    """A publish frame from the server -> (canonical topic, msg); else None."""
    try:
        frame = json.loads(text)
    except ValueError:
        return None
    if not isinstance(frame, dict) or frame.get("op") != "publish":
        return None
    topic, msg = frame.get("topic"), frame.get("msg")
    if not isinstance(topic, str) or not isinstance(msg, dict):
        return None
    return topic, msg


def no_return_as_inf(topic: str, msg: dict) -> dict:
    """null distances (JSON has no infinity) as +Inf: nothing within reach (REP 117)."""
    if topic == "/scan" and isinstance(msg.get("ranges"), list):
        return {**msg, "ranges": [math.inf if r is None else r for r in msg["ranges"]]}
    if topic == "/range" and "range" in msg and msg["range"] is None:
        return {**msg, "range": math.inf}
    return msg


class EchoGuard:
    """Keeps a topic that goes both ways from coming straight back.

    /speech_to_text goes both ways: the phone's text comes into ROS, and a
    ROS node may publish its own text there for smabo-web. Without this, the
    bridge would hear the phone's text it just put into ROS and send it back
    to the server, and smabo-web would show it twice. /emergency_stop too:
    a ROS node may stop the robot, and sees who else did.
    """

    def __init__(self, both_ways: set[str], clock=time.monotonic) -> None:
        self._both = both_ways
        self._clock = clock
        self._seen: dict[str, list[tuple[float, str]]] = {}

    def tracks(self, topic: str) -> bool:
        return topic in self._both

    def came_in(self, topic: str, msg: dict) -> None:
        if topic in self._both:
            now = self._clock()
            seen = [(t, m) for t, m in self._seen.get(topic, []) if now - t < ECHO_S]
            seen.append((now, json.dumps(msg, sort_keys=True)))
            self._seen[topic] = seen

    def is_echo(self, topic: str, msg: dict) -> bool:
        """True (once) for a message that just came in on [topic]."""
        seen = self._seen.get(topic)
        if not seen:
            return False
        now, key = self._clock(), json.dumps(msg, sort_keys=True)
        for i, (t, m) in enumerate(seen):
            if m == key and now - t < ECHO_S:
                del seen[i]
                return True
        return False


def both_ways() -> set[str]:
    """Topics the bridge both puts into ROS and sends back to the server, under the same name."""
    out = outbound_table()
    return {t for t, (ros, _) in inbound_table().items() if ros == t and t in out}
