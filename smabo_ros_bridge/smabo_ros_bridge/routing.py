"""What the bridge sends where: pure logic, no ROS (tested without ROS).

The server in the phone (smabo-app, packages/smabo_hub) speaks a rosbridge v2
JSON subset. The bridge connects to it as a program outside the phone (role
``ext``): its own topics carry the ``/ext`` prefix, and the server sends it the
robot's topics under their canonical names.

Into ROS, each topic goes out under its canonical name (``/scan``,
``/imu/data`` ...); the ESP32's and the phone's stamps are moved onto the
host's clock on the way (clock_sync.py).

Commands smabo-web and smabo-app send (``/cmd_vel`` from a browser,
``/speech/say`` ...) arrive as copies under ``/observed/web/...`` and
``/observed/app/...`` and go into ROS under those names, only to be seen:
never under the canonical names the robot obeys.

Out of ROS, the canonical topics the robot obeys (``/cmd_vel`` from Nav2,
``/joint_trajectory`` from MoveIt, ``/webrtc/answer`` from webrtc_camera_node ...)
go to the hub as ``/ext/<topic>``.
"""

import json
import math
import time

from .protocol_gen import (
    EXTENSION_OBSERVE,
    EXTENSION_PREFIX,
    EXTENSION_PUBLISH,
    EXTENSION_SUBSCRIBE,
    OBSERVED_PREFIX,
    PROTOCOL_VERSION,
    PUBLISH,
    SOURCE_PREFIXES,
)

CLIENT = "smabo-ros-bridge"
VERSION = "0.3.0"  # keep in step with setup.py / package.xml

# Made by the server itself, not by a device. /server/info is only logged.
HUB_ONLY = frozenset({"/server/info"})

# Made by the server and put into ROS under another name. /odom: smabo-app's
# odometry; odom_node re-stamps it in ROS time as /odom and publishes the
# odom -> base_link tf (or, with odom_source:=ros, integrates /wheel_vels itself).
SERVER_TOPICS = {"/odom": "/server/odom"}

# Sent once and on change: kept in ROS for nodes that start later (latched).
LATCHED = frozenset({"/joint_info", "/mobile_robot_info"})

# How long a message put into ROS counts as ours when it comes back.
ECHO_S = 2.0


def inbound_table() -> dict[str, tuple[str, str]]:
    """canonical topic from the hub -> (ROS topic, message type)."""
    out = {}
    for topic, msg_type in EXTENSION_SUBSCRIBE.items():
        if topic in HUB_ONLY:
            continue
        out[topic] = (SERVER_TOPICS.get(topic, topic), msg_type)
    out.update(observed_table())
    return out


def observed_table() -> dict[str, tuple[str, str]]:
    """Copies of web's and app's commands: hub topic -> (ROS topic, type), the same name."""
    out = {}
    for topic, msg_type in EXTENSION_OBSERVE.items():
        for client in ("web", "app"):
            if topic in PUBLISH.get(client, {}):
                name = f"{OBSERVED_PREFIX}{SOURCE_PREFIXES[client]}{topic}"
                out[name] = (name, msg_type)
    return out


def outbound_table() -> dict[str, str]:
    """canonical ROS topic -> message type, sent to the hub as /ext<topic>."""
    return {t: ty for t, ty in EXTENSION_PUBLISH.items() if t != "/hello"}


def first_frames(program: str = "") -> list[dict]:
    """What the bridge sends right after connecting.

    The /ext advertise tells the hub this is the extension, and /hello reports
    the protocol number. ``program``: the same as in the device link's (device_link.py).
    """
    frames = []
    frames.append({"op": "advertise", "topic": f"{EXTENSION_PREFIX}/hello", "type": EXTENSION_PUBLISH["/hello"]})
    for topic, msg_type in outbound_table().items():
        frames.append({"op": "advertise", "topic": f"{EXTENSION_PREFIX}{topic}", "type": msg_type})
    frames.append(publish_frame("/hello", {"protocol": PROTOCOL_VERSION, "client": CLIENT, "version": VERSION,
                                           "program": program}))
    return frames


def publish_frame(topic: str, msg: dict) -> dict:
    return {"op": "publish", "topic": f"{EXTENSION_PREFIX}{topic}", "msg": msg}


def parse(text: str) -> tuple[str, dict] | None:
    """A publish frame from the hub -> (canonical topic, msg); else None."""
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
    to the server, and smabo-web would show it twice.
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
    """Topics the bridge both puts into ROS and sends back to the server."""
    return set(inbound_table()) & set(outbound_table())
