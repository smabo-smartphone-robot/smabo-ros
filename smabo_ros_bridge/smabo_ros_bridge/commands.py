"""Commands with a result, and the devices' settings: pure logic, no ROS (tested without ROS).

Commands (protocol.json ``commands``): the bridge sends a goal to the hub as
``/ext/speech/say`` with ``{"id", <args>}`` (JSON in a std_msgs/String),
and the phone answers on ``/speech/say/result`` with the same id:
``{"id", "status", "reason"?}``. The statuses follow ROS 2 actions
(accepted, then succeeded / aborted / rejected). hub_bridge_node wraps each
command as a ROS 2 action server; this module numbers the goals, matches the
results and waits for them.

Settings: the hub relays ``/devices/{esp32|app}/<path>`` to that device's REST
API (smabo-app's gateway.dart; smabo-web uses the same route). hub_bridge_node
wraps them as ROS 2 services; :func:`device_url` builds the address.
"""

import itertools
import json
import threading
import time
from urllib.parse import urlsplit, urlunsplit

from .protocol_gen import COMMANDS, EXTENSION_PREFIX

ACCEPTED = "accepted"
SUCCEEDED = "succeeded"
ABORTED = "aborted"
REJECTED = "rejected"
FINAL = frozenset({SUCCEEDED, ABORTED, REJECTED})

# How long a goal may wait for its result before it counts as aborted.
TIMEOUT_S = {"say": 120.0, "expression": 5.0}
DEFAULT_TIMEOUT_S = 30.0


def result_topics() -> dict[str, str]:
    """result topic -> command name."""
    return {c["result"]: name for name, c in COMMANDS.items()}


def parse_result(msg: dict) -> tuple[str, str, str] | None:
    """A result message -> (id, status, reason); None if it is not one."""
    try:
        body = json.loads(msg.get("data", ""))
    except (TypeError, ValueError):
        return None
    if not isinstance(body, dict):
        return None
    gid, status = body.get("id"), body.get("status")
    if not isinstance(gid, str) or status not in FINAL | {ACCEPTED}:
        return None
    reason = body.get("reason")
    return gid, status, reason if isinstance(reason, str) else ""


class _Slot:
    def __init__(self) -> None:
        self.final = threading.Event()
        self.accepted = threading.Event()
        self.status = ""
        self.reason = ""


class Commands:
    """Numbers goals and hands each result to the goal waiting for it.

    Thread-safe: results arrive on the WebSocket thread, goals wait on ROS
    executor threads.
    """

    def __init__(self, prefix: str = "ros") -> None:
        self._ids = itertools.count(1)
        self._prefix = f"{prefix}-{int(time.time())}"
        self._slots: dict[str, _Slot] = {}
        self._lock = threading.Lock()
        self._results = result_topics()

    def goal(self, name: str, args: dict) -> tuple[str, dict]:
        """A new goal for command [name] -> (id, publish frame for the hub)."""
        cmd = COMMANDS[name]
        gid = f"{self._prefix}-{next(self._ids)}"
        with self._lock:
            self._slots[gid] = _Slot()
        body = {"id": gid, **{a: args.get(a, "") for a in cmd["args"]}}
        frame = {"op": "publish", "topic": f"{EXTENSION_PREFIX}{cmd['goal']}",
                 "msg": {"data": json.dumps(body, ensure_ascii=False)}}
        return gid, frame

    def is_result(self, topic: str) -> bool:
        return topic in self._results

    def on_result(self, msg: dict) -> bool:
        """A result from the hub; True if a goal of ours was waiting for it."""
        parsed = parse_result(msg)
        if parsed is None:
            return False
        gid, status, reason = parsed
        with self._lock:
            slot = self._slots.get(gid)
        if slot is None:
            return False                    # someone else's goal (e.g. smabo-web's)
        if status == ACCEPTED:
            slot.accepted.set()
        else:
            slot.status, slot.reason = status, reason
            slot.accepted.set()
            slot.final.set()
        return True

    def wait(self, gid: str, timeout: float, on_accepted=None,
             cancelled=lambda: False, poll_s: float = 0.05) -> tuple[str, str]:
        """Block until goal [gid] ends -> (status, reason).

        ``on_accepted`` is called once when the phone starts on it. With no
        result within ``timeout`` (or when ``cancelled()`` turns true) the goal
        counts as aborted ("timeout" / "cancelled"); a late result is ignored.
        """
        with self._lock:
            slot = self._slots[gid]
        deadline = time.monotonic() + timeout
        told = False
        try:
            while True:
                if not told and slot.accepted.is_set():
                    told = True
                    if on_accepted is not None:
                        on_accepted()
                if slot.final.wait(poll_s):
                    if not told and on_accepted is not None:
                        on_accepted()
                    return slot.status, slot.reason
                if cancelled():
                    return ABORTED, "cancelled"
                if time.monotonic() >= deadline:
                    return ABORTED, "timeout"
        finally:
            with self._lock:
                self._slots.pop(gid, None)

    def drop(self, gid: str) -> None:
        with self._lock:
            self._slots.pop(gid, None)


def timeout_for(name: str) -> float:
    return TIMEOUT_S.get(name, DEFAULT_TIMEOUT_S)


# ── settings (REST through the hub) ────────────────────────────────────────
DEVICES = ("esp32", "app")


def device_url(hub_url: str, device: str, path: str) -> str:
    """ws://<hub>:9090/ -> http://<hub>:9090/devices/<device>/<path>."""
    if device not in DEVICES:
        raise ValueError(f"unknown device {device!r}")
    u = urlsplit(hub_url)
    scheme = {"ws": "http", "wss": "https"}.get(u.scheme, u.scheme or "http")
    return urlunsplit((scheme, u.netloc, f"/devices/{device}/{path.lstrip('/')}", "", ""))


def check_json_object(text: str) -> dict:
    """The JSON object in [text] (a settings patch); ValueError if it is not one."""
    value = json.loads(text) if text.strip() else {}
    if not isinstance(value, dict):
        raise ValueError("expected a JSON object")
    return value


class ToolLists:
    """The LLM tools registered from several ROS topics, sent to the hub as one list.

    A list may come with an id ({"id", "tools": [...]}); the hub's /tools/status for the
    list it went out in carries it."""

    def __init__(self) -> None:
        self._lists: dict[str, list] = {}
        self._asked = ("", "")   # (source, id) of a list that came with one and has not been sent

    def put(self, source: str, data: str) -> bool:
        """``source``'s list replaces what it sent before; False when it is not a list."""
        try:
            tools = json.loads(data)
        except ValueError:
            return False
        gid = ""
        if isinstance(tools, dict):
            gid, tools = tools.get("id"), tools.get("tools")
        if not isinstance(tools, list):
            return False
        self._lists[source] = tools
        if isinstance(gid, str) and gid:
            self._asked = (source, gid)
        elif self._asked[0] == source:
            self._asked = ("", "")          # this list took the place of the one that asked
        return True

    @property
    def any(self) -> bool:
        return any(self._lists.values())

    def merged(self) -> str:
        """/tools' data for the hub: the list, with the id waiting for an answer if any."""
        tools = [t for ts in self._lists.values() for t in ts]
        return json.dumps({"id": self._asked[1], "tools": tools} if self._asked[1] else tools, ensure_ascii=False)

    def sent(self) -> None:
        """What merged() gave went out: its id is not sent again."""
        self._asked = ("", "")
