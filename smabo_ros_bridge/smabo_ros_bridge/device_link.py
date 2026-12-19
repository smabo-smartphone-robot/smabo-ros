"""A base or an arm with its own ROS 2 driver, as a device of smabo-app's server:
pure logic, no ROS (tested without ROS).

The server takes any program as the device that moves the robot (smabo-protocol's
README: it tells /base, /odom, /joints and /joint_states, and takes /cmd_vel and
/servo/command). hub_bridge does that for a ROS 2 driver, in a second connection
beside its own, so smabo-web, the LLM's tools and the phone's tracking move the robot
as they move an ESP32's, under the same rules (who drives, stops, limits).

  /cmd_vel        -> a Twist on /robot/cmd_vel, within the base's limits; zero when the
                     commands stop coming (BaseLink)
  /servo/command  -> goals for the controllers' actions, at a limited speed (ArmLink)
"""

from __future__ import annotations

import json

from .protocol_gen import PROTOCOL_VERSION, SOURCE_PREFIXES

PREFIX = SOURCE_PREFIXES["esp32"]   # the devices' side of the server
CMD_TIMEOUT_S = 0.5                 # as the ESP32's dc.cmd_timeout
GOAL_EVERY_S = 0.1                  # a slider sends faster than a controller needs goals
MAX_RAD_S = 1.0472                  # 60 deg/s, what the LLM's tool steps at
MAX_M_S = 0.05
MIN_GOAL_S = 0.15


def clamp(v: float, limit: float | None) -> float:
    return v if limit is None else max(-limit, min(limit, v))


def frame(topic: str, msg: dict) -> dict:
    return {"op": "publish", "topic": f"{PREFIX}{topic}", "msg": msg}


def first_frames(driver: dict, client: str, version: str, program: str) -> list[dict]:
    """What the link says right after connecting. ``program`` is the one in the
    bridge's own /hello: the server then does not send it its own data back."""
    return [{"op": "advertise", "topic": f"{PREFIX}/hello", "type": "std_msgs/msg/String"},
            _say("/hello", {"protocol": PROTOCOL_VERSION, "client": client, "version": version,
                            "program": program}),
            *robot_frames(driver)]


def _say(topic: str, data: dict) -> dict:
    return frame(topic, {"data": json.dumps(data)})


def robot_frames(driver: dict) -> list[dict]:
    """What can be moved: /base and /joints."""
    out = []
    if driver.get("base"):
        out.append(_say("/base", driver["base"]))
    if driver.get("joints"):
        out.append(_say("/joints", {"on": True, "joints": driver["joints"],
                                 **({"arms": driver["arms"]} if driver.get("arms") else {})}))
    return out


def only_adds(old: dict | None, new: dict | None) -> bool:
    """``new`` has all ``old`` has: it can be told without joining again (which would end
    what moves now). To take a part back, the link leaves and joins again."""
    if old is None or new is None:
        return False
    had, has = ({j["name"] for j in d["joints"]} for d in (old, new))
    return (old["base"] is None or new["base"] is not None) and had <= has


def ready(driver: dict, base_listens: bool, measured: bool, served: set[str]) -> dict | None:
    """The part of ``driver`` (/robot/driver) whose driver is there now; None: nothing."""
    base = {**driver["base"], "on": True, "measured": measured} if driver.get("base") and base_listens else None
    controllers = [c for c in driver.get("controllers") or [] if c["action"] in served]
    names = {j for c in controllers for j in c["joints"]}
    joints = [j for j in driver.get("joints") or [] if j["name"] in names]
    if base is None and not joints:
        return None
    arms = [a for a in driver.get("arms") or []
            if {s["joint"] for s in a["steps"] if "joint" in s} <= names]
    return {"base": base, "joints": joints, "controllers": controllers, "arms": arms}


class BaseLink:
    """What goes out on /robot/cmd_vel."""

    def __init__(self, base: dict) -> None:
        self._linear, self._angular = base.get("max_linear"), base.get("max_angular")
        self._last: float | None = None   # when the robot was last told to move

    def command(self, msg: dict, now: float) -> tuple[float, float]:
        num = lambda part, axis: float((msg.get(part) or {}).get(axis) or 0.0)  # noqa: E731
        v, w = clamp(num("linear", "x"), self._linear), clamp(num("angular", "z"), self._angular)
        self._last = now if v or w else None
        return v, w

    def overdue(self, now: float) -> bool:
        """True (once) when a moving robot has heard nothing for too long: send a zero."""
        if self._last is None or now - self._last < CMD_TIMEOUT_S:
            return False
        self._last = None
        return True

    def lost(self) -> bool:
        """The server is gone. True when the robot was moving: send a zero."""
        moving, self._last = self._last is not None, None
        return moving


class ArmLink:
    """/servo/command → one goal per controller: {"action", "type", "joints", "positions", "seconds"}.

    Starts from where the arm is and takes as long as the slowest joint needs at its
    limited speed, whatever time the command gives (a slider gives none). A goal names all
    the controller's joints: those not commanded keep their last target while it is being
    reached, else stay where they are."""

    def __init__(self, driver: dict) -> None:
        self._joints = {j["name"]: j for j in driver["joints"]}
        self._controllers = driver["controllers"]
        self._at: dict[str, float] = {}
        self._want: dict[str, float] = {}
        self._given: dict[str, float] = {}             # seconds the command asked for
        self._going: dict[str, tuple[float, dict]] = {}  # action -> (until, targets)
        self._sent: dict[str, float] = {}

    def joint_states(self, names: list[str], positions: list[float]) -> dict | None:
        """The arm's own joints of a /joint_states message, or None."""
        mine = {n: float(p) for n, p in zip(names, positions) if n in self._joints}
        self._at.update(mine)
        return {"name": list(mine), "position": list(mine.values())} if mine else None

    def command(self, msg: dict) -> None:
        points = msg.get("points") or []
        if not points:
            return
        last = points[-1]
        t = last.get("time_from_start") or {}
        seconds = float(t.get("sec") or 0) + float(t.get("nanosec") or 0) * 1e-9
        for name, pos in zip(msg.get("joint_names") or [], last.get("positions") or []):
            j = self._joints.get(name)
            if j is None or not isinstance(pos, (int, float)):
                continue
            self._want[name] = max(j["min"], min(j["max"], float(pos)))
            self._given[name] = seconds

    def speed(self, name: str) -> float:
        j = self._joints[name]
        top = MAX_M_S if j["type"] == "prismatic" else MAX_RAD_S
        return min(top, j["max_speed"]) if j.get("max_speed") else top

    def due(self, now: float) -> list[dict]:
        """The goals to send now."""
        out = []
        for c in self._controllers:
            action, names = c["action"], c["joints"]
            new = {n: self._want[n] for n in names if n in self._want}
            if not new or now - self._sent.get(action, -1e9) < GOAL_EVERY_S:
                continue
            if any(n not in self._at for n in names):
                continue   # not known where the arm is: nothing moves
            until, targets = self._going.get(action, (0.0, {}))
            target = {n: self._at[n] for n in names}
            if now < until:
                target.update(targets)
            target.update(new)
            seconds = max([MIN_GOAL_S, *(self._given[n] for n in new),
                           *(abs(target[n] - self._at[n]) / self.speed(n) for n in names)])
            for n in new:
                del self._want[n]
            self._going[action] = (now + seconds, target)
            self._sent[action] = now
            out.append({"action": action, "type": c["type"], "joints": list(names),
                        "positions": [target[n] for n in names], "seconds": seconds})
        return out

    def lost(self) -> None:
        self._want.clear()
        self._going.clear()
