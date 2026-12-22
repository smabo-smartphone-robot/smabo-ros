"""What the connected robot can do, used for smabo's own models.

How fast the robot drives, its size and how far and fast each joint turns are
settings of the robot (smabo-web's Config tab). smabo-app's server tells them on
/mobile_robot_info and /joint_info, so nothing of it has to be written here again:

  nav2_params.yaml   speeds are capped at the robot's, robot_radius covers its size
  URDF, MoveIt       joints get the robot's ranges, speeds are capped at the robot's

The files keep what is tuned (how fast navigation should go, accelerations) and
what is used while no robot has told its limits. Uploaded packages are used as
they are (robot_package checks them instead).

Limits are passed between robot_manager, stack_runner and the launch files as
JSON: {"mobile_robot": {"linear", "angular", "radius"}, "joints": {name: [lower, upper,
speed or null]}}; a part that is not known is left out. The topics carry them as a
RobotLimits message (to_msg_values, from_msg_values).

Pure Python (no ROS), like robot_config.
"""

from __future__ import annotations

import copy
import json
import math
import xml.etree.ElementTree as ET


def _positive(v) -> float | None:
    ok = isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) and v > 0
    return float(v) if ok else None


def limits(robot: dict | None, joints: list | None) -> dict:
    """From /mobile_robot_info and /joint_info (None: not known yet)."""
    out: dict = {}
    b = robot or {}
    found = {"linear": _positive(b.get("max_linear")), "angular": _positive(b.get("max_angular"))}
    sides = [_positive(b.get(k)) for k in ("front", "back", "left", "right")]
    front, back, left, right = sides
    if front and back and left and right:
        # base_link to the farthest corner: it must be clear when the robot turns
        found["radius"] = round(math.hypot(max(front, back), max(left, right)), 3)
    found = {k: v for k, v in found.items() if v is not None}
    if found:
        out["mobile_robot"] = found
    js = {}
    for j in joints or []:
        if not isinstance(j, dict) or not isinstance(j.get("name"), str):
            continue
        lo, hi = j.get("min"), j.get("max")
        if not (isinstance(lo, (int, float)) and isinstance(hi, (int, float))
                and math.isfinite(lo) and math.isfinite(hi)) or lo >= hi:
            continue
        js[j["name"]] = [round(float(lo), 6), round(float(hi), 6), _positive(j.get("max_speed"))]
    if js:
        out["joints"] = js
    return out


def for_stack(lim: dict, stack: str) -> dict:
    """The part a stack uses: nav the mobile robot, plan the joints."""
    key = {"nav": "mobile_robot", "plan": "joints"}[stack]
    return {key: lim[key]} if lim.get(key) else {}


def to_msg_values(lim: dict) -> dict:
    """RobotLimits' fields."""
    robot = lim.get("mobile_robot") or {}
    return {"max_linear": robot.get("linear", 0.0), "max_angular": robot.get("angular", 0.0),
            "radius": robot.get("radius", 0.0),
            "joints": [{"name": n, "min": lo, "max": hi, "max_speed": speed or 0.0}
                       for n, (lo, hi, speed) in (lim.get("joints") or {}).items()]}


def from_msg_values(msg: dict) -> dict:
    """The limits a RobotLimits message tells."""
    robot = {k: msg[f] for k, f in (("linear", "max_linear"), ("angular", "max_angular"), ("radius", "radius"))
             if msg.get(f)}
    joints = {j["name"]: [j["min"], j["max"], j["max_speed"] or None] for j in msg.get("joints") or []}
    return {**({"mobile_robot": robot} if robot else {}), **({"joints": joints} if joints else {})}


def dumps(lim: dict) -> str:
    return json.dumps(lim, sort_keys=True) if lim else ""


def loads(text: str) -> dict:
    try:
        lim = json.loads(text) if text else {}
    except ValueError:
        return {}
    return lim if isinstance(lim, dict) else {}


# a forward speed / a turning speed in nav2_params.yaml (below controller_server,
# behavior_server), and the same as [x, y, theta] in velocity_smoother
_LINEAR = ("max_vel_x", "max_speed_xy")
_ANGULAR = ("max_vel_theta", "rotate_to_heading_angular_vel", "max_rotational_vel",
            "min_speed_theta", "min_rotational_vel")


def fit_nav2(params: dict, lim: dict) -> dict:
    """Nav2's parameters with the robot's speeds and size."""
    robot = lim.get("mobile_robot") or {}
    params = copy.deepcopy(params)
    linear, angular = robot.get("linear", math.inf), robot.get("angular", math.inf)
    radius = robot.get("radius", 0.0)

    def cap(v, top):
        return max(-top, min(top, v)) if abs(v) > top else v

    def walk(d: dict) -> None:
        grown = 0.0
        if "robot_radius" in d and radius > d["robot_radius"]:
            grown = radius - d["robot_radius"]
            d["robot_radius"] = radius
        for k, v in d.items():
            if isinstance(v, dict):
                # a wider robot keeps the same distance from obstacles
                if grown and "inflation_radius" in v:
                    v["inflation_radius"] = round(v["inflation_radius"] + grown, 3)
                walk(v)
            elif k in _LINEAR:
                d[k] = cap(v, linear)
            elif k in _ANGULAR:
                d[k] = cap(v, angular)
            elif k in ("max_velocity", "min_velocity") and isinstance(v, list) and len(v) == 3:
                d[k] = [cap(v[0], linear), v[1], cap(v[2], angular)]

    walk(params)
    return params


def fit_urdf(urdf: str, lim: dict) -> str:
    """The URDF with the robot's range and speed for each joint it has."""
    known = lim.get("joints") or {}
    if not known:
        return urdf
    root = ET.fromstring(urdf)
    for joint in root.findall("joint"):
        limit = joint.find("limit")
        if joint.get("name") not in known or limit is None:
            continue
        lo, hi, speed = known[joint.get("name")]
        limit.set("lower", repr(lo))
        limit.set("upper", repr(hi))
        if speed is not None:
            limit.set("velocity", repr(min(speed, float(limit.get("velocity", "inf")))))
    return ET.tostring(root, encoding="unicode")


def fit_joint_limits(doc: dict, lim: dict) -> dict:
    """MoveIt's joint_limits.yaml with speeds no higher than the robot's."""
    doc = copy.deepcopy(doc)
    for name, entry in (doc.get("joint_limits") or {}).items():
        speed = ((lim.get("joints") or {}).get(name) or [None] * 3)[2]
        if speed is not None and entry.get("has_velocity_limits"):
            entry["max_velocity"] = min(entry["max_velocity"], speed)
    return doc


def changed(used: dict | None, now: dict, stack: str) -> list[str]:
    """Warning that ``stack`` runs with other limits (``used``) than the robot's now."""
    now = for_stack(now, stack)
    if used is None or not now or used == now:
        return []
    return ["the robot's limits changed after this was started: stop and start it to use them"]
