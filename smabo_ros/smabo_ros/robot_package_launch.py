"""From a saved robot package (robot_package.py) to what a stack starts with: the URDF,
MoveIt's and Nav2's parameters, the controllers, the arm's shape and the speeds."""

from __future__ import annotations

from typing import Any

import math
import os
import xml.etree.ElementTree as ET
import yaml

from .robot_package_check import (
    PackageError,
    controllers_of,
    movable,
    run_xacro,
    srdf_info,
    urdf_info,
    yaml_params,
)


def path_of(pkg: dict, role: str) -> str | None:
    rel = pkg["files"].get(role)
    return os.path.join(pkg["dir"], *rel.split("/")) if rel else None


def need_path(pkg: dict, role: str) -> str:
    """path_of for a file the package must have (the check made sure it is there)."""
    path = path_of(pkg, role)
    if path is None:
        raise PackageError(f"the package has no {role} file")
    return path


def build_urdf(pkg: dict, name: str, for_moveit: bool = False) -> str:
    """The package's URDF with its meshes pointing where they are kept: smabo-robot://
    (the screen gets them from robot_model_server) or file:// (MoveIt reads them)."""
    path = need_path(pkg, "urdf")
    if path.lower().endswith(".xacro"):
        text = run_xacro(path)
    else:
        with open(path, encoding="utf-8") as f:
            text = f.read()
    root = ET.fromstring(text)
    for m in root.iter("mesh"):
        rel = pkg["meshes"].get(m.get("filename", ""))
        if rel:
            m.set("filename", "file://" + os.path.join(pkg["dir"], *rel.split("/")) if for_moveit
                  else f"smabo-robot://{name}/{rel}")
    return ET.tostring(root, encoding="unicode")


def _load(path: str):
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def controllers(pkg: dict) -> list[dict]:
    return controllers_of(_load(need_path(pkg, "controllers")))


# servers nav2_bringup starts that a package's nav2_params.yaml may leave out
NAV2_EXTRA = ("collision_monitor", "docking_server", "route_server")


def with_nav2_extra(params: dict, smabo: dict) -> dict:
    """A package's Nav2 parameters, with smabo's for the servers it does not set, and
    without a map of its own: it would win over the one chosen on the screen."""
    out = {**{k: smabo[k] for k in NAV2_EXTRA if k in smabo}, **params}
    own = (out.get("map_server") or {}).get("ros__parameters") or {}
    if "yaml_filename" in own:
        out["map_server"] = {"ros__parameters": {k: v for k, v in own.items() if k != "yaml_filename"}}
    return out


def default_ompl(smabo_ompl: dict) -> dict:
    """smabo's OMPL settings without its own groups' entries."""
    return {k: v for k, v in smabo_ompl.items()
            if not (isinstance(v, dict) and "planner_configs" in v and k != "planner_configs")}


def _read_srdf(pkg: dict) -> str:
    with open(need_path(pkg, "srdf"), encoding="utf-8") as f:
        return f.read()


def moveit_params(pkg: dict, name: str, smabo_ompl: dict) -> dict:
    """move_group's parameters for a plan package (the same keys MoveItConfigsBuilder makes)."""
    srdf = _read_srdf(pkg)
    # the package's file over smabo's: one made by MoveIt's Setup Assistant may hold only the planners
    ompl = {**default_ompl(smabo_ompl), **((_load(need_path(pkg, "ompl")) or {}) if pkg["files"].get("ompl") else {})}
    limits = _load(need_path(pkg, "joint_limits")) or {}
    ctrl = _load(need_path(pkg, "controllers")) or {}
    params = {
        "robot_description": build_urdf(pkg, name, for_moveit=True),
        "robot_description_semantic": srdf,
        "robot_description_kinematics": _load(need_path(pkg, "kinematics")) or {},
        "robot_description_planning": limits,
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "ompl": ompl,
        "moveit_manage_controllers": True,
        "moveit_controller_manager": ctrl.get(
            "moveit_controller_manager",
            "moveit_simple_controller_manager/MoveItSimpleControllerManager"),
        "moveit_simple_controller_manager": ctrl.get("moveit_simple_controller_manager", ctrl),
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
        # core's robot_state_publisher has the screen's copy (smabo-robot:// meshes)
        "publish_robot_description": False,
        "publish_robot_description_semantic": True,
    }
    return params


def action_names(pkg: dict) -> list[str]:
    """The actions MoveIt sends the plan package's trajectories to, one per controller."""
    return [f"{c['name']}/{c['action_ns']}" for c in controllers(pkg)]


def check_joints(joints: dict[str, tuple[float | None, float | None]], listed: list[dict]) -> list[str]:
    """Warnings for the joints MoveIt moves against the robot's joints (/joint_info from
    smabo-app; both in rad, or m for a joint that slides)."""
    robot = {j.get("name"): j for j in listed if isinstance(j, dict)}
    out = []
    for name, (lo, hi) in joints.items():
        j = robot.get(name)
        if j is None:
            out.append(f"the robot has no joint {name} (smabo-mcu's servos: add it to servos.joints"
                       " in its settings)")
            continue
        try:
            jlo, jhi = float(j["min"]), float(j["max"])
        except (KeyError, TypeError, ValueError):
            continue
        if lo is None or hi is None:
            continue
        scale, unit = (1000, " mm") if j.get("type") == "prismatic" else (180 / math.pi, "°")
        want, have = (round(lo * scale), round(hi * scale)), (round(jlo * scale), round(jhi * scale))
        if abs(want[0] - have[0]) > 1 or abs(want[1] - have[1]) > 1:
            out.append(f"{name}: the URDF's range {want[0]}..{want[1]}{unit} is not the robot's"
                       f" {have[0]}..{have[1]}{unit}")
    return out


def plan_joint_ranges(pkg: dict, name: str) -> dict:
    """{joint: (lower, upper)} of the joints the controllers move."""
    info = urdf_info(build_urdf(pkg, name))
    out = {}
    for c in controllers(pkg):
        for j in c["joints"]:
            d = info["joints"].get(j) or {}
            out[j] = (d.get("lower"), d.get("upper"))
    return out


def arm_shapes(urdf: str, srdf: str) -> list[dict]:
    """The `arms` of /joint_info (fields of Arm messages): per end effector of the SRDF, the joints from the URDF's
    root to the tip and the gripper's open and closed positions (from its group states,
    whose names say open / close). What cannot be told is left out."""
    robot, sem = ET.fromstring(urdf), ET.fromstring(srdf)
    by_child = {child.get("link"): j for j in robot.findall("joint")
                if (child := j.find("child")) is not None and j.find("parent") is not None}
    moves = set(movable(urdf_info(urdf)))
    groups = srdf_info(srdf)["groups"]

    def nums(el, key: str, default: str) -> list[float]:
        return [float(v) for v in ((el.get(key) if el is not None else None) or default).split()]

    out = []
    for e in sem.findall("end_effector"):
        chains = (groups.get(e.get("parent_group")) or {}).get("chains") or []
        link = chains[0][1] if chains else e.get("parent_link")
        steps: list[dict] = []
        while link in by_child and len(steps) < 100:
            j = by_child[link]
            o = j.find("origin")
            step: dict[str, Any] = {"xyz": nums(o, "xyz", "0 0 0"), "rpy": nums(o, "rpy", "0 0 0")}
            if j.get("name") in moves:
                step |= {"joint": j.get("name"), "axis": nums(j.find("axis"), "xyz", "1 0 0")}
            steps.insert(0, step)
            parent = j.find("parent")
            link = parent.get("link") if parent is not None else None
        if not any("joint" in s for s in steps):
            continue
        arm: dict[str, Any] = {"name": e.get("parent_group") or e.get("name"), "steps": steps}
        at: dict[str, dict[Any, float]] = {}
        for st in sem.findall("group_state"):
            kind = next((k for k in ("open", "clos") if k in st.get("name", "").lower()), None)
            if st.get("group") == e.get("group") and kind:
                at.setdefault(kind, {x.get("name"): float(str(x.get("value")).split()[0]) for x in st.findall("joint")})
        # one joint opens it; the others follow it (mimic) or there is no telling
        both = [n for n in at.get("open", {}) if n in at.get("clos", {}) and n in moves]
        if len(both) == 1:
            arm |= {"gripper_joint": both[0], "gripper_open": at["open"][both[0]],
                    "gripper_closed": at["clos"][both[0]]}
        out.append(arm)
    return out


def driver_arm(pkg: dict, name: str) -> dict:
    """What smabo-app's server is told of an arm with its own driver: its joints as in
    /joint_info, and the actions that move them."""
    urdf = build_urdf(pkg, name)
    info = urdf_info(urdf)
    joints, ctrls = [], []
    for c in controllers(pkg):
        ctrls.append({"action": f"{c['name']}/{c['action_ns']}", "type": c["type"], "joints": c["joints"]})
        for n in c["joints"]:
            d = info["joints"].get(n) or {}
            lo, hi = d.get("lower"), d.get("upper")
            if d.get("type") == "continuous" or lo is None or hi is None:
                lo, hi = -math.pi, math.pi
            joints.append({"name": n, "type": "prismatic" if d.get("type") == "prismatic" else "revolute",
                           "min": lo, "max": hi, "enabled": True, "reads_position": True,
                           **({"max_speed": d["velocity"]} if d.get("velocity") else {})})
    out = {"joints": joints, "controllers": ctrls}
    try:
        out["arms"] = arm_shapes(urdf, _read_srdf(pkg))
    except (ET.ParseError, PackageError, OSError, ValueError, AttributeError):
        pass   # the joints can be moved one by one all the same
    return out


# the controllers' names for their top speed: DWB, Regulated Pure Pursuit, MPPI
_LINEAR = ("max_vel_x", "desired_linear_vel", "vx_max")
_ANGULAR = ("max_vel_theta", "wz_max")


def nav_speeds(params_path: str) -> tuple[float | None, float | None]:
    """How fast Nav2 may drive with these parameters (m/s, rad/s; None: not said)."""
    found: dict[str, list[float]] = {"linear": [], "angular": []}
    num = lambda v: isinstance(v, (int, float)) and not isinstance(v, bool)  # noqa: E731

    def walk(d: dict) -> None:
        for k, v in d.items():
            if isinstance(v, dict):
                walk(v)
            elif num(v) and k in _LINEAR:
                found["linear"].append(float(v))
            elif num(v) and k in _ANGULAR:
                found["angular"].append(float(v))

    top = None
    for node, p in yaml_params(_load(params_path)):
        if node == "controller_server":
            walk(p)
        elif node == "velocity_smoother":
            top = p.get("max_velocity")   # [x, y, theta]: the last word on the speed
    linear, angular = (max(found[k]) if found[k] else None for k in ("linear", "angular"))
    if isinstance(top, list) and len(top) == 3 and all(map(num, top)):
        linear = float(top[0]) if linear is None else min(linear, float(top[0]))
        angular = float(top[2]) if angular is None else min(angular, float(top[2]))
    return linear, angular
