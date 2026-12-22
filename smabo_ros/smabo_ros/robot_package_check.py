"""Checking an uploaded robot package: which file plays which part, and what is missing
or does not fit together. Nothing is saved here (robot_package.py saves; robot_package_launch.py
builds MoveIt's and Nav2's parameters from a saved package)."""

from __future__ import annotations

from typing import Any

from typing import AbstractSet

import io
import os
import posixpath
import re
import subprocess
import xml.etree.ElementTree as ET
import zipfile
import yaml

KINDS = ("plan", "nav")
# what moves a package's arm or base: smabo-mcu (plan: through smabo's servo bridge,
# /joint_trajectory), or its own ROS 2 driver, which serves the controllers' actions itself
# (plan) or takes /robot/cmd_vel and publishes /odom (nav)
CONNECTIONS = ("servo", "driver")
ACTION_TYPES = {"servo": ("FollowJointTrajectory",),
                "driver": ("FollowJointTrajectory", "GripperCommand")}
NAME = re.compile(r"^[A-Za-z0-9_-]{1,40}$")
PACKAGE_FILE_HEADER = ("# made by smabo-ros's control screen (an uploaded robot package);"
                       " upload it again to change it\n")
KEEP_EXT = (".urdf", ".xacro", ".srdf", ".yaml", ".yml", ".lua", ".xml",
            ".stl", ".dae", ".obj", ".mtl", ".png", ".jpg", ".jpeg")
MAX_BYTES = 64 * 1024 * 1024
MAX_FILES = 2000

# what each stack needs: (role, label, required). "slam" is one of two roles.
NEEDS = {
    "plan": [("urdf", "URDF", True), ("srdf", "SRDF", True),
             ("kinematics", "kinematics.yaml", True), ("joint_limits", "joint_limits.yaml", True),
             ("controllers", "moveit_controllers.yaml", True),
             ("ompl", "ompl_planning.yaml", False)],
    "nav": [("urdf", "URDF", True), ("nav2_params", "nav2_params.yaml", True),
            ("slam", "SLAM (cartographer .lua / slam_toolbox .yaml)", True)],
}
SLAM_ROLES = ("cartographer", "slam_toolbox")
# the frames smabo's own nodes use: odometry publishes odom -> base_link, smabo-mcu's
# lidar sends /scan in "laser" (its lidar.frame_id)
BASE_FRAME = "base_link"
LASER_FRAME = "laser"


class PackageError(ValueError):
    pass


# --------------------------------------------------------------------------- #
# reading the upload
# --------------------------------------------------------------------------- #
def check_name(name: str, reserved: AbstractSet[str] = frozenset()) -> str:
    if not NAME.match(name or ""):
        raise PackageError("the name must be 1-40 letters, digits, _ or -")
    if name in reserved:
        raise PackageError(f"{name} is one of smabo's own models: pick another name")
    return name


def files_from_zip(data: bytes) -> tuple[dict[str, bytes], int]:
    """The kept files of a zip ({path: bytes}) and how many were left out."""
    try:
        z = zipfile.ZipFile(io.BytesIO(data))
    except zipfile.BadZipFile:
        raise PackageError("not a zip file") from None
    infos = [i for i in z.infolist() if not i.is_dir()]
    if len(infos) > MAX_FILES:
        raise PackageError(f"too many files (more than {MAX_FILES})")
    if sum(i.file_size for i in infos) > MAX_BYTES:
        raise PackageError(f"too large unpacked (over {MAX_BYTES // 1024 // 1024} MB)")
    files, skipped = {}, 0
    for i in infos:
        rel = clean_path(i.filename)
        if rel is None or not rel.lower().endswith(KEEP_EXT):
            skipped += 1
            continue
        files[rel] = z.read(i)
    return strip_top(files), skipped


def clean_path(path: str) -> str | None:
    """A safe relative path, or None (absolute, .., hidden, macOS junk)."""
    p = path.replace("\\", "/")
    if p.startswith("/") or re.match(r"^[A-Za-z]:", p):
        return None
    parts = [x for x in p.split("/") if x not in ("", ".")]
    if not parts or any(x == ".." or x.startswith(".") or x == "__MACOSX" for x in parts):
        return None
    return "/".join(parts)


def strip_top(files: dict[str, bytes]) -> dict[str, bytes]:
    """Drop one folder all files are in (a zip of a folder)."""
    tops = {p.split("/", 1)[0] for p in files}
    if len(tops) == 1 and all("/" in p for p in files):
        return {p.split("/", 1)[1]: d for p, d in files.items()}
    return files


def _yaml(data: bytes):
    try:
        return yaml.safe_load(data.decode("utf-8"))
    except (UnicodeDecodeError, yaml.YAMLError):
        return None


def yaml_role(doc) -> str | None:
    """What a parsed YAML file is, by its content."""
    if not isinstance(doc, dict):
        return None
    if "bt_navigator" in doc and "controller_server" in doc:
        return "nav2_params"
    if "slam_toolbox" in doc:
        return "slam_toolbox"
    if "moveit_simple_controller_manager" in doc or "controller_names" in doc:
        return "controllers"
    if "joint_limits" in doc:
        return "joint_limits"
    if "planner_configs" in doc:
        return "ompl"
    if doc and all(isinstance(v, dict) and "kinematics_solver" in v for v in doc.values()):
        return "kinematics"
    return None


_INCLUDE = re.compile(r"<xacro:include[^>]*filename\s*=\s*[\"']([^\"']+)[\"']")


def find_roles(files: dict[str, bytes]) -> dict[str, list[str]]:
    """{role: [paths]} for every file whose role is known."""
    roles: dict[str, list[str]] = {}
    add = lambda r, p: roles.setdefault(r, []).append(p)  # noqa: E731
    xacros = []
    for p, data in sorted(files.items()):
        low = p.lower()
        if low.endswith(".urdf"):
            add("urdf", p)
        elif low.endswith(".srdf"):
            add("srdf", p)
        elif low.endswith(".xacro") and not low.endswith(".srdf.xacro"):
            xacros.append(p)
        elif low.endswith(".lua"):
            text = data.decode("utf-8", "replace")
            if "tracking_frame" in text and "options" in text:
                add("cartographer", p)
        elif low.endswith((".yaml", ".yml")):
            r = yaml_role(_yaml(data))
            if r:
                add(r, p)
    if "urdf" not in roles:
        # a xacro another one includes is a part (macros), not the robot
        included = set()
        for p in xacros:
            for f in _INCLUDE.findall(files[p].decode("utf-8", "replace")):
                included.add(posixpath.basename(f))
        top = [p for p in xacros if posixpath.basename(p) not in included
               and b"<robot" in files[p]]
        if top:
            roles["urdf"] = top
    return roles


# --------------------------------------------------------------------------- #
# the URDF
# --------------------------------------------------------------------------- #
def run_xacro(path: str) -> str:
    try:
        r = subprocess.run(["xacro", path], capture_output=True, text=True, timeout=60)
    except FileNotFoundError:
        raise PackageError("xacro is not installed here: upload a .urdf") from None
    if r.returncode != 0:
        raise PackageError(f"xacro failed: {(r.stderr or r.stdout).strip()[-300:]}")
    return r.stdout


def urdf_info(text: str) -> dict:
    """links, joints ({name: {type, parent, child, lower, upper}}) and mesh filenames."""
    try:
        root = ET.fromstring(text)
    except ET.ParseError as e:
        raise PackageError(f"the URDF is not valid XML: {e}") from None
    if root.tag != "robot":
        raise PackageError("the URDF's root element must be <robot>")
    links = [link.get("name") for link in root.findall("link")]
    joints = {}
    for j in root.findall("joint"):
        lim = j.find("limit")
        joints[j.get("name")] = {
            "type": j.get("type"),
            "parent": (parent.get("link") if (parent := j.find("parent")) is not None else None),
            "child": (child.get("link") if (child := j.find("child")) is not None else None),
            "lower": float(lim.get("lower", 0)) if lim is not None else None,
            "upper": float(lim.get("upper", 0)) if lim is not None else None,
            "velocity": float(lim.get("velocity", 0)) if lim is not None else None,
        }
    meshes = sorted({fn for m in root.iter("mesh") if (fn := m.get("filename"))})
    return {"links": links, "joints": joints, "meshes": meshes}


def movable(info: dict) -> list[str]:
    return [n for n, j in info["joints"].items() if j["type"] not in ("fixed", "floating", "planar")]


def resolve_mesh(uri: str, urdf_rel: str, paths: set[str]) -> str | None:
    """The upload's file for a mesh reference, or None."""
    if uri.startswith("package://"):
        rest = uri[len("package://"):]
        pkg, _, sub = rest.partition("/")
        for want in (f"{pkg}/{sub}", sub):
            hits = sorted(p for p in paths if p == want or p.endswith("/" + want))
            if hits:
                return min(hits, key=len)
        return None
    if uri.startswith("file://") or uri.startswith("/") or "://" in uri:
        return None
    rel = posixpath.normpath(posixpath.join(posixpath.dirname(urdf_rel), uri))
    return rel if rel in paths else None


# --------------------------------------------------------------------------- #
# checking a package
# --------------------------------------------------------------------------- #
def srdf_info(text: str) -> dict:
    try:
        root = ET.fromstring(text)
    except ET.ParseError as e:
        raise PackageError(f"the SRDF is not valid XML: {e}") from None
    groups = {}
    for g in root.findall("group"):
        groups[g.get("name")] = {
            "joints": [x.get("name") for x in g.findall("joint")],
            "links": [x.get("name") for x in g.findall("link")],
            "chains": [(x.get("base_link"), x.get("tip_link")) for x in g.findall("chain")],
            "groups": [x.get("name") for x in g.findall("group")],
        }
    return {"groups": groups}


def controllers_of(doc: dict) -> list[dict]:
    """[{name, type, action_ns, joints}] of a moveit_controllers.yaml."""
    m = doc.get("moveit_simple_controller_manager", doc) if isinstance(doc, dict) else {}
    out = []
    for name in (m.get("controller_names") or []):
        c = m.get(name) or {}
        out.append({"name": name, "type": c.get("type", ""),
                    "action_ns": c.get("action_ns") or "follow_joint_trajectory",
                    "joints": list(c.get("joints") or [])})
    return out


def yaml_params(doc) -> list[tuple[str, dict]]:
    """(node, its ros__parameters) of a ROS 2 parameter file (nested ones too)."""
    out = []
    if isinstance(doc, dict):
        for k, v in doc.items():
            if isinstance(v, dict):
                if isinstance(v.get("ros__parameters"), dict):
                    out.append((k, v["ros__parameters"]))
                else:
                    out += yaml_params(v)
    return out


def _lua_string(text: str, key: str) -> str | None:
    m = re.search(rf"\b{key}\s*=\s*\"([^\"]*)\"", text)
    return m.group(1) if m else None


def check(kind: str, files: dict[str, bytes], workdir: str | None = None,
          connection: str = "servo") -> dict:
    """What the upload has for ``kind`` and whether it fits together:
    {kind, ok, items: [{role, label, required, files, ok}], errors, warnings, meshes}.
    ``workdir``: a folder with the files written out (needed for a .xacro URDF)."""
    if kind not in KINDS:
        raise PackageError(f"kind must be one of {', '.join(KINDS)}")
    check_connection(connection)
    roles = find_roles(files)
    errors: list[str] = []
    warnings: list[str] = []
    items, chosen = [], {}
    for role, label, required in NEEDS[kind]:
        found = ([p for r in SLAM_ROLES for p in roles.get(r, [])] if role == "slam"
                 else roles.get(role, []))
        ok = len(found) == 1 if role != "slam" else (
            bool(found) and all(len(roles.get(r, [])) <= 1 for r in SLAM_ROLES))
        if len(found) > 1 and role != "slam":
            errors.append(f"{len(found)} files look like {label}: {', '.join(found)}"
                          " (leave one in the zip)")
        elif role == "slam" and any(len(roles.get(r, [])) > 1 for r in SLAM_ROLES):
            errors.append(f"more than one SLAM settings file of a kind: {', '.join(found)}")
        elif not found and required:
            errors.append(f"missing: {label}")
        items.append({"role": role, "label": label, "required": required,
                      "files": found, "ok": ok or (not required and not found)})
        if ok:
            if role == "slam":
                for r in SLAM_ROLES:
                    if roles.get(r):
                        chosen[r] = roles[r][0]
            else:
                chosen[role] = found[0]
    result: dict[str, Any] = {"kind": kind, "items": items, "errors": errors, "warnings": warnings,
              "files": chosen, "meshes": {}}
    if "urdf" in chosen:
        try:
            _check_contents(kind, files, chosen, workdir, result, connection)
        except PackageError as e:
            errors.append(str(e))
    result["ok"] = not errors
    return result


def _check_contents(kind, files, chosen, workdir, result, connection) -> None:
    errors, warnings = result["errors"], result["warnings"]
    urdf_rel = chosen["urdf"]
    if urdf_rel.lower().endswith(".xacro"):
        if workdir is None:
            raise PackageError("a .xacro URDF can only be checked once written out")
        text = run_xacro(os.path.join(workdir, urdf_rel))
    else:
        text = files[urdf_rel].decode("utf-8", "replace")
    info = urdf_info(text)
    links, joints = set(info["links"]), info["joints"]
    paths = set(files)
    for uri in info["meshes"]:
        rel = resolve_mesh(uri, urdf_rel, paths)
        if rel is None:
            errors.append(f"a mesh the URDF uses is not in the zip: {uri}")
        else:
            result["meshes"][uri] = rel
    move = set(movable(info))

    if kind == "plan":
        srdf = srdf_info(files[chosen["srdf"]].decode("utf-8", "replace")) if "srdf" in chosen else None
        if srdf is not None:
            if not srdf["groups"]:
                errors.append("the SRDF has no planning group")
            for g, d in srdf["groups"].items():
                for j in d["joints"]:
                    if j not in joints:
                        errors.append(f"SRDF group {g}: no joint {j} in the URDF")
                for link in d["links"] + [x for c in d["chains"] for x in c]:
                    if link not in links:
                        errors.append(f"SRDF group {g}: no link {link} in the URDF")
                for sub in d["groups"]:
                    if sub not in srdf["groups"]:
                        errors.append(f"SRDF group {g}: no group {sub}")
        if "kinematics" in chosen and srdf is not None:
            for g in _yaml(files[chosen["kinematics"]]) or {}:
                if g not in srdf["groups"]:
                    errors.append(f"kinematics.yaml: no group {g} in the SRDF")
        if "controllers" in chosen:
            ctrls = controllers_of(_yaml(files[chosen["controllers"]]) or {})
            if not ctrls:
                errors.append("moveit_controllers.yaml has no controller (controller_names)")
            for c in ctrls:
                if c["type"] not in ACTION_TYPES[connection]:
                    errors.append(f"controller {c['name']}: type must be "
                                  + " or ".join(ACTION_TYPES[connection])
                                  + (" (smabo's servo bridge serves only that)" if connection == "servo" else "")
                                  + f", not {c['type'] or 'none'}")
                for j in c["joints"]:
                    if j not in move:
                        errors.append(f"controller {c['name']}: no movable joint {j} in the URDF")
        if "joint_limits" in chosen:
            for j in ((_yaml(files[chosen["joint_limits"]]) or {}).get("joint_limits") or {}):
                if j not in joints:
                    warnings.append(f"joint_limits.yaml: no joint {j} in the URDF")
    else:
        if BASE_FRAME not in links:
            errors.append(f"the URDF needs the link {BASE_FRAME} (smabo's odometry moves it)")
        if LASER_FRAME not in links and connection == "servo":
            warnings.append(f"the URDF has no link {LASER_FRAME}: smabo-mcu's lidar sends /scan"
                            f" in {LASER_FRAME} (its lidar.frame_id)")
        if "nav2_params" in chosen:
            for node, p in yaml_params(_yaml(files[chosen["nav2_params"]])):
                for key in ("robot_base_frame", "base_frame_id"):
                    v = p.get(key)
                    if isinstance(v, str) and v and v not in links:
                        warnings.append(f"nav2_params {node}.{key}: no link {v} in the URDF")
                v = p.get("scan_topic")
                if isinstance(v, str) and v.strip("/") not in ("", "scan"):
                    warnings.append(f"nav2_params {node}.scan_topic is {v}: smabo publishes /scan")
                for key, v in p.items():
                    if isinstance(v, str) and v.startswith("/") and v.endswith(".xml"):
                        warnings.append(f"nav2_params {node}.{key} reads {v}: it must exist"
                                        " in the nav container")
        if "cartographer" in chosen:
            text = files[chosen["cartographer"]].decode("utf-8", "replace")
            for key in ("tracking_frame", "published_frame"):
                v = _lua_string(text, key)
                if v and v not in links and v != "odom":
                    warnings.append(f"cartographer {key} is {v}: not a link in the URDF")
        if "slam_toolbox" in chosen:
            for _node, p in yaml_params(_yaml(files[chosen["slam_toolbox"]])):
                v = p.get("base_frame")
                if isinstance(v, str) and v and v not in links:
                    warnings.append(f"slam_toolbox base_frame: no link {v} in the URDF")


# --------------------------------------------------------------------------- #
# saving
# --------------------------------------------------------------------------- #


def check_connection(connection: object) -> str:
    if connection not in CONNECTIONS:
        raise PackageError(f"connection must be one of {', '.join(CONNECTIONS)}, not {connection!r}")
    return connection
