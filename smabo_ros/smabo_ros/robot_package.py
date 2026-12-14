"""Robot packages uploaded from smabo-ros's control screen: every file a stack needs.

A zip is uploaded for one stack (Motion Plan or Navigation tab). Its files are found
by name and content, wherever they are in the zip (a MoveIt Setup Assistant package
can be zipped as it is):

  plan  URDF of the whole robot (.urdf, or a top-level .xacro without args), SRDF
        (.srdf), kinematics.yaml, joint_limits.yaml, moveit_controllers.yaml
        (FollowJointTrajectory controllers), and ompl_planning.yaml (optional:
        smabo's is used without one)
  nav   URDF of the whole robot, Nav2's parameters (nav2_params.yaml), and SLAM's:
        Cartographer's .lua or slam_toolbox's .yaml (one at least)

plus the meshes the URDF uses (package://<pkg>/<path> is looked up in the upload).
``check`` says what was found, what is missing and what does not fit together; a
package is saved only when nothing is missing or broken.

Saved in ~/smabo-robot (robot_config.user_dir): the files in ``<name>/``, and
``<name>.yaml``, the robot model the screen chooses ({package: {kind, files, meshes}};
robot_config reads it). Pure Python (xacro is run as a program when a URDF is one).
"""

from __future__ import annotations

import io
import os
import posixpath
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET
import zipfile

import yaml

KINDS = ("plan", "nav")
NAME = re.compile(r"^[A-Za-z0-9_-]{1,40}$")
PACKAGE_FILE_HEADER = ("# made by smabo-ros's control screen (an uploaded robot package);"
                       " upload it again to change it\n")
KEEP_EXT = (".urdf", ".xacro", ".srdf", ".yaml", ".yml", ".lua", ".xml",
            ".stl", ".dae", ".obj", ".mtl", ".png", ".jpg", ".jpeg")
MESH_EXT = (".stl", ".dae", ".obj")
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
# the frames smabo's own nodes use: odometry publishes odom -> base_link, the ESP32's
# lidar sends /scan in "laser" (its lidar.frame_id)
BASE_FRAME = "base_link"
LASER_FRAME = "laser"


class PackageError(ValueError):
    pass


# --------------------------------------------------------------------------- #
# reading the upload
# --------------------------------------------------------------------------- #
def check_name(name: str, reserved: set[str] = frozenset()) -> str:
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
    links = [l.get("name") for l in root.findall("link")]
    joints = {}
    for j in root.findall("joint"):
        lim = j.find("limit")
        joints[j.get("name")] = {
            "type": j.get("type"),
            "parent": (j.find("parent").get("link") if j.find("parent") is not None else None),
            "child": (j.find("child").get("link") if j.find("child") is not None else None),
            "lower": float(lim.get("lower", 0)) if lim is not None else None,
            "upper": float(lim.get("upper", 0)) if lim is not None else None,
        }
    meshes = sorted({m.get("filename") for m in root.iter("mesh") if m.get("filename")})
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
def _srdf_info(text: str) -> dict:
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


def _params(doc) -> list[tuple[str, dict]]:
    """(node, its ros__parameters) of a ROS 2 parameter file (nested ones too)."""
    out = []
    if isinstance(doc, dict):
        for k, v in doc.items():
            if isinstance(v, dict):
                if isinstance(v.get("ros__parameters"), dict):
                    out.append((k, v["ros__parameters"]))
                else:
                    out += _params(v)
    return out


def _lua_string(text: str, key: str) -> str | None:
    m = re.search(rf"\b{key}\s*=\s*\"([^\"]*)\"", text)
    return m.group(1) if m else None


def check(kind: str, files: dict[str, bytes], workdir: str | None = None) -> dict:
    """What the upload has for ``kind`` and whether it fits together:
    {kind, ok, items: [{role, label, required, files, ok}], errors, warnings, meshes}.
    ``workdir``: a folder with the files written out (needed for a .xacro URDF)."""
    if kind not in KINDS:
        raise PackageError(f"kind must be one of {', '.join(KINDS)}")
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
    result = {"kind": kind, "items": items, "errors": errors, "warnings": warnings,
              "files": chosen, "meshes": {}}
    if "urdf" in chosen:
        try:
            _check_contents(kind, files, chosen, workdir, result)
        except PackageError as e:
            errors.append(str(e))
    result["ok"] = not errors
    return result


def _check_contents(kind, files, chosen, workdir, result) -> None:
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
        srdf = _srdf_info(files[chosen["srdf"]].decode("utf-8", "replace")) if "srdf" in chosen else None
        if srdf is not None:
            if not srdf["groups"]:
                errors.append("the SRDF has no planning group")
            for g, d in srdf["groups"].items():
                for j in d["joints"]:
                    if j not in joints:
                        errors.append(f"SRDF group {g}: no joint {j} in the URDF")
                for l in d["links"] + [x for c in d["chains"] for x in c]:
                    if l not in links:
                        errors.append(f"SRDF group {g}: no link {l} in the URDF")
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
                if c["type"] != "FollowJointTrajectory":
                    errors.append(f"controller {c['name']}: type must be FollowJointTrajectory"
                                  f" (smabo's servo bridge serves only that), not {c['type'] or 'none'}")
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
        if LASER_FRAME not in links:
            warnings.append(f"the URDF has no link {LASER_FRAME}: the ESP32's lidar sends /scan"
                            f" in {LASER_FRAME} (its lidar.frame_id)")
        if "nav2_params" in chosen:
            for node, p in _params(_yaml(files[chosen["nav2_params"]])):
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
            for node, p in _params(_yaml(files[chosen["slam_toolbox"]])):
                v = p.get("base_frame")
                if isinstance(v, str) and v and v not in links:
                    warnings.append(f"slam_toolbox base_frame: no link {v} in the URDF")


# --------------------------------------------------------------------------- #
# saving
# --------------------------------------------------------------------------- #
def write_files(folder: str, files: dict[str, bytes]) -> None:
    for rel, data in files.items():
        path = os.path.join(folder, *rel.split("/"))
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "wb") as f:
            f.write(data)


def model_path(user: str, name: str) -> str:
    return os.path.join(user, name + ".yaml")


def read_model(user: str, name: str) -> dict | None:
    try:
        with open(model_path(user, name), encoding="utf-8") as f:
            doc = yaml.safe_load(f)
    except (OSError, yaml.YAMLError):
        return None
    return doc.get("package") if isinstance(doc, dict) and isinstance(doc.get("package"), dict) else None


def upload(user: str, name: str, kind: str, data: bytes, reserved: set[str] = frozenset()) -> dict:
    """Check a zip for ``kind``; save it as ``name`` when it is complete. The check's
    result with ``saved`` (and ``skipped``: files left out)."""
    check_name(name, reserved)
    if os.path.exists(model_path(user, name)):
        old = read_model(user, name)
        if old is None:
            raise PackageError(f"{name}.yaml in ~/smabo-robot is not an uploaded package:"
                               " pick another name")
        if old.get("kind") != kind:
            raise PackageError(f"{name} is already used for the other stack:"
                               " delete it first or pick another name")
    files, skipped = files_from_zip(data)
    tmp = os.path.join(user, f".{name}.upload")
    shutil.rmtree(tmp, ignore_errors=True)
    os.makedirs(user, exist_ok=True)
    try:
        write_files(tmp, files)
        result = check(kind, files, tmp)
        result["skipped"] = skipped
        result["saved"] = False
        if not result["ok"]:
            return result
        folder = os.path.join(user, name)
        old = os.path.join(user, f".{name}.old")
        shutil.rmtree(old, ignore_errors=True)
        if os.path.exists(folder):
            os.replace(folder, old)
        os.replace(tmp, folder)
        shutil.rmtree(old, ignore_errors=True)
        doc = {"package": {"kind": kind, "files": result["files"], "meshes": result["meshes"]}}
        with open(model_path(user, name) + ".new", "w", encoding="utf-8") as f:
            f.write(PACKAGE_FILE_HEADER)
            yaml.safe_dump(doc, f, sort_keys=False, allow_unicode=True)
        os.replace(model_path(user, name) + ".new", model_path(user, name))
        result["saved"] = True
        return result
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def list_packages(user: str) -> list[dict]:
    out = []
    try:
        names = sorted(f[:-5] for f in os.listdir(user) if f.endswith(".yaml"))
    except OSError:
        return out
    for n in names:
        pkg = read_model(user, n)
        if pkg is not None and os.path.isdir(os.path.join(user, n)):
            out.append({"name": n, "kind": pkg.get("kind"), "files": pkg.get("files", {}),
                        "source": model_path(user, n)})
    return out


def delete(user: str, name: str) -> None:
    check_name(name)
    if read_model(user, name) is None:
        raise PackageError(f"no uploaded package {name}")
    os.remove(model_path(user, name))
    shutil.rmtree(os.path.join(user, name), ignore_errors=True)


# --------------------------------------------------------------------------- #
# using a saved package (robot_config's cfg["package"])
# --------------------------------------------------------------------------- #
def parse(doc: object) -> dict:
    """Check a robot model's ``package`` entry (robot_config.parse)."""
    if not isinstance(doc, dict) or doc.get("kind") not in KINDS:
        raise PackageError(f"package.kind must be one of {', '.join(KINDS)}")
    files, meshes = doc.get("files"), doc.get("meshes", {})
    if not isinstance(files, dict) or "urdf" not in files or not isinstance(meshes, dict):
        raise PackageError("package.files must name the URDF")
    for rel in [*files.values(), *meshes.values()]:
        if not isinstance(rel, str) or clean_path(rel) != rel:
            raise PackageError(f"package: bad file path {rel!r}")
    return {"kind": doc["kind"], "files": dict(files), "meshes": dict(meshes)}


def path_of(pkg: dict, role: str) -> str | None:
    rel = pkg["files"].get(role)
    return os.path.join(pkg["dir"], *rel.split("/")) if rel else None


def build_urdf(pkg: dict, name: str, for_moveit: bool = False) -> str:
    """The package's URDF with its meshes pointing where they are kept: smabo-robot://
    (the screen gets them from robot_model_server) or file:// (MoveIt reads them)."""
    path = path_of(pkg, "urdf")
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
    return controllers_of(_load(path_of(pkg, "controllers")))


def default_ompl(smabo_ompl: dict) -> dict:
    """smabo's OMPL settings without its own groups' entries."""
    return {k: v for k, v in smabo_ompl.items()
            if not (isinstance(v, dict) and "planner_configs" in v and k != "planner_configs")}


def moveit_params(pkg: dict, name: str, smabo_ompl: dict) -> dict:
    """move_group's parameters for a plan package (the same keys MoveItConfigsBuilder makes)."""
    srdf_path = path_of(pkg, "srdf")
    with open(srdf_path, encoding="utf-8") as f:
        srdf = f.read()
    ompl = _load(path_of(pkg, "ompl")) if pkg["files"].get("ompl") else default_ompl(smabo_ompl)
    limits = _load(path_of(pkg, "joint_limits")) or {}
    ctrl = _load(path_of(pkg, "controllers")) or {}
    params = {
        "robot_description": build_urdf(pkg, name, for_moveit=True),
        "robot_description_semantic": srdf,
        "robot_description_kinematics": _load(path_of(pkg, "kinematics")) or {},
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


def check_servos(joints: dict[str, tuple[float | None, float | None]], esp32_cfg: dict) -> list[str]:
    """Warnings for the joints MoveIt moves against the ESP32's servos.joints
    (min_angle / max_angle in degrees; the URDF's limits in radians)."""
    servos = ((esp32_cfg or {}).get("servos") or {}).get("joints") or {}
    out = []
    for j, (lo, hi) in joints.items():
        s = servos.get(j)
        if not isinstance(s, dict):
            out.append(f"no servo {j} in the ESP32's settings (servos.joints)")
            continue
        if lo is None or hi is None:
            continue
        try:
            slo, shi = float(s.get("min_angle")), float(s.get("max_angle"))
        except (TypeError, ValueError):
            continue
        ulo, uhi = round(lo * 180 / 3.141592653589793), round(hi * 180 / 3.141592653589793)
        if abs(ulo - slo) > 1 or abs(uhi - shi) > 1:
            out.append(f"{j}: the URDF's range {ulo}..{uhi}° is not the servo's {slo:g}..{shi:g}°")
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
