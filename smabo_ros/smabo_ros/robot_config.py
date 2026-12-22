"""The robot configuration (robot model): what this smabo is made of.

A configuration is a small YAML file (smabo_description/robots/<name>.yaml):

    mount: dg01d_e      # none | tt_motor | dg01d_e | neck   (what smabo stands on)
    breadboard: true
    hand: false
    arm: null           # no arm; with the arm: {model: smabo_arm}

A name (base, mobile, arm) or a path to a file names one. Each stack runs with
a model that has what it needs:

  nav   smabo on the mobile base with encoders and the lidar (dg01d_e)
  plan  an arm
  (a model with both can serve both)

The URDF (smabo.urdf.xacro args) core publishes is that of the running stacks'
models merged (merge); with none running, SMABO_ROBOT's (unset: ``base``).

A robot package uploaded from the control screen (robot_package) is a model too:
``~/smabo-robot/<name>.yaml`` is ``{package: {kind, files, meshes}}`` and its files
are in ``~/smabo-robot/<name>/``. It serves the one stack it was uploaded for with
its own URDF and settings; merged with others, its URDF is the one used.

Pure Python (no ROS) so it is tested without ROS; the launch files,
robot_manager and stack_runner read it.
"""

from __future__ import annotations

import os
import subprocess

import yaml

DEFAULT = "base"
MOUNTS = ("none", "tt_motor", "dg01d_e", "neck")
ARM_MODELS = ("smabo_arm",)
# the mount nav runs on: Nav2 needs the encoders' odometry and the lidar's /scan
NAV_MOUNTS = ("dg01d_e",)
STACKS = ("nav", "plan")


class ConfigError(ValueError):
    pass


DEFAULT_USER_DIR = "~/smabo-robot"


def user_dir() -> str:
    """Where robot packages uploaded from the control screen are kept:
    $SMABO_ROBOTS_DIR (docker-compose mounts the host's ~/smabo-robot there), else
    ~/smabo-robot. Made when missing."""
    d = os.path.abspath(os.path.expanduser(
        os.environ.get("SMABO_ROBOTS_DIR", "").strip() or DEFAULT_USER_DIR))
    try:
        os.makedirs(d, exist_ok=True)
    except OSError:
        pass
    return d


def robots_dir() -> str:
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory("smabo_description"), "robots")


def resolve(name_or_path: str | None, directory: str | None = None) -> str:
    """The file for a SMABO_ROBOT value: a path as given, a name in robots/."""
    value = (name_or_path or "").strip() or DEFAULT
    if os.sep in value or value.endswith((".yaml", ".yml")):
        return os.path.expanduser(value)
    return os.path.join(directory or robots_dir(), value + ".yaml")


def parse(data: object) -> dict:
    """Check a loaded configuration and fill in the defaults."""
    if data is None:
        data = {}
    if not isinstance(data, dict):
        raise ConfigError("the robot configuration must be a mapping")
    if "package" in data:
        from . import robot_package
        if set(data) != {"package"}:
            raise ConfigError("an uploaded package's model has only the key package")
        try:
            pkg = robot_package.parse(data["package"])
        except robot_package.PackageError as e:
            raise ConfigError(str(e)) from None
        return {"mount": "none", "breadboard": False, "hand": False, "arm": None, "package": pkg}
    unknown = set(data) - {"mount", "breadboard", "hand", "arm"}
    if unknown:
        raise ConfigError(f"unknown keys: {', '.join(sorted(unknown))}")
    mount = data.get("mount", "none")
    if mount not in MOUNTS:
        raise ConfigError(f"mount must be one of {', '.join(MOUNTS)}, not {mount!r}")
    cfg = {"mount": mount}
    for k in ("breadboard", "hand"):
        v = data.get(k, False)
        if not isinstance(v, bool):
            raise ConfigError(f"{k} must be true or false, not {v!r}")
        cfg[k] = v
    arm = data.get("arm")
    if arm is not None:
        if not isinstance(arm, dict) or arm.get("model") not in ARM_MODELS:
            raise ConfigError(f"arm must be null or {{model: {' | '.join(ARM_MODELS)}}}")
        unknown = set(arm) - {"model"}
        if unknown:
            raise ConfigError(f"unknown arm keys: {', '.join(sorted(unknown))}")
        arm = {"model": arm["model"]}
    cfg["arm"] = arm
    return cfg


def load(name_or_path: str | None = None, directory: str | None = None) -> dict:
    """The configuration SMABO_ROBOT (or the given name / path) names, with its name."""
    path = resolve(name_or_path if name_or_path is not None else os.environ.get("SMABO_ROBOT"),
                   directory)
    try:
        with open(path, encoding="utf-8") as f:
            data = yaml.safe_load(f)
    except FileNotFoundError:
        raise ConfigError(f"no robot configuration {path}") from None
    except yaml.YAMLError as e:
        raise ConfigError(f"{path}: {e}") from None
    try:
        cfg = parse(data)
    except ConfigError as e:
        raise ConfigError(f"{path}: {e}") from None
    cfg["name"] = os.path.splitext(os.path.basename(path))[0]
    if "package" in cfg:
        cfg["package"]["dir"] = os.path.join(os.path.dirname(os.path.abspath(path)), cfg["name"])
        cfg["source"] = os.path.abspath(path)
    return cfg


def list_robots(directory: str | None = None, extra_dir: str | None = None) -> list[dict]:
    """The configurations to choose from: the shipped ones (by name) and the files in
    ``extra_dir`` (user_dir: the uploaded packages; by path). Unreadable files are left out."""
    out = []
    dirs = [(directory or robots_dir(), False)]
    extra = extra_dir if extra_dir is not None else user_dir()
    if extra:
        dirs.append((os.path.expanduser(extra), True))
    for d, by_path in dirs:
        try:
            files = sorted(f for f in os.listdir(d) if f.endswith((".yaml", ".yml")))
        except OSError:
            continue
        for f in files:
            source = os.path.join(d, f) if by_path else os.path.splitext(f)[0]
            try:
                cfg = load(source, d)
            except ConfigError:
                continue
            out.append({"name": cfg["name"], "source": source, "stacks": stacks(cfg)})
    return out


def xacro_args(cfg: dict) -> dict[str, str]:
    """smabo.urdf.xacro's args for this configuration."""
    return {"arm": str(cfg["arm"] is not None).lower(), "hand": str(cfg["hand"]).lower(),
            "breadboard": str(cfg["breadboard"]).lower(), "mount": cfg["mount"]}


def stacks(cfg: dict) -> dict[str, bool]:
    """Which stacks run on this robot."""
    if "package" in cfg:
        return {s: s == cfg["package"]["kind"] for s in STACKS}
    return {"nav": cfg["mount"] in NAV_MOUNTS, "plan": cfg["arm"] is not None}


def merge(cfgs: list[dict], fallback: dict) -> dict:
    """One configuration with the parts of all of ``cfgs`` (the models of the stacks
    that run): the first mount that is not none, the first arm, breadboard / hand if
    any has it. Without any: ``fallback``. Its name joins theirs ("mobile + arm")."""
    if not cfgs:
        return dict(fallback)
    packages = [c for c in cfgs if "package" in c]
    if packages:
        # an uploaded package's URDF is the whole robot: it cannot take other parts
        return dict(packages[0])
    mount = next((c["mount"] for c in cfgs if c["mount"] != "none"), "none")
    arm = next((c["arm"] for c in cfgs if c["arm"] is not None), None)
    names = []
    for c in cfgs:
        if c["name"] not in names:
            names.append(c["name"])
    return {"name": " + ".join(names), "mount": mount, "arm": arm,
            "breadboard": any(c["breadboard"] for c in cfgs),
            "hand": any(c["hand"] for c in cfgs)}


def build_urdf(cfg: dict, lim: dict | None = None) -> str:
    """The URDF of smabo.urdf.xacro for this configuration with the robot's joint limits
    (robot_limits), or an uploaded package's as it is (RuntimeError when xacro fails)."""
    if "package" in cfg:
        from . import robot_package, robot_package_launch
        try:
            return robot_package_launch.build_urdf(cfg["package"], cfg["name"])
        except (OSError, robot_package.PackageError) as e:
            raise RuntimeError(f"{cfg['name']}: {e}") from None
    from ament_index_python.packages import get_package_share_directory
    path = os.path.join(get_package_share_directory("smabo_description"), "urdf",
                        "smabo.urdf.xacro")
    args = [f"{k}:={v}" for k, v in xacro_args(cfg).items()]
    r = subprocess.run(["xacro", path, *args], capture_output=True, text=True, timeout=60)
    if r.returncode != 0:
        raise RuntimeError(f"xacro failed: {(r.stderr or r.stdout).strip()[-200:]}")
    from . import robot_limits
    return robot_limits.fit_urdf(r.stdout, lim or {})
