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
robot_config reads it; ``connection: driver`` is added for an arm or a base with its
own ROS 2 driver). Pure Python (xacro is run as a program when a URDF is one).

This module saves, lists and deletes packages; robot_package_check.py checks an upload,
robot_package_launch.py builds the parameters from a saved one.
"""

from __future__ import annotations

from typing import AbstractSet

import os
import shutil
import yaml

from .robot_package_check import (
    KINDS,
    PACKAGE_FILE_HEADER,
    PackageError,
    check,
    check_connection,
    check_name,
    clean_path,
    files_from_zip,
)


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


def upload(user: str, name: str, kind: str, data: bytes, reserved: AbstractSet[str] = frozenset(),
           connection: str = "servo") -> dict:
    """Check a zip for ``kind``; save it as ``name`` when it is complete. The check's
    result with ``saved`` (and ``skipped``: files left out)."""
    check_name(name, reserved)
    if os.path.exists(model_path(user, name)):
        prev = read_model(user, name)
        if prev is None:
            raise PackageError(f"{name}.yaml in ~/smabo-robot is not an uploaded package:"
                               " pick another name")
        if prev.get("kind") != kind:
            raise PackageError(f"{name} is already used for the other stack:"
                               " delete it first or pick another name")
    files, skipped = files_from_zip(data)
    tmp = os.path.join(user, f".{name}.upload")
    shutil.rmtree(tmp, ignore_errors=True)
    os.makedirs(user, exist_ok=True)
    try:
        write_files(tmp, files)
        result = check(kind, files, tmp, connection)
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
        if connection != "servo":
            doc["package"]["connection"] = connection
        with open(model_path(user, name) + ".new", "w", encoding="utf-8") as f:
            f.write(PACKAGE_FILE_HEADER)
            yaml.safe_dump(doc, f, sort_keys=False, allow_unicode=True)
        os.replace(model_path(user, name) + ".new", model_path(user, name))
        result["saved"] = True
        return result
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def list_packages(user: str) -> list[dict]:
    out: list[dict] = []
    try:
        names = sorted(f[:-5] for f in os.listdir(user) if f.endswith(".yaml"))
    except OSError:
        return out
    for n in names:
        pkg = read_model(user, n)
        if pkg is not None and os.path.isdir(os.path.join(user, n)):
            out.append({"name": n, "kind": pkg.get("kind"), "files": pkg.get("files", {}),
                        "connection": pkg.get("connection", "servo"), "source": model_path(user, n)})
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
    return {"kind": doc["kind"], "files": dict(files), "meshes": dict(meshes),
            "connection": check_connection(doc.get("connection", "servo"))}

