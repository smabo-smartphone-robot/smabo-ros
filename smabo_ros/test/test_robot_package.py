"""robot_package: finding and checking the files of an uploaded zip (no ROS needed)."""

import io
import os
import zipfile

import pytest
import yaml

from smabo_ros import robot_config as rc
from smabo_ros import robot_package as rp

URDF = """<?xml version="1.0"?>
<robot name="toy">
  <link name="base_link"><visual><geometry><mesh filename="package://toy_description/meshes/base.stl"/></geometry></visual></link>
  <link name="laser"/>
  <link name="l1"><visual><geometry><mesh filename="../meshes/l1.stl"/></geometry></visual></link>
  <link name="tool"/>
  <joint name="laser_joint" type="fixed"><parent link="base_link"/><child link="laser"/></joint>
  <joint name="j1" type="revolute"><parent link="base_link"/><child link="l1"/>
    <limit lower="-1.5708" upper="1.5708" effort="1" velocity="2"/></joint>
  <joint name="j2" type="revolute"><parent link="l1"/><child link="tool"/>
    <limit lower="0" upper="1.5708" effort="1" velocity="2"/></joint>
</robot>
"""
SRDF = """<?xml version="1.0"?>
<robot name="toy">
  <group name="arm"><chain base_link="base_link" tip_link="tool"/></group>
  <group_state name="home" group="arm"><joint name="j1" value="0"/><joint name="j2" value="0"/></group_state>
</robot>
"""
PLAN = {
    "toy_description/urdf/toy.urdf": URDF,
    "toy_description/meshes/base.stl": "solid a\nendsolid a\n",
    "toy_description/meshes/l1.stl": "solid b\nendsolid b\n",
    "toy_moveit_config/config/toy.srdf": SRDF,
    "toy_moveit_config/config/kinematics.yaml": yaml.safe_dump(
        {"arm": {"kinematics_solver": "kdl_kinematics_plugin/KDLKinematicsPlugin"}}),
    "toy_moveit_config/config/joint_limits.yaml": yaml.safe_dump(
        {"joint_limits": {"j1": {"has_velocity_limits": True, "max_velocity": 2.0}}}),
    "toy_moveit_config/config/moveit_controllers.yaml": yaml.safe_dump({
        "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
        "moveit_simple_controller_manager": {
            "controller_names": ["arm_controller"],
            "arm_controller": {"type": "FollowJointTrajectory", "action_ns": "follow_joint_trajectory",
                               "default": True, "joints": ["j1", "j2"]}}}),
    "toy_moveit_config/package.xml": "<package/>",
}
NAV = {
    "urdf/toy.urdf": URDF,
    "meshes/base.stl": "solid a\nendsolid a\n",
    "meshes/l1.stl": "solid b\nendsolid b\n",
    "config/nav2_params.yaml": yaml.safe_dump({
        "bt_navigator": {"ros__parameters": {"robot_base_frame": "base_link"}},
        "controller_server": {"ros__parameters": {}},
        "amcl": {"ros__parameters": {"base_frame_id": "base_link", "scan_topic": "scan"}}}),
    "config/carto.lua": 'include "map_builder.lua"\noptions = {\n  tracking_frame = "base_link",\n'
                        '  published_frame = "odom",\n}\nreturn options\n',
}


def zipped(files: dict[str, str], top: str = "") -> bytes:
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w") as z:
        for p, text in files.items():
            z.writestr(top + p, text)
    return buf.getvalue()


def as_bytes(files):
    return {p: t.encode() for p, t in files.items()}


def test_find_roles_by_name_and_content():
    roles = rp.find_roles(as_bytes(PLAN))
    assert roles["urdf"] == ["toy_description/urdf/toy.urdf"]
    assert roles["kinematics"] == ["toy_moveit_config/config/kinematics.yaml"]
    assert roles["controllers"] and roles["joint_limits"] and roles["srdf"]
    nav = rp.find_roles(as_bytes(NAV))
    assert nav["nav2_params"] == ["config/nav2_params.yaml"]
    assert nav["cartographer"] == ["config/carto.lua"]


def test_top_level_xacro_is_the_urdf():
    files = as_bytes({"a/robot.urdf.xacro": '<robot xmlns:xacro="x"><xacro:include filename="parts.xacro"/>'
                      '<link name="b"/></robot>',
                      "a/parts.xacro": '<robot xmlns:xacro="x"><xacro:macro name="m"/></robot>'})
    assert rp.find_roles(files)["urdf"] == ["a/robot.urdf.xacro"]


def test_plan_package_is_complete():
    r = rp.check("plan", as_bytes(PLAN))
    assert r["ok"], r["errors"]
    assert r["meshes"] == {"package://toy_description/meshes/base.stl": "toy_description/meshes/base.stl",
                           "../meshes/l1.stl": "toy_description/meshes/l1.stl"}
    assert {i["role"]: i["ok"] for i in r["items"]}["ompl"] is True   # optional, not given


def test_missing_and_broken_files_are_reported():
    files = dict(PLAN)
    del files["toy_moveit_config/config/kinematics.yaml"]
    del files["toy_description/meshes/l1.stl"]
    files["toy_moveit_config/config/moveit_controllers.yaml"] = yaml.safe_dump({
        "controller_names": ["g"], "g": {"type": "GripperCommand", "joints": ["nope"]}})
    r = rp.check("plan", as_bytes(files))
    assert not r["ok"]
    text = "\n".join(r["errors"])
    assert "missing: kinematics.yaml" in text
    assert "not in the zip: ../meshes/l1.stl" in text
    assert "type must be FollowJointTrajectory" in text and "no movable joint nope" in text


def test_two_candidates_is_an_error():
    files = {**PLAN, "other/config/kinematics.yaml": PLAN["toy_moveit_config/config/kinematics.yaml"]}
    r = rp.check("plan", as_bytes(files))
    assert not r["ok"] and any("2 files look like kinematics.yaml" in e for e in r["errors"])


def test_srdf_names_must_be_in_the_urdf():
    files = {**PLAN, "toy_moveit_config/config/toy.srdf": SRDF.replace('tip_link="tool"', 'tip_link="hand"')}
    r = rp.check("plan", as_bytes(files))
    assert any("no link hand" in e for e in r["errors"])


def test_nav_package():
    r = rp.check("nav", as_bytes(NAV))
    assert r["ok"], r["errors"]
    assert r["files"]["cartographer"] == "config/carto.lua"
    no_slam = {k: v for k, v in NAV.items() if not k.endswith(".lua")}
    r = rp.check("nav", as_bytes(no_slam))
    assert not r["ok"] and any("SLAM" in e for e in r["errors"])
    no_base = {**NAV, "urdf/toy.urdf": URDF.replace("base_link", "body")}
    r = rp.check("nav", as_bytes(no_base))
    assert any("needs the link base_link" in e for e in r["errors"])


def test_zip_paths_are_cleaned():
    files, skipped = rp.files_from_zip(zipped({**NAV, "../evil.urdf": "x", "__MACOSX/._a.urdf": "x",
                                               "README.md": "x"}, top="pkg/"))
    assert "urdf/toy.urdf" in files and skipped == 3
    assert all(not p.startswith("..") for p in files)
    with pytest.raises(rp.PackageError):
        rp.files_from_zip(b"not a zip")


def test_upload_saves_a_robot_model(tmp_path):
    user = str(tmp_path)
    bad = rp.upload(user, "toy", "plan", zipped({k: v for k, v in PLAN.items() if "srdf" not in k}))
    assert not bad["saved"] and not os.path.exists(tmp_path / "toy.yaml")
    r = rp.upload(user, "toy", "plan", zipped(PLAN, top="toy/"))
    assert r["saved"] and r["skipped"] == 0
    cfg = rc.load(str(tmp_path / "toy.yaml"))
    assert cfg["name"] == "toy" and rc.stacks(cfg) == {"nav": False, "plan": True}
    assert cfg["package"]["dir"] == str(tmp_path / "toy")
    urdf = rp.build_urdf(cfg["package"], "toy")
    assert "smabo-robot://toy/toy_description/meshes/base.stl" in urdf
    assert "file://" + str(tmp_path / "toy" / "toy_description" / "meshes" / "l1.stl") in \
        rp.build_urdf(cfg["package"], "toy", for_moveit=True)
    assert rp.plan_joint_ranges(cfg["package"], "toy") == {"j1": (-1.5708, 1.5708), "j2": (0.0, 1.5708)}
    params = rp.moveit_params(cfg["package"], "toy", {"planner_configs": {}, "arm_x": {"planner_configs": []}})
    assert params["ompl"] == {"planner_configs": {}}
    assert params["moveit_simple_controller_manager"]["controller_names"] == ["arm_controller"]
    assert params["publish_robot_description"] is False
    assert [p["name"] for p in rp.list_packages(user)] == ["toy"]
    # the same name for the other stack: refused
    with pytest.raises(rp.PackageError):
        rp.upload(user, "toy", "nav", zipped(NAV))
    rp.delete(user, "toy")
    assert rp.list_packages(user) == [] and not os.path.exists(tmp_path / "toy")


def test_reserved_and_bad_names(tmp_path):
    with pytest.raises(rp.PackageError):
        rp.upload(str(tmp_path), "arm", "plan", zipped(PLAN), reserved={"arm"})
    with pytest.raises(rp.PackageError):
        rp.upload(str(tmp_path), "../x", "plan", zipped(PLAN))


def test_merge_takes_the_package():
    pkg = {"name": "toy", "mount": "none", "breadboard": False, "hand": False, "arm": None,
           "package": {"kind": "plan"}}
    mobile = {"name": "mobile", "mount": "dg01d_e", "breadboard": True, "hand": False, "arm": None}
    assert rc.merge([mobile, pkg], mobile)["name"] == "toy"


def test_user_dir_is_made(tmp_path, monkeypatch):
    monkeypatch.setenv("SMABO_ROBOTS_DIR", str(tmp_path / "smabo-robot"))
    assert rc.user_dir() == str(tmp_path / "smabo-robot") and os.path.isdir(tmp_path / "smabo-robot")
