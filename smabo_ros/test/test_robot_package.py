"""robot_package: finding and checking the files of an uploaded zip (no ROS needed)."""

import io
import os
import zipfile

import pytest
import yaml

from smabo_ros import robot_config as rc
from smabo_ros import robot_package as rp
from smabo_ros import robot_package_check as rpc
from smabo_ros import robot_package_launch as rpl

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
    roles = rpc.find_roles(as_bytes(PLAN))
    assert roles["urdf"] == ["toy_description/urdf/toy.urdf"]
    assert roles["kinematics"] == ["toy_moveit_config/config/kinematics.yaml"]
    assert roles["controllers"] and roles["joint_limits"] and roles["srdf"]
    nav = rpc.find_roles(as_bytes(NAV))
    assert nav["nav2_params"] == ["config/nav2_params.yaml"]
    assert nav["cartographer"] == ["config/carto.lua"]


def test_top_level_xacro_is_the_urdf():
    files = as_bytes({"a/robot.urdf.xacro": '<robot xmlns:xacro="x"><xacro:include filename="parts.xacro"/>'
                      '<link name="b"/></robot>',
                      "a/parts.xacro": '<robot xmlns:xacro="x"><xacro:macro name="m"/></robot>'})
    assert rpc.find_roles(files)["urdf"] == ["a/robot.urdf.xacro"]


def test_plan_package_is_complete():
    r = rpc.check("plan", as_bytes(PLAN))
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
    r = rpc.check("plan", as_bytes(files))
    assert not r["ok"]
    text = "\n".join(r["errors"])
    assert "missing: kinematics.yaml" in text
    assert "not in the zip: ../meshes/l1.stl" in text
    assert "type must be FollowJointTrajectory" in text and "no movable joint nope" in text


def test_two_candidates_is_an_error():
    files = {**PLAN, "other/config/kinematics.yaml": PLAN["toy_moveit_config/config/kinematics.yaml"]}
    r = rpc.check("plan", as_bytes(files))
    assert not r["ok"] and any("2 files look like kinematics.yaml" in e for e in r["errors"])


def test_srdf_names_must_be_in_the_urdf():
    files = {**PLAN, "toy_moveit_config/config/toy.srdf": SRDF.replace('tip_link="tool"', 'tip_link="hand"')}
    r = rpc.check("plan", as_bytes(files))
    assert any("no link hand" in e for e in r["errors"])


def test_nav_package():
    r = rpc.check("nav", as_bytes(NAV))
    assert r["ok"], r["errors"]
    assert r["files"]["cartographer"] == "config/carto.lua"
    no_slam = {k: v for k, v in NAV.items() if not k.endswith(".lua")}
    r = rpc.check("nav", as_bytes(no_slam))
    assert not r["ok"] and any("SLAM" in e for e in r["errors"])
    no_base = {**NAV, "urdf/toy.urdf": URDF.replace("base_link", "body")}
    r = rpc.check("nav", as_bytes(no_base))
    assert any("needs the link base_link" in e for e in r["errors"])


def test_zip_paths_are_cleaned():
    files, skipped = rpc.files_from_zip(zipped({**NAV, "../evil.urdf": "x", "__MACOSX/._a.urdf": "x",
                                               "README.md": "x"}, top="pkg/"))
    assert "urdf/toy.urdf" in files and skipped == 3
    assert all(not p.startswith("..") for p in files)
    with pytest.raises(rp.PackageError):
        rpc.files_from_zip(b"not a zip")


def test_upload_saves_a_robot_model(tmp_path):
    user = str(tmp_path)
    bad = rp.upload(user, "toy", "plan", zipped({k: v for k, v in PLAN.items() if "srdf" not in k}))
    assert not bad["saved"] and not os.path.exists(tmp_path / "toy.yaml")
    r = rp.upload(user, "toy", "plan", zipped(PLAN, top="toy/"))
    assert r["saved"] and r["skipped"] == 0
    cfg = rc.load(str(tmp_path / "toy.yaml"))
    assert cfg["name"] == "toy" and rc.stacks(cfg) == {"nav": False, "plan": True}
    assert cfg["package"]["dir"] == str(tmp_path / "toy")
    urdf = rpl.build_urdf(cfg["package"], "toy")
    assert "smabo-robot://toy/toy_description/meshes/base.stl" in urdf
    assert "file://" + str(tmp_path / "toy" / "toy_description" / "meshes" / "l1.stl") in \
        rpl.build_urdf(cfg["package"], "toy", for_moveit=True)
    assert rpl.plan_joint_ranges(cfg["package"], "toy") == {"j1": (-1.5708, 1.5708), "j2": (0.0, 1.5708)}
    params = rpl.moveit_params(cfg["package"], "toy", {"planner_configs": {}, "arm_x": {"planner_configs": []}})
    assert params["ompl"] == {"planner_configs": {}}
    assert params["moveit_simple_controller_manager"]["controller_names"] == ["arm_controller"]
    assert params["publish_robot_description"] is False
    assert [p["name"] for p in rp.list_packages(user)] == ["toy"]
    # the same name for the other stack: refused
    with pytest.raises(rp.PackageError):
        rp.upload(user, "toy", "nav", zipped(NAV))
    rp.delete(user, "toy")
    assert rp.list_packages(user) == [] and not os.path.exists(tmp_path / "toy")


def test_an_arm_with_its_own_driver(tmp_path):
    """Its package is marked, and its driver may serve a GripperCommand action too."""
    user = str(tmp_path)
    doc = yaml.safe_load(PLAN["toy_moveit_config/config/moveit_controllers.yaml"])
    manager = doc["moveit_simple_controller_manager"]
    manager["controller_names"] = ["arm_controller", "hand"]
    manager["hand"] = {"type": "GripperCommand", "action_ns": "gripper_cmd", "joints": ["j2"]}
    data = zipped({**PLAN, "toy_moveit_config/config/moveit_controllers.yaml": yaml.safe_dump(doc)})
    servo = rp.upload(user, "toy", "plan", data)
    assert not servo["saved"] and "servo bridge serves only that" in servo["errors"][0]
    assert rp.upload(user, "toy", "plan", data, connection="driver")["saved"]
    pkg = rc.load(str(tmp_path / "toy.yaml"))["package"]
    assert pkg["connection"] == "driver" == rp.list_packages(user)[0]["connection"]
    assert rpl.action_names(pkg) == ["arm_controller/follow_joint_trajectory", "hand/gripper_cmd"]
    # without the mark (also every package saved before it existed): smabo's servos
    rp.upload(user, "toy", "plan", zipped(PLAN))
    assert rc.load(str(tmp_path / "toy.yaml"))["package"]["connection"] == "servo"
    with pytest.raises(rp.PackageError):
        rp.upload(user, "toy", "plan", data, connection="usb")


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


def test_driver_arm(tmp_path):
    user = str(tmp_path)
    assert rp.upload(user, "toy", "plan", zipped(PLAN), connection="driver")["saved"]
    got = rpl.driver_arm(rc.load(str(tmp_path / "toy.yaml"))["package"], "toy")
    assert got["controllers"] == [{"action": "arm_controller/follow_joint_trajectory",
                                   "type": "FollowJointTrajectory", "joints": ["j1", "j2"]}]
    assert got["joints"][1] == {"name": "j2", "type": "revolute", "min": 0.0, "max": 1.5708,
                                "enabled": True, "reads_position": True, "max_speed": 2.0}


def test_arm_shapes(tmp_path):
    urdf = URDF.replace('<child link="tool"/>\n', '<child link="tool"/><origin xyz="0.1 0 0" rpy="0 0 1.5"/>'
                        '<axis xyz="0 1 0"/>\n').replace("</robot>", """
  <link name="finger"/>
  <joint name="j3" type="prismatic"><parent link="tool"/><child link="finger"/>
    <limit lower="0" upper="0.04" effort="1" velocity="1"/></joint></robot>""")
    hand = """<group name="hand"><joint name="j3"/></group>
  <end_effector name="hand" parent_link="tool" group="hand" parent_group="arm"/>
  <group_state name="Open" group="hand"><joint name="j3" value="0.04"/></group_state>
  <group_state name="closed" group="hand"><joint name="j3" value="0"/></group_state></robot>"""
    srdf = SRDF.replace("</robot>", hand)
    want = {"name": "arm", "steps": [
        {"xyz": [0, 0, 0], "rpy": [0, 0, 0], "joint": "j1", "axis": [1, 0, 0]},
        {"xyz": [0.1, 0, 0], "rpy": [0, 0, 1.5], "joint": "j2", "axis": [0, 1, 0]}],
        "gripper_joint": "j3", "gripper_open": 0.04, "gripper_closed": 0.0}
    assert rpl.arm_shapes(urdf, srdf) == [want]
    assert rpl.arm_shapes(urdf, SRDF) == []   # no end effector: no telling where the tip is
    assert "gripper_joint" not in rpl.arm_shapes(urdf, srdf.replace('name="closed"', 'name="shut"'))[0]
    files = {**PLAN, "toy_description/urdf/toy.urdf": urdf, "toy_moveit_config/config/toy.srdf": srdf}
    assert rp.upload(str(tmp_path), "toy", "plan", zipped(files), connection="driver")["saved"]
    assert rpl.driver_arm(rc.load(str(tmp_path / "toy.yaml"))["package"], "toy")["arms"] == [want]


def test_nav_speeds(tmp_path):
    p = tmp_path / "nav2_params.yaml"
    doc = {"controller_server": {"ros__parameters": {"FollowPath": {"max_vel_x": 0.3, "max_vel_theta": 1.5}}}}
    p.write_text(yaml.safe_dump(doc))
    assert rpl.nav_speeds(str(p)) == (0.3, 1.5)
    doc["velocity_smoother"] = {"ros__parameters": {"max_velocity": [0.2, 0.0, 2.0]}}
    p.write_text(yaml.safe_dump(doc))
    assert rpl.nav_speeds(str(p)) == (0.2, 1.5)
    p.write_text(yaml.safe_dump({"bt_navigator": {"ros__parameters": {}}}))
    assert rpl.nav_speeds(str(p)) == (None, None)


def test_nav2_parameters_are_filled_in():
    smabo = {"collision_monitor": {"ros__parameters": {"a": 1}}, "route_server": {"ros__parameters": {}}, "amcl": {}}
    got = rpl.with_nav2_extra({"collision_monitor": {"ros__parameters": {"a": 2}},
                              "map_server": {"ros__parameters": {"yaml_filename": "x.yaml", "topic_name": "map"}}}, smabo)
    assert got == {"collision_monitor": {"ros__parameters": {"a": 2}}, "route_server": {"ros__parameters": {}},
                   "map_server": {"ros__parameters": {"topic_name": "map"}}}


def test_an_ompl_file_with_only_the_planners(tmp_path):
    """MoveIt's Setup Assistant may leave out the plugins: smabo's are used."""
    user = str(tmp_path)
    files = {**PLAN, "toy_moveit_config/config/ompl_planning.yaml": "planner_configs:\n  Q: {type: x}\n"}
    assert rp.upload(user, "toy", "plan", zipped(files))["saved"]
    ompl = rpl.moveit_params(rc.load(str(tmp_path / "toy.yaml"))["package"], "toy",
                            {"planning_plugins": ["p"], "planner_configs": {"R": {}}})["ompl"]
    assert ompl == {"planning_plugins": ["p"], "planner_configs": {"Q": {"type": "x"}}}
