"""robot_manager: /robot/state, the model a stack may use, the merged URDF model."""

import os

import pytest

pytest.importorskip("rclpy")  # robot_manager imports rclpy at the top

from smabo_ros import robot_config as rc  # noqa: E402
from smabo_ros.robot_manager import (  # noqa: E402
    check_assign, merged, model_key, nav_warnings, plan_warnings, robot_state, shown_warnings)

ROBOTS = os.path.join(os.path.dirname(__file__), "..", "..", "smabo_description", "robots")
ASSIGN = {"nav": "mobile", "plan": "arm"}


@pytest.fixture
def shipped(monkeypatch):
    real = rc.load
    monkeypatch.setattr(rc, "load", lambda src, d=None: real(src, d or ROBOTS))


def test_state_per_stack():
    cfg = {"name": "mobile + arm", "mount": "dg01d_e", "breadboard": True, "hand": False,
           "arm": {"model": "smabo_arm"}}
    s = robot_state(cfg, [], ASSIGN, {"nav": True, "plan": False}, {"bt_navigator", "nav_runner"},
                    warnings={"plan": ["not smabo-mcu servos (servos.joints): arm_joint_4"]})
    assert s["robot"] == "mobile + arm" and (s["package"], s["mount"]) == ("", "dg01d_e")
    assert {k: s[k] for k in ("nav", "plan")} == {
        "nav": {"robot": "mobile", "enabled": True, "available": True, "running": True, "warnings": [],
                "rev": 0},
        "plan": {"robot": "arm", "enabled": False, "available": False, "running": False,
                 "warnings": ["not smabo-mcu servos (servos.joints): arm_joint_4"], "rev": 0}}
    assert s["busy"] is False and s["error"] == ""
    assert s["limits"] == {"max_linear": 0.0, "max_angular": 0.0, "radius": 0.0, "joints": []}


def test_the_state_fits_its_message():
    from smabo_interfaces.msg import RobotState
    from smabo_ros.msgs import message, values

    robots = [{"name": "arm", "source": "arm", "stacks": {"nav": False, "plan": True}}]
    limits = {"mobile_robot": {"linear": 0.2}, "joints": {"j1": [-1.0, 1.0, None]}}
    s = robot_state({"name": "toy", "package": {}}, robots, ASSIGN, {"nav": True, "plan": False}, set(),
                    warnings={"nav": ["w"]}, revs={"nav": 2}, limits=limits)
    assert values(message(RobotState, s)) == s
    assert s["package"] == "toy" and s["robots"] == [{"name": "arm", "source": "arm", "nav": False, "plan": True}]


def test_unreadable_model():
    s = robot_state(None, [], ASSIGN, {"nav": False, "plan": False}, set(), error="no robot x")
    assert s["robot"] == "" and s["mount"] == "none" and s["error"] == "no robot x"


def test_a_stack_uses_only_a_model_that_has_it(shipped):
    assert check_assign("nav", "mobile")["name"] == "mobile"
    assert check_assign("plan", "arm")["name"] == "arm"
    with pytest.raises(rc.ConfigError, match="mobile base"):
        check_assign("nav", "arm")
    with pytest.raises(rc.ConfigError, match="an arm"):
        check_assign("plan", "mobile")
    with pytest.raises(rc.ConfigError, match="no stack"):
        check_assign("drive", "mobile")


def test_merged_model_of_the_running_stacks(shipped):
    base = rc.load("base")
    args = lambda en: rc.xacro_args(merged(ASSIGN, en, base))  # noqa: E731
    assert args({"nav": False, "plan": False}) == rc.xacro_args(base)
    assert args({"nav": True, "plan": False}) == rc.xacro_args(rc.load("mobile"))
    assert args({"nav": False, "plan": True}) == rc.xacro_args(rc.load("arm"))
    both = merged(ASSIGN, {"nav": True, "plan": True}, base)
    assert both["name"] == "mobile + arm"
    assert both["mount"] == "dg01d_e" and both["arm"] == {"model": "smabo_arm"}
    assert rc.stacks(both) == {"nav": True, "plan": True}


def test_plan_warnings():
    arm = {"connection": "servo", "joints": {"j1": (-1.5708, 1.5708)}, "actions": ["a/follow"]}
    assert plan_warnings(None, []) == [] and plan_warnings(arm, None) == []
    assert plan_warnings(arm, []) == ["the robot has no joint j1 (smabo-mcu's servos: add it to"
                                      " servos.joints in its settings)"]
    joint = {"name": "j1", "type": "revolute", "min": -1.570796, "max": 1.570796}
    assert plan_warnings(arm, [joint]) == []
    assert plan_warnings(arm, [{**joint, "min": 0}]) == [
        "j1: the URDF's range -90..90° is not the robot's 0..90°"]
    slide = {**arm, "joints": {"j1": (0.0, 0.2)}}
    assert plan_warnings(slide, [{**joint, "type": "prismatic", "min": 0, "max": 0.1}]) == [
        "j1: the URDF's range 0..200 mm is not the robot's 0..100 mm"]


def test_plan_warnings_with_its_own_driver():
    """smabo's joints do not matter to it; its driver must be there once MoveIt runs."""
    arm = {"connection": "driver", "joints": {"j1": (-3.0, 3.0)}, "actions": ["a/follow", "g/grip"]}
    assert plan_warnings(arm, [], set(), running=False) == []
    assert plan_warnings(arm, [], {"a/follow"}, running=True) == [
        "no driver serves g/grip yet: start the arm's ROS 2 driver"]
    assert plan_warnings(arm, [], {"a/follow", "g/grip"}, running=True) == []


def test_nav_warnings():
    nav = {"connection": "servo", "linear": 0.3, "angular": 1.5}
    assert nav_warnings(None, None, False) == [] == nav_warnings(nav, None, False)
    assert nav_warnings(nav, {"max_linear": 0.3, "max_angular": 1.5}, False) == []
    assert nav_warnings(nav, {"max_linear": 0.12, "max_angular": 1.5}, False) == [
        "Nav2 may drive at 0.3 m/s, but the robot's limit is 0.12 m/s: lower max_vel_x in nav2_params.yaml"]
    own = {**nav, "connection": "driver"}
    assert nav_warnings(own, {"max_linear": 0.1}, True) == []
    assert nav_warnings(own, None, False) == [
        "no driver takes /robot/cmd_vel yet: start the mobile robot's ROS 2 driver"]


def test_model_key(tmp_path):
    base = {"name": "a", "mount": "none", "breadboard": False, "hand": False, "arm": None}
    assert model_key(base) == model_key({**base, "name": "b"})
    assert model_key(base) != model_key({**base, "arm": {"model": "smabo_arm"}})
    # the robot's joint limits are in the URDF; its speed is not
    assert model_key(base) == model_key(base, {"mobile_robot": {"linear": 0.2}})
    assert model_key(base) != model_key(base, {"joints": {"j1": [-1, 1, None]}})
    src = tmp_path / "p.yaml"
    src.write_text("x")
    pkg = {**base, "package": {"kind": "plan"}, "source": str(src)}
    assert model_key(pkg)[:2] == ("package", str(src))


def test_shown_warnings():
    pkg = {"name": "my", "source": "/r/my.yaml", "package": {"kind": "plan"}}
    w = shown_warnings(pkg, {"nav": "mobile", "plan": "/r/my.yaml"}, {"nav": True, "plan": True})
    assert list(w) == ["nav"]
    assert shown_warnings({"name": "base"}, ASSIGN, {"nav": True, "plan": True}) == {}
