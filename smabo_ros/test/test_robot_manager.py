"""robot_manager: /robot/state, the model a stack may use, the merged URDF model."""

import os

import pytest

pytest.importorskip("rclpy")  # robot_manager imports rclpy at the top

from smabo_ros import robot_config as rc  # noqa: E402
from smabo_ros.robot_manager import (  # noqa: E402
    check_assign, merged, model_key, plan_warnings, robot_state, shown_warnings)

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
                    warnings={"plan": ["not ESP32 servos (servos.joints): arm_joint_4"]})
    assert s["robot"] == "mobile + arm" and s["model"]["arm"] == "true"
    assert s["stacks"] == {
        "nav": {"robot": "mobile", "enabled": True, "available": True, "running": True, "warnings": [],
                "rev": 0},
        "plan": {"robot": "arm", "enabled": False, "available": False, "running": False,
                 "warnings": ["not ESP32 servos (servos.joints): arm_joint_4"], "rev": 0}}
    assert s["busy"] is False and s["error"] == ""


def test_unreadable_model():
    s = robot_state(None, [], ASSIGN, {"nav": False, "plan": False}, set(), error="no robot x")
    assert s["robot"] == "" and s["model"] == {} and s["error"] == "no robot x"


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
    joints = {"j1": (-1.5708, 1.5708)}
    assert plan_warnings(None, {"servos": {}}) == [] and plan_warnings(joints, None) == []
    assert plan_warnings(joints, {"servos": {"joints": {}}}) == [
        "no servo j1 in the ESP32's settings (servos.joints)"]
    assert plan_warnings(joints, {"servos": {"joints": {"j1": {
        "min_angle": -90, "max_angle": 90}}}}) == []
    assert plan_warnings(joints, {"servos": {"joints": {"j1": {
        "min_angle": 0, "max_angle": 90}}}}) == [
        "j1: the URDF's range -90..90° is not the servo's 0..90°"]


def test_model_key(tmp_path):
    base = {"name": "a", "mount": "none", "breadboard": False, "hand": False, "arm": None}
    assert model_key(base) == model_key({**base, "name": "b"})
    assert model_key(base) != model_key({**base, "arm": {"model": "smabo_arm"}})
    src = tmp_path / "p.yaml"
    src.write_text("x")
    pkg = {**base, "package": {"kind": "plan"}, "source": str(src)}
    assert model_key(pkg)[:2] == ("package", str(src))


def test_shown_warnings():
    pkg = {"name": "my", "source": "/r/my.yaml", "package": {"kind": "plan"}}
    w = shown_warnings(pkg, {"nav": "mobile", "plan": "/r/my.yaml"}, {"nav": True, "plan": True})
    assert list(w) == ["nav"]
    assert shown_warnings({"name": "base"}, ASSIGN, {"nav": True, "plan": True}) == {}
