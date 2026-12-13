"""robot_manager: /robot/state, the model a stack may use, the merged URDF model."""

import os

import pytest

pytest.importorskip("rclpy")  # robot_manager imports rclpy at the top

from smabo_ros import robot_config as rc  # noqa: E402
from smabo_ros.robot_manager import check_assign, merged, robot_state  # noqa: E402

ROBOTS = os.path.join(os.path.dirname(__file__), "..", "..", "smabo_description", "robots")
ASSIGN = {"nav": "mobile", "plan": "arm"}


@pytest.fixture
def shipped(monkeypatch):
    real = rc.load
    monkeypatch.setattr(rc, "load", lambda src, d=None: real(src, d or ROBOTS))


def test_state_per_stack():
    cfg = {"name": "mobile + arm", "mount": "dg01d_e", "breadboard": True, "hand": False,
           "arm": {"model": "smabo_arm"}}
    s = robot_state(cfg, [], ASSIGN, {"nav": True, "plan": False}, {"bt_navigator", "nav_runner"})
    assert s["robot"] == "mobile + arm" and s["model"]["arm"] == "true"
    assert s["stacks"] == {
        "nav": {"robot": "mobile", "enabled": True, "available": True, "running": True},
        "plan": {"robot": "arm", "enabled": False, "available": False, "running": False}}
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
