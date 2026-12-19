"""stack_runner: which model a stack runs with, from /robot/state."""

import pytest

pytest.importorskip("rclpy")  # stack_runner imports rclpy at the top

from smabo_ros.stack_runner import KEEP, launch_args, launch_env, wanted  # noqa: E402


def state(nav=True, plan=False, busy=False, nav_robot="mobile", plan_robot="arm"):
    return {"busy": busy,
            "stacks": {"nav": {"enabled": nav, "robot": nav_robot},
                       "plan": {"enabled": plan, "robot": plan_robot}}}


def test_runs_while_enabled_with_its_own_model():
    assert wanted(state(), "nav") == "mobile"
    assert wanted(state(), "plan") is None
    # both at once, each on its model
    assert [wanted(state(plan=True), s) for s in ("nav", "plan")] == ["mobile", "arm"]
    assert wanted(state(plan=True, plan_robot="my_arm.yaml"), "plan") == "my_arm.yaml"


def test_stopped_or_unknown_stops_and_busy_keeps():
    assert wanted(state(nav=False), "nav") is None
    assert wanted(state(nav_robot=""), "nav") is None
    assert wanted({}, "nav") is None
    assert wanted(state(busy=True), "nav") == KEEP


def test_launch_args_and_env():
    assert launch_args("plan", "arm") == ["ros2", "launch", "smabo_bringup", "plan.launch.py", "robot:=arm"]
    env = {"SMABO_MAP": "room_1", "ROS_DOMAIN_ID": "77"}
    # SMABO_MAP only on the first start
    assert launch_env(env, True) == env
    assert launch_env(env, False) == {"ROS_DOMAIN_ID": "77"}
    assert env["SMABO_MAP"] == "room_1"


def test_a_reload_restarts_on_the_same_model():
    s = state(plan=True, plan_robot="/home/me/smabo-robot/my_arm.yaml")
    first = wanted(s, "plan")
    s["stacks"]["plan"]["rev"] = 1
    again = wanted(s, "plan")
    assert first != again
    assert launch_args("plan", again)[-1] == "robot:=/home/me/smabo-robot/my_arm.yaml"


def test_the_robots_limits_go_to_the_launch_file():
    lim = {"base": {"linear": 0.2}}
    assert launch_args("nav", "mobile", lim)[-1] == 'limits:={"base": {"linear": 0.2}}'
    assert launch_args("nav", "mobile", {}) == launch_args("nav", "mobile")
    s = state()
    s["limits"] = lim
    assert wanted(s, "nav") == "mobile"          # new limits do not restart a running stack
