"""trajectory_goal: which goals are refused, and when the arm has arrived."""

import math

from smabo_ros import trajectory_goal as tg

KNOWN = {"a", "b"}


def test_goals_that_cannot_be_followed():
    ok = [([0.0, 0.1], 0.0), ([0.2, 0.3], 1.0)]
    assert tg.invalid(["a", "b"], ok, KNOWN) is None
    assert tg.invalid(["a", "x"], ok, KNOWN)[0] == tg.INVALID_JOINTS
    assert "joint_states" in tg.invalid(["a", "b"], ok, set())[1]
    assert tg.invalid([], ok, KNOWN)[0] == tg.INVALID_JOINTS
    assert tg.invalid(["a", "a"], ok, KNOWN)[0] == tg.INVALID_JOINTS
    assert tg.invalid(["a", "b"], [], KNOWN)[0] == tg.INVALID_GOAL
    assert tg.invalid(["a", "b"], [([0.0], 1.0)], KNOWN)[0] == tg.INVALID_GOAL
    assert tg.invalid(["a", "b"], [([0.0, math.nan], 1.0)], KNOWN)[0] == tg.INVALID_GOAL
    assert tg.invalid(["a", "b"], ok[::-1], KNOWN)[0] == tg.INVALID_GOAL


def test_tolerances_of_the_goal_and_the_default():
    tol = tg.tolerances(["a", "b", "c"], {"b": 0.2, "c": -1.0}, 0.05)
    assert tol == {"a": 0.05, "b": 0.2, "c": math.inf}


def test_arrived_or_not():
    goal, tol = {"a": 1.0, "b": 0.0}, {"a": 0.05, "b": math.inf}
    assert tg.off_goal(goal, {"a": 1.04, "b": 3.0}, tol) == {}
    off = tg.off_goal(goal, {"a": 0.5}, tol)
    assert off == {"a": -0.5} and "a is -0.500 rad" in tg.why(off, tol)
    off = tg.off_goal(goal, {}, tol)
    assert off == {"a": None} and "/joint_states" in tg.why(off, tol)
