"""robot_limits: /mobile_robot_info and /joint_info → Nav2's parameters, the URDF and MoveIt's limits."""

import os
import xml.etree.ElementTree as ET

import pytest
import yaml

from smabo_ros import robot_limits as rl

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
ROBOT = {"enabled": True, "max_linear": 0.21, "max_angular": 1.2,
         "front": 0.07, "back": 0.075, "left": 0.08, "right": 0.08}
JOINT = {"name": "j1", "min": -1.0, "max": 0.5, "max_speed": 1.5708}


def shipped(*path):
    with open(os.path.join(ROOT, *path), encoding="utf-8") as f:
        return yaml.safe_load(f)


def test_limits_take_only_what_the_robot_tells():
    assert rl.limits(None, None) == {} == rl.limits({}, [])
    lim = rl.limits(ROBOT, [JOINT, {"name": "free", "min": 0, "max": 1}, {"name": "bad", "min": 1, "max": 1}, 3])
    assert lim == {"mobile_robot": {"linear": 0.21, "angular": 1.2, "radius": 0.11},
                   "joints": {"j1": [-1.0, 0.5, 1.5708], "free": [0.0, 1.0, None]}}
    assert rl.limits({"max_linear": 0, "max_angular": "x", "front": 1}, None) == {}
    assert rl.for_stack(lim, "nav") == {"mobile_robot": lim["mobile_robot"]}
    assert rl.for_stack({}, "plan") == {}
    assert rl.loads(rl.dumps(lim)) == lim and rl.loads("") == {} == rl.loads("{")
    assert rl.from_msg_values(rl.to_msg_values(lim)) == lim and rl.from_msg_values(rl.to_msg_values({})) == {}


def numbers(doc, path=()):
    for k, v in (doc.items() if isinstance(doc, dict) else enumerate(doc)):
        if isinstance(v, (dict, list)):
            yield from numbers(v, (*path, k))
        else:
            yield (*path, k), v


def test_the_shipped_nav2_params_follow_the_robot():
    params = shipped("smabo_navigation", "config", "nav2_params.yaml")
    assert rl.fit_nav2(params, {}) == params
    # the robot's defaults change nothing
    assert rl.fit_nav2(params, {"mobile_robot": {"linear": 0.3, "angular": 1.5, "radius": 0.11}}) == params
    fit = rl.fit_nav2(params, {"mobile_robot": {"linear": 0.1, "angular": 0.6, "radius": 0.2}})
    diff = {".".join(map(str, k)).replace("ros__parameters.", ""): v
            for (k, v), (_, old) in zip(numbers(fit), numbers(params)) if v != old}
    assert diff == {
        "controller_server.FollowPath.rotate_to_heading_angular_vel": 0.6,
        "controller_server.FollowPath.max_vel_x": 0.1,
        "controller_server.FollowPath.max_vel_theta": 0.6,
        "controller_server.FollowPath.max_speed_xy": 0.1,
        "controller_server.FollowPath.min_speed_theta": 0.6,
        "local_costmap.local_costmap.robot_radius": 0.2,
        "local_costmap.local_costmap.inflation_layer.inflation_radius": 0.38,
        "global_costmap.global_costmap.robot_radius": 0.2,
        "global_costmap.global_costmap.inflation_layer.inflation_radius": 0.38,
        "velocity_smoother.max_velocity.0": 0.1, "velocity_smoother.max_velocity.2": 0.6,
        "velocity_smoother.min_velocity.0": -0.1, "velocity_smoother.min_velocity.2": -0.6}


def test_a_faster_robot_does_not_raise_the_tuned_speeds():
    params = shipped("smabo_navigation", "config", "nav2_params.yaml")
    assert rl.fit_nav2(params, {"mobile_robot": {"linear": 2.0, "angular": 9.0}}) == params


URDF = """<robot name="r"><joint name="j1" type="revolute"><limit lower="-1.5708" upper="1.5708" effort="0.2" velocity="2.0"/></joint>
<joint name="other" type="revolute"><limit lower="-1" upper="1" effort="1" velocity="1"/></joint><joint name="f" type="fixed"/></robot>"""


def limit(urdf, name):
    return ET.fromstring(urdf).find(f"joint[@name='{name}']/limit").attrib


def test_the_urdf_gets_the_robots_ranges():
    assert rl.fit_urdf(URDF, {}) == URDF
    out = rl.fit_urdf(URDF, rl.limits(None, [JOINT, {"name": "f", "min": 0, "max": 1}]))
    assert limit(out, "j1") == {"lower": "-1.0", "upper": "0.5", "effort": "0.2", "velocity": "1.5708"}
    assert limit(out, "other") == limit(URDF, "other")
    fast = rl.fit_urdf(URDF, rl.limits(None, [{**JOINT, "max_speed": 9}]))
    assert limit(fast, "j1")["velocity"] == "2.0"


def test_moveit_plans_no_faster_than_the_robot():
    doc = shipped("smabo_moveit_config", "config", "joint_limits.yaml")
    out = rl.fit_joint_limits(doc, {"joints": {"arm_joint_1": [-1, 1, 1.5], "arm_joint_2": [-1, 1, None],
                                               "head_pan": [-1, 1, 5.0]}})
    v = {k: j["max_velocity"] for k, j in out["joint_limits"].items()}
    assert v == {"arm_joint_1": 1.5, "arm_joint_2": 2.0, "arm_joint_3": 2.0, "arm_joint_4": 2.0, "head_pan": 2.0, "head_tilt": 2.0}
    assert doc["joint_limits"]["arm_joint_1"]["max_velocity"] == 2.0


@pytest.mark.parametrize("used,n", [(None, 0), ({}, 1), ({"mobile_robot": {"linear": 0.21, "angular": 1.2, "radius": 0.11}}, 0),
                                    ({"mobile_robot": {"linear": 0.3}}, 1)])
def test_a_stack_started_with_other_limits_is_told(used, n):
    assert len(rl.changed(used, rl.limits(ROBOT, None), "nav")) == n
    assert rl.changed(used, {}, "nav") == []
