"""device_link: a ROS 2 driver as a device of the server (no ROS needed)."""
import pytest

from smabo_ros_bridge import device_link as dl

J = {"type": "revolute", "min": -1.5, "max": 1.5, "enabled": True, "reads_position": True}
DRIVER = {"has_mobile_robot": True, "mobile_robot": {"enabled": True, "max_linear": 0.2, "max_angular": 1.0},
          "joints": [{**J, "name": "a", "max_speed": 0.5}, {**J, "name": "b"},
                     {**J, "name": "grip", "type": "prismatic", "min": 0.0, "max": 0.04}],
          "controllers": [{"action": "arm/follow", "type": "FollowJointTrajectory", "joints": ["a", "b"]},
                          {"action": "hand/cmd", "type": "GripperCommand", "joints": ["grip"]}], "arms": []}


def cmd(**want):
    return {"joint_names": list(want), "points": [{"positions": list(want.values())}]}


def test_only_the_part_whose_driver_is_there():
    assert dl.ready(DRIVER, False, False, set()) is None
    arm = dl.ready(DRIVER, False, False, {"arm/follow"})
    assert arm["mobile_robot"] is None and [j["name"] for j in arm["joints"]] == ["a", "b"]
    base = dl.ready(DRIVER, True, True, set())
    assert base["mobile_robot"]["measured"] is True and base["joints"] == []


def test_first_frames():
    f = dl.first_frames(dl.ready(DRIVER, True, False, set()), "c", "1", "p1")
    subs = [x["topic"] for x in f if x["op"] == "subscribe"]
    assert {"/cmd_vel", "/joint_trajectory"} <= set(subs)        # what a device reads
    f = f[len(subs):]
    assert f[0]["topic"] == "/hello"
    assert f[1]["msg"]["program"] == "p1"
    assert [x["topic"] for x in f[2:]] == ["/mobile_robot_info"]   # no joints to speak of


def test_what_is_added_needs_no_new_connection():
    base, arm = dl.ready(DRIVER, True, False, set()), dl.ready(DRIVER, False, False, {"arm/follow"})
    both = dl.ready(DRIVER, True, True, {"arm/follow"})
    assert dl.only_adds(base, both) and dl.only_adds(arm, both)
    assert not dl.only_adds(both, base) and not dl.only_adds(both, arm)
    assert not dl.only_adds(None, base) and not dl.only_adds(base, None)


def test_the_mobile_robot_stays_within_its_limits_and_stops_when_commands_end():
    b = dl.DriveLink(DRIVER["mobile_robot"])
    assert b.command({"linear": {"x": 1.0}, "angular": {"z": -3}}, 10.0) == (0.2, -1.0)
    assert not b.overdue(10.4)
    assert b.overdue(10.6) and not b.overdue(10.7)   # once
    b.command({"linear": {"x": 0.1}}, 11.0)
    assert b.command({}, 11.1) == (0.0, 0.0)
    assert not b.overdue(20.0) and not b.lost()      # it was told to stop
    b.command({"linear": {"x": 0.1}}, 21.0)
    assert b.lost()


def test_the_arm_moves_at_a_limited_speed_from_where_it_is():
    a = dl.ArmLink(DRIVER)
    a.command(cmd(a=1.0))
    assert a.due(0.0) == []                          # where it is, is not known yet
    assert a.joint_states(["a", "b", "other"], [0.0, 0.3, 9.0]) == {"name": ["a", "b"], "position": [0.0, 0.3]}
    assert a.joint_states(["other"], [1.0]) is None
    (g,) = a.due(0.0)
    assert g["joints"] == ["a", "b"] and g["positions"] == [1.0, 0.3]
    assert g["seconds"] == pytest.approx(2.0)        # 1 rad at 0.5 rad/s
    assert a.due(0.1) == []                          # sent once


def test_a_second_joint_does_not_stop_the_first():
    a = dl.ArmLink(DRIVER)
    a.joint_states(["a", "b"], [0.0, 0.0])
    a.command(cmd(a=1.0))
    a.due(0.0)
    a.joint_states(["a", "b"], [0.25, 0.0])
    a.command(cmd(b=0.2))
    assert a.due(0.05) == []                         # not more often than needed
    assert a.due(0.5)[0]["positions"] == [1.0, 0.2]
    a.joint_states(["a", "b"], [0.9, 0.2])
    a.command(cmd(b=0.0))
    assert a.due(60.0)[0]["positions"] == [0.9, 0.0]  # long over: a stays where it is


def test_range_gripper_and_a_lost_server():
    a = dl.ArmLink(DRIVER)
    a.joint_states(["a", "b", "grip"], [0.0, 0.0, 0.0])
    a.command(cmd(a=9.0, grip=0.02))
    arm, hand = a.due(0.0)
    assert arm["positions"][0] == 1.5
    assert hand["type"] == "GripperCommand" and hand["seconds"] == pytest.approx(0.4)
    a.command(cmd(a=0.0))
    a.lost()
    assert a.due(5.0) == []


def test_the_arm_is_told_once_all_its_joints_can_move():
    step = {"xyz": [0.0] * 3, "rpy": [0.0] * 3, "axis": [0.0] * 3}
    arm = {"name": "arm", "steps": [{**step, "joint": "a"}, {**step, "joint": ""}, {**step, "joint": "b"}]}
    with_arm = {**DRIVER, "arms": [arm]}
    assert dl.ready(with_arm, False, False, {"arm/follow"})["arms"] == [arm]
    assert dl.ready(with_arm, True, False, {"hand/cmd"})["arms"] == []


def test_no_speed_limit_told():
    assert dl.DriveLink({"max_linear": 0.0}).command({"linear": {"x": 1.0}}, 0.0) == (1.0, 0.0)
