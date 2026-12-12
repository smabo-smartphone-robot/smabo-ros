"""vio_odom_node's maths (no ROS needed): python3 -m pytest smabo_ros/test"""
import math

import numpy as np
import pytest

from smabo_ros.vio_odom_node import (
    CmdGate, HeightCheck, dither_factor, planar_base_pose, quat_to_matrix, reanchor, relative_pose, rpy_to_matrix,
)

# the phone in the front holder (smabo-sim measures the same in MuJoCo):
# device x down, y left, z forward; 5.8 cm ahead of and 5 cm above base_link
R_B_I = rpy_to_matrix(0.0, math.pi / 2, 0.0)
P_B_I = np.array([0.058, 0.0, 0.05])


def test_holder_axes():
    assert R_B_I == pytest.approx(np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]]), abs=1e-12)


def imu_pose_for(x, y, yaw):
    """Where the IMU is when base_link is at (x, y, yaw)."""
    r_g_b = rpy_to_matrix(0, 0, yaw)
    return r_g_b @ R_B_I, np.array([x, y, 0.0]) + r_g_b @ P_B_I


@pytest.mark.parametrize("pose", [(0, 0, 0), (1.2, -0.4, 0.7), (-2, 3, -2.9)])
def test_base_pose_undoes_the_holder(pose):
    r, p = imu_pose_for(*pose)
    x, y, yaw = planar_base_pose(r, p, R_B_I, P_B_I)
    assert (x, y) == pytest.approx(pose[:2], abs=1e-9)
    assert math.cos(yaw - pose[2]) == pytest.approx(1.0)


def test_relative_pose_anchors_the_start():
    start = (1.0, 2.0, math.pi / 2)
    assert relative_pose(start, start) == pytest.approx((0, 0, 0), abs=1e-12)
    # 1 m ahead of a robot facing +y
    assert relative_pose(start, (1.0, 3.0, math.pi / 2)) == pytest.approx((1, 0, 0), abs=1e-12)


def test_quaternion_matches_rpy():
    yaw = 0.8
    assert quat_to_matrix(0, 0, math.sin(yaw / 2), math.cos(yaw / 2)) == pytest.approx(rpy_to_matrix(0, 0, yaw))


@pytest.mark.parametrize("pose,last", [
    ((0.0, 0.0, 0.0), (1.2, -0.4, 2.0)),
    ((3.0, -1.0, -2.5), (0.5, 0.7, 0.3)),
    ((-0.2, 0.1, 3.1), (-2.0, 1.5, -3.0)),
])
def test_reanchor_continues_from_the_last_pose(pose, last):
    # OpenVINS restarted: its new frame puts the robot at ``pose``; odom must stay at ``last``
    x, y, yaw = relative_pose(reanchor(pose, last), pose)
    assert (x, y) == pytest.approx(last[:2], abs=1e-9)
    assert math.cos(yaw - last[2]) == pytest.approx(1.0, abs=1e-12)


def test_reanchor_then_motion_is_in_the_robot_frame():
    # after re-anchoring, driving 1 m forward in the new VIO frame moves odom 1 m along the robot's heading
    pose, last = (2.0, 2.0, 1.0), (0.0, 0.0, math.pi / 2)
    origin = reanchor(pose, last)
    moved = (pose[0] + math.cos(pose[2]), pose[1] + math.sin(pose[2]), pose[2])
    assert relative_pose(origin, moved)[:2] == pytest.approx((0.0, 1.0), abs=1e-9)


def test_gate_is_closed_until_vio_runs():
    g = CmdGate(stale_after=0.5, cancel_after=2.0)          # no grace
    assert not g.allow(0.0)
    assert g.allow(0.0, moving=False)    # stopping always passes
    assert g.check(10.0) is None          # never opened: nothing to report


def test_gate_lets_the_first_drive_start_for_grace():
    # OpenVINS with zero-velocity updates has no pose until the robot moves
    g = CmdGate(stale_after=0.5, cancel_after=2.0, grace=1.5)
    assert g.allow(5.0, moving=False) and g.check(5.0) is None   # stops do not start the clock
    assert g.allow(10.0) and g.allow(11.4)                        # drive for up to 1.5 s
    assert g.check(11.4) is None
    assert g.on_pose(11.2) and g.state == "live"                  # VIO started
    assert g.allow(11.5) and g.check(11.6) is None


def test_gate_stops_a_drive_that_brings_no_pose():
    g = CmdGate(stale_after=0.5, cancel_after=2.0, grace=1.5)
    assert g.allow(10.0)
    assert not g.allow(11.6)
    assert g.check(11.6) == "no_start"    # stop + cancel the goal, once
    assert g.check(12.0) is None
    assert g.allow(20.0)                  # a new goal may try again
    assert g.check(21.5) == "no_start"


def test_gate_waits_for_the_slow_down_after_a_loss_then_lets_the_next_goal_try():
    g = CmdGate(stale_after=0.5, cancel_after=2.0, grace=1.5, quiet=1.0)
    g.on_pose(0.0)
    assert g.check(2.1) == "cancel"
    # the velocity smoother keeps sending its slow-down after the cancel
    assert not g.allow(2.2) and not g.allow(2.9)
    # a goal sent right away drives on without a break: it still gets its try
    assert g.allow(3.2) and g.allow(4.6)
    assert g.check(4.8) == "no_start"


def test_gate_after_a_failed_try_waits_for_the_drive_to_end():
    g = CmdGate(stale_after=0.5, cancel_after=2.0, grace=1.5, quiet=1.0)
    assert g.allow(0.0) and g.check(1.6) == "no_start"
    # the goal's cancel did not work: it keeps driving, and gets no new try
    assert not any(g.allow(1.6 + i * 0.05) for i in range(100))
    assert g.allow(8.0)                   # 1 s of quiet: a new goal may drive


def test_gate_lose_goes_down_at_once_without_a_cancel_event():
    g = CmdGate(stale_after=0.5, cancel_after=2.0, grace=1.5, quiet=1.0)
    g.on_pose(0.0)
    g.lose(0.1)
    assert g.state == "down" and not g.allow(0.2) and not g.allow(1.0)
    assert g.check(3.0) is None           # no "stop" / "cancel" for a goal sent meanwhile
    assert g.allow(3.0)


def test_gate_after_a_loss_a_new_drive_may_restart_vio():
    g = CmdGate(stale_after=0.5, cancel_after=2.0, grace=1.5)
    g.on_pose(0.0)
    assert g.check(0.6) == "stop" and not g.allow(1.0)            # held, not driven
    assert g.check(2.1) == "cancel" and g.state == "down"
    assert not g.allow(2.5)                                       # right after the cancel: no
    assert g.allow(30.0)                                          # the next goal drives
    assert g.on_pose(30.4) and g.allow(30.5)


def test_gate_holds_on_a_short_gap_and_carries_on():
    g = CmdGate(stale_after=0.5, cancel_after=2.0)
    g.on_pose(1.0)
    assert g.allow(1.3) and g.check(1.3) is None
    assert not g.allow(1.6)
    assert g.check(1.6) == "stop"          # held, once
    assert g.check(1.7) is None
    assert g.on_pose(1.8)                 # poses resume within cancel_after: no cancel
    assert g.allow(1.9)
    assert g.check(3.5) == "stop"         # a later gap is a new hold
    assert g.check(5.0) == "cancel"


def test_gate_cancels_once_when_vio_stays_away():
    g = CmdGate(stale_after=0.5, cancel_after=2.0)
    g.on_pose(0.0)
    assert g.check(0.6) == "stop"
    assert g.check(1.9) is None
    assert g.check(2.1) == "cancel"
    assert g.check(10.0) is None
    assert g.on_pose(20.0)                # back after the restart
    assert g.allow(20.2)


def test_gate_late_check_goes_straight_to_cancel():
    g = CmdGate(stale_after=0.5, cancel_after=2.0)
    g.on_pose(0.0)
    assert g.check(3.0) == "cancel"
    assert g.check(4.0) is None


def test_dither_alternates_up_and_down_each_half_period():
    assert dither_factor(0.2, 0.3, 2.0) == pytest.approx(1.3)
    assert dither_factor(1.2, 0.3, 2.0) == pytest.approx(0.7)
    assert dither_factor(2.2, 0.3, 2.0) == pytest.approx(1.3)
    # the mean speed over a period stays the same
    ts = np.arange(0.0, 2.0, 0.05)
    assert np.mean([dither_factor(t, 0.3, 2.0) for t in ts]) == pytest.approx(1.0)


def test_dither_off():
    assert dither_factor(0.2, 0.0, 2.0) == 1.0
    assert dither_factor(0.2, 0.3, 0.0) == 1.0


def test_height_check_ignores_a_slow_drift():
    # a working OpenVINS in smabo-sim: +5 cm over 134 s (rm8), never fast
    h = HeightCheck(0.08, window=20.0, settle=3.0)
    assert not any(h.update(i * 0.1, 0.10 + 0.05 * i / 1340 + (0.005 if i % 2 else -0.005))
                   for i in range(1341))


def test_height_check_fires_once_on_a_jump():
    h = HeightCheck(0.08, window=20.0, settle=3.0)
    for i in range(300):                               # 30 s level: 0.10 +/- 1 cm
        assert not h.update(i * 0.1, 0.10 + (0.01 if i % 2 else -0.01))
    assert not h.update(30.0, 0.17)                    # 7-8 cm span: within the limit
    assert h.update(31.0, 0.20)                        # 10-11 cm within 20 s: broken
    assert h.moved == pytest.approx(0.11, abs=1e-9)
    assert not h.update(31.1, 0.50)                    # only once


def test_height_check_forgets_heights_older_than_the_window():
    h = HeightCheck(0.08, window=20.0, settle=0.0)
    assert not h.update(0.0, 0.00)
    assert not h.update(10.0, 0.04)
    assert not h.update(25.0, 0.10)                    # 0.00 is 25 s old: span 0.04..0.10 = 6 cm
    assert h.update(26.0, 0.01)                        # 0.10..0.01 = 9 cm within 20 s

def test_height_check_settles_before_judging_and_resets():
    h = HeightCheck(0.05, window=20.0, settle=3.0)
    assert not h.update(0.0, 0.0)
    assert not h.update(1.0, 0.5)                     # still settling: not judged
    assert not h.update(3.0, 0.0)
    h.reset()
    assert not h.update(10.0, 0.4)                    # a new frame settles again
    assert not h.update(13.0, -0.20)
    assert not h.update(13.5, -0.24)
    assert h.update(14.0, -0.26)


def test_height_check_off():
    h = HeightCheck(0.0)
    assert not any(h.update(t, z) for t, z in [(0, 0.0), (5, 1.0), (10, -1.0)])
