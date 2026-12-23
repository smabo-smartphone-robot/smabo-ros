"""odometry_core against smabo-protocol's odometry_cases.json (smabo-mcu's
odom.py is checked against the same file): python3 -m pytest smabo_ros/test"""
import json
import pathlib

import pytest

from smabo_ros.odometry_core import Odometry, WheelAngles, build_pose_covariance, build_twist_covariance

CASES = json.loads((pathlib.Path(__file__).resolve().parent / "odometry_cases.json").read_text(encoding="utf-8"))


@pytest.mark.parametrize("case", CASES["cases"], ids=lambda c: c["name"])
def test_same_odometry_as_smabo_app(case):
    odom = Odometry()
    odom.update_robot(case["mobile_robot"])
    for i, ((left, right, dt), e) in enumerate(zip(case["steps"], case["expected"])):
        r = odom.integrate(left, right, dt)
        if e is None:
            assert r is None, f"step {i}"
            continue
        for k in ("x", "y", "theta", "vx", "wz"):
            assert r[k] == pytest.approx(e[k], abs=1e-9), f"step {i} {k}"
        assert (r["odom_frame"], r["base_frame"]) == (e["odom_frame"], e["base_frame"])
        assert build_pose_covariance(r["cov"]) == pytest.approx(e["pose_covariance"])
        assert build_twist_covariance(r["cov"]) == pytest.approx(e["twist_covariance"])


def test_wheel_speeds_come_from_the_change_of_the_wheel_angles():
    w = WheelAngles()
    names = ["neck", "left_wheel_joint", "right_wheel_joint"]
    assert w.update(names, [0.3, 1.0, 2.0], 10.0) is None                 # the first: nothing to compare
    v_l, v_r, dt = w.update(names, [0.3, 1.5, 1.0], 10.5, radius=0.1)
    assert (v_l, v_r, dt) == pytest.approx((0.1, -0.2, 0.5))
    assert w.update(names, [0.3, 1.6, 1.0], 10.5) is None                 # not later
    assert w.update(["neck"], [0.2], 11.0) is None                         # a servo's
    assert w.update(["fl_wheel_joint", "fr_wheel_joint"], [0.0, 0.0], 12.0, joints=("fl_wheel_joint", "fr_wheel_joint")) is None
    assert w.update(["fl_wheel_joint", "fr_wheel_joint"], [1.0, 1.0], 13.0,
                    joints=("fl_wheel_joint", "fr_wheel_joint"), radius=0.05) == pytest.approx((0.05, 0.05, 1.0))

