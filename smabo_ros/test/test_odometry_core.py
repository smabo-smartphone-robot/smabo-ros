"""odometry_core against smabo-protocol's odometry_cases.json (smabo-app's
odometry.dart is checked against the same file): python3 -m pytest smabo_ros/test"""
import json
import pathlib

import pytest

from smabo_ros.odometry_core import Odometry, build_pose_covariance, build_twist_covariance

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
