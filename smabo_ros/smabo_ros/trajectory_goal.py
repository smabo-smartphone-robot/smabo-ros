"""Did the joints get there? What FollowJointTrajectory asks of its server: pure logic, no ROS.

The goal may bring its own tolerances (control_msgs/JointTolerance): 0 or left out means
this server's default, below 0 any position will do.
"""

import math

SUCCESSFUL, INVALID_GOAL, INVALID_JOINTS, GOAL_TOLERANCE_VIOLATED = 0, -1, -2, -5


def invalid(joint_names: list[str], points: list[tuple[list[float], float]],
            known: set[str]) -> tuple[int, str] | None:
    """(error code, why) for a trajectory that cannot be followed, else None.

    ``points``: (positions, seconds from the start) each. ``known``: the robot's joints.
    """
    if not joint_names or len(set(joint_names)) != len(joint_names):
        return INVALID_JOINTS, "the trajectory names no joints, or one twice"
    unknown = [j for j in joint_names if j not in known]
    if unknown:
        have = ", ".join(sorted(known)) or "none (nothing arrives on /joint_states)"
        return INVALID_JOINTS, f"the robot has no joint {', '.join(unknown)}; it has: {have}"
    if not points:
        return INVALID_GOAL, "the trajectory has no points"
    last = -1.0
    for i, (positions, t) in enumerate(points):
        if len(positions) != len(joint_names) or not all(map(math.isfinite, positions)):
            return INVALID_GOAL, f"point {i} does not give a position for each joint"
        if t <= last:
            return INVALID_GOAL, f"point {i} is not later than the one before it"
        last = t
    return None


def tolerances(joint_names: list[str], asked: dict[str, float], default: float) -> dict[str, float]:
    """How far each joint may end from its goal (inf: anywhere)."""
    out = {}
    for j in joint_names:
        t = asked.get(j, 0.0)
        out[j] = math.inf if t < 0 else (t or default)
    return out


def off_goal(goal: dict[str, float], actual: dict[str, float], tolerance: dict[str, float]) -> dict[str, float | None]:
    """The joints not at the goal, each with how far off it is (None: no reading)."""
    out: dict[str, float | None] = {}
    for j, want in goal.items():
        if math.isinf(tolerance[j]):
            continue
        if j not in actual:
            out[j] = None
        elif abs(actual[j] - want) > tolerance[j]:
            out[j] = actual[j] - want
    return out


def why(off: dict[str, float | None], tolerance: dict[str, float]) -> str:
    return "; ".join(
        f"{j}: no position on /joint_states" if d is None
        else f"{j} is {d:+.3f} rad from its goal (tolerance {tolerance[j]:.3f})"
        for j, d in off.items())
