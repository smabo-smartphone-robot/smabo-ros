"""Differential-drive odometry: the same integration as smabo-mcu's (odom.py).

Used by odom_node with ``odom_source:=ros`` (the base's /odom not sent outside). Pure: ``integrate()`` returns plain pose/twist
values and odom_node builds the ROS messages. Wheel geometry, covariance and
frame names come from what the server tells of the robot (``/mobile_robot_info``, ``update_robot()``).

Both integrators are checked against smabo-protocol's odometry_cases.json
(test/odometry_cases.json here, tests/ in smabo-mcu), so change them together.
"""

import math

_BIG = 1e6   # variance for unmeasured DoF (z, roll, pitch)


def build_pose_covariance(cov_cfg: dict) -> list[float]:
    """Build the 36-element (6x6 row-major) pose covariance for nav_msgs/Odometry.

    Pure value→value; shared by every transport that emits nav_msgs/Odometry.
    """
    c = [0.0] * 36
    c[0]  = cov_cfg.get("pose_xx") or 0.001
    c[7]  = cov_cfg.get("pose_yy") or 0.001
    c[14] = _BIG
    c[21] = _BIG
    c[28] = _BIG
    c[35] = cov_cfg.get("pose_aa") or 0.001
    return c


def build_twist_covariance(cov_cfg: dict) -> list[float]:
    """Build the 36-element (6x6 row-major) twist covariance for nav_msgs/Odometry."""
    c = [0.0] * 36
    c[0]  = cov_cfg.get("twist_vv") or 0.001
    c[7]  = _BIG
    c[14] = _BIG
    c[21] = _BIG
    c[28] = _BIG
    c[35] = cov_cfg.get("twist_ww") or 0.001
    return c


class Odometry:
    """Stateful integrator returning raw pose/twist values (no message, no time).

    Call update_robot() when /mobile_robot_info changes and integrate() on each
    wheel-speed sample (WheelAngles, from the wheels' /joint_states); the caller turns the returned values into whatever message its
    transport needs.
    """

    def __init__(self) -> None:
        self.x     = 0.0
        self.y     = 0.0
        self.theta = 0.0
        self._robot: dict = {}

    def update_robot(self, robot: dict) -> None:
        """Wheel geometry / covariance / frame names, as in /mobile_robot_info (0 or empty: not told)."""
        self._robot = robot

    def integrate(self, v_left: float, v_right: float, dt: float) -> dict | None:
        """Integrate one wheel-velocity sample into the pose.

        Parameters
        ----------
        v_left, v_right : float
            Left / right wheel speed in m/s.
        dt : float
            Integration interval in seconds.

        Returns
        -------
        dict or None
            Raw pose/twist values plus covariance and frame names::

                {"x", "y", "theta", "vx", "wz",
                 "cov", "odom_frame", "base_frame"}

            or None if dt <= 0.  Time-stamping and message building are left to
            the caller (odom_node).
        """
        if dt <= 0:
            return None

        sep = self._robot.get("wheel_separation") or 0.13

        d_l = v_left  * dt
        d_r = v_right * dt
        d_center = (d_l + d_r) / 2.0
        d_theta  = (d_r - d_l) / sep

        self.x     += d_center * math.cos(self.theta + d_theta / 2.0)
        self.y     += d_center * math.sin(self.theta + d_theta / 2.0)
        self.theta += d_theta
        self.theta  = math.atan2(math.sin(self.theta), math.cos(self.theta))

        return {
            "x":          self.x,
            "y":          self.y,
            "theta":      self.theta,
            "vx":         d_center / dt,
            "wz":         d_theta  / dt,
            "cov":        self._robot.get("covariance") or {},
            "odom_frame": self._robot.get("odom_frame") or "odom",
            "base_frame": self._robot.get("base_frame") or "base_link",
        }


class WheelAngles:
    """The left and the right wheel's speeds from their angles in /joint_states.

    smabo-mcu sends each wheel's joint (``wheel_joints`` of /mobile_robot_info,
    left then right) with its angle in rad, counted since it started, as ROS 2's
    joint_state_broadcaster does. The speed is the change of the angle over the
    change of the stamp, times the wheel radius: a lost message does not lose
    the distance, which a speed alone would.
    """

    def __init__(self) -> None:
        self._last: tuple[float, float, float] | None = None    # left, right (rad), t (s)
        self._joints: tuple = ()

    def update(self, names, positions, t: float, joints=("left_wheel_joint", "right_wheel_joint"),
               radius: float = 0.03) -> tuple[float, float, float] | None:
        """One /joint_states (``name``, ``position``, stamp ``t`` in s): (v_left,
        v_right in m/s, dt in s), or None: it has not the two wheels, it is the
        first, or its stamp is not later than the last one's."""
        names, joints = list(names), tuple(joints[:2])
        if any(j not in names for j in joints):
            return None
        left, right = (float(positions[names.index(j)]) for j in joints)
        if joints != self._joints:                  # other wheels: start again
            self._joints, self._last = joints, None
        last = self._last
        if last is not None and t <= last[2]:
            return None
        self._last = (left, right, t)
        if last is None:
            return None
        dt = t - last[2]
        return (left - last[0]) * radius / dt, (right - last[1]) * radius / dt, dt

