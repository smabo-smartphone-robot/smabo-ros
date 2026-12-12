"""Visual-inertial odometry (OpenVINS) -> /odom and odom -> base_link for Nav2.

OpenVINS (ov_msckf, a separate GPL-3.0 program run unmodified, see
docker/Dockerfile) estimates the pose of the phone's IMU from the phone camera
(/camera/image_raw) and IMU (/imu/data). It publishes that pose on
/ov_msckf/odomimu (nav_msgs/Odometry) in its own ``global`` frame: z up along
gravity, origin and yaw wherever it initialised. This node turns it into what
Nav2 expects from a wheel odometry, so a robot without wheel encoders can
navigate:

  * the pose of base_link, not of the IMU: the phone's place in the front
    holder (``imu_xyz``, ``imu_rpy``: imu_link in base_link) is undone;
  * planar: x, y and yaw only (z, roll and pitch dropped) for the 2D stack;
  * anchored so base_link starts at the odom origin facing +x;
  * published as /odom and on TF as odom -> base_link (``publish_tf``), or,
    with an EKF (vio.launch.py: robot_localization fuses it with the phone's
    IMU and publishes /odom + TF), on ``odom_topic`` only;
  * continuous when OpenVINS restarts (vio.launch.py respawns it): after a
    gap of ``reset_gap`` seconds it carries on from the last pose. With
    ``fused_topic`` (the EKF's /odom) the first pose is put where the fused
    odometry has the robot, and after a restart the heading comes from it, so
    the turns the IMU saw while VIO was silent are kept.

It also guards the drive (``cmd_in``, set by nav.launch.py with odom:=vio):
Nav2's velocity commands come in on ``cmd_in`` and go on to ``cmd_out``
(/cmd_vel) while VIO is alive: without odometry Nav2 would keep driving on the
last pose. When no pose has come for ``stale_after`` seconds the robot gets one
zero command and is held (a busy host can delay OpenVINS that long; the goal
goes on when the poses resume); after ``cancel_after`` seconds (OpenVINS
crashed or is re-initialising) Nav2's goals are cancelled too. OpenVINS with
zero-velocity updates publishes no pose until the robot first moves, so before
the first pose (and after a loss) a drive may start for ``grace`` seconds; if
VIO does not come in that time the robot is stopped and the goal cancelled
(see ``CmdGate``). Teleop (/web/cmd_vel) does not pass through here.

The guard can also dither the drive (``dither``, 0 = off): the commands that
pass are scaled by 1 + dither and 1 - dither in turn, each for half of
``dither_period``. Linear and angular speed are scaled together, so the path's
curvature and the mean speed stay the same. Monocular VIO gets its scale from
the accelerometer, and at a constant speed there is almost no acceleration: in
smabo-sim OpenVINS put the distance 8-12 % too long when driving at constant
speeds, and within 2 % with +/-30 % dither every second (+/-15 %: up to 9 %).

It also watches for a broken filter (``z_limit``, 0 = off). The robot drives
on the floor, so the height (z) of the IMU in OpenVINS' frame should hardly
move. A working OpenVINS still lets it creep: in smabo-sim up to 5 cm over a
9-14 m drive (0.3-0.5 cm per metre) while x and y stayed within a few cm, so
the check looks at how far the height moves within ``z_window`` seconds, not
at its distance from the start. In smabo-sim OpenVINS sometimes went wrong (4
of 45 saved runs; the cause is not known): then the height moved by 13-77 cm
within 10 s, and "over 8 cm within 20 s" fired 0-13 s after the position
error passed 30 cm; in the 41 other runs the height never moved more than
3.7 cm within 30 s. The first ``z_settle`` seconds are not judged. When the
height moves more than ``z_limit`` the poses are dropped, the
robot is stopped and the goals cancelled, and ``restart_cmd`` is run to end
OpenVINS (vio.launch.py respawns it); /odom then continues from the last pose
as after any restart. Without ``restart_cmd`` it only stops the robot. On a
real floor (slopes, a noisy phone IMU) the limit may need to be larger.

The pure maths (``planar_base_pose``), the gate (``CmdGate``) and the height
check (``HeightCheck``) have no ROS dependency so they can be tested on their own.

Do not run it together with odom_node on wheel encoders: both would publish
odom -> base_link.
"""

from __future__ import annotations

import math
from collections import deque

import numpy as np

# --------------------------------------------------------------------------- #
# pure maths
# --------------------------------------------------------------------------- #


def quat_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF / tf convention: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def planar_base_pose(r_g_i: np.ndarray, p_g_i: np.ndarray,
                     r_b_i: np.ndarray, p_b_i: np.ndarray) -> tuple[float, float, float]:
    """(x, y, yaw) of base_link in the VIO frame, from the IMU's pose there.

    ``r_g_i``, ``p_g_i``: IMU in the VIO frame. ``r_b_i``, ``p_b_i``: IMU in
    base_link (the phone holder). T_G_B = T_G_I · T_B_I⁻¹, then flattened.
    """
    r_g_b = r_g_i @ r_b_i.T
    p_g_b = p_g_i - r_g_b @ p_b_i
    # yaw of base_link's x axis projected on the ground (robust to small tilt)
    yaw = math.atan2(r_g_b[1, 0], r_g_b[0, 0])
    return float(p_g_b[0]), float(p_g_b[1]), yaw


def relative_pose(origin: tuple[float, float, float],
                  pose: tuple[float, float, float]) -> tuple[float, float, float]:
    """``pose`` expressed in the frame of ``origin`` (both planar x, y, yaw)."""
    ox, oy, oyaw = origin
    dx, dy = pose[0] - ox, pose[1] - oy
    c, s = math.cos(oyaw), math.sin(oyaw)
    yaw = math.atan2(math.sin(pose[2] - oyaw), math.cos(pose[2] - oyaw))
    return c * dx + s * dy, -s * dx + c * dy, yaw


def reanchor(pose: tuple[float, float, float],
             last: tuple[float, float, float]) -> tuple[float, float, float]:
    """The origin that puts ``pose`` (in a new VIO frame) at ``last`` (in odom).

    After OpenVINS restarts its frame is new; anchoring there keeps /odom
    continuous: ``relative_pose(reanchor(p, last), p) == last``.
    """
    yaw = pose[2] - last[2]
    c, s = math.cos(yaw), math.sin(yaw)
    return (pose[0] - (c * last[0] - s * last[1]), pose[1] - (s * last[0] + c * last[1]),
            math.atan2(math.sin(yaw), math.cos(yaw)))


class CmdGate:
    """Passes velocity commands while VIO poses keep coming.

    Three states:

    * live: poses are coming; commands pass.
    * held: no pose for ``stale_after`` seconds (a busy host can delay OpenVINS
      that long and it carries on); commands are dropped, one stop is sent
      ("stop"). After ``cancel_after`` seconds VIO counts as lost (OpenVINS
      crashed or restarted): the goals are cancelled ("cancel") and the gate
      goes down.
    * down: VIO has not started yet, or was lost. OpenVINS with zero-velocity
      updates publishes no pose until the robot first moves (it holds a still
      robot with them instead), so here a drive may start: commands pass for
      ``grace`` seconds counted from the first moving one. If no pose comes by
      then, the robot is stopped and the goals cancelled ("no_start"). After
      that, a new try starts only after ``quiet`` seconds without moving
      commands, so each goal gets one (a goal whose cancel did not work does
      not drive on in tries). After a loss ("cancel", or ``lose``) moving
      commands are dropped for ``quiet`` seconds, however they come: Nav2's
      velocity smoother still sends its slow-down (from full speed to zero in
      0.75 s with nav2_params.yaml), and a goal sent right after it must get
      its try, or VIO, which needs the robot to move, would not come back
      while it runs. Stop commands always pass.

    Times are the caller's clock (seconds). ``grace`` 0: nothing moves before a
    pose (the gate starts closed).
    """

    def __init__(self, stale_after: float, cancel_after: float | None = None, grace: float = 0.0,
                 quiet: float = 1.0) -> None:
        self.stale_after = stale_after
        self.cancel_after = max(cancel_after if cancel_after is not None else stale_after, stale_after)
        self.grace = grace
        self.quiet = quiet
        self._last_pose: float | None = None
        self._state = "down"
        self._try_from: float | None = None     # first moving command of this try
        self._blocked_at: float | None = None   # last moving command dropped after a failed try
        self._quiet_until = -math.inf           # no try before this (after a loss)

    @property
    def state(self) -> str:
        return self._state

    def is_alive(self, now: float) -> bool:
        return self._last_pose is not None and now - self._last_pose <= self.stale_after

    def on_pose(self, now: float) -> bool:
        """A VIO pose arrived. True when this (re)opens the gate."""
        self._last_pose = now
        reopened = self._state != "live"
        self._state = "live"
        self._try_from = None
        return reopened

    def allow(self, now: float, moving: bool = True) -> bool:
        """Whether a velocity command arriving now may pass."""
        if self._state == "live":
            return self.is_alive(now)
        if self._state == "held":
            return False
        if not moving:
            return True
        if self.grace <= 0:
            return False
        if self._try_from is None:
            if now < self._quiet_until:
                return False                    # the cancelled drive slowing down
            if self._blocked_at is not None and now - self._blocked_at < self.quiet:
                self._blocked_at = now          # still the last drive: wait for it to end
                return False
            self._try_from = now
        if now - self._try_from < self.grace:
            return True
        self._blocked_at = now
        return False

    def check(self, now: float) -> str | None:
        """Call periodically. "stop" once when the poses stop (hold the robot),
        "cancel" once if they stay away ``cancel_after`` (cancel the goals),
        "no_start" once when a drive while down brought no pose in ``grace``."""
        if self._state == "down":
            if self._try_from is not None and now - self._try_from >= self.grace:
                self._try_from = None
                self._blocked_at = now
                return "no_start"
            return None
        silent = now - self._last_pose
        if self._state == "live" and silent > self.stale_after:
            if silent > self.cancel_after:
                self.lose(now)
                return "cancel"
            self._state = "held"
            return "stop"
        if self._state == "held" and silent > self.cancel_after:
            self.lose(now)
            return "cancel"
        return None

    def lose(self, now: float) -> None:
        """VIO is lost now (the caller stops the robot and cancels the goals):
        down, and the next drive may try after ``quiet`` seconds."""
        self._state = "down"
        self._try_from = self._blocked_at = None
        self._quiet_until = now + self.quiet


def dither_factor(now: float, amplitude: float, period: float) -> float:
    """Speed scale for a command at ``now`` (s): 1 + amplitude for the first half
    of each ``period``, 1 - amplitude for the second. 1 when off."""
    if amplitude <= 0 or period <= 0:
        return 1.0
    return 1.0 + amplitude if (now % period) < period / 2 else 1.0 - amplitude


class HeightCheck:
    """Whether the VIO height (z, m) has jumped: a broken filter, not a slow drift.

    ``update`` returns True once, when the heights of the last ``window``
    seconds span more than ``limit`` (``moved`` holds that span). The first
    ``settle`` seconds after the start or a ``reset`` (a new VIO frame) are
    not judged. ``limit`` <= 0: never fires.
    """

    def __init__(self, limit: float, window: float = 20.0, settle: float = 3.0) -> None:
        self.limit = limit
        self.window = window
        self.settle = settle
        self.reset()

    def reset(self) -> None:
        self._start: float | None = None
        self._recent: deque[tuple[float, float]] = deque()
        self.moved = 0.0
        self.fired = False

    def update(self, now: float, z: float) -> bool:
        if self.limit <= 0 or self.fired:
            return False
        if self._start is None:
            self._start = now
        if now - self._start < self.settle:
            return False
        self._recent.append((now, z))
        while self._recent[0][0] < now - self.window:
            self._recent.popleft()
        zs = [h for _, h in self._recent]
        self.moved = max(zs) - min(zs)
        if self.moved > self.limit:
            self.fired = True
            return True
        return False


# --------------------------------------------------------------------------- #
# ROS node
# --------------------------------------------------------------------------- #


def main(args=None) -> None:
    import subprocess

    import rclpy
    from action_msgs.srv import CancelGoal
    from geometry_msgs.msg import TransformStamped, Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from tf2_ros import TransformBroadcaster

    class VioOdomNode(Node):
        def __init__(self) -> None:
            super().__init__("vio_odom")
            self.declare_parameter("vio_topic", "/ov_msckf/odomimu")
            self.declare_parameter("odom_topic", "odom")
            self.declare_parameter("odom_frame", "odom")
            self.declare_parameter("base_frame", "base_link")
            self.declare_parameter("publish_tf", True)
            # a gap this long (s) in /ov_msckf/odomimu means OpenVINS restarted:
            # respawning and re-initialising take several seconds, while a busy
            # host has delayed its output by over a second without a restart
            self.declare_parameter("reset_gap", 3.0)
            # imu_link (the phone's sensor axes) in base_link. Default: the phone
            # in the front holder, landscape, screen forward, front camera on the
            # robot's left (device x down, y left, z forward).
            self.declare_parameter("imu_xyz", [0.058, 0.0, 0.05])
            self.declare_parameter("imu_rpy", [0.0, math.pi / 2, 0.0])
            p = lambda n: self.get_parameter(n).value  # noqa: E731
            self.odom_frame, self.base_frame = p("odom_frame"), p("base_frame")
            self.publish_tf = bool(p("publish_tf"))
            self.reset_gap = float(p("reset_gap"))
            self.p_b_i = np.array(p("imu_xyz"), dtype=float)
            self.r_b_i = rpy_to_matrix(*p("imu_rpy"))
            # the EKF's output (vio.launch.py); "" = none
            self.declare_parameter("fused_topic", "")
            self.fused: tuple[float, float, float] | None = None
            self.origin: tuple[float, float, float] | None = None
            self.last: tuple[float, tuple[float, float, float]] | None = None
            self.pub = self.create_publisher(Odometry, p("odom_topic"), 10)
            self.tf = TransformBroadcaster(self) if self.publish_tf else None
            # OpenVINS only fills odomimu while someone subscribes
            self.create_subscription(Odometry, p("vio_topic"), self.on_vio, 10)
            if p("fused_topic"):
                self.create_subscription(Odometry, p("fused_topic"), self.on_fused, 10)
            self.get_logger().info(f"VIO odometry: {p('vio_topic')} -> {p('odom_topic')}"
                                   f"{' + TF' if self.publish_tf else ''}")
            # broken-filter check on the VIO height (see the module docstring)
            self.declare_parameter("z_limit", 0.0)       # m, 0: off
            self.declare_parameter("z_window", 20.0)     # s: the height may move z_limit in this
            self.declare_parameter("z_settle", 3.0)      # s not judged after a (re)start
            self.declare_parameter("restart_cmd", [""])  # command that ends OpenVINS
            self.height = HeightCheck(float(p("z_limit")), float(p("z_window")), float(p("z_settle")))
            self.restart_cmd = [a for a in p("restart_cmd") if a]
            self.broken = False     # poses dropped until OpenVINS restarts
            if self.height.limit > 0:
                self.get_logger().info(
                    f"VIO height check: moves more than {self.height.limit:.2f} m within "
                    f"{self.height.window:.0f} s -> stop"
                    + (f", restart OpenVINS ({' '.join(self.restart_cmd)})" if self.restart_cmd else ""))

            # drive guard: Nav2's commands pass only while VIO is alive ("" = off)
            self.declare_parameter("cmd_in", "")
            self.declare_parameter("cmd_out", "/cmd_vel")
            self.declare_parameter("stale_after", 0.5)    # s without a pose: hold the robot
            self.declare_parameter("cancel_after", 2.0)   # s without a pose: cancel the goals
            # s a drive may go on without a pose while VIO is down (0: none)
            self.declare_parameter("grace", 1.5)
            self.declare_parameter("cancel_actions", ["/navigate_to_pose", "/navigate_through_poses"])
            # speed dither for the VIO scale (0: off), see the module docstring
            self.declare_parameter("dither", 0.0)
            self.declare_parameter("dither_period", 2.0)
            self.dither = min(max(float(p("dither")), 0.0), 0.9)
            self.dither_period = float(p("dither_period"))
            self.gate: CmdGate | None = None
            if p("cmd_in"):
                self.gate = CmdGate(float(p("stale_after")), float(p("cancel_after")), float(p("grace")))
                self.cmd_pub = self.create_publisher(Twist, p("cmd_out"), 10)
                self.create_subscription(Twist, p("cmd_in"), self.on_cmd, 10)
                self.cancel_clients = [self.create_client(CancelGoal, f"{a}/_action/cancel_goal")
                                       for a in p("cancel_actions") if a]
                self.create_timer(0.1, self.check_vio)
                self.get_logger().info(
                    f"drive guard: {p('cmd_in')} -> {p('cmd_out')} while VIO is alive"
                    + (f", speed dither +/-{self.dither:.0%} every {self.dither_period / 2:g} s"
                       if self.dither > 0 else ""))

        def now_s(self) -> float:
            return self.get_clock().now().nanoseconds * 1e-9

        def on_cmd(self, msg: Twist) -> None:
            moving = any(abs(v) > 1e-6 for v in (msg.linear.x, msg.linear.y, msg.angular.z))
            now = self.now_s()
            if self.gate.allow(now, moving):
                f = dither_factor(now, self.dither, self.dither_period)
                if f != 1.0:
                    msg.linear.x *= f
                    msg.linear.y *= f
                    msg.angular.z *= f
                self.cmd_pub.publish(msg)

        def cancel_goals(self) -> None:
            self.cmd_pub.publish(Twist())
            for c in self.cancel_clients:
                if c.service_is_ready():
                    c.call_async(CancelGoal.Request())   # zero goal id + stamp: cancel all

        def check_vio(self) -> None:
            event = self.gate.check(self.now_s())
            if event == "stop":
                self.cmd_pub.publish(Twist())
                self.get_logger().warn(
                    f"no VIO pose for {self.gate.stale_after:.1f} s: robot held until VIO is back")
            elif event == "cancel":
                self.cancel_goals()
                self.get_logger().error(
                    f"VIO lost (no pose for {self.gate.cancel_after:.1f} s): robot stopped, "
                    f"navigation goals cancelled; a new goal may drive {self.gate.grace:.1f} s to restart it")
            elif event == "no_start":
                self.cancel_goals()
                self.get_logger().error(
                    f"no VIO pose after driving {self.gate.grace:.1f} s: robot stopped, navigation "
                    "goals cancelled (is OpenVINS running and initialised? it needs the robot still to start)")

        def on_fused(self, msg: Odometry) -> None:
            q = msg.pose.pose.orientation
            self.fused = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                          2.0 * math.atan2(q.z, q.w))

        def on_broken(self, z: float) -> None:
            self.get_logger().error(
                f"VIO height moved {self.height.moved:.2f} m within {self.height.window:.0f} s (limit "
                f"{self.height.limit:.2f}, now z {z:+.2f}): OpenVINS has gone wrong; robot stopped, navigation goals "
                "cancelled" + (", restarting OpenVINS" if self.restart_cmd else ""))
            if self.gate is not None:
                self.cancel_goals()
                if self.restart_cmd:
                    self.gate.lose(self.now_s())    # down now: no second cancel for a later goal
            if self.restart_cmd:
                self.broken = True
                try:
                    subprocess.Popen(self.restart_cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                except OSError as e:
                    self.get_logger().error(f"restart_cmd failed: {e}")

        def on_vio(self, msg: Odometry) -> None:
            stamp_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            new_frame = self.last is not None and stamp_s - self.last[0] > self.reset_gap
            if self.broken:
                if not new_frame:
                    return          # the broken OpenVINS, until the respawned one publishes
                self.broken = False
            if new_frame:
                self.height.reset()
            q, t = msg.pose.pose.orientation, msg.pose.pose.position
            if self.height.update(stamp_s, t.z):
                self.on_broken(t.z)
                if self.broken:
                    return
            if self.gate is not None and self.gate.on_pose(self.now_s()) and self.origin is not None:
                self.get_logger().info("VIO back: drive commands pass again")
            pose = planar_base_pose(quat_to_matrix(q.x, q.y, q.z, q.w), np.array([t.x, t.y, t.z]),
                                    self.r_b_i, self.p_b_i)
            if self.origin is None:
                if self.fused is not None:
                    self.origin = reanchor(pose, self.fused)
                    self.get_logger().info("VIO initialised: odom continues from the fused pose "
                                           f"({self.fused[0]:+.2f}, {self.fused[1]:+.2f}, "
                                           f"{math.degrees(self.fused[2]):+.0f} deg)")
                else:
                    self.origin = pose
                    self.get_logger().info("VIO initialised: odom origin set at the robot's pose")
            elif new_frame:
                # OpenVINS (re)initialised after a gap, e.g. respawned: its frame is
                # new, so continue from where the robot is instead of jumping
                # position: the last VIO pose (the gate stops the robot when VIO goes
                # silent, while the EKF keeps moving it at its last velocity);
                # heading: the fused one, which the IMU kept turning
                lx, ly, lyaw = self.last[1]
                at = (lx, ly, self.fused[2] if self.fused is not None else lyaw)
                self.origin = reanchor(pose, at)
                self.get_logger().warn(f"VIO resumed after {stamp_s - self.last[0]:.1f} s: odom continues "
                                       "from the last pose" + (" (heading: fused)" if self.fused else ""))
            x, y, yaw = relative_pose(self.origin, pose)
            vx = wz = 0.0
            if self.last is not None:
                dt = stamp_s - self.last[0]
                if 0.0 < dt < 1.0:
                    lx, ly, lyaw = self.last[1]
                    dx, dy = x - lx, y - ly
                    vx = (dx * math.cos(yaw) + dy * math.sin(yaw)) / dt
                    wz = math.atan2(math.sin(yaw - lyaw), math.cos(yaw - lyaw)) / dt
            self.last = (stamp_s, (x, y, yaw))

            out = Odometry()
            out.header.stamp = msg.header.stamp
            out.header.frame_id = self.odom_frame
            out.child_frame_id = self.base_frame
            out.pose.pose.position.x, out.pose.pose.position.y = x, y
            out.pose.pose.orientation.z, out.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            # x, y, yaw variances from OpenVINS (position block, then orientation z)
            cov = list(msg.pose.covariance)
            pc = [0.0] * 36
            pc[0], pc[7], pc[35] = cov[0], cov[7], cov[35]
            pc[14] = pc[21] = pc[28] = 1e6                  # z, roll, pitch: not estimated here
            out.pose.covariance = pc
            out.twist.twist.linear.x, out.twist.twist.angular.z = vx, wz
            self.pub.publish(out)
            if self.tf is not None:
                tf = TransformStamped()
                tf.header = out.header
                tf.child_frame_id = self.base_frame
                tf.transform.translation.x, tf.transform.translation.y = x, y
                tf.transform.rotation = out.pose.pose.orientation
                self.tf.sendTransform(tf)

    rclpy.init(args=args)
    node = VioOdomNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
