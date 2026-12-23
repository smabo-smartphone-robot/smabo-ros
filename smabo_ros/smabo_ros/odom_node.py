"""Odometry node: /odom in ROS time, plus the odom -> base_link tf.

Where the odometry comes from (parameter ``source``, bringup ``odom_source``):

  app (default)  the /odom the server hands out, integrated by smabo-mcu (odom.py;
                 the server computes none). server_bridge puts it into
                 ROS as ``server/odom``, stamped with the sender's clock; this node
                 republishes it on ``odom`` stamped with ROS time.
  ros            this node integrates the wheels' angles in ``/joint_states`` itself
                 (odometry_core, the same integration), with the wheel joints and
                 geometry the server tells (``/mobile_robot_info``). For when the
                 phone does not send that /odom outside: the wheels' /joint_states
                 still come.

Either way the stamp is ROS time, the clock Nav2 / SLAM / AMCL compare tf against.
"""

import math

from .node_main import run
from geometry_msgs.msg import Quaternion, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from tf2_ros import TransformBroadcaster

from sensor_msgs.msg import JointState

from smabo_interfaces.msg import MobileRobotInfo
from smabo_ros.msgs import values
from smabo_ros.odometry_core import Odometry as OdometryCore, WheelAngles, build_pose_covariance, build_twist_covariance

SOURCES = ("app", "ros")


def restamped(msg: Odometry, stamp) -> tuple[Odometry, TransformStamped]:
    """[msg] with header.stamp = [stamp], and its odom -> base tf."""
    out = Odometry()
    out.header.stamp = stamp
    out.header.frame_id = msg.header.frame_id
    out.child_frame_id = msg.child_frame_id
    out.pose = msg.pose
    out.twist = msg.twist

    t = TransformStamped()
    t.header.stamp = stamp
    t.header.frame_id = msg.header.frame_id
    t.child_frame_id = msg.child_frame_id
    p = msg.pose.pose.position
    t.transform.translation.x = p.x
    t.transform.translation.y = p.y
    t.transform.translation.z = p.z
    t.transform.rotation = msg.pose.pose.orientation
    return out, t


def odometry_msg(r: dict) -> Odometry:
    """nav_msgs/Odometry (no stamp) from odometry_core's values."""
    odom = Odometry()
    odom.header.frame_id = r["odom_frame"]
    odom.child_frame_id = r["base_frame"]
    odom.pose.pose.position.x = r["x"]
    odom.pose.pose.position.y = r["y"]
    odom.pose.pose.orientation = Quaternion(z=math.sin(r["theta"] / 2.0), w=math.cos(r["theta"] / 2.0))
    odom.pose.covariance = build_pose_covariance(r["cov"])
    odom.twist.twist.linear.x = r["vx"]
    odom.twist.twist.angular.z = r["wz"]
    odom.twist.covariance = build_twist_covariance(r["cov"])
    return odom


class OdomNode(Node):

    def __init__(self) -> None:
        super().__init__("odom")
        self.declare_parameter("source", "app")
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("input_topic", "server/odom")      # source:=app
        self.declare_parameter("joint_topic", "joint_states")     # source:=ros
        self.declare_parameter("robot_topic", "mobile_robot_info")  # source:=ros
        self.declare_parameter("output_topic", "odom")
        val = lambda name: self.get_parameter(name).value  # noqa: E731

        source = val("source")
        if source not in SOURCES:
            self.get_logger().warn(f"source '{source}' is not app or ros: using app")
            source = "app"
        self._pub = self.create_publisher(Odometry, val("output_topic"), 10)
        self._tf = TransformBroadcaster(self) if val("publish_tf") else None
        if source == "app":
            self.create_subscription(Odometry, val("input_topic"), self._on_odom, qos_profile_sensor_data)
        else:
            self._core = OdometryCore()
            self._wheels = WheelAngles()
            self._robot: dict = {}
            self.create_subscription(JointState, val("joint_topic"), self._on_joints, qos_profile_sensor_data)
            # kept by the bridge (latched): it comes even when this node starts later
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(MobileRobotInfo, val("robot_topic"), self._on_robot, latched)
        where = "smabo-app" if source == "app" else "the wheels' /joint_states, computed here"
        self.get_logger().info(f"smabo-ros odom node started (odometry from {where})")

    def _send(self, msg: Odometry) -> None:
        out, tf = restamped(msg, self.get_clock().now().to_msg())
        self._pub.publish(out)
        if self._tf is not None:
            self._tf.sendTransform(tf)

    def _on_odom(self, msg: Odometry) -> None:
        self._send(msg)

    def _on_robot(self, msg: MobileRobotInfo) -> None:
        self._robot = values(msg)
        self._core.update_robot(self._robot)

    def _on_joints(self, msg: JointState) -> None:
        joints = tuple(self._robot.get("wheel_joints") or ("left_wheel_joint", "right_wheel_joint"))
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        speeds = self._wheels.update(msg.name, msg.position, t, joints, self._robot.get("wheel_radius") or 0.03)
        if speeds is not None:
            r = self._core.integrate(*speeds)
            if r is not None:
                self._send(odometry_msg(r))


def main(args=None) -> None:
    run(OdomNode, args)


if __name__ == "__main__":
    main()
