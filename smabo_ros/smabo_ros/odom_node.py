"""Odometry node: /odom in ROS time, plus the odom -> base_link tf.

Where the odometry comes from (parameter ``source``, bringup ``odom_source``):

  app (default)  smabo-app's server integrates the ESP32's /wheel_vel
                 (packages/smabo_hub, odometry.dart). hub_bridge puts its /odom
                 into ROS as ``server/odom``, stamped with the phone's clock; this
                 node republishes it on ``odom`` stamped with ROS time.
  ros            this node integrates ``wheel_vel`` itself (odometry_core, the same
                 integration), with the wheel geometry the server tells
                 (``base``). For when smabo-app does not compute the
                 odometry or does not send it outside: like image processing, the
                 phone sends the raw data (its "Wheel speeds (/wheel_vel)") instead.

Either way the stamp is ROS time, the clock Nav2 / SLAM / AMCL compare tf against.
"""

import json
import math

import rclpy
from geometry_msgs.msg import Quaternion, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from smabo_interfaces.msg import WheelVel
from smabo_ros.odometry_core import Odometry as OdometryCore, build_pose_covariance, build_twist_covariance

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


def base_info(text: str) -> dict | None:
    """What the server tells of the base (/base: JSON in a std_msgs/String), or None."""
    try:
        base = json.loads(text)
    except (TypeError, ValueError):
        return None
    return base if isinstance(base, dict) else None


class OdomNode(Node):

    def __init__(self) -> None:
        super().__init__("odom")
        self.declare_parameter("source", "app")
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("input_topic", "server/odom")      # source:=app
        self.declare_parameter("wheel_topic", "wheel_vel")        # source:=ros
        self.declare_parameter("base_topic", "base")              # source:=ros
        self.declare_parameter("output_topic", "odom")
        val = lambda name: self.get_parameter(name).value  # noqa: E731

        source = val("source")
        if source not in SOURCES:
            self.get_logger().warn(f"source '{source}' is not app or ros: using app")
            source = "app"
        self._pub = self.create_publisher(Odometry, val("output_topic"), 10)
        self._tf = TransformBroadcaster(self) if val("publish_tf") else None
        if source == "app":
            self.create_subscription(Odometry, val("input_topic"), self._on_odom, 10)
        else:
            self._core = OdometryCore()
            self.create_subscription(WheelVel, val("wheel_topic"), self._on_wheel, 10)
            # kept by the bridge (latched): it comes even when this node starts later
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(String, val("base_topic"), self._on_base, latched)
        where = "smabo-app" if source == "app" else "wheel_vel, computed here"
        self.get_logger().info(f"smabo-ros odom node started (odometry from {where})")

    def _send(self, msg: Odometry) -> None:
        out, tf = restamped(msg, self.get_clock().now().to_msg())
        self._pub.publish(out)
        if self._tf is not None:
            self._tf.sendTransform(tf)

    def _on_odom(self, msg: Odometry) -> None:
        self._send(msg)

    def _on_base(self, msg: String) -> None:
        base = base_info(msg.data)
        if base:
            self._core.update_base(base)

    def _on_wheel(self, msg: WheelVel) -> None:
        r = self._core.integrate(msg.left, msg.right, msg.dt)
        if r is not None:
            self._send(odometry_msg(r))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OdomNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
