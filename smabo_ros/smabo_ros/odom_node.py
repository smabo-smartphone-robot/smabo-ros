"""Odometry node: smabo-app's /odom, re-stamped in ROS time, plus the tf.

smabo-app's server is the one place that integrates the ESP32's /wheel_vel
into a pose (packages/smabo_hub, odometry.dart, with the wheel geometry from
the ESP32's config). hub_bridge puts that /odom into ROS as ``server/odom``,
stamped with the phone's clock. This node republishes it on ``odom`` stamped
with ROS time (the clock Nav2 / SLAM / AMCL compare tf against) and publishes
the ``odom -> base_link`` tf.
"""

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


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


class OdomNode(Node):
    """server/odom (phone clock) -> odom (ROS time) + tf."""

    def __init__(self) -> None:
        super().__init__("odom")
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("input_topic", "server/odom")
        self.declare_parameter("output_topic", "odom")
        val = lambda name: self.get_parameter(name).value  # noqa: E731

        self._pub = self.create_publisher(Odometry, val("output_topic"), 10)
        self._tf = TransformBroadcaster(self) if val("publish_tf") else None
        self.create_subscription(Odometry, val("input_topic"), self._on_odom, 10)
        self.get_logger().info("smabo-ros odom node started (odometry from smabo-app)")

    def _on_odom(self, msg: Odometry) -> None:
        out, tf = restamped(msg, self.get_clock().now().to_msg())
        self._pub.publish(out)
        if self._tf is not None:
            self._tf.sendTransform(tf)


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
