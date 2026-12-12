"""odom_node re-stamps smabo-app's /odom (needs ROS 2 messages): python3 -m pytest smabo_ros/test"""
import pytest

nav_msgs = pytest.importorskip("nav_msgs.msg")
from builtin_interfaces.msg import Time  # noqa: E402

from smabo_ros.odom_node import esp32_config, odometry_msg, restamped  # noqa: E402


def test_restamped_keeps_the_pose_and_takes_the_ros_time():
    msg = nav_msgs.Odometry()
    msg.header.stamp = Time(sec=1_700_000_000, nanosec=5)   # the phone's clock
    msg.header.frame_id = "odom"
    msg.child_frame_id = "base_link"
    msg.pose.pose.position.x = 0.5
    msg.pose.pose.position.y = -0.2
    msg.pose.pose.orientation.z = 0.3826834
    msg.pose.pose.orientation.w = 0.9238795
    msg.pose.covariance[0] = 0.01
    msg.twist.twist.linear.x = 0.1
    msg.twist.twist.angular.z = 0.4

    now = Time(sec=42, nanosec=7)
    out, tf = restamped(msg, now)

    assert out.header.stamp == now and tf.header.stamp == now
    assert (out.header.frame_id, out.child_frame_id) == ("odom", "base_link")
    assert (tf.header.frame_id, tf.child_frame_id) == ("odom", "base_link")
    assert out.pose == msg.pose and out.twist == msg.twist
    t = tf.transform
    assert (t.translation.x, t.translation.y) == (0.5, -0.2)
    assert t.rotation == msg.pose.pose.orientation
    assert msg.header.stamp.sec == 1_700_000_000   # the input is left alone


def test_odometry_msg_from_the_core_values():
    r = {"x": 1.0, "y": 2.0, "theta": 3.14159265 / 2, "vx": 0.1, "wz": 0.2, "cov": {"pose_xx": 0.5},
         "odom_frame": "odom", "base_frame": "base_link"}
    m = odometry_msg(r)
    assert (m.header.frame_id, m.child_frame_id) == ("odom", "base_link")
    assert (m.pose.pose.position.x, m.pose.pose.position.y) == (1.0, 2.0)
    assert m.pose.pose.orientation.z == pytest.approx(0.7071068) and m.pose.pose.orientation.w == pytest.approx(0.7071068)
    assert m.pose.covariance[0] == 0.5 and m.twist.twist.angular.z == 0.2


def test_esp32_config():
    assert esp32_config('{"dc": {"wheel_separation": 0.2}}') == {"dc": {"wheel_separation": 0.2}}
    assert esp32_config("[1]") is None and esp32_config("nope") is None
