import json

from smabo_ros_bridge import routing


def test_device_topics_go_into_ros_under_their_canonical_names():
    t = routing.inbound_table()
    assert t["/scan"] == ("/scan", "sensor_msgs/msg/LaserScan")
    assert t["/wheel_vel"] == ("/wheel_vel", "smabo_interfaces/msg/WheelVel")
    assert t["/imu/data"] == ("/imu/data", "sensor_msgs/msg/Imu")
    # raw camera signalling and audio stay available to extensions
    assert t["/webrtc/offer"][0] == "/webrtc/offer"
    assert t["/speech/audio"] == ("/speech/audio", "audio_common_msgs/msg/AudioData")
    # made by the hub: /server/info stays out; /odom comes in under another
    # name, for odom_node to re-stamp in ROS time
    assert "/server/info" not in t
    assert t["/odom"] == ("/server/odom", "nav_msgs/msg/Odometry")
    # results made on the phone come in too
    assert t["/speech/recognized"] == ("/speech/recognized", "std_msgs/msg/String")
    assert t["/vision/detections"][0] == "/vision/detections"


def test_ros_commands_go_to_the_hub_with_the_ext_prefix():
    out = routing.outbound_table()
    assert out["/cmd_vel"] == "geometry_msgs/msg/Twist"
    assert "/servo/command" in out and "/webrtc/answer" in out
    assert "/hello" not in out
    assert routing.publish_frame("/cmd_vel", {"linear": {"x": 0.1}}) == {
        "op": "publish", "topic": "/ext/cmd_vel", "msg": {"linear": {"x": 0.1}}}


def test_only_the_guarded_topics_go_both_ways():
    """A topic the bridge both puts into ROS and sends to the hub has an EchoGuard (no loops)."""
    ros_in = {ros for ros, _ in routing.inbound_table().values()}
    assert ros_in & set(routing.outbound_table()) == routing.both_ways()


def test_first_frames_say_who_we_are():
    frames = routing.first_frames()
    assert frames[0]["topic"] == "/ext/hello"          # the hub reads the role here
    hello = json.loads(frames[-1]["msg"]["data"])
    assert frames[-1]["topic"] == "/ext/hello"
    assert hello["client"] == "smabo-ros-bridge" and hello["protocol"] == routing.PROTOCOL_VERSION


def test_parse_only_takes_publish_frames():
    assert routing.parse('{"op":"publish","topic":"/scan","msg":{"ranges":[]}}') == ("/scan", {"ranges": []})
    assert routing.parse('{"op":"auth","ok":true}') is None
    assert routing.parse("not json") is None
    assert routing.server_info({"data": '{"server":"smabo-hub"}'}) == {"server": "smabo-hub"}


def test_the_phones_text_does_not_come_straight_back():
    assert routing.both_ways() == {"/speech/recognized"}
    now = [100.0]
    g = routing.EchoGuard(routing.both_ways(), clock=lambda: now[0])
    hi = {"data": "こんにちは"}
    g.came_in("/speech/recognized", hi)
    assert g.is_echo("/speech/recognized", hi)            # heard back from ROS: dropped
    assert not g.is_echo("/speech/recognized", hi)        # only once
    assert not g.is_echo("/speech/recognized", {"data": "ROS の文"})  # a node's own text goes out
    g.came_in("/speech/recognized", hi)
    now[0] += routing.ECHO_S + 0.1
    assert not g.is_echo("/speech/recognized", hi)        # the same words said again later
    g.came_in("/scan", {"ranges": []})
    assert not g.is_echo("/scan", {"ranges": []})         # one-way topics are not tracked


def test_web_and_app_commands_are_seen_in_ros_under_observed():
    t = routing.inbound_table()
    assert t["/observed/web/cmd_vel"] == ("/observed/web/cmd_vel", "geometry_msgs/msg/Twist")
    assert t["/observed/app/cmd_vel"][0] == "/observed/app/cmd_vel"            # vision tracking
    assert t["/observed/web/servo/command"][1] == "trajectory_msgs/msg/JointTrajectory"
    assert t["/observed/web/speech/say"][0] == "/observed/web/speech/say"
    assert "/observed/app/speech/say" not in t                                  # the app does not send it
    # never the canonical names the robot obeys
    assert all(ros.startswith("/observed/") for k, (ros, _) in t.items() if k.startswith("/observed/"))
