from smabo_ros_bridge import routing


def test_device_topics_go_into_ros_under_their_canonical_names():
    t = routing.inbound_table()
    assert t["/scan"] == ("/scan", "sensor_msgs/msg/LaserScan")
    assert t["/joint_states"] == ("/joint_states", "sensor_msgs/msg/JointState")
    assert "/wheel_vels" not in t
    assert t["/imu/data"] == ("/imu/data", "sensor_msgs/msg/Imu")
    # raw camera signalling and audio come in too
    assert t["/webrtc/offer"][0] == "/webrtc/offer"
    assert t["/speech/audio"] == ("/speech/audio", "smabo_interfaces/msg/SpeechAudio")
    # made by the server: /server/info stays out; /odom comes in under another
    # name, for odom_node to re-stamp in ROS time
    assert "/server/info" not in t
    assert t["/odom"] == ("/server/odom", "nav_msgs/msg/Odometry")
    # results made on the phone come in too
    assert t["/speech_to_text"] == ("/speech_to_text", "smabo_interfaces/msg/SpeechText")
    assert t["/vision/detections"][0] == "/vision/detections"


def test_the_joints_and_the_mobile_robot_are_kept_for_nodes_that_start_later():
    for topic in ("/joint_info", "/mobile_robot_info"):
        assert routing.inbound_table()[topic][0] == topic
        assert topic in routing.LATCHED


def test_ros_commands_go_to_the_server_under_the_same_names():
    out = routing.outbound_table()
    assert out["/cmd_vel"] == "geometry_msgs/msg/Twist"
    assert "/joint_trajectory" in out and "/webrtc/answer" in out
    assert "/hello" not in out
    assert routing.publish_frame("/cmd_vel", {"linear": {"x": 0.1}}) == {
        "op": "publish", "topic": "/cmd_vel", "msg": {"linear": {"x": 0.1}}}


def test_only_the_guarded_topics_go_both_ways():
    """A topic the bridge both puts into ROS and sends to the server has an EchoGuard (no loops)."""
    ros_in = {ros for ros, _ in routing.inbound_table().values()}
    assert ros_in & set(routing.outbound_table()) == routing.both_ways()


def test_first_frames_say_who_we_are():
    frames = routing.first_frames()
    subs = [f["topic"] for f in frames if f["op"] == "subscribe"]
    assert set(subs) == set(routing.SUBSCRIBE)            # the server sends only what is asked for
    assert frames[len(subs)] == {"op": "advertise", "topic": "/hello", "type": "smabo_interfaces/msg/Hello"}
    hello = frames[-1]["msg"]
    assert frames[-1]["topic"] == "/hello"
    assert hello["client"] == "smabo-ros-bridge" and hello["protocol"] == routing.PROTOCOL_VERSION


def test_parse_only_takes_publish_frames():
    assert routing.parse('{"op":"publish","topic":"/scan","msg":{"ranges":[]}}') == ("/scan", {"ranges": []})
    assert routing.parse('{"op":"auth","ok":true}') is None
    assert routing.parse("not json") is None


def test_the_phones_text_does_not_come_straight_back():
    assert routing.both_ways() == {"/speech_to_text", "/emergency_stop"}
    now = [100.0]
    g = routing.EchoGuard(routing.both_ways(), clock=lambda: now[0])
    hi = {"id": "", "text": "こんにちは", "error": ""}
    g.came_in("/speech_to_text", hi)
    assert g.is_echo("/speech_to_text", hi)            # heard back from ROS: dropped
    assert not g.is_echo("/speech_to_text", hi)        # only once
    assert not g.is_echo("/speech_to_text", {"id": "", "text": "ROS の文", "error": ""})  # a node's own text goes out
    g.came_in("/speech_to_text", hi)
    now[0] += routing.ECHO_S + 0.1
    assert not g.is_echo("/speech_to_text", hi)        # the same words said again later
    assert g.tracks("/speech_to_text") and not g.tracks("/scan")
    g.came_in("/scan", {"ranges": []})
    assert not g.is_echo("/scan", {"ranges": []})         # one-way topics are not tracked


def test_commands_read_from_the_server_are_seen_in_ros_under_observed():
    t = routing.inbound_table()
    assert t["/cmd_vel"] == ("/observed/cmd_vel", "geometry_msgs/msg/Twist")
    assert t["/joint_trajectory"][1] == "trajectory_msgs/msg/JointTrajectory"
    assert t["/speech/say"][0] == "/observed/speech/say"
    # never the canonical names the robot obeys, so nothing obeys them twice
    out = routing.outbound_table()
    assert t["/joint_command"] == ("/observed/joint_command", "sensor_msgs/msg/JointState")
    assert not any(ros in out for ros, _ in t.values() if ros not in ("/speech_to_text", "/emergency_stop"))
    assert "/cmd_vel" not in routing.both_ways()


def test_llm_topics_pass_through():
    # ROS nodes can register tools and answer their calls, type to the server's
    # conversation host and read its answers
    out = routing.outbound_table()
    assert [out[t].split("/")[-1] for t in ("/tools/list", "/tools/result", "/llm/prompt")] == [
        "ToolList", "ToolResult", "LlmPrompt"]
    t = routing.inbound_table()
    for topic, name in (("/tools/call", "ToolCall"), ("/tools/status", "ToolListStatus"), ("/llm/response", "LlmResponse")):
        assert t[topic] == (topic, f"smabo_interfaces/msg/{name}")
    # only recognised speech and the stop go both ways (the echo guard handles them)
    assert routing.both_ways() == {"/speech_to_text", "/emergency_stop"}


def test_nothing_in_reach_is_infinity_in_ros():
    inf = float("inf")
    assert routing.no_return_as_inf("/scan", {"ranges": [None, 1.5]}) == {"ranges": [inf, 1.5]}
    assert routing.no_return_as_inf("/range", {"range": None, "max_range": 2.0}) == {"range": inf, "max_range": 2.0}
    assert routing.no_return_as_inf("/range", {"range": 0.3}) == {"range": 0.3}
    assert routing.no_return_as_inf("/imu/data", {"range": None}) == {"range": None}


def test_the_servers_address():
    assert routing.server_url("ws://192.0.2.5:9090/") == "ws://192.0.2.5:9090"
    assert routing.server_url("192.0.2.5:9090") == "ws://192.0.2.5:9090"
    assert routing.server_url("wss://h:9090/anything") == "wss://h:9090"
