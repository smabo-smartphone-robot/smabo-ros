import json
import threading
import time

import pytest

from smabo_ros_bridge import commands, routing


def _result(gid, status, reason=None):
    body = {"id": gid, "status": status}
    if reason:
        body["reason"] = reason
    return {"data": json.dumps(body)}


def test_a_goal_goes_to_the_phone_with_an_id():
    c = commands.Commands()
    gid, frame = c.goal("say", {"text": "こんにちは", "extra": 1})
    assert frame["op"] == "publish" and frame["topic"] == "/ext/speech/say"
    assert json.loads(frame["msg"]["data"]) == {"id": gid, "text": "こんにちは"}
    gid2, frame2 = c.goal("expression", {"name": "happy"})
    assert gid2 != gid and frame2["topic"] == "/ext/expression"


def test_parse_result():
    assert commands.parse_result(_result("a", "rejected", "tts_off")) == ("a", "rejected", "tts_off")
    assert commands.parse_result(_result("a", "accepted")) == ("a", "accepted", "")
    assert commands.parse_result({"data": '{"id":"a","status":"maybe"}'}) is None
    assert commands.parse_result({"data": "nope"}) is None
    assert commands.parse_result({}) is None


def test_wait_ends_with_the_phones_result_after_accepted():
    c = commands.Commands()
    gid, _ = c.goal("say", {"text": "hi"})
    seen = []

    def phone():
        time.sleep(0.05)
        assert c.on_result(_result(gid, "accepted"))
        time.sleep(0.1)
        c.on_result(_result(gid, "succeeded"))

    threading.Thread(target=phone).start()
    assert c.wait(gid, 2.0, on_accepted=lambda: seen.append("accepted")) == ("succeeded", "")
    assert seen == ["accepted"]
    assert not c.on_result(_result(gid, "succeeded"))     # a late copy: nobody waits


def test_wait_reports_rejection_timeout_and_cancel():
    c = commands.Commands()
    gid, _ = c.goal("expression", {"name": "nope"})
    c.on_result(_result(gid, "rejected", "unknown_name"))
    assert c.wait(gid, 1.0) == ("rejected", "unknown_name")

    gid, _ = c.goal("say", {"text": "hi"})
    assert c.wait(gid, 0.1) == ("aborted", "timeout")
    gid, _ = c.goal("say", {"text": "hi"})
    assert c.wait(gid, 5.0, cancelled=lambda: True) == ("aborted", "cancelled")


def test_results_for_other_goals_are_ignored():
    c = commands.Commands()
    assert not c.on_result(_result("web-1", "succeeded"))  # smabo-web's own goal
    assert c.is_result("/speech/say/result") and c.is_result("/expression/result")
    assert not c.is_result("/speech/say")


def test_device_url_goes_through_the_hubs_relay():
    assert commands.device_url("ws://192.0.2.5:9090/", "esp32", "config") == "http://192.0.2.5:9090/devices/esp32/config"
    assert commands.device_url("wss://hub.local/", "app", "/config") == "https://hub.local/devices/app/config"
    with pytest.raises(ValueError):
        commands.device_url("ws://h:9090/", "web", "config")


def test_settings_patch_must_be_a_json_object():
    assert commands.check_json_object('{"a": 1}') == {"a": 1}
    assert commands.check_json_object("") == {}
    with pytest.raises(ValueError):
        commands.check_json_object("[1]")
    with pytest.raises(ValueError):
        commands.check_json_object("nope")


def test_results_and_settings_come_into_ros():
    t = routing.inbound_table()
    assert t["/speech/say/result"] == ("/speech/say/result", "std_msgs/msg/String")
    assert t["/expression/result"][0] == "/expression/result"
    assert t["/phone/config"][0] == "/phone/config"
    assert t["/vision/config"][0] == "/vision/config"
    out = routing.outbound_table()
    assert "/speech/say" in out and "/expression" in out     # JSON with an id, from a ROS node


def test_tool_lists_are_merged_per_source():
    t = commands.ToolLists()
    assert not t.any
    assert t.put("/tools", '[{"name": "a"}]') and t.put("/smabo/tools", '[{"name": "b"}]')
    assert [x["name"] for x in json.loads(t.merged())] == ["a", "b"]
    assert t.put("/tools", "[]")                        # one source clears only its own
    assert [x["name"] for x in json.loads(t.merged())] == ["b"]
    assert not t.put("/tools", "{}") and not t.put("/tools", "nope")
    assert t.any


def test_the_id_of_a_tool_list_goes_to_the_hub_once():
    t = commands.ToolLists()
    assert t.put("/smabo/tools", '[{"name": "b"}]')
    assert t.put("/tools", '{"id": "n-1", "tools": [{"name": "a"}]}')
    assert t.put("/smabo/tools", '[{"name": "c"}]')      # another node's list: the id still waits
    sent = json.loads(t.merged())
    assert sent["id"] == "n-1" and [x["name"] for x in sent["tools"]] == ["c", "a"]
    t.sent()
    assert isinstance(json.loads(t.merged()), list)     # e.g. sent again after a reconnection
    assert t.put("/tools", '{"id": "n-2", "tools": []}') and t.put("/tools", "[]")
    assert isinstance(json.loads(t.merged()), list)     # its list was replaced before it went out
    assert not t.put("/tools", '{"id": "n-3"}')
