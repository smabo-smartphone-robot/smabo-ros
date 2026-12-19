from smabo_ros.command_result import ABORTED, ACCEPTED, command_id, result


def test_only_a_string_is_an_id():
    assert command_id({"op": "stop", "id": "web-1"}) == "web-1"
    for cmd in ({"op": "stop"}, {"id": ""}, {"id": 3}, ["id"], None, "id"):
        assert command_id(cmd) is None


def test_a_reason_only_when_there_is_one():
    assert result("a", ACCEPTED) == {"id": "a", "status": "accepted"}
    assert result("a", ABORTED, "no map") == {"id": "a", "status": "aborted", "reason": "no map"}
