"""llm_tool_defs: definitions, places and SRDF poses (no ROS)."""

import json

import pytest

from smabo_ros import llm_tool_defs as d


def test_moving_tools_say_so():
    tools = {t["name"]: t for t in d.nav_tools(["kitchen"]) + d.arm_tools(["arm/ready"])}
    assert {n for n, t in tools.items() if t["_meta"]["smabo/moves"]} == {
        "go_to_place", "go_to_position", "move_arm_to_pose"}
    assert tools["go_to_place"]["inputSchema"]["properties"]["name"]["enum"] == ["kitchen"]
    assert all(t["inputSchema"]["type"] == "object" and t["description"] for t in tools.values())


def test_without_places_or_poses_nothing_to_go_to():
    assert "go_to_place" not in [t["name"] for t in d.nav_tools([])]
    assert d.arm_tools([]) == []


def test_places_are_kept_per_map(tmp_path):
    md = str(tmp_path)
    assert d.load_places(md, "room") == {}
    d.save_place(md, "room", " 台所 ", 1.23456, -2, 0.5)
    d.save_place(md, "room", "door", 0, 0, 0)
    assert d.load_places(md, "room") == {"台所": {"x": 1.235, "y": -2.0, "yaw": 0.5},
                                         "door": {"x": 0.0, "y": 0.0, "yaw": 0.0}}
    assert d.load_places(md, "hall") == {}
    with pytest.raises(ValueError):
        d.save_place(md, "room", "", 0, 0, 0)
    with pytest.raises(ValueError):
        d.save_place(md, "../x", "a", 0, 0, 0)      # stays inside maps_dir


def test_broken_places_file_is_empty(tmp_path):
    (tmp_path / "room.places.json").write_text('{"a": {"x": 1}, "b": 3}')
    assert d.load_places(str(tmp_path), "room") == {}
    (tmp_path / "room.places.json").write_text("nope")
    assert d.load_places(str(tmp_path), "room") == {}


def test_srdf_poses():
    srdf = """<robot name="r"><group name="arm"/>
      <group_state name="ready" group="arm"><joint name="j1" value="0"/><joint name="j2" value="0.6"/></group_state>
      <group_state name="odd" group="arm"><joint name="j3" value="0 1 2"/></group_state></robot>"""
    assert d.srdf_poses(srdf) == {"arm/ready": {"group": "arm", "joints": {"j1": 0.0, "j2": 0.6}}}
    assert d.srdf_poses("not xml") == {}


def test_result():
    assert json.loads(d.result("h1", "aborted", "why")) == {"id": "h1", "status": "aborted", "reason": "why"}
