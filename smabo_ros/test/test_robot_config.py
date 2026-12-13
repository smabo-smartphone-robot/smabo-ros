"""robot_config: the robot configurations, their URDF args and stacks."""

import os

import pytest

from smabo_ros import robot_config as rc

ROBOTS = os.path.join(os.path.dirname(__file__), "..", "..", "smabo_description", "robots")


@pytest.mark.parametrize("name, args, stacks", [
    ("base", {"arm": "false", "hand": "false", "breadboard": "false", "mount": "none"},
     {"nav": False, "plan": False}),
    ("mobile", {"arm": "false", "hand": "false", "breadboard": "true", "mount": "dg01d_e"},
     {"nav": True, "plan": False}),
    ("arm", {"arm": "true", "hand": "false", "breadboard": "false", "mount": "none"},
     {"nav": False, "plan": True}),
])
def test_shipped_configurations(name, args, stacks):
    cfg = rc.load(name, ROBOTS)
    assert cfg["name"] == name
    assert rc.xacro_args(cfg) == args
    assert rc.stacks(cfg) == stacks


def test_unset_is_base(monkeypatch):
    monkeypatch.delenv("SMABO_ROBOT", raising=False)
    assert rc.load(directory=ROBOTS)["name"] == "base"
    monkeypatch.setenv("SMABO_ROBOT", "arm")
    assert rc.load(directory=ROBOTS)["name"] == "arm"


def test_a_path(tmp_path):
    p = tmp_path / "mine.yaml"
    p.write_text("mount: tt_motor\nhand: true\n")
    cfg = rc.load(str(p))
    assert cfg["name"] == "mine"
    assert rc.xacro_args(cfg) == {"arm": "false", "hand": "true", "breadboard": "false",
                                  "mount": "tt_motor"}
    assert rc.stacks(cfg) == {"nav": False, "plan": False}   # TT motors: no encoders, no lidar


@pytest.mark.parametrize("text, message", [
    ("mount: wheels\n", "mount must be"),
    ("hand: yes please\n", "hand must be"),
    ("arm: true\n", "arm must be"),
    ("arm: {model: other_arm}\n", "arm must be"),
    ("arm: {model: smabo_arm, at: base_link}\n", "unknown arm keys"),
    ("legs: 4\n", "unknown keys"),
    ("- mount\n", "must be a mapping"),
    ("mount: [\n", "mine.yaml"),
])
def test_bad_files(tmp_path, text, message):
    p = tmp_path / "mine.yaml"
    p.write_text(text)
    with pytest.raises(rc.ConfigError, match=message):
        rc.load(str(p))


def test_missing():
    with pytest.raises(rc.ConfigError, match="no robot configuration"):
        rc.load("nothing_like_this", ROBOTS)


def test_list_robots(tmp_path):
    names = [r["name"] for r in rc.list_robots(ROBOTS, "")]
    assert names == ["arm", "base", "mobile"]
    mobile = [r for r in rc.list_robots(ROBOTS, "") if r["name"] == "mobile"][0]
    assert mobile == {"name": "mobile", "source": "mobile", "stacks": {"nav": True, "plan": False}}
    (tmp_path / "my_arm.yaml").write_text("arm: {model: smabo_arm}\n")
    (tmp_path / "broken.yaml").write_text("mount: wheels\n")
    extra = [r for r in rc.list_robots(ROBOTS, str(tmp_path)) if r["source"].startswith(str(tmp_path))]
    assert extra == [{"name": "my_arm", "source": str(tmp_path / "my_arm.yaml"),
                      "stacks": {"nav": False, "plan": True}}]


def test_merge():
    mobile, arm, base = rc.load("mobile", ROBOTS), rc.load("arm", ROBOTS), rc.load("base", ROBOTS)
    assert rc.merge([], base) == base
    m = rc.merge([mobile, arm], base)
    assert (m["name"], m["mount"], m["arm"], m["breadboard"]) == ("mobile + arm", "dg01d_e", {"model": "smabo_arm"}, True)
    # one model serving both stacks: itself
    assert rc.merge([mobile, mobile], base)["name"] == "mobile"
