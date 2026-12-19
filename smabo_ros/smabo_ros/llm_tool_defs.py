"""What llm_tools offers the LLM, without ROS: definitions, named places, arm poses.

A tool definition has the shape of an MCP tool (smabo-protocol's ``/tools``).
"""

from __future__ import annotations

import json
import math
import os
import xml.etree.ElementTree as ET

from .nav_maps import check_name

NAV_TIMEOUT_S = 300
ARM_TIMEOUT_S = 60
MAX_PLACES = 100


def _tool(name: str, description: str, props: dict | None = None, required: list[str] | None = None,
          moves: bool = False, timeout_s: int = 10) -> dict:
    schema = {"type": "object", "properties": props or {}}
    if required:
        schema["required"] = required
    return {"name": name, "description": description, "inputSchema": schema,
            "_meta": {"smabo/moves": moves, "smabo/timeout_s": timeout_s}}


def nav_tools(place_names: list[str]) -> list[dict]:
    """While Nav2 runs on a saved map."""
    out = [
        _tool("where_am_i", "Where the robot is on its map (metres, degrees), and the places it remembers."),
        _tool("remember_place", "Remember where the robot is now under a name, to go back to it later. "
                                "The same name again replaces the place.",
              {"name": {"type": "string", "description": "What to call the place, e.g. kitchen"}}, ["name"]),
        _tool("go_to_position", "Drive to a position on the map, around obstacles. "
                                "Call it only when the person asked the robot to move.",
              {"x_m": {"type": "number"}, "y_m": {"type": "number"},
               "heading_deg": {"type": "number", "description": "Which way to face there (0 = the map's +x, "
                                                                "counter-clockwise); leave out to face the way it goes"}},
              ["x_m", "y_m"], moves=True, timeout_s=NAV_TIMEOUT_S),
    ]
    if place_names:
        out.append(_tool("go_to_place", "Drive to a remembered place, around obstacles. "
                                        "Call it only when the person asked the robot to move.",
                         {"name": {"type": "string", "enum": place_names}}, ["name"],
                         moves=True, timeout_s=NAV_TIMEOUT_S))
    return out


def arm_tools(poses: list[str]) -> list[dict]:
    """While MoveIt runs: the poses its model names (SRDF group_state)."""
    if not poses:
        return []
    return [_tool("move_arm_to_pose", "Move the robot's arm (or gripper, or head) to a named pose, "
                                      "without hitting itself. A name is <part>/<pose>.",
                  {"pose": {"type": "string", "enum": poses}}, ["pose"], moves=True, timeout_s=ARM_TIMEOUT_S)]


def srdf_poses(srdf: str) -> dict[str, dict]:
    """``{"arm/ready": {"group": "arm", "joints": {name: rad}}}`` from an SRDF's group_states."""
    try:
        root = ET.fromstring(srdf)
    except ET.ParseError:
        return {}
    out = {}
    for s in root.iter("group_state"):
        group, name = s.get("group"), s.get("name")
        try:
            joints = {j.get("name"): float(j.get("value")) for j in s.iter("joint")}
        except (TypeError, ValueError):
            continue                       # a joint with several values: not a servo
        if group and name and joints:
            out[f"{group}/{name}"] = {"group": group, "joints": joints}
    return out


# ── places: <maps_dir>/<map>.places.json, {name: {x, y, yaw}} ────────────────
def places_path(maps_dir: str, map_name: str) -> str:
    return os.path.join(maps_dir, check_name(map_name) + ".places.json")


def load_places(maps_dir: str, map_name: str) -> dict[str, dict]:
    try:
        with open(places_path(maps_dir, map_name), encoding="utf-8") as f:
            data = json.load(f)
    except (OSError, ValueError):
        return {}
    if not isinstance(data, dict):
        return {}
    return {str(n): {k: float(p[k]) for k in ("x", "y", "yaw")} for n, p in data.items()
            if isinstance(p, dict) and all(isinstance(p.get(k), (int, float)) for k in ("x", "y", "yaw"))}


def save_place(maps_dir: str, map_name: str, name: str, x: float, y: float, yaw: float) -> dict[str, dict]:
    """Add a place and return them all. ValueError when it cannot be kept."""
    name = name.strip()
    if not name or len(name) > 40:
        raise ValueError("a place's name has 1 to 40 characters")
    places = load_places(maps_dir, map_name)
    if name not in places and len(places) >= MAX_PLACES:
        raise ValueError(f"{MAX_PLACES} places are remembered already")
    places[name] = {"x": round(x, 3), "y": round(y, 3), "yaw": round(yaw, 4)}
    path = places_path(maps_dir, map_name)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(places, f, ensure_ascii=False, indent=2)
    os.replace(tmp, path)
    return places


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def result(call_id: str, status: str, reason: str | None = None, content: str | None = None) -> str:
    """``/tool/result``'s data."""
    out = {"id": call_id, "status": status}
    if reason is not None:
        out["reason"] = reason
    if content is not None:
        out["content"] = content
    return json.dumps(out, ensure_ascii=False)
