"""#5888: раскладка меток потолка темой /ceiling_tags/layout (rob_box_sim.ceiling_tags_layout) — без ROS."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from rob_box_sim import ceiling_tags_layout as ctl

REPO_ROOT = Path(__file__).resolve().parents[3]
SIM_LAUNCH = REPO_ROOT / "src" / "rob_box_sim" / "launch" / "sim.launch.py"


def test_layout_file_sits_next_to_the_world():
    assert ctl.layout_path("/sim_worlds/local/new_year/building_new_year_close.sdf") == Path(
        "/sim_worlds/local/new_year/building_new_year_close.tags.json"
    )
    assert ctl.layout_path("/sim_worlds/building") == Path("/sim_worlds/building.tags.json")


def test_message_is_the_world_layout_in_map_frame_from_the_sim():
    layout = {
        "version": 1,
        "frame": "world",
        "family": "36h11",
        "size": 0.119,
        "tags": {"108": {"x": 0, "y": 0, "z": 3.11, "yaw": 0.0}, "100": {"x": 6, "y": 0, "z": 3.11, "yaw": 0.0}},
    }
    message = json.loads(ctl.layout_message(layout))
    assert message["frame"] == "map" and message["source"] == "sim"
    assert (message["family"], message["size"], message["version"]) == ("36h11", 0.119, 1)
    assert list(message["tags"]) == ["100", "108"]
    assert message["tags"]["108"] == {"x": 0, "y": 0, "z": 3.11, "yaw": 0.0}
    assert layout["frame"] == "world"  # исходник не тронут


def test_unknown_frame_is_refused():
    with pytest.raises(ValueError):
        ctl.layout_message({"frame": "odom", "tags": {}})


def test_sim_launch_publishes_the_layout_with_the_ceiling_camera():
    text = SIM_LAUNCH.read_text(encoding="utf-8")
    start = text.index("ceiling_tags_layout = ExecuteProcess(")
    block = text[start : text.index(")\n", text.index("condition=", start)) + 1]
    assert '"rob_box_sim.ceiling_tags_layout", "--world", world' in block
    assert 'IfCondition(LaunchConfiguration("ceiling_camera"))' in block
    assert "        ceiling_tags_layout,\n" in text
    assert ctl.LAYOUT_TOPIC == "/ceiling_tags/layout"
