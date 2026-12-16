"""``list_waypoints`` говорит, у какой точки стоит робот и сколько до остальных (прогон владельца 16.12 15:32Z).

Личность начала маршрут «в холл», стоя в холле: ``already_there`` за 0,9 с, и вереница кончилась без движения — тул отдавал
только имена и координаты, позы робота в ответе не было. Контракт:
  1. ``here`` — точка ближе ``HERE_RADIUS_M`` (0,5 м), иначе ``None``; ``distance_m`` у каждой точки — по прямой от робота.
  2. В сообщении точки идут от ближней к дальней, точка «здесь» названа отдельно.
  3. Позы нет (нет TF, нет источника) — список как раньше и честное «где стою — неизвестно», не нули и не одометрия.
"""

import importlib.util
import math
import sys
import types
from pathlib import Path
from unittest.mock import MagicMock

import pytest

from rob_box_mcp_tools import map_pose as mp
from rob_box_mcp_tools.waypoint_store import WaypointStore
from rob_box_nav_common.tf_lookup import NoTransform, RigidTransform

_PKG = Path(__file__).resolve().parents[2] / "rob_box_mcp_tools"


@pytest.fixture
def nav(monkeypatch):
    for name in (
        "rclpy", "rclpy.action", "geometry_msgs", "geometry_msgs.msg", "nav2_msgs", "nav2_msgs.action",
        "action_msgs", "action_msgs.srv", "action_msgs.msg",
    ):
        monkeypatch.setitem(sys.modules, name, MagicMock())
    tools_pkg = types.ModuleType("rob_box_mcp_tools.tools")
    tools_pkg.__path__ = [str(_PKG / "tools")]
    monkeypatch.setitem(sys.modules, "rob_box_mcp_tools.tools", tools_pkg)
    monkeypatch.delitem(sys.modules, "rob_box_mcp_tools.tools.navigation", raising=False)
    spec = importlib.util.spec_from_file_location(
        "rob_box_mcp_tools.tools.navigation", _PKG / "tools" / "navigation.py"
    )
    module = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, spec.name, module)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def store():
    s = WaypointStore(db_path=":memory:")
    # точки этажа (building.goals.yaml): холл в начале карты, вахта и столовая рядом, библиотека в конце коридора
    s.save_waypoint("холл", 0.21, 0.02, 0.0, frame_id="map")
    s.save_waypoint("библиотека", 20.12, -2.37, -1.52, frame_id="map")
    s.save_waypoint("вахта", 4.7, 0.0, 0.0, frame_id="map")
    s.save_waypoint("столовая", 5.96, -2.38, -1.5, frame_id="map")
    yield s
    s.close()


class _Session:
    def __init__(self, outcome):
        self.outcome = outcome

    def latest(self, target, source, timeout_sec):
        if isinstance(self.outcome, type) and issubclass(self.outcome, Exception):
            raise self.outcome("boom")
        return self.outcome

    def close(self):
        pass


def _robot_at(x, y):
    return mp.MapPoseSource(lambda: _Session(RigidTransform(translation=(x, y, 0.0), rotation=(0.0, 0.0, 0.0, 1.0))))


def _tool(nav, store, pose_source):
    tool = nav.ListWaypointsTool.__new__(nav.ListWaypointsTool)
    tool.node = MagicMock()
    tool.waypoint_store = store
    tool._pose_source = pose_source
    return tool


@pytest.mark.unit
def test_robot_in_the_hall_is_told_it_is_there_and_the_rest_go_nearest_first(nav, store):
    res = _tool(nav, store, _robot_at(0.0, 0.0)).execute()
    assert res.success is True
    assert res.data["here"] == "холл" and res.data["pose_known"] is True
    distances = {w["name"]: w["distance_m"] for w in res.data["waypoints"]}
    assert distances == {"холл": 0.2, "библиотека": 20.3, "вахта": 4.7, "столовая": 6.4}
    assert "ты у точки «холл»" in res.message
    listed = res.message.split("По прямой от тебя: ", 1)[1]
    assert listed.index("вахта 4.7 м") < listed.index("столовая 6.4 м") < listed.index("библиотека 20.3 м")
    assert "холл 0.2" not in listed, "точка «здесь» — отдельно, не в очереди поездок"


@pytest.mark.unit
def test_between_points_no_point_is_here(nav, store):
    res = _tool(nav, store, _robot_at(10.0, 0.0)).execute()
    assert res.data["here"] is None
    assert "ни у одной точки не стоишь" in res.message
    assert res.message.split("По прямой от тебя: ", 1)[1].startswith("столовая 4.7 м, вахта 5.3 м")


@pytest.mark.unit
def test_here_radius_is_wider_than_the_nav2_goal_tolerance(nav, store):
    """Приехав, робот встаёт в 0,22–0,32 м от точки; «у точки» он и там, хотя Nav2 повёз бы ещё раз."""
    assert nav.ListWaypointsTool.HERE_RADIUS_M == 0.5 > 0.32
    assert _tool(nav, store, _robot_at(0.21 + 0.45, 0.02)).execute().data["here"] == "холл"
    assert _tool(nav, store, _robot_at(0.21 + 0.6, 0.02)).execute().data["here"] is None


@pytest.mark.unit
def test_without_tf_the_list_is_honest_about_the_unknown_pose(nav, store):
    source = mp.MapPoseSource(lambda: _Session(NoTransform))
    res = _tool(nav, store, source).execute()
    assert res.success is True
    assert res.data["here"] is None and res.data["pose_known"] is False
    assert all("distance_m" not in w for w in res.data["waypoints"])
    assert res.message.endswith("где стою — неизвестно: " + mp.POSE_FAILURE_REASONS["no_transform"])


@pytest.mark.unit
def test_without_pose_source_it_still_lists_points(nav, store):
    res = _tool(nav, store, None).execute()
    assert res.success is True and res.data["pose_known"] is False
    assert sorted(w["name"] for w in res.data["waypoints"]) == ["библиотека", "вахта", "столовая", "холл"]


@pytest.mark.unit
def test_tool_waits_for_tf_like_get_current_pose(nav):
    """Поза — сеанс TF до 1,5 с: тул FAST, как «где ты», а не INSTANT."""
    tool = nav.ListWaypointsTool.__new__(nav.ListWaypointsTool)
    assert tool.execution_type == nav.ToolExecutionType.FAST
    assert "here" in tool.description and "distance_m" in tool.description
