"""Комнаты называют посреди съёмки карты: точка держится за узлы графа rtabmap рядом и встаёт на место вместе с ними.

Робот объезжает дом, человек говорит «это кухня». К концу съёмки петля замыкается, и узлы графа сдвигаются: записанные при
съёмке координаты указывали бы мимо кухни.
"""

import json
import math
import sqlite3
import sys
import types
from unittest.mock import MagicMock

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_mcp_tools import map_hold
from rob_box_mcp_tools.mapping_state import MappingState
from rob_box_mcp_tools.waypoint_store import WaypointStore

from . import test_mapping as tm
from .test_issue_4363_mapping_phrases import _spoken
from .test_issue_4390_waypoint_frame_map import _MAP_FROM_BASE, _source, nav  # noqa: F401 - фикстура модуля навигации

#: Узлы у кухни: робот стоял рядом с ними, когда её назвали.
NODES = {40: (3.0, -1.2, math.pi / 2), 41: (3.0, -1.1, math.pi / 2), 42: (3.0, -1.05, math.pi / 2), 7: (2.8, -1.0, 0.0)}


def shifted(nodes, dx, dy, turn):
    """Те же узлы после замыкания петли: вся карта рядом повернулась и съехала."""
    cos, sin = math.cos(turn), math.sin(turn)
    return {node: (cos * x - sin * y + dx, sin * x + cos * y + dy, yaw + turn) for node, (x, y, yaw) in nodes.items()}


@pytest.fixture
def store():
    s = WaypointStore(db_path=":memory:")
    s.create_map("дом")
    yield s
    s.close()


class Graph:
    """Граф карты у rtabmap: узлы рядом и все."""

    def __init__(self, near=None, whole=None):
        self._near, self._whole, self.asked = near, whole, []

    def near(self, x, y):
        self.asked.append((x, y))
        return self._near

    def whole(self):
        return self._whole


def place_of(store, name):
    point = store.get_waypoint(name)
    return point["x"], point["y"], point["theta"]


# --- за что держится точка --------------------------------------------------------------------------------------------------


@pytest.mark.unit
def test_the_point_moves_with_its_node(store):
    store.save_waypoint("кухня", 3.0, -1.0, math.pi / 2, frame_id="map")
    assert store.hold_waypoint("Кухня", 3.0, -1.0, map_hold.hold((3.0, -1.0, math.pi / 2), NODES))

    moved = map_hold.settle(store, shifted(NODES, 0.5, 0.2, 0.1))

    x, y = math.cos(0.1) * 3.0 + math.sin(0.1) + 0.5, math.sin(0.1) * 3.0 - math.cos(0.1) + 0.2
    assert place_of(store, "кухня") == pytest.approx((x, y, math.pi / 2 + 0.1))
    assert moved == {"кухня": pytest.approx(math.dist((x, y), (3.0, -1.0)))}


@pytest.mark.unit
def test_the_point_stands_by_the_last_nodes_and_survives_without_the_first():
    holders = map_hold.hold((3.0, -1.0, 0.0), NODES)
    assert [node for node, *_ in json.loads(holders)] == [42, 41, 40], "след прошлого захода (7) мог съехать"
    left = {node: place for node, place in NODES.items() if node != 42}
    assert map_hold.held_at(holders, left) == pytest.approx((3.0, -1.0, 0.0))
    assert map_hold.held_at(holders, {7: NODES[7]}) is None
    assert map_hold.hold((3.0, -1.0, 0.0), {}) is None


@pytest.mark.unit
def test_the_course_stays_within_a_turn(store):
    store.save_waypoint("кухня", 0.0, 0.0, 3.0)
    store.hold_waypoint("кухня", 0.0, 0.0, map_hold.hold((0.0, 0.0, 3.0), {1: (0.0, 0.0, 0.0)}))
    map_hold.settle(store, {1: (0.0, 0.0, 1.0)})
    assert place_of(store, "кухня")[2] == pytest.approx(4.0 - 2 * math.pi)


@pytest.mark.unit
def test_a_point_named_again_does_not_hold_on_to_the_old_place(store):
    old = map_hold.hold((3.0, -1.0, 0.0), NODES)
    store.save_waypoint("кухня", 3.0, -1.0)
    store.hold_waypoint("кухня", 3.0, -1.0, old)
    store.save_waypoint("кухня", 8.0, 8.0)
    assert store.held_waypoints() == []
    assert not store.hold_waypoint("кухня", 3.0, -1.0, old), "ответ rtabmap о старом месте опоздал"


@pytest.mark.unit
def test_points_of_another_map_stay(store):
    store.save_waypoint("кухня", 3.0, -1.0)
    store.hold_waypoint("кухня", 3.0, -1.0, map_hold.hold((3.0, -1.0, 0.0), NODES))
    home = store.get_active_map_id()
    store.create_map("дача")
    assert map_hold.settle(store, shifted(NODES, 1.0, 1.0, 0.0)) == {}
    store.set_active_map(home)
    assert place_of(store, "кухня")[:2] == (3.0, -1.0)


@pytest.mark.unit
def test_the_old_base_gets_the_column(tmp_path):
    path = str(tmp_path / "tools.db")
    first = WaypointStore(db_path=path)
    first.save_waypoint("кухня", 1.0, 2.0)
    first.close()
    raw = sqlite3.connect(path)
    raw.execute("ALTER TABLE waypoints DROP COLUMN holders")
    raw.commit()
    raw.close()
    again = WaypointStore(db_path=path)
    assert again.held_waypoints() == [] and place_of(again, "кухня")[:2] == (1.0, 2.0)
    again.close()


# --- «это кухня» посреди съёмки ----------------------------------------------------------------------------------------------


@pytest.fixture
def at_once(nav, monkeypatch):  # noqa: F811 - фикстура
    """Узлы графа точка спрашивает в своём потоке; здесь - сразу."""
    monkeypatch.setattr(nav.threading, "Thread", lambda target, args, daemon: types.SimpleNamespace(start=lambda: target(*args)))
    return nav


def _save(nav, store, graph):  # noqa: F811
    tool = nav.SaveWaypointTool.__new__(nav.SaveWaypointTool)
    tool.node, tool.waypoint_store, tool.map_graph = MagicMock(), store, graph
    tool._pose_source, _ = _source(_MAP_FROM_BASE)
    return tool


@pytest.mark.unit
def test_a_room_named_on_the_way_holds_on_to_the_nodes_nearby(at_once, store):
    graph = Graph(near=NODES)
    assert _save(at_once, store, graph).execute("кухня").success is True
    assert graph.asked == [pytest.approx((3.0, -1.0))]
    assert [point["name"] for point in store.held_waypoints()] == ["кухня"]


@pytest.mark.unit
@pytest.mark.parametrize("near", [None, {}])
def test_without_nodes_the_point_is_saved_as_before(at_once, store, near):
    tool = _save(at_once, store, Graph(near=near))
    assert tool.execute("кухня").success is True
    assert place_of(store, "кухня")[:2] == pytest.approx((3.0, -1.0)) and store.held_waypoints() == []


@pytest.mark.unit
def test_points_may_be_named_while_the_map_is_drawn():
    state = MappingState()
    state.set_mapping()
    assert all(state.is_tool_allowed(tool) for tool in ("save_waypoint", "list_waypoints", "delete_waypoint"))
    assert not state.is_tool_allowed("navigate_to_waypoint"), "ехать по недописанной карте нельзя (решение 08.12.2026)"


# --- карта дописана ------------------------------------------------------------------------------------------------------------


def _pose(x, y, yaw):
    turn = types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
    return types.SimpleNamespace(position=types.SimpleNamespace(x=x, y=y, z=0.0), orientation=turn)


@pytest.fixture
def rig(monkeypatch):
    """Модуль тулов карты и фейковый узел rtabmap."""
    tm._install_fake_service_modules(monkeypatch)
    module = tm._load_mapping_module(monkeypatch)
    monkeypatch.setattr(module, "wait_future", lambda future, timeout_sec: not isinstance(future, tm._NeverDoneFuture))
    return types.SimpleNamespace(module=module, node=tm._FakeNode())


def _near_service(monkeypatch):
    class GetNodesInRadius:
        class Request:
            pass

    monkeypatch.setattr(sys.modules["rtabmap_msgs.srv"], "GetNodesInRadius", GetNodesInRadius, raising=False)


@pytest.mark.unit
def test_the_graph_is_asked_for_the_nodes_nearby_and_for_all(rig, monkeypatch):
    _near_service(monkeypatch)
    graph = rig.module.MapGraph(rig.node)
    near, whole = (rig.node.clients[f"/rtabmap/rtabmap/{name}"] for name in ("get_nodes_in_radius", "get_map_data"))
    seen = types.SimpleNamespace(ids=[42, -7], poses=[_pose(3.0, -1.05, 1.5), _pose(0.0, 0.0, 0.0)])
    near.result_value = seen
    whole.result_value = types.SimpleNamespace(
        data=types.SimpleNamespace(graph=types.SimpleNamespace(poses_id=seen.ids, poses=seen.poses)))

    assert graph.near(3.0, -1.0) == graph.whole() == {42: pytest.approx((3.0, -1.05, 1.5))}, "-7 - метка, а не место робота"
    asked, all_of_it = near.requests[0], whole.requests[0]
    assert (asked.x, asked.y, asked.radius) == (3.0, -1.0, map_hold.NEAR_M)
    assert all_of_it.global_map and all_of_it.optimized and all_of_it.graph_only
    near.ready = whole.ready = False
    assert graph.near(3.0, -1.0) is None and graph.whole() is None


@pytest.mark.unit
def test_without_rtabmap_messages_there_is_no_graph(rig):
    graph = rig.module.MapGraph(rig.node)  # GetNodesInRadius в rtabmap_msgs нет: старая сборка или другая Pi
    assert graph.near(0.0, 0.0) is None and graph.whole() is None


def _named(store, *names):
    for name in names:
        store.save_waypoint(name, 3.0, -1.0, 0.0)
        store.hold_waypoint(name, 3.0, -1.0, map_hold.hold((3.0, -1.0, 0.0), NODES))


@pytest.mark.unit
def test_the_finished_map_puts_the_rooms_in_place_and_names_them(rig, store):
    _named(store, "кухня", "зал")
    graph = Graph(whole=shifted(NODES, 0.5, 0.2, 0.0))
    done = rig.module.FinishMappingTool(rig.node, store, map_graph=graph).execute()

    assert done.success is True
    assert place_of(store, "кухня")[:2] == pytest.approx((3.5, -0.8))
    assert done.data[kn.MAP_POINTS_FIELD] == "зал, кухня"
    assert _spoken("finish_mapping", {}, done) == "Карта «дом» сохранена. Знаю на ней: зал, кухня."


@pytest.mark.unit
def test_many_rooms_are_not_read_out_one_by_one(rig, store):
    _named(store, *(f"кабинет {number}" for number in range(1, 9)))
    done = rig.module.FinishMappingTool(rig.node, store, map_graph=Graph(whole=NODES)).execute()
    assert done.data[kn.MAP_POINTS_FIELD].endswith("кабинет 6 и ещё 2")


@pytest.mark.unit
@pytest.mark.parametrize("broken", ["graph", "store"])
def test_the_map_is_finished_even_if_the_points_are_not_moved(rig, store, broken, monkeypatch):
    _named(store, "кухня")
    if broken == "store":
        monkeypatch.setattr(store, "held_waypoints", MagicMock(side_effect=sqlite3.OperationalError("locked")))
    done = rig.module.FinishMappingTool(rig.node, store, map_graph=Graph(whole=None)).execute()
    assert done.success is True and place_of(store, "кухня")[:2] == (3.0, -1.0)
    assert rig.node.get_logger().warning_messages


@pytest.mark.unit
def test_an_optimized_map_moves_its_points_too(rig, store):
    _named(store, "кухня")
    done = rig.module.OptimizeMapTool(rig.node, store, Graph(whole=shifted(NODES, 0.0, 1.0, 0.0))).execute()
    assert done.success is True and place_of(store, "кухня")[:2] == pytest.approx((3.0, 0.0))
