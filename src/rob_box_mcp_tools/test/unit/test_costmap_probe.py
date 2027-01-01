"""``CostmapProbe``: корпус робота и цена мест по глобальному костмапу Nav2 (#4369).

Контракт:
  1. Корпус - из параметров костмапа, цены - по точкам, в том же порядке.
  2. Точка за краем карты остальных не портит: Nav2 отвечает ``success=False``, но цены отдаёт все.
  3. Клиент у сервиса один на всю жизнь узла.
  4. Сервис не поднялся, не ответил или отказал - ``None`` и строка в журнале, а не падение тула. Ответил не всё -
     тоже ``None``.
  5. Костмап целиком - таблица ``[x, y]`` со своим началом; он в другом кадре - ``None`` (#7608).
"""

from __future__ import annotations

import array
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from rob_box_mcp_tools import costmap_probe
from rob_box_mcp_tools.core.map_item_approach import body_of

pytestmark = pytest.mark.unit

FOOTPRINT = "[[0.3, 0.3], [0.3, -0.3], [-0.3, -0.3], [-0.3, 0.3]]"
BODY_VALUES = [
    SimpleNamespace(string_value=FOOTPRINT),
    SimpleNamespace(double_value=0.03),
    SimpleNamespace(double_value=3.0),
    SimpleNamespace(double_value=1.5),
]
POINTS = [(1.0, 2.0), (3.0, -4.0)]


class _Costs:
    class Request:
        def __init__(self):
            self.use_footprint = True
            self.poses = []


class _Parameters:
    class Request:
        names = ()


def _pose():
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=""),
        pose=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0), orientation=SimpleNamespace(w=0.0)),
    )


@pytest.fixture(autouse=True)
def ros_types(monkeypatch):
    """Типы ROS, которые зонд берёт в момент вопроса."""
    for module, member, value in (
        ("rcl_interfaces.srv", "GetParameters", _Parameters),
        ("nav2_msgs.srv", "GetCosts", _Costs),
        ("geometry_msgs.msg", "PoseStamped", _pose),
    ):
        monkeypatch.setitem(sys.modules, module, SimpleNamespace(**{member: value}))


class Future:
    """Ответ сервиса: ``None`` - так и не пришёл, исключение - сервис отказал."""

    def __init__(self, answer):
        self._answer = answer

    def add_done_callback(self, callback):
        if self._answer is not None:
            callback(self)

    def result(self):
        if isinstance(self._answer, Exception):
            raise self._answer
        return self._answer


class Nav2:
    """Узел, через который видны сервисы костмапа; на любой вопрос они отвечают ``answer``."""

    def __init__(self, answer, up=True):
        self._answer = answer
        self._up = up
        self.clients = []
        self.asked = []
        self.get_logger = MagicMock()

    def create_client(self, service, name):
        self.clients.append((service, name))
        return SimpleNamespace(wait_for_service=lambda timeout_sec: self._up, call_async=self._ask)

    def _ask(self, request):
        self.asked.append(request)
        return Future(self._answer)


def test_body_comes_from_the_costmap_parameters():
    nav2 = Nav2(SimpleNamespace(values=BODY_VALUES))
    assert costmap_probe.CostmapProbe(nav2).body() == body_of(FOOTPRINT, 0.03, 3.0, 1.5)
    assert nav2.clients == [(_Parameters, "/global_costmap/global_costmap/get_parameters")]
    assert nav2.asked[0].names == [
        "footprint",
        "footprint_padding",
        "inflation_layer.cost_scaling_factor",
        "inflation_layer.inflation_radius",
    ]


def test_costs_come_back_in_the_order_of_the_points():
    nav2 = Nav2(SimpleNamespace(success=True, costs=[0.0, 252.0]))
    assert costmap_probe.CostmapProbe(nav2).costs(POINTS, "map") == [0.0, 252.0]
    assert nav2.clients == [(_Costs, "/global_costmap/get_cost_global_costmap")]
    (request,) = nav2.asked
    assert request.use_footprint is False
    assert [(pose.header.frame_id, pose.pose.position.x, pose.pose.position.y) for pose in request.poses] == [
        ("map", 1.0, 2.0),
        ("map", 3.0, -4.0),
    ]
    assert {pose.pose.orientation.w for pose in request.poses} == {1.0}


def test_point_beyond_the_map_does_not_spoil_the_others():
    nav2 = Nav2(SimpleNamespace(success=False, costs=[0.0, 255.0]))
    assert costmap_probe.CostmapProbe(nav2).costs(POINTS, "map") == [0.0, 255.0]


def test_client_of_a_service_is_made_once():
    nav2 = Nav2(SimpleNamespace(values=BODY_VALUES, costs=[0.0, 0.0]))
    probe = costmap_probe.CostmapProbe(nav2)
    for _ in range(3):
        assert probe.body() is not None
        assert probe.costs(POINTS, "map") is not None
    assert len(nav2.clients) == 2


@pytest.mark.parametrize(
    "nav2, why",
    [
        (Nav2(SimpleNamespace(values=BODY_VALUES, costs=[0.0, 0.0]), up=False), "сервиса нет"),
        (Nav2(None), "ответа нет"),
        (Nav2(RuntimeError("сервис снят")), "сервис снят"),
    ],
    ids=["not_up", "no_answer", "refused"],
)
def test_silent_costmap_is_none_and_the_log_says_why(nav2, why, monkeypatch):
    monkeypatch.setattr(costmap_probe, "ANSWER_S", 0.0)
    probe = costmap_probe.CostmapProbe(nav2)
    assert probe.body() is None
    assert probe.costs(POINTS, "map") is None
    assert [call.args[0] for call in nav2.get_logger.return_value.warning.call_args_list] == [
        f"/global_costmap/global_costmap/get_parameters: {why}",
        f"/global_costmap/get_cost_global_costmap: {why}",
    ]


def test_the_whole_costmap_is_a_table_by_x_and_y(monkeypatch):
    monkeypatch.setitem(sys.modules, "nav2_msgs.srv", SimpleNamespace(GetCostmap=SimpleNamespace(Request=object)))
    meta = SimpleNamespace(
        size_x=3, size_y=2, resolution=0.05, origin=SimpleNamespace(position=SimpleNamespace(x=-1.5, y=2.0))
    )
    rows = array.array("B", [0, 10, 253, 254, 255, 7])
    nav2 = Nav2(SimpleNamespace(map=SimpleNamespace(header=SimpleNamespace(frame_id="map"), metadata=meta, data=rows)))
    grid = costmap_probe.CostmapProbe(nav2).whole("map")
    assert (grid.low, grid.cell_m, grid.costs.tolist()) == ((-1.5, 2.0), 0.05, [[0, 254], [10, 255], [253, 7]])
    assert nav2.clients[0][1] == "/global_costmap/get_costmap"
    assert costmap_probe.CostmapProbe(nav2).whole("odom") is None


def test_incomplete_answer_is_no_answer():
    probe = costmap_probe.CostmapProbe(Nav2(SimpleNamespace(values=BODY_VALUES[:3], costs=[0.0])))
    assert probe.body() is None
    assert probe.costs(POINTS, "map") is None
