"""costmap_probe.py - глобальный костмап Nav2 по запросу: корпус робота, цена мест (#4369), весь план (#7608).

Сам костмап - тема на сотни килобайт; чтобы узнать цену сотни мест, хватает одного вызова сервиса.
"""

from __future__ import annotations

import threading
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

from .base import wait_future
from .core.map_item_approach import Body, body_of
from .core.sound_floor import CostGrid

COSTS_SRV = "/global_costmap/get_cost_global_costmap"
GRID_SRV = "/global_costmap/get_costmap"
PARAMETERS_SRV = "/global_costmap/global_costmap/get_parameters"
#: Из чего складывается корпус - в порядке аргументов ``body_of``.
_BODY_PARAMETERS = (
    "footprint",
    "footprint_padding",
    "inflation_layer.cost_scaling_factor",
    "inflation_layer.inflation_radius",
)
SERVER_WAIT_S = 1.0
ANSWER_S = 2.0


class CostmapProbe:
    """Вопросы к глобальному костмапу; костмап молчит - ``None``.

    Клиенты заводятся при первом вопросе и больше не снимаются: снятие из потока тула роняло исполнитель узла
    (``tools.approach.RosPathCheck``).
    """

    def __init__(self, node: Any) -> None:
        self._node = node
        self._clients: Dict[str, Any] = {}
        self._lock = threading.Lock()

    def body(self) -> Optional[Body]:
        """Корпус робота и цена клетки, в которой он помещается при любом развороте."""
        from rcl_interfaces.srv import GetParameters  # noqa: PLC0415 - ROS-типы только в рантайме ноды

        request = GetParameters.Request()
        request.names = list(_BODY_PARAMETERS)
        response = self._ask(GetParameters, PARAMETERS_SRV, request)
        if response is None or len(response.values) != len(_BODY_PARAMETERS):
            return None
        footprint, padding, scaling, inflation = response.values
        return body_of(footprint.string_value, padding.double_value, scaling.double_value, inflation.double_value)

    def costs(self, points: Sequence[Tuple[float, float]], frame_id: str) -> Optional[List[float]]:
        """Цена каждой точки: 0 - свободно, 253 и 254 - препятствие, 255 - неизвестно."""
        from geometry_msgs.msg import PoseStamped  # noqa: PLC0415
        from nav2_msgs.srv import GetCosts  # noqa: PLC0415

        request = GetCosts.Request()
        request.use_footprint = False
        for x, y in points:
            pose = PoseStamped()
            pose.header.frame_id = frame_id
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.w = 1.0
            request.poses.append(pose)
        # ``success`` не смотрим: он ложен, когда хоть одна точка за краем карты, а цены остальных верны.
        response = self._ask(GetCosts, COSTS_SRV, request)
        if response is None or len(response.costs) != len(points):
            return None
        return list(response.costs)

    def whole(self, frame_id: str) -> Optional[CostGrid]:
        """Костмап целиком: когда мест нужны тысячи."""
        from nav2_msgs.srv import GetCostmap  # noqa: PLC0415

        response = self._ask(GetCostmap, GRID_SRV, GetCostmap.Request())
        if response is None or response.map.header.frame_id != frame_id:
            return None
        meta = response.map.metadata
        rows = np.frombuffer(response.map.data, np.uint8).reshape(meta.size_y, meta.size_x)
        return CostGrid((meta.origin.position.x, meta.origin.position.y), float(meta.resolution), rows.T)

    def _ask(self, service: Any, name: str, request: Any) -> Optional[Any]:
        """Ответ сервиса; не поднялся, не успел или отказал - ``None``, а почему - в журнале."""
        with self._lock:
            if name not in self._clients:
                self._clients[name] = self._node.create_client(service, name)
            client = self._clients[name]
        try:
            if not client.wait_for_service(timeout_sec=SERVER_WAIT_S):
                raise TimeoutError("сервиса нет")
            future = client.call_async(request)
            if not wait_future(future, ANSWER_S):
                raise TimeoutError("ответа нет")
            return future.result()
        except Exception as exc:  # noqa: BLE001 - костмап молчит, а не падение тула
            self._node.get_logger().warning(f"{name}: {exc}")
            return None
