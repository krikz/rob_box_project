#!/usr/bin/env python3
"""map_item_trip.py - тул ``go_to_map_item``: подъехать к предмету или надписи карты (#4369, #7302, ADR-0169 §2.5).

К какому предмету - решает ``core.map_items``, где у него встать - ``core.map_item_approach`` по глобальному костмапу
и планировщику Nav2. Сама поездка - та же, что к точке: замок руля, сторож локализации, гашение контроллера, фразы
исхода (``tools.navigation``).
"""

from __future__ import annotations

import time
from functools import partial
from typing import TYPE_CHECKING, Any, Callable, Dict, List, NamedTuple, Optional

from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient

from rob_box_dialog import knowledge as kn

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType
from ..core import map_item_approach, map_items, map_signs
from ..core.action_outcome import NAV_SERVER_UNAVAILABLE, NAV_XY_TOLERANCE_M, trip_ceiling_s
from ..costmap_probe import CostmapProbe
from ..localization_watch import LocalizationWatch
from ..map_pose import MapPose
from .approach import PLANNER_BUDGET_S, PathVerdict, RosPathCheck
from .navigation import (
    ControllerHalt,
    _lock_refusal,
    _nav_failure,
    _pose_failure,
    _send_nav_goal,
    _with_target,
    nav_goal_watch,
    twist_mux_locks,
)

if TYPE_CHECKING:
    from ..waypoint_adapter import WaypointAdapter

#: Почему не поехал - ``outcome`` данных, сверх отказов самой навигации, ``map_items`` и ``kn.NAV_UNKNOWN_TARGET``.
MAP_MISMATCH = "map_mismatch"
NO_ROOM = "no_room"
NO_PATH = "no_path"


class _NotGoing(Exception):
    """Не поехал: ответ тула уже готов."""

    def __init__(self, result: MCPToolResult) -> None:
        super().__init__(result.message)
        self.result = result


class _Trip(NamedTuple):
    """Куда едем и что об этом сказать."""

    route: map_item_approach.Route
    frame_id: str
    #: К чему едем - для фраз.
    goal: map_items.Goal
    #: Он же в данных тула.
    facts: Dict[str, Any]


def _refused(kind: str, message: str, **facts: Any) -> _NotGoing:
    data = {kn.NAV_OUTCOME_FIELD: kind, "reason": kind, "summary": map_items.sentence(message), **facts}
    return _NotGoing(MCPToolResult(success=False, error=kind, message=message, data=data))


class GoToMapItemTool(MCPTool):
    """Подъехать к мебели или технике, отмеченной на карте, и встать к ней лицом."""

    event_source = "action:/navigate_to_pose"
    #: Сторож локализации, замки руля и сторож чужих целей - как у поездки по координатам; ставит ``__init__``.
    localization_watch: Optional[LocalizationWatch] = None

    def __init__(
        self,
        node: Any,
        waypoint_store: "WaypointAdapter",
        pose_source: Callable[[], MapPose],
        layer_source: Callable[[], Optional[Dict[str, Any]]],
        costmap: Optional[CostmapProbe] = None,
        path_check: Optional[RosPathCheck] = None,
    ) -> None:
        super().__init__(node)
        self.nav_client = ActionClient(node, NavigateToPose, "navigate_to_pose")
        self.controller_halt = ControllerHalt(node)
        self.localization_watch = LocalizationWatch(node)
        self.twist_locks = twist_mux_locks(node)
        self.goal_watch = nav_goal_watch(node)
        self._waypoints = waypoint_store
        self._pose_source = pose_source
        self._layer_source = layer_source
        self._costmap = costmap if costmap is not None else CostmapProbe(node)
        self._path_check = path_check if path_check is not None else RosPathCheck(node)

    @property
    def name(self) -> str:
        return "go_to_map_item"

    @property
    def description(self) -> str:
        return (
            "Подъехать к предмету, отмеченному на карте, и встать к нему лицом: диван, стол, холодильник, телевизор, "
            "раковина. Для «подъедь к дивану», «съезди к холодильнику», а знаешь кличку предмета - «поезжай к "
            "Барсику». И к табличке, которую робот раньше прочёл: «подъедь к табличке «Склад»». Что вообще отмечено - "
            "map_items; к точке по имени едет navigate_to_waypoint, к человеку - approach_person. Подходят несколько - "
            "не едет и возвращает их список: спроси, к какому."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="target",
                type="string",
                description="К чему: слово человека или кличка, «диван», «Барсик», «табличка Склад».",
                required=True,
            ),
            MCPToolParameter(
                name="near",
                type="string",
                description=(
                    "Рядом с чем он стоит, если это сказали: имя точки, предмет или стена («кухня», «диван», "
                    "«стена»)."
                ),
                required=False,
                default="",
            ),
            MCPToolParameter(
                name="nearest",
                type="boolean",
                description="Просят ближайший к роботу: «к ближайшему стулу».",
                required=False,
                default=False,
            ),
        ]

    @property
    def slice(self) -> str:
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.LONG

    def execute(self, target: str, near: str = "", nearest: bool = False) -> MCPToolResult:
        started = time.monotonic()
        layer = self._layer_source()
        word = map_items.called(target, layer["items"] if layer else ())
        refusal = _lock_refusal(self, f"К предмету «{word}» не поехал")
        if refusal is not None:
            return _with_target(refusal, word)
        try:
            trip = self._plan(layer, target, near, nearest)
        except _NotGoing as refused:
            self.log_warning(f"🧭 {word}: {refused}")
            return _with_target(refused.result, word)
        return self._drive(trip, trip_ceiling_s() - (time.monotonic() - started))

    def _plan(self, layer: Optional[Dict[str, Any]], target: str, near: str, nearest: bool) -> _Trip:
        """Предмет и место у него; ехать не к чему или нельзя - :class:`_NotGoing`."""
        if not target:
            raise _refused(kn.NAV_UNKNOWN_TARGET, "К чему ехать, не сказано")
        if layer is None:
            raise _refused(map_items.LAYER_SILENT, "Не поехал: слой карты молчит, не знаю, что где стоит")
        place = map_items.place_of(layer["map"], self._waypoints.get_active_map(), self._waypoints.list_waypoints())
        if place.trouble:
            raise _refused(MAP_MISMATCH, "Не поехал: предметы отмечены на другой карте", map_name=place.name)
        pose = self._pose_source()
        if not pose.ok:
            raise _NotGoing(_pose_failure(pose, "Не поехал: не знаю, где стою на карте"))
        now = self.node.get_clock().now().nanoseconds / 1e9
        choice = map_items.choose(layer, place, pose, now, target, near, nearest, map_signs.as_items(layer))
        if choice.options:
            raise _refused(map_items.SEVERAL, f"{choice.trouble}. К какому ехать?", options=choice.options)
        if choice.item is None:
            raise _refused(kn.NAV_UNKNOWN_TARGET, choice.trouble)
        goal = map_items.on_the_road(choice.item)
        return _Trip(self._route(choice.item, pose, goal), pose.frame_id, goal, choice.facts)

    def _route(self, item: Dict[str, Any], pose: MapPose, goal: map_items.Goal) -> map_item_approach.Route:
        """Где встать у предмета. Робот уже у него - там, где стоит: только повернётся."""
        body = self._costmap.body()
        if body is None:
            raise _NotGoing(_nav_failure(NAV_SERVER_UNAVAILABLE))
        robot, costs = (pose.x, pose.y), partial(self._costs, frame_id=pose.frame_id)
        stands = map_item_approach.places(item, body)
        under_robot, *around = costs([robot] + [(stand.x, stand.y) for stand in stands])
        if under_robot == map_item_approach.UNKNOWN_COST:  # под собой робот место знает: карты цен ещё нет
            raise _NotGoing(_nav_failure(NAV_SERVER_UNAVAILABLE))
        here = map_item_approach.own_place(item, body, robot)
        if here and body.fits(under_robot) and not map_item_approach.walled_off(item, here, costs):
            return map_item_approach.Route(here, 0.0, 0)
        if min(around) == map_item_approach.UNKNOWN_COST:
            raise _refused(NO_ROOM, f"К {goal.to} не подъехать: место вокруг {goal.him} на карте не обследовано")
        free = [stand for stand, cost in zip(stands, around) if body.fits(cost)]
        if not free:
            raise _refused(NO_ROOM, f"К {goal.to} не подъехать: рядом нет свободного места")
        route = self._road(item, free, pose, body, costs)
        if route.stand is None:
            raise _refused(NO_PATH, f"Не нашёл, как проехать к {goal.to}", goal_checks=route.asked)
        return route

    def _road(
        self,
        item: Dict[str, Any],
        stands: List[map_item_approach.Stand],
        pose: MapPose,
        body: map_item_approach.Body,
        costs: Callable[[List[map_item_approach.Vec2]], List[float]],
    ) -> map_item_approach.Route:
        """Лучшее из свободных мест: предмет от него не за стеной, дорога есть, в конце её робот повернётся."""
        deadline = time.monotonic() + PLANNER_BUDGET_S
        with self._path_check.session() as ask:

            def way_to(stand: map_item_approach.Stand) -> Optional[PathVerdict]:
                if map_item_approach.walled_off(item, stand, costs):
                    return PathVerdict(False)
                verdict = ask((stand.x, stand.y), stand.heading, pose.frame_id)
                if verdict.reachable:
                    stop = map_item_approach.stop_of(verdict.path, NAV_XY_TOLERANCE_M)
                    if not body.fits(costs([stop])[0]):
                        return None
                return verdict

            return map_item_approach.best(stands, (pose.x, pose.y), way_to, lambda: time.monotonic() > deadline)

    def _costs(self, points: List[map_item_approach.Vec2], frame_id: str) -> List[float]:
        """Цены точек; костмап молчит - :class:`_NotGoing`."""
        costs = self._costmap.costs(points, frame_id)
        if costs is None:
            raise _NotGoing(_nav_failure(NAV_SERVER_UNAVAILABLE))
        return costs

    def _drive(self, trip: _Trip, ceiling: float) -> MCPToolResult:
        stand, path_m, asked = trip.route
        self.log_info(
            f"🧭 {trip.goal.word}: встану в ({stand.x:.2f}, {stand.y:.2f}), до края {stand.gap_m:.2f} м, "
            f"путь {'неизвестен' if path_m is None else format(path_m, '.2f') + ' м'}, мест спрошено {asked}"
        )
        result = _send_nav_goal(
            self.nav_client,
            self.node,
            stand.x,
            stand.y,
            stand.heading,
            frame_id=trip.frame_id,
            halt=self.controller_halt,
            localization=self.localization_watch,
            ceiling=ceiling,
            watch=getattr(self, "goal_watch", None),
        )
        _with_target(
            result,
            trip.goal.word,
            item=trip.facts,
            goal={"x": round(stand.x, 3), "y": round(stand.y, 3), "theta": round(stand.heading, 3)},
            frame_id=trip.frame_id,
            gap_m=round(stand.gap_m, 2),
            path_m=None if path_m is None else round(path_m, 2),
            goal_checks=asked,
        )
        if result.success:
            result.message = _arrived_words(result, trip.goal, trip.facts["on_place"])
            result.data["summary"] = map_items.sentence(result.message)
        return result


def _arrived_words(result: MCPToolResult, goal: map_items.Goal, on_place: bool) -> str:
    there = result.data.get(kn.NAV_ARRIVAL_FIELD) == kn.NAV_ALREADY_THERE
    said = f"Уже стою у {goal.at}, смотрю на {goal.him}" if there else f"Подъехал к {goal.to}"
    return said if on_place else f"{said}. В последний раз я его здесь не нашёл"
