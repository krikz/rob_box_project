#!/usr/bin/env python3
"""find_sound.py - тул ``find_sound``: «найди, где пищит», «поищи, где капает» (#7608).

С одного места слышно, с какой стороны звук, но не как далеко. Робот прислушивается, сам выбирает, куда отъехать, прислушивается
ещё - и, когда точка сошлась, подъезжает к ней и слушает там: издали обманывает и отражение от стены. Не здесь - ищет дальше.
Точку и места считает ``core.sound_search`` по костмапу Nav2; подъезд - тот же, что к предмету карты (``go_to_map_item``), вплоть до
планировщика и замка руля.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from functools import partial
from itertools import islice
from typing import TYPE_CHECKING, Any, Callable, Dict, List, Optional, Tuple

from rob_box_dialog import knowledge as kn
from rob_box_nav_common.heard_status import HeardStatus

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType
from ..core import board_turn, map_items, sound_floor, sound_place, sound_search
from ..core.action_outcome import (
    NAV_ABORTED,
    NAV_GOAL_STALLED,
    NAV_SERVER_UNAVAILABLE,
    NAV_SUCCEEDED,
    NAV_TIMEOUT,
    trip_ceiling_s,
)
from ..costmap_probe import CostmapProbe
from ..ear_feed import EarFeed
from ..map_pose import MapPose
from ..motion_calls import CALLS
from .approach import RosPathCheck
from .hear_around import NO_EAR
from .map_item_trip import GoToMapItemTool, _NotGoing, _refused, _Trip
from .navigation import _lock_refusal, _nav_failure, _pose_failure, _send_nav_goal

if TYPE_CHECKING:
    from ..waypoint_adapter import WaypointAdapter

#: Сколько слушать на остановке, с: датчик дыма с севшей батарейкой пищит раз в сорок секунд. Слышно сразу - сразу и едем.
LISTEN_S = 65.0
#: На столько остановок без звука подряд поиск кончается: затихло.
SILENT_STOPS = 2
#: Сколько мест спросить у планировщика, пока не найдётся дорога: в комнате, куда не заехать, их дюжина.
ASKED = 16
#: Подъезд к точке - не дольше, с; он и последняя остановка должны уложиться в срок поездки.
COME_UP_S = 120.0

#: Почему не нашёл - ``reason`` данных, сверх отказов поездки и ``hear_around.NO_EAR``.
NO_TURN = "board_turn_unknown"
SILENT = "silent"
NOT_FOUND = "sound_not_found"
#: Место не достать - спросим другое; стоп, руль и потеря карты - конец поиска.
SKIP_OUTCOMES = (NAV_ABORTED, NAV_TIMEOUT, NAV_GOAL_STALLED)

_GOAL = map_items.Goal("источник звука", "источнику звука", "источника звука", "него")


@dataclass(frozen=True)
class _Hunt:
    """Что ищем, как повёрнута плата и когда пора заканчивать (часы ``monotonic``)."""

    wanted: sound_search.Wanted
    turn: board_turn.Turn
    deadline: float

    @property
    def left(self) -> float:
        return self.deadline - time.monotonic()


class FindSoundTool(GoToMapItemTool, MCPTool):
    """Найти, откуда звук, и подъехать."""

    event_source = "action:/navigate_to_pose"

    def __init__(
        self,
        node: Any,
        waypoint_store: "WaypointAdapter",
        pose_source: Callable[[], MapPose],
        layer_source: Callable[[], Optional[Dict[str, Any]]],
        ear: EarFeed,
        turn: Callable[[], Optional[board_turn.Turn]] = board_turn.known,
        clock: Callable[[], float] = time.time,
        costmap: Optional[CostmapProbe] = None,
        path_check: Optional[RosPathCheck] = None,
    ) -> None:
        super().__init__(node, waypoint_store, pose_source, layer_source, costmap=costmap, path_check=path_check)
        self._ear = ear
        self._turn = turn
        self._clock = clock

    @property
    def name(self) -> str:
        return "find_sound"

    @property
    def description(self) -> str:
        return (
            "Найти, где источник звука - пищит, капает, гудит, стучит, - и подъехать к нему. Звать на «найди, где пищит», «поищи, "
            "где капает», «что-то гудит - съезди найди». Робот прислушивается, сам отъезжает в несколько мест, прислушивается ещё, "
            "подъезжает и говорит, где нашёл. Идёт минуты, всё это время молчит. Просто сказать, откуда звук, никуда не уезжая, - "
            "hear_around; найти человека - find_person."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="sound",
                type="string",
                description="Что ищем: пищит - «писк», капает, течёт - «вода», гудит - «гул». Не сказали или нет в списке - не заполняй.",
                required=False,
                default="",
                enum=[
                    "писк", "вода", "стук", "гул", "звонок", "телефон", "сирена", "лай", "кошка", "плач", "крик", "кашель", "храп",
                    "пылесос", "стекло", "хлопки", "салют", "музыка", "пила или дрель",
                ],
                enum_strict=False,
            ),
        ]

    @property
    def slice(self) -> str:
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.LONG

    def execute(self, sound: str = "") -> MCPToolResult:
        deadline = time.monotonic() + trip_ceiling_s() - COME_UP_S - LISTEN_S
        refusal = _lock_refusal(self, "Искать звук не поехал")
        if refusal is not None:
            return refusal
        try:
            if not self._ear.works():
                raise _refused(NO_EAR, "Не поищу: слух сейчас выключен")
            turn = self._turn()
            if turn is None:
                raise _refused(NO_TURN, "Не поищу: не знаю, где у меня какой микрофон. Поговори со мной, стоя передо мной, - разберусь")
            return self._find(_Hunt(sound_search.Wanted(" ".join((sound or "").split())), turn, deadline))
        except _NotGoing as refused:
            self.log_warning(f"👂 поиск звука: {refused}")
            return refused.result

    def _find(self, hunt: _Hunt) -> MCPToolResult:
        """Найти, подъехать и сказать, где."""
        search, here, stuck = self._search(hunt)
        if not search.stops:
            raise _refused(SILENT, "Прислушался и ничего отдельного не услышал: искать нечего")
        place = search.place()
        came = sound_search.converged(place) and not stuck and self._come_up(search, place)
        return self._told(place, hunt.wanted.word, came or here)

    def _search(self, hunt: _Hunt) -> Tuple[sound_search.Search, bool, bool]:
        """Слушать и отъезжать, пока точка не сойдётся там, где робот стоит: услышанное, у источника ли он и не пробраться ли туда."""
        pose = self._where()
        search = sound_search.Search(self._floor(pose), (pose.x, pose.y))
        silent, stuck = 0, False
        while True:
            heard = self._listen(hunt.wanted)
            silent = 0 if heard else silent + 1
            if heard:
                self._note(search, heard, pose, hunt)
            place = search.place()
            here = place.found and sound_search.beside(place, (pose.x, pose.y))
            if here or silent == SILENT_STOPS or search.stops >= sound_search.STOPS:
                break
            stuck = place.found and not self._come_up(search, place)
            if stuck or not (place.found or self._move(search, pose, hunt)):
                break
            pose = self._where()
        return search, here, stuck

    def _note(self, search: sound_search.Search, heard: HeardStatus, pose: MapPose, hunt: _Hunt) -> None:
        """Услышанное на этой остановке - в поиск."""
        hunt.wanted.learn(heard)
        place = search.hear(pose.x, pose.y, pose.theta or 0.0, heard, hunt.turn)
        self.log_info(f"👂 остановка {search.stops}: {hunt.wanted.word} в ({place.x:.1f}, {place.y:.1f}) ± {place.radius_m:.1f} м")

    def _floor(self, pose: MapPose) -> sound_floor.Floor:
        """План вокруг робота."""
        body, grid = self._costmap.body(), self._costmap.whole(pose.frame_id)
        if body is None or grid is None:
            raise _NotGoing(_nav_failure(NAV_SERVER_UNAVAILABLE))
        return sound_floor.Floor.around(grid, (pose.x, pose.y), body)

    def _listen(self, wanted: sound_search.Wanted) -> Optional[HeardStatus]:
        """Отрезок с искомым звуком. За всё время не узнал - самый отчётливый из тех, где слышно неизвестно что."""
        maybe: List[HeardStatus] = []

        def over(heard: HeardStatus) -> bool:
            if wanted.may_be_in(heard):
                maybe.append(heard)
            return CALLS.ended() is not None or wanted.is_in(heard)

        return self._ear.after(self._clock(), LISTEN_S, over) or max(maybe, key=lambda heard: max(heard.angles), default=None)

    def _where(self) -> MapPose:
        pose = self._pose_source()
        if not pose.ok:
            raise _NotGoing(_pose_failure(pose, "Не ищу дальше: не знаю, где стою на карте"))
        return pose

    def _move(self, search: sound_search.Search, pose: MapPose, hunt: _Hunt) -> bool:
        """Переехать на лучшее место, куда есть дорога. Некуда или поздно - ``False``."""
        here = (pose.x, pose.y)
        for spot in islice(search.ahead(here), ASKED):
            if hunt.left <= 0.0:
                break
            heading = math.atan2(spot[1] - here[1], spot[0] - here[0])
            with self._path_check.session() as ask:
                if ask(spot, heading, pose.frame_id).reachable is False:
                    continue
            send = partial(_send_nav_goal, self.nav_client, self.node, *spot, heading, frame_id=pose.frame_id, ceiling=hunt.left)
            if _came(send(halt=self.controller_halt, localization=self.localization_watch, watch=self.goal_watch)):
                return True
        return False

    def _come_up(self, search: sound_search.Search, place: sound_place.Place) -> bool:
        """Подъехать к точке и встать к ней лицом. Не подъехать - ``False``."""
        pose = self._where()
        try:
            route = self._route(search.as_item(place), pose, _GOAL)
        except _NotGoing as refused:
            self.log_warning(f"👂 {refused}")
            return False
        return _came(self._drive(_Trip(route, pose.frame_id, _GOAL, {"on_place": True}), COME_UP_S))

    def _told(self, place: sound_place.Place, what: str, came: bool) -> MCPToolResult:
        layer = self._layer_source()
        where = sound_search.where_words((place.x, place.y), layer["items"] if layer else (), self._waypoints.list_waypoints())
        said = sound_search.told(what, where, place, came)
        self.log_info(f"👂 {said}")
        facts = {
            "sound": what,
            "found": place.found,
            "x": round(place.x, 2),
            "y": round(place.y, 2),
            "radius_m": round(place.radius_m, 2),
            "stops": place.stops,
        }
        if not sound_search.converged(place):
            raise _refused(NOT_FOUND, said, **facts)
        data = {kn.NAV_OUTCOME_FIELD: NAV_SUCCEEDED, "summary": map_items.sentence(said), **facts}
        return MCPToolResult(success=True, message=said, data=data)


def _came(result: MCPToolResult) -> bool:
    """Доехал ли. Стоп, руль, потеря карты - конец поиска."""
    if not result.success and (result.data or {}).get(kn.NAV_OUTCOME_FIELD) not in SKIP_OUTCOMES:
        raise _NotGoing(result)
    return result.success
