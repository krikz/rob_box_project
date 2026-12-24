#!/usr/bin/env python3
"""find_person.py - тул ``find_person``: найти знакомого человека по имени («найди Максима», «где Маша?»).

Владелец 17.12.2026: «робот при каждой встрече ведёт журнал, где он встречал лицо, чтобы иметь какую-то карту
распределения вероятностей, где искать это лицо». Журнал пишет узел ``face_sightings`` (#6146) в базу реестра карт,
места с вероятностью считает ``core.sightings.places``.

Как ищет:

1. Имя → записи лиц службы ``/perception/people`` (как ``approach_person``: имя в падеже, кличка).
2. Смотрит в кадр: человек здесь - подъезжает к нему (тот же подъезд, что у ``approach_person``).
3. Нет в кадре - места из журнала встреч на активной карте по убыванию вероятности (не больше ``places``): едет в
   точку обзора места (оттуда робот его уже видел), смотрит, поворачивается на ±40° и смотрит ещё. Увидел -
   подъезжает. Место не достать (Nav2 не построил путь, не доехал в срок) - следующее; стоп, руль, потеря карты -
   конец поиска.
4. Не нашёл - исход ``person_not_found`` с тем, когда и где видел последний раз (словами и ближайшей точкой
   реестра); в журнале его нет - ``person_never_seen``.

Фразы исхода строит ядро диалога по данным (поля - :data:`FIND_FIELDS`), как у подъезда; успех - поля подъезда
(``turn_only``, ``name``) плюс где нашёл (``found_at``).
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

from rob_box_dialog import knowledge as kn

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType
from ..core import approach as ap
from ..core import find_person as fp
from ..core import sightings as sg
from ..core.action_outcome import NAV_ABORTED, NAV_REJECTED, NAV_SUCCEEDED, NAV_TIMEOUT, trip_ceiling_s
from ..sightings_store import SightingsStore
from . import approach as approach_tools
from .approach import (
    APPROACH_NO_RANGE,
    APPROACH_TRIP_TIMEOUT_S,
    APPROACH_UNKNOWN_NAME,
    APPROACH_VISION_SILENT,
    LOOK_S,
    PERSON_WORD,
    _failure,
)
from .navigation import _lock_refusal, _pose_failure, _send_nav_goal, _with_target

FIND_TOOL = "find_person"

#: Сколько смотреть на точке обзора, с: лицо узнаётся не с первого кадра (5 кадров в секунду).
LOOK_PLACE_S = 2.5
#: Весь поиск не дольше, с: ядро ждёт тул поездки до своего потолка (``kn.TRIP_WAIT_S``), а после поиска ещё подъезд.
FIND_BUDGET_S = 480.0
#: Меньше этого в запасе - к следующему месту не едем, с.
MIN_TRIP_BUDGET_S = 20.0
#: Поворот на месте для второго взгляда, с.
TURN_TIMEOUT_S = 20.0
#: Срок подъезда к найденному, с: дольше, чем у ``approach_person`` (60 с под потолок класса движения ядра 120 с) -
#: поиск в ``kn.LATE_SPOKEN_TOOLS``, его итог ждут дольше. Стенд 18.12 00:34Z: Максим найден в 5 м, путь 5,3 м, на
#: темпе стенда 0,09 м/с подъезд вышел за 60 с.
FOUND_APPROACH_TIMEOUT_S = 120.0
#: Исходы подъезда к найденному на месте из журнала, после которых итог всё равно «нашёл» (успех с ``approached``
#: ``False`` и видом исхода в ``approach_outcome``): человек ушёл, путь занят, срок вышел, дальность не измерить.
#: Стоп, руль, карта - неуспех, как раньше. Найденный сразу в кадре (``here``) - как раньше: фраза ядра для него -
#: «Подъехал…».
FOUND_NOT_REACHED_OUTCOMES: Tuple[str, ...] = (NAV_TIMEOUT, NAV_ABORTED, NAV_REJECTED, APPROACH_NO_RANGE)

# Виды исхода (поле ``outcome``) и поля данных - контракт с ядром диалога: фразы исхода строит ядро по ним
# (``kn.FIND_TOOL_PHRASES``, rob_box_dialog_core 0.7.130), значения берутся оттуда.
FIND_NEVER_SEEN = kn.FIND_NEVER_SEEN
FIND_NOT_FOUND = kn.FIND_NOT_FOUND
#: Поле данных: где нашёл - :data:`FOUND_HERE` (в кадре сразу) или :data:`FOUND_PLACE` (на месте из журнала).
FOUND_AT_FIELD = kn.FIND_FOUND_AT_FIELD
FOUND_HERE = kn.FIND_HERE
FOUND_PLACE = kn.FIND_AT_PLACE
#: Поле данных: что с журналом встреч (``ok`` - прочитан и в нём есть встречи; во фразы не идёт).
JOURNAL_FIELD = kn.FIND_JOURNAL_FIELD
JOURNAL_OK = "ok"
JOURNAL_EMPTY = kn.FIND_JOURNAL_EMPTY
JOURNAL_NO_MAP = kn.FIND_JOURNAL_NO_MAP
JOURNAL_ERROR = kn.FIND_JOURNAL_ERROR
#: Поля данных поиска поверх полей подъезда и Nav2 (для фраз ядра и журнала стенда).
FIND_FIELDS: Tuple[str, ...] = (
    FOUND_AT_FIELD, JOURNAL_FIELD, "places_known", "places_checked", "searched_s", "place",
    "last_seen_t", "last_seen_ago_s", "last_seen_words", "last_seen_point", "last_seen_place", "last_seen_place_m",
    "approached", "approach_outcome",
)
#: Исходы поездки к месту, после которых ищем дальше: место не достать или не доехали в срок (цель снята, контроллер
#: погашен - робот стоит). Стенд 17.12 22:59Z: подъезд к далёкому незнакомцу вышел за срок 125 с, и весь поиск
#: кончился «Навигация превысила таймаут» вместо «не нашёл, последний раз видел…». Остальные (стоп, руль, карта) -
#: конец поиска. ``NAV_REJECTED`` - тоже конец: Nav2 не принимает целей вовсе, робот не сдвинется ни к одному месту, и
#: «не нашёл» было бы неправдой - он не искал.
SKIP_PLACE_OUTCOMES: Tuple[str, ...] = (NAV_ABORTED, NAV_TIMEOUT)

#: ``вид -> (ошибка для журнала, подсказка модели)``; ``{target}`` - имя.
FIND_FAILURES: Dict[str, Tuple[str, str]] = {
    FIND_NEVER_SEEN: ("В журнале встреч на этой карте нет этого человека", "Не встречал на этой карте: {target}"),
    FIND_NOT_FOUND: ("Человека нет ни в кадре, ни на местах из журнала встреч", "Не нашёл: {target}"),
}
_JOURNAL_HINTS = {
    JOURNAL_NO_MAP: "Не знаю, где искать: {target} - карта не выбрана",
    JOURNAL_ERROR: "Не могу прочитать журнал встреч - не знаю, где искать: {target}",
}


def planned_goal(check: Any, goal: fp.SearchGoal, pose: Any, frame_id: str,
                 log: Callable[[str], None]) -> Optional[fp.SearchGoal]:
    """Цель поездки к месту: «перед лицом» - первая из :func:`core.find_person.front_options`, до которой планировщик
    Nav2 строит путь без объезда (:func:`core.approach.detour_ok`); ни одной - сразу запасная точка обзора
    (:func:`core.find_person.view_goal`, может быть ``None``), без минуты попыток Nav2 у занятой клетки (стенд
    18.12.2026, №81). Не «перед местом», проверки или позы нет, сервер планировщика молчит на первой цели - как есть.
    Функция модуля: класс тула не растёт (ADR-0145, class_budget).
    """
    if check is None or goal.source != fp.VIEW_SOURCE_FRONT or not getattr(pose, "ok", False):
        return goal
    robot = (pose.x, pose.y, pose.theta or 0.0)
    started = time.monotonic()
    with check.session() as ask:
        for index, option in enumerate(fp.front_options(goal)):
            if index and time.monotonic() - started > approach_tools.PLANNER_BUDGET_S:
                break
            verdict = ask((option.x, option.y), option.yaw, frame_id)
            if verdict.reachable is None:
                return goal if index == 0 else fp.view_goal(goal)
            if verdict.reachable and ap.detour_ok(robot[:2], (option.x, option.y), verdict.length_m):
                if index:
                    log(f"🧭 перед местом занято - встану в ({option.x:.2f}, {option.y:.2f}), "
                        f"путь {verdict.length_m:.1f} м")
                return option
    log("🧭 перед местом встать негде - смотрю оттуда, откуда видел в прошлый раз")
    return fp.view_goal(goal)


def _nav_outcome(result: MCPToolResult) -> Any:
    """Исход Nav2 в данных неуспешной поездки (``None`` - не сказан)."""
    return (result.data or {}).get(kn.NAV_OUTCOME_FIELD)


def _find_failure(kind: str, target: str, fields: Dict[str, Any]) -> MCPToolResult:
    """Неуспех поиска: вид - в данных (по нему фраза ядра), подсказка модели - готовая строка."""
    error, message = FIND_FAILURES[kind]
    name = fields.get(kn.APPROACH_NAME_FIELD) or target
    hint = _JOURNAL_HINTS.get(str(fields.get(JOURNAL_FIELD)), message).format(target=name)
    if kind == FIND_NOT_FOUND and fields.get("last_seen_words"):
        hint += f". Последний раз видел {fields['last_seen_words']}"
        if fields.get("last_seen_place"):
            hint += f" у точки «{fields['last_seen_place']}»"
    data = {kn.NAV_OUTCOME_FIELD: kind, "reason": kind, kn.NAV_TARGET_FIELD: target, **fields}
    return MCPToolResult(success=False, error=error, message=hint, data=data)


def found_result(result: MCPToolResult, target: str, found_at: str) -> MCPToolResult:
    """Итог поиска после подъезда к найденному: доехал - успех с ``approached=True``; на месте из журнала подъезд не
    дошёл (:data:`FOUND_NOT_REACHED_OUTCOMES`) - всё равно «нашёл»: успех с ``approached=False`` и исходом подъезда
    в ``approach_outcome`` (стенд 18.12 00:35Z: Максим найден, подъезд вышел за срок - ядро сказало «Не доехал — время
    вышло» вместо «Нашёл: Максим»). Остальное - как вернул подъезд."""
    data = dict(result.data or {})
    if result.success:
        data["approached"] = True
        result.data = data
        return result
    outcome = data.get(kn.NAV_OUTCOME_FIELD)
    if found_at != FOUND_PLACE or outcome not in FOUND_NOT_REACHED_OUTCOMES:
        return result
    name = data.get(kn.APPROACH_NAME_FIELD) or target
    data.update({"approached": False, "approach_outcome": outcome, kn.NAV_OUTCOME_FIELD: NAV_SUCCEEDED})
    return MCPToolResult(
        success=True, message=f"Нашёл: {name}, но подъехать не вышло ({outcome}) - мог уйти", data=data,
    )


@dataclass
class _Search:
    """Ход поиска: кого ищем, сколько мест знаем и объехали, сколько времени осталось."""

    target: str
    #: Поля данных о человеке (:func:`.approach.person_fields`): имя или кличка его лица.
    who: Dict[str, Any]
    ids: List[str]
    stop_m: float
    started: float = field(default_factory=time.monotonic)
    budget_s: float = FIND_BUDGET_S
    places_known: int = 0
    places_checked: int = 0
    journal: str = JOURNAL_OK
    #: Время начала поиска по часам unix: свежие встречи журнала - после него.
    started_wall: float = field(default_factory=lambda: time.time())
    #: Сколько раз подъезжали посмотреть на далёкого человека без узнанного лица.
    closer: int = 0
    #: Съездили ли туда, где человека видели во время поиска.
    caught_up: bool = False
    #: Наблюдения последнего взгляда (для подъезда к далёкому человеку).
    last_sightings: List[ap.Sighting] = field(default_factory=list)

    def remaining(self) -> float:
        return self.budget_s - (time.monotonic() - self.started)

    def fields(self) -> Dict[str, Any]:
        return {
            **self.who,
            JOURNAL_FIELD: self.journal,
            "places_known": self.places_known,
            "places_checked": self.places_checked,
            "searched_s": round(time.monotonic() - self.started, 1),
            "closer": self.closer,
            "caught_up": self.caught_up,
        }


class FindPersonTool(approach_tools.ApproachPersonTool, MCPTool):
    """Найти знакомого по имени: кадр → места из журнала встреч → подъезд.

    Поиск человека в кадре, точка и подъезд - от ``approach_person`` (наследование). ``MCPTool`` в базах и свойства
    каталога в теле класса - для генератора каталога (tools/gen_tool_catalog.py читает исходник, наследованное он
    не видит), как у ``follow_person``.
    """

    event_source = "action:/navigate_to_pose"

    def __init__(
        self,
        node: Any,
        pose_source: Optional[Callable[[], Any]] = None,
        waypoint_store: Any = None,
        people_call: Any = None,
        sensors: Any = None,
        path_check: Any = None,
        journal_factory: Optional[Callable[[], Any]] = None,
    ) -> None:
        super().__init__(
            node, pose_source=pose_source, people_call=people_call, sensors=sensors, path_check=path_check,
            waypoint_store=waypoint_store,
            journal_factory=journal_factory if journal_factory is not None else SightingsStore,
        )

    @property
    def name(self) -> str:
        return "find_person"

    @property
    def description(self) -> str:
        return (
            "Найти знакомого человека по имени и подъехать к нему. Звать на «найди Максима», «поищи Петра "
            "Сергеевича», «разыщи Ольгу». "
            "Сначала смотрит в кадр; нет - едет туда, где встречал этого человека раньше (журнал встреч), начиная с "
            "самого вероятного места, и смотрит там. Не нашёл - скажет, когда и где видел его последний раз. "
            "Человек уже перед роботом («подъедь к Маше») - approach_person."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="name",
                type="string",
                description="Имя или кличка знакомого человека в именительном падеже («Максим», а не «Максима»).",
                required=True,
            ),
            # Числа - литералами: каталог тулов строится разбором исходника (tools/gen_tool_catalog.py).
            MCPToolParameter(
                name="places",
                type="integer",
                description="Сколько мест из журнала встреч объехать, самое вероятное первым (по умолчанию 3).",
                required=False,
                default=3,
                minimum=1,
                maximum=5,
            ),
            MCPToolParameter(
                name="distance",
                type="number",
                description="На каком расстоянии от человека остановиться, м (по умолчанию 1.2).",
                required=False,
                default=1.2,
                minimum=0.9,
                maximum=3.0,
            ),
        ]

    @property
    def slice(self) -> str:
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.LONG

    def execute(self, name: str = "", places: int = fp.DEFAULT_PLACES, distance: float = ap.STOP_DISTANCE_M):
        said = (name or "").strip()
        target = said or PERSON_WORD
        if not said:
            return _failure(APPROACH_UNKNOWN_NAME, target)
        self.log_info(f"🔎 Ищу: {target}")
        refusal = _lock_refusal(self, f"Поиск ({target}) не начат")
        if refusal is not None:
            return _with_target(refusal, target)
        named = self._ids_for(said)
        if isinstance(named, MCPToolResult):
            return named
        who, ids = named
        search = _Search(target, who, ids, ap.clamp_stop_distance(distance), budget_s=FIND_BUDGET_S)
        seen = self._glance(search, LOOK_S)
        if isinstance(seen, MCPToolResult):
            return seen
        if seen is not None:
            return self._found(search, seen, FOUND_HERE)
        return self._search_journal(search, fp.clamp_places(places))

    # ---------------------------------------------------------------- взгляд и подъезд

    def _look(self, search: _Search, seconds: float):
        """Человек в кадре: ``(наблюдение, все наблюдения окна)``; нет - ``None``; зрение молчит - отказ."""
        sightings, heard = self._sensors.observations(seconds)
        search.last_sightings = list(sightings)
        sighting = ap.pick_target(sightings, search.ids)
        if sighting is not None:
            return sighting, sightings
        if not heard:
            return _failure(APPROACH_VISION_SILENT, search.target, **search.fields())
        return None

    def _glance(self, search: _Search, seconds: float):
        """Взгляд, а нет искомого - подъезд к далёкому человеку без узнанного лица и ещё взгляд."""
        seen = self._look(search, seconds)
        if seen is not None:
            return seen
        return self._look_closer(search)

    def _look_closer(self, search: _Search):
        """Далёкий человек в кадре (> ``CLOSER_MIN_M``), лица не узнать - подъехать до ``CLOSER_STOP_M`` и взглянуть.

        Стенд 17.12: Максим стоял в кадре в 5,8 м, но лицо ≈26 px при пороге 48 - тул уехал по журналу и не нашёл.
        """
        if search.closer >= fp.CLOSER_MAX or search.remaining() < MIN_TRIP_BUDGET_S:
            return None
        candidates = fp.unknown_people(search.last_sightings, search.ids)
        if not candidates:
            return None
        located = self._locate(candidates[0], search.target, search.last_sightings)
        if isinstance(located, MCPToolResult):
            return None
        pose, person, _source = located
        robot = (pose.x, pose.y)
        if math.hypot(person[0] - robot[0], person[1] - robot[1]) < fp.CLOSER_MIN_M:
            return None
        plan = ap.plan_approach(robot, pose.theta or 0.0, person, stop_m=fp.CLOSER_STOP_M)
        search.closer += 1
        self.log_info(f"🔎 {search.target}: далёкий человек ({person[0]:.1f}; {person[1]:.1f}) - подъезжаю посмотреть")
        failed = self._drive_to(search, (plan.goal[0], plan.goal[1], plan.heading), pose.frame_id, turn=plan.turn_only)
        if failed is not None:
            return self._after_failed_trip(search, failed)
        return self._look(search, LOOK_PLACE_S)

    def _found(self, search: _Search, seen: Tuple[ap.Sighting, Sequence[ap.Sighting]], found_at: str,
               goal: Optional[fp.SearchGoal] = None) -> MCPToolResult:
        sighting, sightings = seen
        extra: Dict[str, Any] = {**search.fields(), FOUND_AT_FIELD: found_at}
        if goal is not None:
            extra["place"] = goal.place.as_dict()
        self.log_info(f"👀 {search.target}: вижу ({found_at}, мест объехал {search.places_checked}) - подъезжаю")
        timeout = max(APPROACH_TRIP_TIMEOUT_S, min(FOUND_APPROACH_TIMEOUT_S, search.remaining()))
        result = self._approach_seen(
            sighting, search.who, sightings, search.target, search.stop_m, extra, timeout=timeout,
        )
        return found_result(result, search.target, found_at)

    # ---------------------------------------------------------------- журнал встреч

    def _journal_rows(self, search: _Search) -> List[Dict[str, Any]]:
        """Встречи этого человека на активной карте; что с журналом - в ``search.journal``."""
        store = approach_tools.journal_store(self)
        if store is None:
            search.journal = JOURNAL_ERROR
            return []
        try:
            map_id = store.active_map_id()
            rows = store.visits(map_id, search.ids) if map_id else []
        except Exception as exc:  # noqa: BLE001
            self.log_warning(f"🔎 журнал встреч не прочитан: {exc}")
            search.journal = JOURNAL_ERROR
            return []
        if not map_id:
            search.journal = JOURNAL_NO_MAP
        else:
            search.journal = JOURNAL_OK if rows else JOURNAL_EMPTY
        return rows

    def _search_journal(self, search: _Search, limit: int) -> MCPToolResult:
        rows = self._journal_rows(search)
        if not rows:
            return self._give_up(search, FIND_NEVER_SEEN, rows)
        pose = self._pose_source()
        if not pose.ok:
            failure = _pose_failure(pose, "Не поехал искать: не знаю, где стою на карте")
            return _with_target(failure, search.target, **search.fields())
        places = sg.places(rows, time.time())
        search.places_known = len(places)
        for goal in fp.search_goals(places, (pose.x, pose.y, pose.theta or 0.0), limit):
            if search.remaining() < MIN_TRIP_BUDGET_S:
                self.log_warning(f"🔎 {search.target}: время поиска вышло, мест объехал {search.places_checked}")
                break
            outcome = self._visit(search, goal, pose.frame_id)
            if outcome is not None:
                return outcome
        caught = self._catch_up(search)
        if caught is not None:
            return caught
        return self._give_up(search, FIND_NOT_FOUND, self._journal_rows(search) or rows)

    def _catch_up(self, search: _Search) -> Optional[MCPToolResult]:
        """Человека видели, пока искали (свежая встреча журнала) - съездить туда, где видели, и посмотреть ещё раз.

        Стенд 17.12: «найди Максима» - не нашёл, а журнал сказал «последний раз видел только что»: студент ходит.
        """
        if search.caught_up or search.remaining() < MIN_TRIP_BUDGET_S:
            return None
        fresh = fp.fresh_rows(self._journal_rows(search), search.started_wall)
        pose = self._pose_source()
        if not fresh or not pose.ok:
            return None
        newest = max(fresh, key=lambda row: float(row["t_end"]))
        goal = fp.fresh_goal(newest, (pose.x, pose.y, pose.theta or 0.0))
        if goal is None:
            return None
        search.caught_up = True
        self.log_info(f"🔎 {search.target}: видели во время поиска - еду туда ещё раз")
        return self._visit(search, goal, pose.frame_id)

    def _give_up(self, search: _Search, kind: str, rows: Sequence[Dict[str, Any]]) -> MCPToolResult:
        last = fp.last_seen(rows, time.time(), approach_tools.waypoint_list(self))
        fields = {**search.fields(), **approach_tools.absent_fields(search.who), **last}
        self.log_info(f"🔎 {search.target}: {kind} ({search.journal}, мест объехал {search.places_checked})")
        return _find_failure(kind, search.target, fields)

    # ---------------------------------------------------------------- осмотр места

    def _visit(self, search: _Search, goal: fp.SearchGoal, frame_id: str) -> Optional[MCPToolResult]:
        """Съездить в точку обзора и осмотреться: исход поиска или ``None`` - здесь нет (или место не достать)."""
        goal = planned_goal(getattr(self, "_path_check", None), goal, self._pose_source(), frame_id, self.log_info)
        if goal is None:
            return None
        self.log_info(
            f"🧭 {search.target}: место {search.places_checked + 1} (вероятность {goal.place.probability:.2f}, "
            f"{goal.source}) - еду в ({goal.x:.2f}, {goal.y:.2f})"
        )
        failed = self._drive_to(search, (goal.x, goal.y, goal.yaw), frame_id, turn=False)
        search.places_checked += 1
        fallback = fp.view_goal(goal)
        if failed is not None and (fallback is None or _nav_outcome(failed) not in SKIP_PLACE_OUTCOMES):
            return self._after_failed_trip(search, failed)
        if failed is None:
            outcome = self._look_around(search, goal, frame_id)
        else:
            outcome = self._look_from_here(search, goal, frame_id)
        if outcome is not None or fallback is None or search.remaining() < MIN_TRIP_BUDGET_S:
            return outcome
        # Перед местом не встать (стол, стена) или оттуда не видно - посмотреть оттуда, откуда видели в прошлый раз.
        search.places_checked -= 1
        return self._visit(search, fallback, frame_id)

    def _look_from_here(self, search: _Search, goal: fp.SearchGoal, frame_id: str) -> Optional[MCPToolResult]:
        """Перед местом не встать: повернуться к месту там, где робот остановился, и осмотреться (стенд 18.12.2026)."""
        here = fp.here_goal(self._pose_source(), goal)
        if here is None:
            return None
        failed = self._turn(search, here, here.yaw, frame_id)
        if failed is not None:
            return self._after_failed_trip(search, failed)
        return self._look_around(search, here, frame_id)

    def _look_around(self, search: _Search, goal: fp.SearchGoal, frame_id: str) -> Optional[MCPToolResult]:
        """Взгляд по курсу точки обзора, затем повороты :data:`core.find_person.GLANCE_OFFSETS_RAD`."""
        for index, heading in enumerate([goal.yaw, *fp.glance_headings(goal.yaw)]):
            if index:
                failed = self._turn(search, goal, heading, frame_id)
                if failed is not None:
                    return self._after_failed_trip(search, failed)
            seen = self._glance(search, LOOK_PLACE_S)
            if isinstance(seen, MCPToolResult):
                return seen
            if seen is not None:
                return self._found(search, seen, FOUND_PLACE, goal)
        return None

    def _turn(self, search: _Search, goal: fp.SearchGoal, heading: float, frame_id: str) -> Optional[MCPToolResult]:
        """Повернуться на месте: цель - где робот стоит сейчас (а не точка обзора), курс - ``heading``."""
        pose = self._pose_source()
        x, y = (pose.x, pose.y) if pose.ok else (goal.x, goal.y)
        return self._drive_to(search, (x, y, heading), frame_id, turn=True)

    def _drive_to(self, search: _Search, target: Tuple[float, float, float], frame_id: str,
                  turn: bool) -> Optional[MCPToolResult]:
        """Цель Nav2 тем же путём, что поездка по координатам: ``None`` - доехал, иначе исход Nav2."""
        remaining = max(1.0, search.remaining())
        result = _send_nav_goal(
            self.nav_client,
            self.node,
            target[0],
            target[1],
            target[2],
            frame_id=frame_id,
            timeout=min(TURN_TIMEOUT_S, remaining) if turn else remaining,
            halt=self.controller_halt,
            localization=self.localization_watch,
            ceiling=None if turn else min(trip_ceiling_s(), remaining),
            watch=getattr(self, "goal_watch", None),
        )
        return None if result.success else result

    def _after_failed_trip(self, search: _Search, failed: MCPToolResult) -> Optional[MCPToolResult]:
        """Место не достать - ищем дальше (``None``); стоп, руль, потеря карты - исход поиска."""
        outcome = _nav_outcome(failed)
        if outcome in SKIP_PLACE_OUTCOMES:
            self.log_warning(f"🧭 {search.target}: место пропущено - {outcome}")
            return None
        return _with_target(failed, search.target, **search.fields())
