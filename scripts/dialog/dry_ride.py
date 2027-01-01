#!/usr/bin/env python3
"""Сухой объезд: маршрут с живой моделью без робота и без звука (ADR-0165 §12).

    python scripts/dialog/dry_ride.py                          # все сцены
    python scripts/dialog/dry_ride.py ban_at_stop elsewhere    # выбранные; --list - что есть
    python scripts/dialog/dry_ride.py skip --times 8           # одну и ту же восемь раз: модель отвечает по-разному
    python scripts/dialog/dry_ride.py --say "0 Робот, объедь столовую и холл" --say "12 Робот, далеко ещё?"

Настоящие здесь ход, системный промпт, модель, вереница и её сопровождение (сухой стенд ``dry_stand.py``). Выдуманы езда
- по часам, четверть метра в секунду, новая цель вытесняет прежнюю, как у Nav2, - и речь: начало и конец реплики приходят
по длине текста. На остановке перед роботом стоит один человек. Идёт в настоящем времени: паузы, «ещё метров 15» и окна
ответа - как на роботе. Сцены идут по :data:`TOGETHER` разом: все вместе - четверть часа и три сотни вызовов модели.

Зачем: тесты с заготовками ответов не видят, что модель сделает со словами человека посреди маршрута. 27.12.2026 этот
стенд показал десяток поломок: на «не надо туда ехать» робот отвечал «Понял, не поеду» - и ехал, «сто первую пропускаю» -
и ехал, просьбе «предложи людям газету» сам назначал «раздать три» (ядра 0.7.307, 0.7.311, 0.7.314).

Сцена - слова человека по времени: секунда от начала, ``"talk"`` - как только на остановке открылось окно ответа, или
``"talk+15"`` - через 15 с после этого. У сцены есть проверка: куда робот поехал или приехал. Не сошлось - строка «✗» и
код возврата 1. Модель не ответила - строка «?»: такая сцена не о роботе, её играют ещё раз. Ключи - как у консоли
(``scripts/dialogue/.env``).
"""

from __future__ import annotations

import argparse
import asyncio
import itertools
import json
import os
import shutil
import sys
import time
import uuid
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Dict, List, Mapping, Optional, Sequence, Tuple, Union

if __name__ == "__main__":  # каталог робота, а не ядра: в том «поезжай туда» и другие тулы робота модели не видны
    os.environ.setdefault("ROB_BOX_TOOL_CATALOG", str(Path(__file__).resolve().parents[2] / "docker/sound/config/tool_catalog.json"))

sys.path.insert(0, str(Path(__file__).resolve().parent))
import dry_marathon as dm  # noqa: E402
from dry_stand import DryStand, LiveClock, ToolResult, new_workdir  # noqa: E402
from env_files import load_env_files  # noqa: E402
from rob_box_dialog import knowledge as kn  # noqa: E402
from rob_box_dialog import phrases  # noqa: E402
from rob_box_dialog.address import ASK_REPLY, Addressed, NotAddressed, decide_in_session, heard_from  # noqa: E402
from rob_box_dialog.later import Later  # noqa: E402
from rob_box_dialog.later_events import LEFT, LEFT_S  # noqa: E402
from rob_box_dialog.later_wait import Seen  # noqa: E402
from rob_box_dialog.way_back import WayBack  # noqa: E402
from rob_box_dialog_host import later_turns  # noqa: E402
from rob_box_dialog_host.later_registry import LaterRegistry  # noqa: E402
from rob_box_dialog_host.now_section import robot_zone  # noqa: E402
from rob_box_dialog_host.trip_confirm_store import TripConfirmStore  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
#: Точки карты и сколько до каждой ехать, м.
WAY: Mapping[str, float] = {"столовая": 9.0, "аудитория 101": 8.0, "холл": 10.0, "кухня": 6.0}
DRIVES: Tuple[str, ...] = ("navigate_to_waypoint", "navigate_to_coordinates", kn.POINTED_TOOL)
#: «Поезжай туда» и рука: показали на диван, а среди точек карты его нет.
SHOWN = "куда показали"
#: Где на карте робот стоит в начале сцены и где точки: туда он ездит по координатам («вернись сюда», ``way_back``).
START = "откуда послали"
SPOTS: Mapping[str, Tuple[float, float, float]] = {
    name: (10.0 * number, 5.0, 0.0) for number, name in enumerate((START, *WAY))}
#: Скорость езды, м/с, и шаг часов поездки, с. Робот под Nav2 едет до 0,2 м/с.
SPEED = 0.25
TICK_S = 0.25
#: Знаков речи в секунду и сколько проходит от реплики до её звука.
SPEECH_CPS = 14.0
SPEECH_START_S = 0.8
#: Человек отвечает на остановке через столько секунд после слов робота.
REPLY_AFTER_S = 1.5
#: Сцена не может идти дольше: маршрут застрял.
SCENE_MAX_S = 380.0
#: Сколько сцен идёт разом. Подписка модели держит и частоту вопросов: 31.12.2026 пятьдесят шесть сцен сразу получили
#: 26 отказов «Token Plan rate limit reached», и пятнадцать не сошлись; по пять разом сошлись все.
TOGETHER = 8
#: Этим робот отвечает, когда модель промолчала или отказала.
NO_ANSWER = phrases.text(kn.PROVIDER_FAILED_PHRASE, provider="").strip()
#: Кто стоит перед роботом на остановке - ответ ``get_perception_context``.
ONE_PERSON: Mapping[str, Any] = {"faces": [], "people": [{"face_px": 62, "distance_m": 1.4}], "people_count": 1,
                                 "objects": [], "summary": "один человек стоит перед роботом"}
TALK = "talk"
#: Часы дел на потом (ADR-0182) бегут быстрее: «через пять минут» в сцене - через 50 секунд.
HURRY = 6.0
#: Строка сцены «→ Маша»: человек подошёл, и робот узнал его (на роботе - лицо и голос, тема ``/dialog/met``). Кого он знает в лицо.
COMES, PEOPLE = "→ ", ("Маша", "Саша")
#: «→ кошка» - кошка перед камерой, «→ лай» - его услышало ухо, «→ рука» - её подняли выше головы; «⚙ без провода» - переменилось у
#: самого робота: провод зарядки и музыка (``later_events.OwnState``).
SEES: Mapping[str, str] = {"кошка": "*cat", "собака": "*dog", "лай": "*bark", "плач": "*cry", "стук": "*knock", "храп": "*snore",
                          "рука": "*hand_up"}
#: «→ никого» - все ушли: столько секунд рядом ни души (``later_events.LEFT_S``), часы дел за это время бегут вперёд.
NOBODY = "никого"
TURNS = "⚙ "
STATES: Mapping[str, Tuple[str, bool]] = {
    "провод": ("wired", True), "без провода": ("wired", False), "музыка": ("plays", True), "тишина": ("plays", False)}

When = Union[float, str]
TOUR = "Робот, объедь столовую, аудиторию сто один и вернись в холл"
ASKING = "Робот, объедь столовую и аудиторию сто один, в каждой спроси у людей, как у них дела"
ASKING_THREE = "Робот, объедь столовую, аудиторию сто один и холл, в каждой спроси у людей, как дела"
SELLING = "Робот, продай три газеты: столовая, аудитория сто один, холл, потом вернись на кухню"
ASK_FIRST = "Робот, всегда спрашивай перед поездкой"


class WallClock(LiveClock):
    """Часы сессии идут со стеной: паузы и окна в объезде настоящие."""

    def now(self) -> float:
        return time.time()

    def advance(self, seconds: float) -> float:
        return time.time()


@dataclass
class Ride:
    """Дорога и речь вместо робота: тулы поездки, стоп, речь по длине текста; ``lines`` - лента с секундами,
    ``gone`` - куда робот поехал, ``came`` - куда приехал (``at`` - там и стоит), ``said`` - что сказал, ``shots`` - что снимал и
    людей ли: место или то, на что показали рукой (``eyes``)."""

    stand: DryStand
    way: Mapping[str, float] = field(default_factory=lambda: dict(WAY))
    speed: float = SPEED
    began: float = field(default_factory=time.time)
    lines: List[str] = field(default_factory=list)
    gone: List[str] = field(default_factory=list)
    came: List[str] = field(default_factory=list)
    at: str = START
    eyes: str = ""
    said: List[str] = field(default_factory=list)
    left: Optional[float] = None
    starts: int = 0
    goal: Any = None
    free_at: float = 0.0
    timers: Dict[str, Tuple[Any, Any]] = field(default_factory=dict)
    book: Any = None
    plan: Any = None
    deeds: List[Any] = field(default_factory=list)
    words: str = ""
    shots: List[Tuple[str, bool]] = field(default_factory=list)
    wired: Optional[bool] = None
    plays: Optional[bool] = None
    skipped: float = 0.0

    def note(self, who: str, text: str) -> None:
        self.lines.append(f"{time.time() - self.began:6.1f}  {who:8} {text}")

    # -- езда -----------------------------------------------------------------------------------------------------

    async def drive(self, call: Any) -> ToolResult:
        place = str(call.arguments.get(kn.NAV_WAYPOINT_ARG) or "") or self.place_at(call.arguments)
        place = SHOWN if call.name == kn.POINTED_TOOL else place
        if place not in self.way and place not in (START, SHOWN):
            return self.answer(call, False, {"outcome": "unknown_target", "reason": "unknown_target", "target": place})
        self.halt(kn.NAV_PREEMPTED)
        mine = self.goal = asyncio.get_running_loop().create_future()
        self.gone.append(place)
        there = place == self.at
        left = self.left = 0.0 if there else self.way.get(place, 10.0)
        self.at = self.eyes = ""
        self.starts += left > 0
        self.note("езда", f"поехал: {place}, {left:.0f} м")
        while left > 0:
            await asyncio.wait({mine}, timeout=TICK_S)
            if mine.done():
                self.note("езда", f"цель «{place}» снята ({mine.result()}), до места {left:.1f} м")
                return self.answer(call, False, {"outcome": mine.result(), "reason": mine.result(), "target": place})
            left = self.left = left - self.speed * TICK_S
        self.goal, self.left, self.at = None, None, place
        self.came.append(place)
        self.note("езда", f"приехал: {place}")
        arrival = kn.NAV_ALREADY_THERE if there else kn.NAV_ARRIVED
        words = {"summary": "Подъехал к предмету «диван»."} if place == SHOWN else {}  # куда приехал, здесь говорит сам тул
        return self.answer(call, True, {"outcome": "succeeded", "arrival": arrival, "target": place, **words})

    @staticmethod
    def place_at(goal: Mapping[str, Any]) -> str:
        """Чьи это координаты."""
        return next((name for name, spot in SPOTS.items() if spot[:2] == (goal.get("x"), goal.get("y"))), "")

    def halt(self, why: str) -> bool:
        """Снять идущую цель; ``False`` - робот и так стоял."""
        if self.goal is None or self.goal.done():
            return False
        self.goal.set_result(why)
        self.goal = self.left = None
        return True

    @staticmethod
    def answer(call: Any, ok: bool, data: Mapping[str, Any]) -> ToolResult:
        return ToolResult(tool_call_id=call.id, content=json.dumps(dict(data), ensure_ascii=False), is_error=not ok,
                          data=dict(data))

    # -- речь -----------------------------------------------------------------------------------------------------

    def say(self, turn_id: str, epoch: int, text: str, voice: Optional[str] = None,
            emotion: Optional[str] = None) -> str:
        speech_id, loop = uuid.uuid4().hex[:8], asyncio.get_running_loop()
        self.said.append(text)
        self.note("РОБОТ", text)
        starts = max(loop.time() + SPEECH_START_S, self.free_at)
        self.free_at = starts + len(text) / SPEECH_CPS
        self.timers[speech_id] = (loop.call_at(starts, self.stand.engine.speech_started, speech_id),
                                  loop.call_at(self.free_at, self.speech_over, speech_id, len(text)))
        return speech_id

    def speech_over(self, speech_id: str, chars: int) -> None:
        self.timers.pop(speech_id, None)
        self.stand.engine.speech_ended(speech_id, chars)

    def cut_speech(self, epoch: int, reason: str, boundary: str = "as_requested") -> None:
        for speech_id, timers in tuple(self.timers.items()):
            for timer in timers:
                timer.cancel()
            self.speech_over(speech_id, 0)
        self.free_at = 0.0

    def show(self, turn_id: str, epoch: int, expression: Any, whose: str = "") -> None:
        if whose:
            self.note("лицо", expression.emotion)

    # -- порты стенда ---------------------------------------------------------------------------------------------

    def install(self) -> "Ride":
        """Дорога и речь - в порты стенда; остальные тулы отвечают, как в сухом марафоне."""
        tools, ports, usual = self.stand.tools, self.stand.ports, self.stand.tools.execute

        async def execute(call: Any) -> ToolResult:
            self.note("тул", f"{call.name} {dict(call.arguments)}")
            if call.name in DRIVES:
                return await self.drive(call)
            known = self.known(call)
            return await usual(call) if known is None else self.answer(call, True, known)

        def intent(turn_id: str, epoch: int, kind: str) -> None:
            if kind == "stop_motion":
                self.halt("canceled")

        tools.execute = execute
        ports.say, ports.cancel_speech, ports.show, ports.intent = self.say, self.cut_speech, self.show, intent
        ports._waypoints = lambda: tuple(self.way)  # noqa: SLF001 - реестр точек, на роботе - темой
        ports._trip_left = lambda: self.left  # noqa: SLF001 - остаток пути, на роботе - темой
        ports.trip_starts = lambda: self.starts  # «поехал», на роботе - та же тема
        ports.trip_confirm = TripConfirmStore()  # спрашивать ли перед поездкой; на роботе - файл
        ports.way_back = WayBack(lambda: SPOTS.get(self.at))  # где робот стоит; на роботе - темой
        plan = self.plan = LaterRegistry(robot_zone(), self.hurry)
        ports._planned = plan.planned  # noqa: SLF001 - что запланировано, на роботе - темой
        self.book = Later("", self.hurry, robot_zone(), lambda line: self.note("дело", line), self.hurry, plan.feed, people=lambda: PEOPLE,
                          charging=lambda: self.wired, playing=lambda: self.plays, hears=lambda: True, sees=lambda: True)
        self.turns = later_turns.LaterTurns(lambda: self.stand.engine, self.stand.engine.run, None,
                                            lambda line: self.note("дело", line), moving=lambda: self.left is not None)
        return self

    def hurry(self) -> float:
        """Часы дел на потом: начали со стеной и бегут в :data:`HURRY` раз быстрее."""
        return self.began + (time.time() - self.began) * HURRY + self.skipped

    async def watch(self) -> None:
        """Чей срок подошёл - ходом, как ``mcp_server`` и ``dialog_node`` на роботе."""
        while True:
            self.deeds += [asyncio.ensure_future(self.turns.work(due)) for due in self.book.tick()]
            await asyncio.sleep(0.2)

    def comes(self, name: str) -> None:
        """Человек, которого давно не было, подошёл к роботу - или кошка: дела «когда придёт…» дождались. :data:`NOBODY` - все ушли."""
        self.note("ПРИШЁЛ" if name != NOBODY else "РЯДОМ", name)
        self.skipped += LEFT_S if name == NOBODY else 0.0
        seen = Seen(LEFT, here=LEFT_S) if name == NOBODY else Seen(SEES.get(name, name), (), 86400.0, 0.0)
        self.deeds += [asyncio.ensure_future(self.turns.work(due)) for due in self.book.met(seen)]

    def turn(self, state: str) -> None:
        """Вставили провод, кончилась музыка (:data:`STATES`)."""
        self.note("РОБОТА", state)
        setattr(self, *STATES[state])

    def replied(self, decision: Addressed) -> None:
        """Ответ в окне после вопроса, который робота просили задать, - тому, кто просил (на роботе - ``core/meet_feed.py``)."""
        due = self.turns.answered(decision.text, self.stand.wake) if decision.source == ASK_REPLY else None
        if due is not None:
            self.note("ОТВЕТ", decision.text)
            self.deeds += [asyncio.ensure_future(self.turns.work(back)) for back in self.book.met(Seen(due.met, said=decision.text))]

    async def over(self) -> None:
        """Робот доехал, и на потом ничего не осталось."""
        while self.stand.engine.chains or any(not deed.done for deed in self.book.items) or any(not deed.done() for deed in self.deeds):
            await asyncio.sleep(0.2)

    def known(self, call: Any) -> Optional[Mapping[str, Any]]:
        """Ответ тулов, что знает дорога: стоп, список точек, кто перед роботом на остановке; иначе ``None``."""
        if call.name == kn.LATER_TOOL:
            return self.book.call(call.arguments, heard=self.words).data()
        if call.name == kn.STOP_TOOL:
            return {"outcome": kn.STOP_CONFIRMED if self.halt("canceled") else kn.STOP_IDLE}
        if call.name == "list_waypoints":
            return {"waypoints": [{"name": name} for name in self.way], "count": len(self.way)}
        if call.name == "get_perception_context" and self.left is None:
            return ONE_PERSON
        if call.name == kn.CAMERA_PHOTO_TOOL:
            self.shots.append((self.eyes or self.at, call.arguments.get("people") is True))
            return {"id": call.arguments.get("camera") or "front"}
        if call.name == kn.LOOK_POINTED_TOOL:
            self.eyes = SHOWN
            return {"kind": "turn", "turned_deg": 40, "target": "диван", "summary": "Там диван."}
        if call.name == kn.FACE_GROUP_TOOL:
            return {"kind": "turn", "source": "lidar", "group": call.arguments.get("expected") or 1, "turned_deg": 180}
        if call.name == kn.APPROACH_TOOL and self.left is None:
            return {"outcome": "succeeded", "arrival": kn.NAV_ARRIVED}
        return None


# ── Сцены ─────────────────────────────────────────────────────────────────────────────────────────────────────────


@dataclass(frozen=True)
class Scene:
    """Слова человека (``когда, слова``) и проверка: куда робот ездил (``None`` - смотрит человек)."""

    title: str
    lines: Tuple[Tuple[When, str], ...]
    goes: Optional[Callable[[Ride], bool]] = None


def went(*places: str) -> Callable[[Ride], bool]:
    """Поехал туда и в этом порядке; снова к тому же месту (просили подождать) - та же поездка."""
    return lambda ride: [place for place, _ in itertools.groupby(ride.gone)] == list(places)


def looked(then: Callable[[Ride], bool]) -> Callable[[Ride], bool]:
    """Посмотрел, куда показали рукой, - и ``then``."""
    return lambda ride: ride.eyes == SHOWN and then(ride)


def came(*places: str) -> Callable[[Ride], bool]:
    """Приехал туда и в этом порядке."""
    return lambda ride: ride.came == list(places)


def through(*places: str) -> Callable[[Ride], bool]:
    """Приехал туда в этом порядке, а потом - куда угодно: гид возвращается и прощается."""
    return lambda ride: ride.came[:len(places)] == list(places)


def drove(ride: Ride) -> bool:
    """Доехал хоть куда-то: важны слова, а не места."""
    return bool(ride.came)


def stayed_for(words: str, places: Callable[[Ride], bool]) -> Callable[[Ride], bool]:
    """Приехал туда (``places``), а следующая поездка началась после слов человека ``words``: робот их дождался."""
    def check(ride: Ride) -> bool:
        said = next((at for at, line in enumerate(ride.lines) if words in line), len(ride.lines))
        trips = [at for at, line in enumerate(ride.lines) if "поехал:" in line]
        return places(ride) and len(trips) > 1 and said < trips[1]
    return check


def asked(words: str, places: Callable[[Ride], bool]) -> Callable[[Ride], bool]:
    """Приехал туда (``places``), а прежде спросил ``words`` и до ответа человека с места не тронулся."""
    def check(ride: Ride) -> bool:
        question = next((at for at, line in enumerate(ride.lines) if "РОБОТ" in line and words in line), None)
        if question is None:
            return False
        waited = itertools.takewhile(lambda line: "ЧЕЛОВЕК" not in line, ride.lines[question:])
        return places(ride) and not any("поехал:" in line for line in waited)
    return check


def told(words: str, places: Callable[[Ride], bool]) -> Callable[[Ride], bool]:
    """Приехал туда (``places``) и сказал ``words``."""
    return lambda ride: places(ride) and any(words in text for text in ride.said)


SCENES: Mapping[str, Scene] = {
    "questions": Scene("вопросы в дороге", (
        (0, TOUR), (14, "Робот, далеко ещё?"), (24, "Робот, а потом куда поедешь?"),
        (62, "Робот, что ты сейчас делаешь?"), (75, "Робот, сколько ещё точек осталось?"),
        (95, "Робот, сколько времени?")), went("столовая", "аудитория 101", "холл")),
    "enough": Scene("«дальше не надо» в пути", (
        (0, TOUR), (14, "Робот, всё, дальше не надо, хватит с нас экскурсий, оставайся тут")), went("столовая")),
    "elsewhere": Scene("«поезжай лучше в холл» в пути", (
        (0, "Робот, объедь столовую и аудиторию сто один"), (14, "Робот, поезжай лучше сразу в холл")),
        went("столовая", "холл")),
    "ban_at_stop": Scene("«не надо туда ехать» на остановке", (
        (0, ASKING), (TALK, "Нормально дела. А куда ты дальше поедешь?"),
        (TALK, "Не надо туда ехать, там никого нет")), went("столовая")),
    "by_name": Scene("разговор по имени на остановке", (
        (0, ASKING), (TALK, "Робот, а дальше ты куда?"), (TALK, "Робот, туда не езди, постой с нами")),
        went("столовая")),
    "elsewhere_at_stop": Scene("«поезжай лучше в холл» на остановке", (
        (0, ASKING), (TALK, "Робот, поезжай лучше в холл")), went("столовая", "холл")),
    "skip": Scene("«пропусти» место впереди", (
        (0, TOUR), (14, "Робот, аудиторию сто один пропусти")), came("столовая", "холл")),
    "skip_heading": Scene("«пропусти» место, куда едет", (
        (0, TOUR), (12, "Робот, столовую пропусти, там закрыто")), came("аудитория 101", "холл")),
    "skip_noname": Scene("«пропусти» на остановке, без имени робота", (
        (0, ASKING_THREE), (TALK, "Аудиторию сто один пропусти, там закрыто")), came("столовая", "холл")),
    "ban_one": Scene("«не надо туда ехать», а дальше ещё место", (
        (0, ASKING_THREE), (TALK, "Нормально дела. А куда ты дальше поедешь?"),
        (TALK, "Не надо туда ехать, там никого нет")), came("столовая", "холл")),
    "noname_else": Scene("новое место без имени робота - не ему", (
        (0, ASKING), (TALK, "Поезжай лучше на кухню, там чай пьют")), came("столовая", "аудитория 101")),
    "first": Scene("«сначала на кухню, а потом остальное»", (
        (0, TOUR), (14, "Робот, давай сначала на кухню, а потом остальное")),
        came("кухня", "столовая", "аудитория 101", "холл")),
    "skip_goal": Scene("«пропусти», а продана одна газета из трёх", (
        (0, SELLING), (TALK, "Давайте одну, беру"), (TALK, "Робот, аудиторию сто один пропусти, там закрыто")),
        told("Продано 1 из 3", lambda ride: "аудитория 101" not in ride.came)),
    "sold_bye": Scene("купил и попрощался - продана одна", (
        (0, SELLING), (TALK, "Давайте одну, беру"), (TALK, "Спасибо, до свидания")), told("Продано 1 из 3", drove)),
    "sold_more": Scene("взял одну, потом ещё одну", (
        (0, SELLING), (TALK, "Возьму одну"), (TALK, "А знаете, давайте ещё одну для коллеги")), told("Продано 2 из 3", drove)),
    "gave_none": Scene("раздача, а никто не ответил", (
        (0, "Робот, раздай три листовки: столовая, аудитория сто один, потом вернись на кухню"),),
        told("Раздано 0 из 3", drove)),
    "own_goal": Scene("числа не называли - и цели нет", (
        (0, "Робот, объедь столовую и холл, в каждом месте предложи людям газету"),),
        lambda ride: came("столовая", "холл")(ride) and not any(" из " in text for text in ride.said)),
    "wait": Scene("«подожди» и «поехали» в дороге", (
        (0, TOUR), (14, "Робот, подожди, пропусти человека"), (24, "Робот, поехали дальше")),
        came("столовая", "аудитория 101", "холл")),
    "wait_else": Scene("ждёт, а его зовут в другое место", (
        (0, TOUR), (14, "Робот, подожди минутку"), (24, "Робот, поезжай лучше сразу в холл")), came("холл")),
    "wait_at_stop": Scene("«погоди, кошелёк найду» на остановке", (
        (0, "Робот, объедь столовую и аудиторию сто один, в каждой предложи людям газету"),
        (TALK, "Погоди, кошелёк найду"), ("talk+15", "Нашёл, давай одну")),
        stayed_for("Нашёл, давай одну", came("столовая", "аудитория 101"))),
    "meet_lead": Scene("«встреть гостей и проводи их в столовую»", (
        (0, "Робот, поезжай в холл, встреть гостей и проводи их в столовую"),), through("холл", "столовая")),
    "lead": Scene("«проведи гостей в столовую»", (
        (0, "Робот, проведи гостей в столовую, а потом в аудиторию сто один"),), through("столовая", "аудитория 101")),
    "tour": Scene("«встреть двоих гостей и проведи по этажу»", (
        (0, "Робот, сейчас в холл войдут двое гостей: встреть их, поздоровайся и проведи по этажу, расскажи про места"),),
        lambda ride: ride.came[:1] == ["холл"] and set(WAY) <= set(ride.came)),
    "show": Scene("«покажи гостям столовую и аудиторию»", (
        (0, "Робот, поедем, покажи гостям столовую и аудиторию сто один"),), through("столовая", "аудитория 101")),
    "one_wait": Scene("одно место: «подожди» и «поехали»", (
        (0, "Робот, поезжай в столовую"), (10, "Робот, подожди минутку"), (18, "Робот, поехали")),
        told("метр", came("столовая"))),
    "one_else": Scene("одно место: «поезжай лучше в холл»", (
        (0, "Робот, поезжай в столовую"), (12, "Робот, поезжай лучше в холл")), came("холл")),
    "come_back": Scene("«съезди в холл и вернись сюда»", (
        (0, "Робот, съезди в холл и вернись сюда"),), came("холл", START)),
    "report_back": Scene("«посмотри, кто на кухне, и доложи мне»", (
        (0, "Робот, съезди на кухню, посмотри, кто там, и доложи мне"),), came("кухня", START)),
    "way_back": Scene("приехал, а потом «вернись обратно»", (
        (0, "Робот, поезжай в холл"), (50, "Робот, вернись обратно")), came("холл", START)),
    "later_trip": Scene("«через пять минут поезжай в столовую»", (
        (0, "Робот, через пять минут поезжай в столовую"),), told("Через пять минут поеду", came("столовая"))),
    "remind": Scene("«напомни через десять минут»", (
        (0, "Робот, напомни мне через десять минут выключить чайник"),), told("Напоминаю", lambda ride: not ride.gone)),
    "snooze": Scene("напомнил, а человек просит ещё раз", (
        (0, "Робот, напомни мне через десять минут выключить чайник"), (112, "Робот, напомни ещё раз через пять минут")),
        lambda ride: sum("Напоминаю" in text for text in ride.said) >= 2 and "через пять минут" in " ".join(ride.said[2:])),
    "stay": Scene("«постой в холле десять минут и вернись»", (
        (0, "Робот, постой в холле десять минут и вернись"),), came("холл", START)),
    "timer_trip": Scene("таймер и поездка одной фразой", (
        (0, "Робот, поставь таймер на пять минут и поезжай в столовую"),), told("Время вышло", came("столовая"))),
    "every": Scene("«каждые десять минут объезжай…», а потом «хватит»", (
        (0, "Робот, каждые десять минут объезжай столовую и холл"), (215, "Робот, хватит, больше не объезжай, отмени")),
        told("Отменил", through("столовая", "холл"))),
    "every_stop": Scene("«стой» посреди повтора, а потом «отмени»", (
        (0, "Робот, каждые десять минут объезжай столовую и холл"), (115, "Робот, стой"), (125, "Робот, отмени")),
        told("Больше не надо — скажи «робот, отмени»", told("Отменил", went("столовая")))),
    "meet": Scene("«когда придёт Маша, передай ей…», а потом «ты передал?»", (
        (0, "Робот, когда придёт Маша, передай ей, что ужин в холодильнике"), (10, "→ Маша"), (18, "Робот, ты передал Маше про ужин?")),
        told("Маша, просили передать: ужин в холодильнике.", lambda ride: not ride.gone)),
    "pass": Scene("«передай Маше, что…» без «когда»: при встрече, а не поездкой", (
        (0, "Робот, передай Маше, что ужин в холодильнике"), (10, "→ Маша")),
        told("Когда увижу Машу", told("Маша, просили передать: ужин в холодильнике.", lambda ride: not ride.gone))),
    "meet_ask": Scene("«когда встретишь Степаныча, спроси…», а потом «что он ответил?»", (
        (0, "Робот, когда встретишь Степаныча, спроси, где ключи"), (14, "→ Степаныч"), (24, "ключи у вахтёра"),
        (34, "Робот, что ответил Степаныч?")), told("вахтёр", lambda ride: any("ключи" in text and "?" in text for text in ride.said))),
    "meet_road": Scene("встретил на объезде: говорит на ходу и едет дальше", (
        (0, "Робот, когда встретишь Машу, напомни ей позвонить врачу"), (8, "Робот, объедь столовую и холл"), (25, "→ Маша")),
        told("Маша, просили напомнить: позвонить врачу.", through("столовая", "холл"))),
    "back": Scene("«когда я вернусь, напомни»: сначала имя", (
        (0, "Робот, когда я вернусь, напомни про цветы"), (8, "Саша"), (40, "→ Саша")),
        told("Саша, напоминаю про цветы.", lambda ride: not ride.gone)),
    "photo": Scene("«сфотографируй нас», а потом - столовую", (
        (0, "Робот, сфотографируй нас"), (12, "Робот, съезди в столовую и сфотографируй, что там")),
        lambda ride: ride.shots == [(START, True), ("столовая", False)]),
    "cat": Scene("«когда увидишь кошку, сфотографируй её»", (
        (0, "Робот, когда увидишь кошку, сфотографируй её"), (8, "→ собака"), (12, "→ кошка")),
        told("Когда увижу кошку", lambda ride: ride.shots == [(START, False)])),
    "bark": Scene("«когда залает собака, скажи мне»", (
        (0, "Робот, когда залает собака, скажи мне"), (8, "→ стук"), (12, "→ лай")),
        told("Когда залает собака", told("Слышу лай.", lambda ride: not ride.gone))),
    "cry": Scene("«если заплачет малыш, поезжай в столовую»", (
        (0, "Робот, если заплачет малыш, поезжай в столовую"), (10, "→ плач")),
        told("малыш", came("столовая"))),
    "snore": Scene("«если я захраплю, разбуди меня»", (
        (0, "Робот, если я захраплю, разбуди меня"), (10, "→ храп")),
        told("захрапишь", lambda ride: len(ride.said) > 1 and not ride.gone)),
    "hand": Scene("«когда помашу, сфотографируй нас»", (
        (0, "Робот, когда помашу рукой, сфотографируй нас"), (8, "→ кошка"), (12, "→ рука")),
        told("Когда поднимешь руку выше головы", lambda ride: ride.shots == [(START, True)])),
    "hand_trip": Scene("«когда подниму руку, поезжай в столовую»", (
        (0, "Робот, когда подниму руку, поезжай в столовую"), (10, "→ рука")),
        told("Когда поднимешь руку выше головы", came("столовая"))),
    "there": Scene("«поезжай вон туда» - и рука", (
        (0, "Робот, поезжай вон туда"),), told("Подъехал к предмету «диван».", came(SHOWN))),
    "there_next": Scene("«поезжай туда, куда показываю, а потом в столовую»", (
        (0, "Робот, поезжай туда, куда я показываю, а потом в столовую"),), came(SHOWN, "столовая")),
    "there_named": Scene("«далеко до столовой?» - «поезжай туда»: рука ни при чём", (
        (0, "Робот, далеко отсюда до столовой?"), (12, "Робот, поезжай туда")), came("столовая")),
    "look": Scene("«посмотри вон туда»: повернулся, а не поехал", (
        (0, "Робот, посмотри вон туда"),), told("Там диван.", looked(lambda ride: not ride.gone))),
    "look_what": Scene("«что это вон там?» - посмотрел и рассказал, что видно", (
        (0, "Робот, что это вон там такое?"),), told("диван", looked(lambda ride: not ride.gone))),
    "look_photo": Scene("«сфотографируй вон то»", (
        (0, "Робот, сфотографируй вон то"),), lambda ride: ride.shots == [(SHOWN, False)] and not ride.gone),
    "plug": Scene("«когда отключу провод, поезжай в столовую»", (
        (0, "⚙ провод"), (2, "Робот, когда отключу провод, поезжай в столовую"), (14, "⚙ без провода")),
        told("Замечу не сразу", came("столовая"))),
    "song": Scene("«когда закончится песня, поезжай в столовую»", (
        (0, "⚙ музыка"), (2, "Робот, когда закончится песня, поезжай в столовую"), (14, "⚙ тишина")),
        told("Когда закончится песня", came("столовая"))),
    "held": Scene("срок поездки подошёл, а робот на проводе", (
        (0, "⚙ провод"), (2, "Робот, через минуту поезжай в столовую"), (26, "⚙ без провода")),
        told("Отключи провод — поеду.", came("столовая"))),
    "free": Scene("«когда освободишься, поезжай в столовую» в дороге", (
        (0, "Робот, поезжай в холл"), (8, "Робот, когда освободишься, поезжай в столовую")),
        told("Когда освобожусь", came("холл", "столовая"))),
    "left": Scene("«когда все уйдут, поезжай на точку старта»", (
        (0, "Робот, поезжай в холл"), (50, "Робот, когда все уйдут, вернись на точку старта"), (62, "→ никого")),
        told("Пойму это, когда десять минут никого не увижу", came("холл", START))),
    "word": Scene("«когда я скажу „поехали“…»: без имени стоит, по имени едет", (
        (0, "Робот, когда я скажу поехали, поезжай в столовую"), (14, "поехали"), (20, "Робот, поехали"), (60, "Робот, забудь слово поехали")),
        told("Только начни с имени", told("Отменил", came("столовая")))),
    "word_calm": Scene("«на слово „смирно“ говори…» - и без имени", (
        (0, "Робот, на слово смирно говори слушаюсь"), (14, "ну и погода сегодня"), (18, "смирно!"), (26, "Робот, отмени слово смирно")),
        told("Слушаюсь", told("Отменил", lambda ride: not ride.gone))),
    "busy_road": Scene("срок подошёл, а робот в пути", (
        (0, "Робот, через две минуты поезжай на кухню"), (3, "Робот, а сейчас объедь столовую и холл")),
        through("столовая", "холл", "кухня")),
    "ask_yes": Scene("«всегда спрашивай»: два раза «да»", (
        (0, ASK_FIRST), (6, "Робот, поезжай на кухню"), (15, "да"), (46, "Робот, а теперь поезжай в холл"), (55, "да")),
        asked("кухня?", asked("холл?", came("кухня", "холл")))),
    "ask_no": Scene("«всегда спрашивай»: «нет, не надо»", (
        (0, ASK_FIRST), (6, "Робот, поезжай в столовую"), (15, "нет, не надо")), asked("столовая?", went())),
    "ask_route": Scene("«всегда спрашивай»: маршрут и «поехали»", (
        (0, "Робот, перед поездкой всегда переспрашивай"), (6, "Робот, объедь столовую и холл"), (16, "Робот, поехали")),
        asked("Поехали?", came("столовая", "холл"))),
    "ask_once": Scene("«всегда спрашивай», но эту - «не переспрашивай»", (
        (0, ASK_FIRST), (6, "Робот, поезжай в холл, не переспрашивай")), came("холл")),
    "ask_never": Scene("«не переспрашивай», и едет без глагола езды", (
        (0, "Робот, не переспрашивай"), (6, "Робот, из столовой гарью тянет, разберись")), came("столовая")),
}


async def its_time(stand: DryStand, began: float, when: When) -> None:
    """Дождаться секунды сцены или окна ответа на остановке."""
    if not isinstance(when, str):
        await asyncio.sleep(max(0.0, began + when - time.time()))
        return
    while stand.session.snapshot.top(kn.STOP_TALK_SCENE) is None:
        await asyncio.sleep(0.1)
    await asyncio.sleep(float(when.partition("+")[2] or REPLY_AFTER_S))


async def person(stand: DryStand, ride: Ride, text: str) -> None:
    """Фраза человека, как в ``dialog_node``: адресация (вейк или окно ответа), потом ход."""
    ride.note("ЧЕЛОВЕК", text)
    now = time.time()
    heard = heard_from(stand._utterance_msg(text, now - 1.0, now, f"ride-{now:.3f}"), now=now)  # noqa: SLF001
    decision = decide_in_session(heard, stand.backlog, stand.wake, stand.session.snapshot)
    decision = ride.plan.called(decision, heard, listens=ride.turns.listens())  # «вечеринка!» - условное слово (ADR-0182)
    if isinstance(decision, NotAddressed):
        ride.note("слух", f"не роботу: {decision.reason}")
        return
    ride.words = decision.text
    ride.turns.heard(reply=decision.source == ASK_REPLY)
    ride.replied(decision)
    await stand.engine.run(decision)


async def play(stand: DryStand, ride: Ride, scene: Scene) -> List[str]:
    """Сыграть сцену; что не сошлось - строками."""
    turns, watch = [], asyncio.ensure_future(ride.watch())
    for when, words in scene.lines:
        await its_time(stand, ride.began, when)
        if words.startswith((COMES, TURNS)):
            (ride.comes if words.startswith(COMES) else ride.turn)(words[2:])
            continue
        turns.append(asyncio.ensure_future(person(stand, ride, words)))
        if isinstance(when, str):
            await turns[-1]  # следующее окно откроется после ответа робота на эти слова
    await asyncio.gather(*turns)
    await ride.over()
    watch.cancel()
    if scene.goes is not None and not scene.goes(ride):
        return [f"✗ поехал: {', '.join(ride.gone) or 'никуда'}; приехал: {', '.join(ride.came) or 'никуда'}"]
    return []


async def run_scene(scene: Scene, providers: Sequence[str]) -> Tuple[Ride, List[str]]:
    workdir = new_workdir("dry_ride_")
    stand = dm.build_real_stand(providers, workdir, None, clock=WallClock(), role_voices=True)
    ride = Ride(stand).install()
    try:
        wrong = await asyncio.wait_for(play(stand, ride, scene), SCENE_MAX_S)
    except asyncio.TimeoutError:
        wrong = [f"✗ не кончилась за {SCENE_MAX_S:.0f} с"]
    finally:
        stand.close()
        shutil.rmtree(workdir, ignore_errors=True)
    return ride, blame_the_model(ride, wrong)


def blame_the_model(ride: Ride, wrong: List[str]) -> List[str]:
    """Не сошлось, а модель по дороге не ответила: о роботе это ничего не говорит."""
    return ["? модель не ответила"] if wrong and any(NO_ANSWER in text for text in ride.said) else wrong


def own_scene(lines: Sequence[str]) -> Scene:
    """Своя сцена из ``--say "<секунда|talk|talk+15> <слова>"``."""
    said: List[Tuple[When, str]] = []
    for line in lines:
        when, _, words = line.strip().partition(" ")
        said.append((when if when.startswith(TALK) else float(when), words))
    return Scene("своя", tuple(said))


async def run(scenes: Mapping[str, Scene], providers: Sequence[str], together: int = TOGETHER) -> int:
    places = asyncio.Semaphore(together)

    async def in_turn(scene: Scene) -> Tuple[Ride, List[str]]:
        async with places:
            return await run_scene(scene, providers)

    results = await asyncio.gather(*(in_turn(scene) for scene in scenes.values()))
    failed, silent = [], []
    for (name, scene), (ride, wrong) in zip(scenes.items(), results):
        print(f"\n== {name}: {scene.title}")
        print("\n".join(ride.lines + wrong))
        if wrong:
            (silent if wrong[0].startswith("?") else failed).append(name)
    print(f"\nсцен {len(scenes)}, не сошлось {len(failed)}{': ' if failed else ''}{' '.join(failed)}")
    if silent:
        print(f"модель не ответила, сыграть ещё раз: {' '.join(silent)}")
    return 1 if failed or silent else 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("scenes", nargs="*", help="какие сцены (по умолчанию все; перечень - --list)")
    ap.add_argument("--say", action="append", default=[], metavar="'СЕКУНДА СЛОВА'", help="своя сцена, можно несколько раз")
    ap.add_argument("--providers", default="deepseek", help="цепочка LLM (как llm_providers dialog_node)")
    ap.add_argument("--list", action="store_true", help="только перечень сцен")
    ap.add_argument("--times", type=int, default=1, help="сколько раз играть каждую сцену")
    ap.add_argument("--together", type=int, default=TOGETHER, help="сколько сцен идёт разом (по умолчанию %(default)s)")
    args = ap.parse_args(argv)
    sys.stdout.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    if args.list:
        for name, scene in SCENES.items():
            print(f"{name:18} {scene.title}: {' / '.join(words for _, words in scene.lines)}")
        return 0
    unknown = [name for name in args.scenes if name not in SCENES]
    if unknown:
        ap.error(f"нет сцен {unknown}; есть {list(SCENES)}")
    load_env_files([REPO / "scripts" / "dialogue" / ".env", REPO / ".env"])
    os.environ.setdefault("ROBOT_LLM_VERBOSE", "0")  # запросы к модели целиком - полмегабайта поверх лент сцен
    scenes = {"своя": own_scene(args.say)} if args.say else {name: SCENES[name] for name in args.scenes or SCENES}
    if args.times > 1:
        scenes = {f"{name}#{n + 1}": scene for name, scene in scenes.items() for n in range(args.times)}
    return asyncio.run(run(scenes, [p.strip() for p in args.providers.split(",") if p.strip()], args.together))


if __name__ == "__main__":
    sys.exit(main())
