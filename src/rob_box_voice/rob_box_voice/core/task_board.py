"""Доска задач Личности (#5895, часть 2): что робот делает сейчас — по событиям хода, тем же, что лента «что в голове».

Слово владельца 15.12.2026 16:08Z: «тарса попросил вывести текущие задачи». ТАРС ответил «Списка задач у меня нет» —
маршрут Личности ему не виден. Доска собирает его по событиям хода ``TurnEngine`` (через :class:`mind_feed.MindFeed`):

* вереница — ``chain``: план (тип, точки шагов), шаг кончился, итог (ядро 0.7.77). Идущий шаг — первый несделанный;
  цель маршрута (#6270, ядро 0.7.163: «продай пять газет») — ``goal`` плана, новый счёт — фаза ``goal``. План хода
  «куда ещё» (реплика ``user`` с ``source: goal``) несёт цель без счёта, а счёт продолжает прежний — доска берёт его у
  маршрута, который этот план сменил;
* действия в работе — ``action``: ``pending`` (обещание: «Еду к точке …») открывает, итог в ходе или поздний
  (``turn.note_late``, ядро 0.7.81) закрывает. Запись, что не закрылась за :data:`ACTING_TTL_S`, снимается.

Снимок уходит темой :data:`TOPIC` (защёлкнутой) только при перемене. ТАРС кладёт его в снимок своего хода разделом
``robot_tasks`` (ядро 0.7.82, :func:`section`). Тексты реплик и аргументы тулов на доску не идут — только имена тулов
и точек.

Чистый модуль: публикацию и часы даёт хост.
"""

from __future__ import annotations

import json
import threading
import time
from typing import Any, Callable, Dict, List, Mapping, Optional, Tuple

TOPIC = "/dialog/tasks"
VERSION = 1
#: Запись «действие идёт», что не закрылась итогом за столько секунд, снимается: итог потерян (перезапуск владельца).
#: Поездка с поздним итогом идёт минуты — запас с лихвой.
ACTING_TTL_S = 900.0
#: Не больше стольких действий и точек маршрута на доске; имя — до :data:`NAME_MAX` знаков.
ACTING_MAX = 8
STEPS_MAX = 16
NAME_MAX = 60
#: Статус действия, что ещё идёт (обещание владельца); любой другой статус — итог.
PENDING = "pending"
#: Поля цели маршрута на доске (#6270): вид, сколько, предмет, сколько сделано.
GOAL_FIELDS = ("kind", "target", "item", "done")
#: Источник хода «куда ещё» (ядро: ``knowledge.GOAL_SOURCE``): его вереница продолжает цель прежней со счётом.
GOAL_SOURCE = "goal"
#: Сколько последних ходов «куда ещё» помнить.
GOAL_TURNS_MAX = 8


def _name(value: Any) -> str:
    return str(value or "")[:NAME_MAX]


def _goal(value: Any) -> Optional[Dict[str, Any]]:
    """Цель маршрута из события ``chain`` (#6270): только свои поля, строки — до :data:`NAME_MAX`; не объект, без вида
    или числа больше нуля — ``None``."""
    if not isinstance(value, Mapping) or not value.get("kind"):
        return None
    target = value.get("target")
    if isinstance(target, bool) or not isinstance(target, int) or target < 1:
        return None
    return {key: _name(value[key]) if isinstance(value[key], str) else value[key]
            for key in GOAL_FIELDS if value.get(key) not in (None, "")}


def _same_goal(a: Optional[Mapping[str, Any]], b: Mapping[str, Any]) -> bool:
    """Одна ли цель: вид, число и предмет (счёт не в счёт)."""
    return a is not None and all(a.get(key) == b.get(key) for key in ("kind", "target", "item"))


class TaskBoard:
    """Что делает агент сейчас: маршрут и действия в работе. ``feed`` — событие хода ядра (вид, ход, данные);
    перемена — снимок в ``publish`` (строка JSON). Сбой публикации доску не ломает: следующая перемена уйдёт."""

    def __init__(self, publish: Callable[[str], None], agent: str = "personality",
                 clock: Callable[[], float] = time.time) -> None:
        self._publish = publish
        self._agent = agent
        self._clock = clock
        self._route: Optional[Dict[str, Any]] = None
        self._acting: Dict[Tuple[str, str], Dict[str, Any]] = {}
        self._goal_turns: List[str] = []
        self._sent = ""
        self._lock = threading.Lock()  # событие хода (поток движка) и таймер узла (flush) — разные потоки

    def feed(self, kind: str, turn_id: str, data: Optional[Mapping[str, Any]]) -> None:
        """Событие хода ядра: ``chain`` и ``action`` меняют доску; реплика хода «куда ещё» (``user`` с ``source: goal``)
        запоминается — его вереница продолжит счёт цели; прочие — без следа."""
        if kind == "user":
            if dict(data or {}).get("source") == GOAL_SOURCE:
                with self._lock:
                    self._goal_turns = [*self._goal_turns, turn_id][-GOAL_TURNS_MAX:]
            return
        if kind not in ("chain", "action"):
            return
        with self._lock:
            if kind == "chain":
                self._chain(turn_id, dict(data or {}))
            else:
                self._action(turn_id, dict(data or {}))
        self.flush()

    def flush(self) -> None:
        """Снять просроченные действия и отправить снимок, если он поменялся."""
        with self._lock:
            now = self._clock()
            for key in [k for k, v in self._acting.items() if now - v["since"] > ACTING_TTL_S]:
                del self._acting[key]
            body = json.dumps(self._body(), ensure_ascii=False, sort_keys=True)
            if body == self._sent:
                return
            self._sent = body
        try:
            self._publish(json.dumps({"v": VERSION, "t": round(now, 3), "agent": self._agent, **json.loads(body)},
                                     ensure_ascii=False))
        except Exception:  # noqa: BLE001 — доска вторична: ход не падает, перемена уйдёт следующей
            with self._lock:
                self._sent = ""

    def snapshot(self) -> Dict[str, Any]:
        """Снимок доски (как в теме, без ``t``)."""
        with self._lock:
            return {"v": VERSION, "agent": self._agent, **self._body()}

    def _chain(self, turn_id: str, data: Dict[str, Any]) -> None:
        phase = data.get("phase")
        if phase == "plan":
            self._plan(turn_id, data)
            return
        route = self._route
        if route is None or route["turn"] != turn_id:
            return  # шаги и итог чужой вереницы маршрут не трогают
        if phase == "goal":
            route["goal"] = _goal(data.get("goal")) or route.get("goal")
        elif phase == "step":
            route["statuses"].append(_name(data.get("status")))
        elif phase == "end":
            self._route = None

    def _plan(self, turn_id: str, data: Dict[str, Any]) -> None:
        """План вереницы — новый маршрут доски. План хода «куда ещё» несёт цель без счёта, а счёт продолжает прежний:
        он — у маршрута, который этот план сменил (та же цель)."""
        steps = [_name(step) for step in list(data.get("steps") or [])[:STEPS_MAX]]
        goal = _goal(data.get("goal"))
        prev = self._route
        if goal is not None and "done" not in goal and turn_id in self._goal_turns and prev is not None:
            if _same_goal(prev.get("goal"), goal):
                goal["done"] = prev["goal"].get("done", 0)
        self._route = {"turn": turn_id, "task": _name(data.get("task")), "steps": steps, "statuses": [],
                       "since": self._clock(), "goal": goal}

    def _action(self, turn_id: str, data: Dict[str, Any]) -> None:
        key = (turn_id, _name(data.get("tool")))
        if data.get("status") == PENDING:
            if len(self._acting) < ACTING_MAX or key in self._acting:
                self._acting[key] = _acting_entry(key[1], data, self._clock())
        else:
            self._acting.pop(key, None)

    def _body(self) -> Dict[str, Any]:
        route = None
        if self._route is not None:
            route = {key: self._route[key] for key in ("task", "steps", "statuses", "since")}
            if self._route.get("goal"):
                route["goal"] = dict(self._route["goal"])
        acting = [dict(item) for item in sorted(self._acting.values(), key=lambda item: item["since"])]
        return {"route": route, "acting": acting}


def _acting_entry(tool: str, data: Mapping[str, Any], since: float) -> Dict[str, Any]:
    """Запись «действие идёт»: тул, класс, с какого момента; у тулов встречи - ``label``, имя человека (ядро 0.7.153,
    ``turn.action_data``): мостик и ТАРС видят, к кому робот едет. Нет имени - поля нет."""
    entry: Dict[str, Any] = {"tool": tool, "cls": _name(data.get("cls")), "since": since}
    label = _name(data.get("label"))
    return {**entry, "label": label} if label else entry


def _acting_line(item: Mapping[str, Any], now: float) -> Dict[str, Any]:
    """Действие в работе для раздела ``robot_tasks`` ТАРС: тул, класс, сколько секунд и имя человека, если есть."""
    for_s = max(0, int(now - float(item.get("since") or now)))
    line = {"tool": item.get("tool"), "cls": item.get("cls"), "for_s": for_s}
    return {**line, "label": item["label"]} if item.get("label") else line


def section(snapshot: Optional[Mapping[str, Any]], now: float) -> Optional[Dict[str, Any]]:
    """Раздел ``robot_tasks`` снимка хода ТАРС (ядро 0.7.82) из снимка доски: маршрут — тип, точки, сколько шагов
    сделано, какая точка следующая (идёт), сколько секунд, цель маршрута со счётом (если есть: «сколько продал?»);
    действия в работе — тул, класс, сколько секунд; ничего — ``{"idle": true}``. Снимка нет (лента Личности молчит) —
    ``None``: раздела нет, ТАРС скажет «данных нет»."""
    if not snapshot:
        return None
    out: Dict[str, Any] = {}
    route = snapshot.get("route")
    if route:
        steps: List[str] = list(route.get("steps") or [])
        done = len(route.get("statuses") or [])
        out["route"] = {"task": route.get("task") or "", "steps": steps, "done": done,
                        "next": steps[done] if done < len(steps) else None,
                        "for_s": max(0, int(now - float(route.get("since") or now)))}
        if route.get("goal"):
            out["route"]["goal"] = dict(route["goal"])
    acting = [_acting_line(item, now) for item in snapshot.get("acting") or []]
    if acting:
        out["acting"] = acting
    return out or {"idle": True}


def parse(message: str) -> Optional[Dict[str, Any]]:
    """Снимок доски из сообщения темы; не JSON или чужая версия — ``None``."""
    try:
        data = json.loads(message)
    except (TypeError, ValueError):
        return None
    return data if isinstance(data, dict) and data.get("v") == VERSION else None


class Latest:
    """Последний снимок доски с темы :data:`TOPIC` (подписчик ТАРС, #5895): ``on_message`` — сообщение
    ``std_msgs/String`` (или строка), ``section`` — раздел ``robot_tasks`` снимка хода на сейчас (:func:`section`)."""

    def __init__(self, clock: Callable[[], float] = time.time) -> None:
        self._clock = clock
        self.snapshot: Optional[Dict[str, Any]] = None

    def on_message(self, message: Any) -> None:
        snapshot = parse(getattr(message, "data", message))
        if snapshot is not None:
            self.snapshot = snapshot

    def section(self) -> Optional[Dict[str, Any]]:
        return section(self.snapshot, self._clock())


__all__ = ["ACTING_MAX", "ACTING_TTL_S", "Latest", "PENDING", "STEPS_MAX", "TOPIC", "TaskBoard", "VERSION", "parse",
           "section"]
