"""Доска задач робота на экране «ГОЛОВА» мостика: тема ``/dialog/tasks`` (issue #5895, часть 2).

Робот (``dialog_node``, ядро 0.7.82, ``rob_box_voice.core.task_board``) при каждой перемене публикует защёлкнутой
темой (``std_msgs/String``, JSON) снимок того, что личность делает сейчас::

    {"v": 1, "t": 1797364700.0, "agent": "personality",
     "route": {"task": "route", "steps": ["208", "деканат"], "statuses": ["done"], "since": 1797364600.0},
     "acting": [{"tool": "navigate_to_waypoint", "cls": "action.motion", "since": 1797364690.0}]}

``route`` — вереница (``null`` — её нет): тип, подписи шагов (имена точек или тулов), итоги законченных шагов по
порядку и с какого момента она идёт; у маршрута с целью (#6270, ядро 0.7.163: «продай пять газет») — ``goal``
``{kind, target, item, done}``, проверенная как в ленте (``mind_feed._goal``): негодная просто не идёт.
``acting`` — действия, обещанные и ещё без итога; у тула встречи с человеком
(``mind_feed.PERSON_TOOLS``) — ещё ``label``, имя человека (у прочих тулов подпись не идёт). Лента ``/dialog/mind``
(core/mind_feed.py) показывает то же событиями, но клиент, вошедший посреди маршрута (план уже выпал из последних
событий), или консоль после перезапуска начала маршрута не застанут; доска защёлкнута и даёт «сейчас» сразу.

Проверка — как у событий ленты: имена тулов, коды статусов и подписи шагов по тем же правилам. Негодный шаг или
статус не выбрасывается, а становится пустым — иначе итоги съедут на соседние шаги. Время робота клиенту не идёт:
вместо ``since`` — ``age_s``, сколько секунд это идёт на момент отправки. Часы робота и консоли сверены NTP (на
площадке расхождение — доли секунды); снимок, пришедший с опозданием (защёлкнутый, после перезапуска консоли),
досчитывается по ним же, а время робота «из будущего» считается нулевым опозданием.
"""

from __future__ import annotations

import json
import time
from typing import Any, Callable, Optional

from .mind_feed import MAX_STEPS, PERSON_TOOLS, SUPPORTED_VERSION, _code, _goal, _label, _name, _robot_time

TOPIC = "/dialog/tasks"
# Больше действий ядро на доску не кладёт (task_board.ACTING_MAX).
MAX_ACTING = 8
# Опоздание снимка длиннее суток — сбой часов, а не опоздание: дальше не досчитываем.
MAX_LAG_S = 86_400.0


def _labels_kept(value: Any) -> list[str]:
    """Подписи шагов с сохранением мест: негодная — пустая строка."""
    if not isinstance(value, (list, tuple)):
        return []
    return [_label(item) or "" for item in value[:MAX_STEPS]]


def _codes_kept(value: Any) -> list[str]:
    """Итоги шагов с сохранением мест: негодный — пустая строка («итог есть, какой — неизвестно»)."""
    if not isinstance(value, (list, tuple)):
        return []
    return [_code(item) or "" for item in value[:MAX_STEPS]]


def _route(raw: Any) -> tuple[Optional[dict[str, Any]], Optional[str]]:
    if not isinstance(raw, dict):
        return None, "route — не объект"
    since = _robot_time(raw.get("since"))
    if since is None:
        return None, "у маршрута нет since"
    route = {
        "task": _code(raw.get("task")) or "",
        "steps": _labels_kept(raw.get("steps")),
        "statuses": _codes_kept(raw.get("statuses")),
        "since": since,
    }
    goal = _goal(raw.get("goal"))
    if goal is not None:
        route["goal"] = goal
    return route, None


def _acting(raw: Any) -> tuple[list[dict[str, Any]], int]:
    """Действия в работе и сколько записей отброшено (без имени тула или времени)."""
    acting: list[dict[str, Any]] = []
    dropped = 0
    for item in raw[:MAX_ACTING] if isinstance(raw, list) else []:
        tool = _name(item.get("tool")) if isinstance(item, dict) else None
        since = _robot_time(item.get("since")) if isinstance(item, dict) else None
        if tool is None or since is None:
            dropped += 1
            continue
        entry = {"tool": tool, "cls": _code(item.get("cls")) or "", "since": since}
        label = _label(item.get("label")) if tool in PERSON_TOOLS else None
        if label is not None:
            entry["label"] = label
        acting.append(entry)
    return acting, dropped


def parse_tasks(text: Any) -> tuple[Optional[dict[str, Any]], Optional[str]]:
    """Сообщение темы → (доска ``{"agent", "t", "route", "acting"}``, замечание); негодное — (None, почему)."""
    try:
        payload = json.loads(text or "")
    except (json.JSONDecodeError, TypeError):
        return None, "не JSON"
    if not isinstance(payload, dict):
        return None, "не объект JSON"
    if payload.get("v") != SUPPORTED_VERSION:
        return None, f"версия {payload.get('v')!r}, нужна {SUPPORTED_VERSION}"
    agent = _name(payload.get("agent"))
    robot_time = _robot_time(payload.get("t"))
    if agent is None or robot_time is None:
        return None, "нет агента или времени t"
    route = None
    if payload.get("route") is not None:
        route, note = _route(payload["route"])
        if route is None:
            return None, note
    if not isinstance(payload.get("acting") or [], list):
        return None, "acting — не список"
    acting, dropped = _acting(payload.get("acting") or [])
    board = {"agent": agent, "t": robot_time, "route": route, "acting": acting}
    return board, (f"отброшено действий без имени тула или времени: {dropped}" if dropped else None)


def _acting_out(item: dict[str, Any], age_s: float) -> dict[str, Any]:
    """Действие доски клиенту: возраст вместо времени робота, подпись — если есть."""
    out = {"tool": item["tool"], "cls": item["cls"], "age_s": age_s}
    if "label" in item:
        out["label"] = item["label"]
    return out


def tasks_event(board: dict[str, Any], received_at: float, now: float) -> dict[str, Any]:
    """Событие ``mind_tasks`` клиенту: доска с возрастом вместо времени робота, на момент ``now`` (часы консоли)."""
    lag = min(max(received_at - board["t"], 0.0), MAX_LAG_S) + max(now - received_at, 0.0)
    robot_now = board["t"] + lag

    def age(since: float) -> float:
        return round(max(robot_now - since, 0.0), 1)

    route = board["route"]
    route_out = None
    if route is not None:
        route_out = {
            "task": route["task"],
            "steps": list(route["steps"]),
            "statuses": list(route["statuses"]),
            "age_s": age(route["since"]),
        }
        if "goal" in route:
            route_out["goal"] = dict(route["goal"])
    return {
        "type": "mind_tasks",
        "agent": board["agent"],
        "route": route_out,
        "acting": [_acting_out(item, age(item["since"])) for item in board["acting"]],
        "ts_ms": int(now * 1000),
    }


class MindTasks:
    """Последняя доска с темы ``/dialog/tasks`` для :class:`~rob_box_quest.core.mind_feed.MindRelay`: сообщение →
    событие клиентам, событие на сейчас — вошедшему позже."""

    def __init__(self, now: Callable[[], float] = time.time) -> None:
        self._now = now
        self._board: Optional[dict[str, Any]] = None
        self._received_at = 0.0

    def on_message(self, text: Any) -> tuple[Optional[dict[str, Any]], Optional[str]]:
        """Текст сообщения → (событие ``mind_tasks`` или None, замечание)."""
        board, note = parse_tasks(text)
        if board is None:
            return None, note
        self._board = board
        self._received_at = self._now()
        return tasks_event(board, self._received_at, self._received_at), note

    def event(self) -> Optional[dict[str, Any]]:
        """Доска на сейчас; сообщений не было — None."""
        if self._board is None:
            return None
        return tasks_event(self._board, self._received_at, self._now())
