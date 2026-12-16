"""Подъезд к человеку в ходе остановки маршрута (rob_box_project#6035; согласовано с vector 16.12.2026 20:07Z).

Ход остановки (``knowledge.STOP_SOURCES``) тулов движения не видит: дальше везёт маршрут. Исключение -
``knowledge.STOP_MOTION_TOOLS``: подъехать к человеку на точке («объехать точки, подъехать к людям, поговорить» -
задание владельца личности «кот Бегемот»). Одним действием, без вереницы (``command._check_stop_trip``). Исход подъезда
идёт модели следующей итерацией хода (:func:`returns`, :func:`moved`), а не фразой кода: слова человеку она говорит,
зная, подъехал ли робот и к кому; не подъехал - скажет иначе или промолчит (``passed``). На последней итерации данных
вернуть некому - об исходе говорит код, как в любом ходе. Чистый модуль.
"""

from __future__ import annotations

from typing import Any, Sequence, Tuple

from rob_box_dialog import knowledge as kn


def moved(results: Sequence[Any]) -> Tuple[Any, ...]:
    """Исходы подъезда (тулов ``knowledge.STOP_MOTION_TOOLS``) среди исходов команды."""
    return tuple(result for result in results if getattr(result, "tool", None) in kn.STOP_MOTION_TOOLS)


def returns(source: str, last: bool, results: Sequence[Any]) -> bool:
    """Исход подъезда хода остановки (источник ``source``) уходит модели: итерации ещё есть, подъезд был."""
    return not last and source in kn.STOP_SOURCES and bool(moved(results))
