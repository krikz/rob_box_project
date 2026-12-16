"""Тема режима «наедине» ТАРС (rob_box_project#5972): защёлкнутая ``/avatar/alone_mode`` по кадру сессии оператора.

Режим - кадр ``Alone`` сессии ТАРС (ядро, ``rob_box_dialog.alone``): «тарс, мы наедине» его кладёт, «мы не одни»
снимает, каждая реплика продлевает, 10 минут без реплик - срок вышел. Слово вызова снимает не ядро: фразы шлема
маршрутизирует stt_node (``rob_box_voice.core.operator_wake``), он читает эту тему. Мостик показывает режим по ней же.

Сообщение - JSON ``{"on": bool, "until": unix_s | null, "ts": unix_s}``; ``until`` - по часам сессии ТАРС
(``time.time`` на той же плате, что stt_node). Издаётся на каждое изменение кадра (вход, выход, продление) и
когда срок вышел сам - по тику хоста: ``Session.expire`` хост ТАРС не зовёт.
"""

from __future__ import annotations

import json
import time
from typing import Any, Callable, Optional, Tuple

TOPIC = "/avatar/alone_mode"


class AloneFeed:
    """Издатель темы режима по снимку сессии: шлёт только смену (вкл/выкл или новый срок)."""

    def __init__(self, session: Any, publish: Callable[[str], None], wall: Callable[[], float] = time.time) -> None:
        self._session = session
        self._publish = publish
        self._wall = wall
        self._last: Optional[Tuple[bool, Optional[float]]] = None

    def update(self, *_event: Any) -> None:
        """Слушатель сессии (``Session.subscribe``) и тик хоста: изменилось - издать."""
        from rob_box_dialog import alone  # noqa: PLC0415 - ядро ≥ 0.7.89

        until = alone.until(self._session.snapshot, self._session.now())
        state = (until is not None, None if until is None else round(until, 1))
        if state == self._last:
            return
        self._last = state
        self._publish(json.dumps({"on": state[0], "until": until, "ts": self._wall()}, ensure_ascii=False))


__all__ = ["AloneFeed", "TOPIC"]
