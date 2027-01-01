"""ear_feed.py - последнее слово уха (``/audio/heard``, #7608) для тулов: подписка одна на всех.

Отрезок годится, когда начался после нужного мига: в прежнем звучит вопрос человека или колёса самого робота. А кто позвал -
наоборот, в прошлом: «подойди ко мне» сказано до тула (``/audio/voice``, :meth:`EarFeed.caller`).
"""

from __future__ import annotations

import threading
import time
from collections import deque
from typing import Any, Callable, Deque, Optional

from rob_box_nav_common import heard_status
from rob_box_nav_common.heard_status import HeardStatus

from .core import board_turn

#: Столько после фразы ещё верим, что позвали оттуда, с: её распознают, модель отвечает, тул идёт смотреть.
CALLED_S = 20.0


class EarFeed:
    """Что слышит ухо робота."""

    def __init__(
        self,
        node: Any,
        turn: Callable[[], Optional[board_turn.Turn]] = board_turn.known,
        clock: Callable[[], float] = time.time,
    ) -> None:
        from std_msgs.msg import String  # noqa: PLC0415 - ROS-типы только в рантайме ноды

        self._node = node
        self._turn = turn
        self._clock = clock
        self._voices: Deque[HeardStatus] = deque(maxlen=10)
        self._news = threading.Condition()
        self._last: Optional[HeardStatus] = None
        node.create_subscription(String, heard_status.TOPIC, lambda message: self.on_heard(message.data), 5)
        node.create_subscription(String, heard_status.VOICE_TOPIC, lambda message: self.on_voice(message.data), 5)

    def on_heard(self, text: str) -> None:
        """Сообщение ``/audio/heard``."""
        status = heard_status.parse(text)
        if status is not None:
            with self._news:
                self._last = status
                self._news.notify_all()

    def on_voice(self, text: str) -> None:
        """Сообщение ``/audio/voice``: рядом договорили фразу. Со всех сторон сразу - не разобрал, откуда."""
        status = heard_status.parse(text)
        if status is not None and board_turn.side(status.angles) is not None:
            self._voices.append(status)

    def caller(self) -> Optional[float]:
        """С какой стороны робота только что говорили, рад: 0 - впереди, плюс - слева. Не слышно, давно или робот ещё не знает, как у него
        повёрнута плата микрофонов, - ``None``."""
        voice, turn = self._voices[-1] if self._voices else None, self._turn()
        if voice is None or turn is None or self._clock() - voice.ended > CALLED_S:
            return None
        return turn.on_robot(board_turn.side(voice.angles))

    def works(self) -> bool:
        """Включено ли ухо."""
        return self._node.count_publishers(heard_status.TOPIC) > 0

    def after(
        self, moment: float, wait_s: float, good: Callable[[HeardStatus], bool] = lambda status: True
    ) -> Optional[HeardStatus]:
        """Первый отрезок, который начался не раньше ``moment`` и годится; не дождались - ``None``."""
        with self._news:
            fits = self._news.wait_for(
                lambda: self._last is not None and self._last.ended - self._last.seconds >= moment and good(self._last),
                timeout=wait_s,
            )
            return self._last if fits else None
