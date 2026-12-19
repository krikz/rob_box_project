"""Темп стенда HIL для сроков поездок: сим идёт медленнее стены, а срок поездки считается по стене.

Стенд 18.12.2026: ``/hil/state`` (#6186) показал ``rtf`` 0,84-0,89 - за секунду стены сим проходит 0,84-0,89 с, и робот
едет на столько же медленнее по стене. Сроки поездок (``action_outcome.trip_deadline_s``: 0,10 м/с + 15 с; подъезд -
60 с) рассчитаны на боевой темп, и на стенде выходили впритык: «найди Максима» - подъезд к найденному вышел за срок
(00:35Z), первый отрезок поиска уложился в 263 с из 265.

Пока ``/hil/state`` свежий (``on: true`` моложе :data:`FRESH_S`), срок поездки умножается на ``1 / rtf`` (``rtf``
ограничен снизу :data:`RTF_MIN`, сверху 1 - быстрее стены срок не сокращаем). В бою темы нет - множитель 1.
"""

from __future__ import annotations

import json
import math
import threading
import time
from typing import Any, Callable, Optional

TOPIC = "/hil/state"
#: Сообщение стенда старше этого - стенда нет (издатель шлёт раз в 2 с), с.
FRESH_S = 6.0
#: Ниже этого ``rtf`` не верим (сим встал или считает рывками): множитель не больше ``1 / RTF_MIN``.
RTF_MIN = 0.3


def parse_rtf(raw: Any) -> "tuple[Optional[bool], Optional[float]]":
    """``(on, rtf)`` из JSON ``/hil/state``; не версия 1 - ``(None, None)``; ``rtf`` нет или не число - ``None``."""
    try:
        data = json.loads(raw) if isinstance(raw, (str, bytes)) else None
    except ValueError:
        return None, None
    if not isinstance(data, dict) or data.get("v") != 1 or not isinstance(data.get("on"), bool):
        return None, None
    rate = data.get("rtf")
    if isinstance(rate, bool) or not isinstance(rate, (int, float)) or not math.isfinite(rate) or rate <= 0:
        rate = None
    return data["on"], (float(rate) if rate is not None else None)


class HilPace:
    """Последний темп стенда и когда он пришёл; :meth:`factor` - множитель срока поездки."""

    def __init__(self, clock: Callable[[], float] = time.monotonic) -> None:
        self._clock = clock
        self._lock = threading.Lock()
        self._rtf: Optional[float] = None
        self._at: Optional[float] = None

    def on_message(self, raw: Any) -> None:
        on, rate = parse_rtf(raw)
        with self._lock:
            if on is True and rate is not None:
                self._rtf, self._at = rate, self._clock()
            elif on is False:
                self._rtf, self._at = None, None

    def factor(self) -> float:
        """``1 / rtf`` (``rtf`` в ``[RTF_MIN, 1]``), пока сообщение стенда свежее; иначе 1."""
        with self._lock:
            rate, at = self._rtf, self._at
        if rate is None or at is None or self._clock() - at > FRESH_S:
            return 1.0
        return 1.0 / min(1.0, max(RTF_MIN, rate))


#: Один на процесс ``mcp_server``: подписку ставит :func:`attach`, читают сроки поездок (``navigation._wait_trip``).
PACE = HilPace()


def attach(node: Any) -> Any:
    """Подписка узла на ``/hil/state`` → :data:`PACE`."""
    from std_msgs.msg import String  # noqa: PLC0415 - ROS-типы только в рантайме узла

    return node.create_subscription(String, TOPIC, lambda message: PACE.on_message(message.data), 10)
