"""Кадры зрения для слежения: наблюдение человека и его вид приходят врозь (#7610).

Модуль без ROS. Наблюдение (``/perception/observations``) узел зрения шлёт сразу, вид человека
(``/perception/people_looks``) - когда посчитает его, на десятки миллисекунд позже. Здесь они сходятся: по штампу кадра
и по рамке. Наблюдение ждёт свой вид не дольше :data:`WAIT_S`, а с ним и всё, что пришло после: кадры идут по порядку.
Вида никто не шлёт - наблюдения проходят сразу.
"""

from __future__ import annotations

import collections
import math
import threading
import time
from dataclasses import replace
from typing import Callable, Deque, List, Optional, Tuple

from rob_box_nav_common.people_looks import PeopleLooks

from .approach import Sighting
from .person_look import Look

#: Наблюдений в очереди между шагами: пять кадров в секунду на узел зрения, два узла.
DEPTH = 64
#: Кадров с видом помнится столько: наблюдение старше их своего вида уже не ждёт.
LOOKS_DEPTH = 16
#: Столько наблюдение ждёт свой вид, с: до шести человек в кадре, до 25 мс на каждого, и дорога.
WAIT_S = 0.4
#: Последний вид пришёл давнее - зрение его больше не считает, с. Кадров с людьми и без - два в секунду.
ALIVE_S = 3.0
#: Тот же кадр и та же рамка: в теме они округлены, с и пиксели.
SAME_FRAME_S = 0.001
SAME_BOX_PX = 1.0
#: У кого бывает вид: у тела. Лицо находит другой узел, на своём кадре.
BODY = "person"


class SightQueue:
    """Наблюдения с прошлого шага, у людей - с видом."""

    def __init__(self, clock: Callable[[], float] = time.monotonic) -> None:
        self._clock = clock
        self._lock = threading.Lock()
        self._sightings: Deque[Tuple[float, Sighting]] = collections.deque(maxlen=DEPTH)
        self._looks: Deque[PeopleLooks] = collections.deque(maxlen=LOOKS_DEPTH)
        self._looks_came = -math.inf

    def put(self, sighting: Sighting) -> None:
        """Пришло наблюдение."""
        with self._lock:
            self._sightings.append((self._clock(), sighting))

    def put_looks(self, looks: PeopleLooks) -> None:
        """Пришёл вид всех, кого видно в кадре."""
        with self._lock:
            self._looks.append(looks)
            self._looks_came = self._clock()

    def take(self) -> List[Sighting]:
        """Наблюдения, пришедшие с прошлого раза."""
        ready: List[Sighting] = []
        with self._lock:
            now = self._clock()
            expected = now - self._looks_came <= ALIVE_S
            while self._sightings:
                came, sighting = self._sightings[0]
                frame = self._frame(sighting)
                if expected and frame is None and sighting.class_name == BODY and now - came < WAIT_S:
                    break
                self._sightings.popleft()
                ready.append(sighting if frame is None else replace(sighting, look=_look(sighting, frame)))
        return ready

    def _frame(self, sighting: Sighting) -> Optional[PeopleLooks]:
        """Вид людей с того же кадра."""
        return next((one for one in self._looks if abs(one.stamp - sighting.stamp) <= SAME_FRAME_S), None)


def _look(sighting: Sighting, frame: PeopleLooks) -> Optional[Look]:
    """Вид этого человека; его плохо видно - ``None``."""
    for box, numbers in frame.people:
        if all(abs(side - other) <= SAME_BOX_PX for side, other in zip(box, sighting.bbox)):
            return Look(numbers)
    return None
