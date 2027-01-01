"""road_reader.py - чтение на ходу: откуда кадр и куда прочитанное (#7610, п. 4) - без ROS.

Когда смотреть и каким надписям верить, решает :class:`sign_watch.SignWatch`. Здесь - шаг потока: спросить, где робот,
открыть камеру, пока он едет, прочесть кадр своей читалкой и отдать надписи темой итога чтения
(``read_text.RESULT_TOPIC``) - её слушает слой карты. Стоящий робот камеру отпускает: одна подписка на неё - шестая
часть ядра.

Включает ``SIGNS_ON_THE_WAY=true`` (docker/vision/docker-compose.yaml); по умолчанию выключено.
"""

from __future__ import annotations

import os
import threading
import time
from collections import deque
from typing import Any, Callable, Deque, Dict, List, Optional, Protocol

from .read_text import Camera, OwnReader, View, spot_of
from .sign_watch import Place, SignWatch

#: Как часто спрашиваем, где робот, с; сколько держим камеру без дела, с; сколько ждём после сбоя, с.
TICK_S = 0.5
IDLE_S = 10.0
AFTER_TROUBLE_S = 30.0
#: Уступаем процессор узлам зрения: приоритет потока (19 - самый скромный).
NICE = 10
#: Столько последних надписей помним, чтобы не писать в журнал одно и то же.
TOLD = 100


class Eyes(Protocol):
    """Камера, открытая на время езды."""

    def view(self) -> Optional[View]:
        """Последний кадр с глубиной; ещё не пришёл - ``None``."""

    def close(self) -> None:
        """Отпустить камеру."""


class RoadReader:
    """Чтение на ходу; каждый шаг - :meth:`step`, свой поток - :meth:`start`."""

    def __init__(
        self,
        place: Callable[[], Optional[Place]],
        open_eyes: Callable[[], Eyes],
        camera: Callable[[str], Optional[Camera]],
        read: OwnReader,
        publish: Callable[[str, Dict[str, Any]], None],
        busy: Callable[[], bool] = lambda: False,
        log: Callable[[str], None] = print,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._place = place
        self._open_eyes = open_eyes
        self._camera = camera
        self._read = read
        self._publish = publish
        self._busy = busy
        self._log = log
        self._clock = clock
        self._watch = SignWatch()
        self._eyes: Optional[Eyes] = None
        self._used_at = 0.0
        self._stamp: Optional[float] = None
        self._count = 0
        self._told: Deque[str] = deque(maxlen=TOLD)

    def start(self) -> None:
        """Читать своим потоком, пока жив узел."""
        threading.Thread(target=self._run, name="road_reader", daemon=True).start()

    def _run(self) -> None:
        if hasattr(os, "setpriority"):  # на Linux приоритет - у потока, а сеть считает в нём же
            os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), NICE)
        while True:
            try:
                self.step()
            except Exception as error:  # noqa: BLE001 - камера, библиотека: чтение на ходу вторично, узел живёт
                self._log(f"чтение на ходу: {type(error).__name__}: {str(error)[:200]}")
                self._rest()
                time.sleep(AFTER_TROUBLE_S)
            time.sleep(TICK_S)

    def step(self) -> None:
        """Один шаг: пора - взглянуть, прочесть и отдать то, чему верим."""
        now, place = self._clock(), self._place()
        if place is None or self._busy():
            return
        if not self._watch.wants(place, now):
            if now - self._used_at > IDLE_S:
                self._rest()
            return
        if self._eyes is None:
            self._eyes, self._used_at = self._open_eyes(), now
        view = self._eyes.view()
        if view is None or view.stamp == self._stamp or view.intrinsics is None:
            return
        self._stamp, self._used_at = view.stamp, now
        rows = self._read(view.rgb) or []
        camera = self._camera(view.frame_id) if rows else None
        for row in rows:
            row["spot"] = spot_of(view, row["box"], camera)
        sure = self._watch.looked(place, now, rows, float(view.intrinsics[0]), view.rgb.shape[0])
        if sure:
            self._tell(sure, view.stamp)

    def _rest(self) -> None:
        """Отпустить камеру."""
        eyes, self._eyes = self._eyes, None
        if eyes is not None:
            eyes.close()

    def _tell(self, rows: List[Dict[str, Any]], stamp: float) -> None:
        """Надписи - темой итога чтения: номер запроса свой, тул чужих итогов не ждёт."""
        self._count += 1
        self._publish(f"way-{self._count}", {"ok": True, "reason": "", "texts": rows, "stamp": stamp, "own": True})
        fresh = [row["text"] for row in rows if row["text"] not in self._told]
        if fresh:
            self._told.extend(fresh)
            self._log("чтение на ходу: " + ", ".join(f"«{text}»" for text in fresh))


__all__ = ["Eyes", "RoadReader"]
