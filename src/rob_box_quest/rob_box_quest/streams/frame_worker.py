"""Рабочий поток кадров камер и карты: тяжёлая обработка — не в исполнителе ROS, ждёт только свежий кадр потока.

Зачем. Исполнитель у узла консоли один: он ведёт тик руля (30 Гц), сторож тишины клиента и все подписки. Перекраска
кадра глубины стоит 19–38 мс, уменьшение цветного кадра под экран шлема — 5–20 мс, карта 958×744 в PNG — 80–160 мс
(замеры на занятом сервере площадки 23.12.2026). Пока кадр кодировался в колбэке, руль и сторож ждали. OpenCV и
numpy на время работы отпускают GIL, поэтому в своём потоке кадр исполнителю не мешает.

Правило. На каждый поток каталога ждёт не больше одного кадра: пришёл новый — прежний, ещё не взятый в работу,
выброшен. Не хватает процессора — кадры идут реже, а очередь и задержка картинки не растут. Место в очереди за
потоком сохраняется: частый поток не вытесняет редкий.

Чистая логика, без ROS и aiohttp. ``Bridge.publish_frame``, куда кадр уходит, рассчитан на вызов из любого потока:
тем же путём идут кадры ``CameraProvider``.
"""

from __future__ import annotations

import logging
import threading
import time
from typing import Callable, Optional

log = logging.getLogger(__name__)

#: Об ошибках кадров одного потока — в журнал не чаще раза в столько секунд: битый источник шлёт их десятками.
FAILURE_LOG_PERIOD_S: float = 10.0
#: Сколько ждать рабочий поток при остановке узла: кадр в работе — десятки миллисекунд.
STOP_TIMEOUT_S: float = 2.0


class FrameWorker:
    """Один рабочий поток на все камеры и карту. ``submit`` не ждёт обработки и зовётся из любого потока."""

    def __init__(self, name: str = "quest-frames", clock: Callable[[], float] = time.monotonic) -> None:
        self._name = name
        self._clock = clock
        self._changed = threading.Condition()
        self._waiting: dict[str, Callable[[], None]] = {}
        self._stopped = False
        self._thread: Optional[threading.Thread] = None
        # Дальше — только рабочий поток: когда писали об ошибке потока каталога и сколько кадров пропало с тех пор.
        self._failure_logged_at: dict[str, float] = {}
        self._failures: dict[str, int] = {}

    def submit(self, stream: str, job: Callable[[], None]) -> None:
        """Отдать кадр в работу: ``job`` обработает его и отправит. После ``stop`` кадр отбрасывается."""
        with self._changed:
            if self._stopped:
                return
            self._waiting[stream] = job
            if self._thread is None:
                # Поток заводит первый кадр: пока камеры никто не смотрит, он не нужен.
                self._thread = threading.Thread(target=self._run, name=self._name, daemon=True)
                self._thread.start()
            self._changed.notify()

    def stop(self) -> None:
        """Остановить поток: ждущие кадры выброшены, взятый в работу доделан."""
        with self._changed:
            self._stopped = True
            self._waiting.clear()
            self._changed.notify()
            thread = self._thread
        if thread is not None:
            thread.join(timeout=STOP_TIMEOUT_S)

    def _run(self) -> None:
        while True:
            with self._changed:
                while not self._waiting and not self._stopped:
                    self._changed.wait()
                if self._stopped:
                    return
                stream = next(iter(self._waiting))
                job = self._waiting.pop(stream)
            try:
                job()
            except Exception as error:  # noqa: BLE001 — битый кадр не останавливает остальные
                self._note_failure(stream, error)

    def _note_failure(self, stream: str, error: Exception) -> None:
        self._failures[stream] = self._failures.get(stream, 0) + 1
        now = self._clock()
        logged_at = self._failure_logged_at.get(stream)
        if logged_at is not None and now - logged_at < FAILURE_LOG_PERIOD_S:
            return
        self._failure_logged_at[stream] = now
        log.warning("%s: кадров пропущено %d, последняя ошибка: %s", stream, self._failures.pop(stream), error)
