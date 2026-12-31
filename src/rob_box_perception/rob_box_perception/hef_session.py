"""Одна модель на ускорителе: открыть, посчитать кадр, подняться после обрыва (ADR-0112, #7602).

Устройство открывает ``hailo_device``, файл ``.hef`` — здесь, при первом счёте. Наружу идут сырые таблицы модели; что
они значат, знает загрузчик.

Отказов два:

* **модель не открылась** — нет файла, нет библиотеки, ускоритель занят. Само не пройдёт: ошибка запоминается и
  поднимается на каждом кадре, новых попыток нет;
* **обрыв** ``HAILO_STREAM_ABORT(63)`` — умер сосед по ускорителю (ADR-0112 §3). Модель открывается заново: первый раз
  сразу, дальше с растущей паузой (#2625).

Загрузчики предметов и лиц (``vision_hailo_loader``, ``vision_face_loader``) держат то же у себя: они старше.
"""

from __future__ import annotations

import logging
import os
import time
from typing import Any, Callable, Dict, List, Optional

from rob_box_perception.hailo_device import open_device
from rob_box_perception.vision_hailo_loader import _is_recoverable_stream_abort, _next_reinit_backoff_sec

_LOG = logging.getLogger(__name__)

#: Сколько ждать один кадр, мс. Модели хватает десятка: секунда — это уже не счёт, а поломка.
RUN_TIMEOUT_MS = 1000


class HefSession:
    """Модель из файла ``.hef``: вход — картинка ``uint8``, выходы — таблицы ``float32``."""

    def __init__(self, hef_path: str, clock: Callable[[], float] = time.monotonic) -> None:
        self.hef_path = hef_path
        self._clock = clock
        #: Всё, что держит модель открытой: устройство, модель, настройка, буферы. ``None`` — не открыта.
        self._open: Optional[_Opened] = None
        self._refused: Optional[Exception] = None
        #: Раньше этого после обрыва не пробуем. ``None`` — обрыва не было.
        self._retry_at: Optional[float] = None
        self._pause_s = 0.0

    def run(self, picture: Any) -> List[Any]:
        """Посчитать кадр. Таблицы живут до следующего счёта: буферы у модели одни."""
        opened = self._opened()
        try:
            return opened.run(picture)
        except Exception as error:
            if _is_recoverable_stream_abort(error):
                _LOG.warning("%s: обрыв ускорителя (%r) - открою модель заново", self.hef_path, error)
                self._open, self._retry_at, self._pause_s = None, self._clock(), 0.0
            raise RuntimeError(f"{self.hef_path}: кадр не посчитан: {error!r}") from error

    def _opened(self) -> _Opened:
        if self._open is not None:
            return self._open
        if self._refused is not None:
            raise self._refused
        after_abort = self._retry_at is not None
        if after_abort and self._clock() < self._retry_at:
            raise RuntimeError(f"{self.hef_path}: после обрыва пробую не чаще, чем раз в {self._pause_s:.1f} с")
        try:
            self._open = _Opened(self.hef_path)
        except Exception as error:
            if not after_abort:
                self._refused = error
                raise
            self._pause_s = _next_reinit_backoff_sec(self._pause_s)
            self._retry_at = self._clock() + self._pause_s
            raise
        if after_abort:
            _LOG.warning("%s: модель открыта заново", self.hef_path)
        self._retry_at, self._pause_s = None, 0.0
        return self._open


class _Opened:
    """Открытая модель. Пока жив этот объект, живы устройство и буферы: HailoRT сам их не держит."""

    def __init__(self, hef_path: str) -> None:
        if not os.path.isfile(hef_path):
            raise FileNotFoundError(
                f"Нет модели {hef_path}: на плату её кладёт Ресурсный пак "
                "(docker/vision/scripts/resource_pack/manifest.yaml)"
            )
        import numpy as np  # noqa: PLC0415 - нужен только с ускорителем

        self.device = open_device()
        from hailo_platform import FormatType  # noqa: PLC0415 - библиотека есть только на плате

        self.model = self.device.vdevice.create_infer_model(hef_path)
        self.model.set_batch_size(1)
        self.model.input().set_format_type(FormatType.UINT8)
        for name in self.model.output_names:
            # Без явного float32 HailoRT ждёт буфер вчетверо меньше и отказывает (на роботе, 15.09.2026).
            self.model.output(name).set_format_type(FormatType.FLOAT32)
        self.configured = self.model.configure()
        inputs: Dict[str, Any] = {
            name: np.empty(self.model.input(name).shape, dtype=np.uint8) for name in self.model.input_names
        }
        outputs: Dict[str, Any] = {
            name: np.empty(self.model.output(name).shape, dtype=np.float32) for name in self.model.output_names
        }
        self.bindings = self.configured.create_bindings(input_buffers=inputs, output_buffers=outputs)
        if self.device.must_activate:
            self.configured.activate()

    def run(self, picture: Any) -> List[Any]:
        self.bindings.input(self.model.input_names[0]).set_buffer(picture)
        self.configured.run([self.bindings], timeout=RUN_TIMEOUT_MS)
        return [self.bindings.output(name).get_buffer() for name in self.model.output_names]
