"""Размер кадра видеопотока per session × topic (issue #5788).

Кадр камеры 1280×720 в шлеме — это заливка текстуры 3,7 МБ на каждый кадр
потока. Замер 14.12.2026 (Quest 2, 90 Гц): с такой камерой шлем пропускает
такт в 2,8 % кадров, с камерой 640×360 и вовсе без камеры — в 0,6 %. При
этом экран-стена мостика с места оператора занимает в буфере глаза около
800 точек по ширине: лишние точки шлем показать не может.

Поэтому SUBSCRIBE несёт необязательный ``max_width`` — «кадр не шире N
точек на этот поток». Сервер уменьшает кадр у себя, до ``ws.send_bytes``:
декод JPEG → уменьшение с усреднением → JPEG. Кадр не шире запрошенного
уходит как есть, байт в байт. Клиент выбирает ``max_width`` по тому,
сколько точек панель занимает в кадре.

Чистая логика и перекодирование, без aiohttp/ROS. ``broadcast_frame``
зовётся из ROS-потоков, SUBSCRIBE приходит в aiohttp-loop — поэтому
состояние под ``Lock``.
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable, Optional

from ..streams.frame_stamp import restamp

# Уже 160 точек кадр камеры не читается, шире 4096 потоков мостика нет:
# значение вне границ — опечатка клиента, трактуем как «поля нет».
MIN_MAX_WIDTH = 160
MAX_MAX_WIDTH = 4096

# Качество JPEG после уменьшения. Исходный кадр робота — JPEG 70–80
# (image_transport); второе сжатие с тем же качеством мельче артефактов
# первого не делает, а ниже 75 на тексте и краях уже видно.
DEFAULT_RESIZE_JPEG_QUALITY = 80

# Раз в столько секунд в журнал уходит строка «во что и за сколько
# уменьшаются кадры» — по ней видно, что уменьшение работает и сколько стоит.
RESIZE_JOURNAL_PERIOD_S = 60.0

_JPEG_SOI = b"\xff\xd8"
# Маркеры начала кадра (SOF0…SOF15), кроме DHT (C4), JPG (C8) и DAC (CC).
_SOF_MARKERS = frozenset(range(0xC0, 0xD0)) - {0xC4, 0xC8, 0xCC}


def is_image_stream(topic: str) -> bool:
    """Поток несёт JPEG-кадры камеры (``camera_*``) — только у них есть ширина."""
    return topic.startswith("camera_")


def parse_max_width(raw: Any) -> Optional[int]:
    """Нормализовать ``max_width`` из SUBSCRIBE-payload.

    Returns: ширина в точках или ``None`` = кадр как есть. ``None`` дают:
    отсутствие поля, bool, не-число, NaN/inf, значение вне
    ``MIN_MAX_WIDTH…MAX_MAX_WIDTH``.
    """
    if isinstance(raw, bool) or not isinstance(raw, (int, float)):
        return None
    value = float(raw)
    if not math.isfinite(value):
        return None
    width = int(value)
    if width < MIN_MAX_WIDTH or width > MAX_MAX_WIDTH:
        return None
    return width


def jpeg_size(data: bytes) -> Optional[tuple[int, int]]:
    """Ширина и высота JPEG из заголовка, без декодирования.

    Returns: ``(width, height)`` или ``None`` — это не JPEG либо заголовок
    оборван. Идём по сегментам до первого SOF; сами данные не трогаем.
    """
    if len(data) < 4 or data[:2] != _JPEG_SOI:
        return None
    position = 2
    size = len(data)
    while position + 4 <= size:
        if data[position] != 0xFF:
            return None
        marker = data[position + 1]
        # Заполнитель FF FF и маркеры без длины (RSTn, SOI, TEM).
        if marker == 0xFF:
            position += 1
            continue
        if marker == 0x01 or 0xD0 <= marker <= 0xD8:
            position += 2
            continue
        segment_length = (data[position + 2] << 8) | data[position + 3]
        if segment_length < 2:
            return None
        if marker in _SOF_MARKERS:
            if position + 9 > size:
                return None
            height = (data[position + 5] << 8) | data[position + 6]
            width = (data[position + 7] << 8) | data[position + 8]
            if width <= 0 or height <= 0:
                return None
            return width, height
        # SOS: дальше сжатые данные, SOF до них не встретился.
        if marker == 0xDA:
            return None
        position += 2 + segment_length
    return None


def fitted_size(width: int, height: int, max_width: int) -> Optional[tuple[int, int]]:
    """Размер кадра, вписанного в ``max_width`` с сохранением пропорций.

    Returns: ``(width, height)`` — чётные числа, или ``None`` — кадр и так
    не шире: уменьшать нечего (и увеличивать не будем).
    """
    if width <= 0 or height <= 0 or width <= max_width:
        return None
    target_width = max(2, max_width - (max_width % 2))
    target_height = max(2, int(round(height * target_width / width)))
    target_height -= target_height % 2
    return target_width, max(2, target_height)


class StreamSizeLimits:
    """Запрошенные размеры одной сессии: topic → ``max_width``."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._widths: dict[str, int] = {}

    def set_limit(self, topic: str, max_width: Optional[int]) -> None:
        """Задать/снять размер. ``None`` — кадр как есть."""
        with self._lock:
            if max_width is None:
                self._widths.pop(topic, None)
            else:
                self._widths[topic] = max_width

    def remove(self, topic: str) -> None:
        """UNSUBSCRIBE: забыть topic."""
        self.set_limit(topic, None)

    def limit(self, topic: str) -> Optional[int]:
        with self._lock:
            return self._widths.get(topic)


@dataclass(frozen=True)
class ResizeOutcome:
    """Что сделано с кадром.

    * ``payload`` — что слать: уменьшенный JPEG либо исходные байты.
    * ``source`` / ``target`` — размеры до и после; ``target is None`` —
      кадр ушёл как есть.
    * ``elapsed_ms`` — время перекодирования (0 — не перекодировали).
    * ``failed`` — уменьшить надо было, но не вышло: ушёл исходный кадр.
    """

    payload: bytes
    source: Optional[tuple[int, int]] = None
    target: Optional[tuple[int, int]] = None
    elapsed_ms: float = 0.0
    failed: bool = False


def _reduced_decode_factor(source_width: int, target_width: int) -> int:
    """Во сколько раз (1, 2, 4, 8) кадр можно уменьшить ещё при декодировании.

    libjpeg отдаёт кадр в 1/2, 1/4 и 1/8 размера прямо из коэффициентов —
    втрое дешевле полного декода. Берём наибольший шаг, после которого кадр
    всё ещё не уже нужного: до точного размера доводит ``INTER_AREA``.
    """
    for factor in (8, 4, 2):
        if -(-source_width // factor) >= target_width:
            return factor
    return 1


class JpegResizer:
    """Уменьшение JPEG-кадра до ширины. Без cv2/numpy кадр уходит как есть."""

    def __init__(
        self,
        quality: int = DEFAULT_RESIZE_JPEG_QUALITY,
        clock: Callable[[], float] = time.perf_counter,
    ) -> None:
        self._quality = int(min(100, max(1, quality)))
        self._clock = clock
        self._available: Optional[bool] = None

    def available(self) -> bool:
        """cv2 и numpy на месте (проверка один раз)."""
        if self._available is None:
            try:
                import cv2  # noqa: F401
                import numpy  # noqa: F401

                self._available = True
            except ImportError:
                self._available = False
        return self._available

    def resize(self, payload: bytes, max_width: int) -> ResizeOutcome:
        """Вписать кадр в ``max_width``. Не JPEG, не шире или сбой — исходные байты."""
        source = jpeg_size(payload)
        if source is None:
            return ResizeOutcome(payload=payload)
        target = fitted_size(source[0], source[1], max_width)
        if target is None:
            return ResizeOutcome(payload=payload, source=source)
        if not self.available():
            return ResizeOutcome(payload=payload, source=source, failed=True)
        started = self._clock()
        try:
            resized = self._transcode(payload, source, target)
        except Exception:  # noqa: BLE001 — битый кадр не должен ронять поток
            resized = None
        elapsed_ms = (self._clock() - started) * 1000.0
        if resized is None:
            return ResizeOutcome(payload=payload, source=source, elapsed_ms=elapsed_ms, failed=True)
        # Время съёмки (#5785) — комментарий исходного JPEG; перекодирование его теряет.
        return ResizeOutcome(payload=restamp(payload, resized), source=source, target=target, elapsed_ms=elapsed_ms)

    def _transcode(
        self,
        payload: bytes,
        source: tuple[int, int],
        target: tuple[int, int],
    ) -> Optional[bytes]:
        import cv2  # type: ignore[import-not-found]
        import numpy as np  # type: ignore[import-not-found]

        factor = _reduced_decode_factor(source[0], target[0])
        flag = {
            1: cv2.IMREAD_COLOR,
            2: cv2.IMREAD_REDUCED_COLOR_2,
            4: cv2.IMREAD_REDUCED_COLOR_4,
            8: cv2.IMREAD_REDUCED_COLOR_8,
        }[factor]
        image = cv2.imdecode(np.frombuffer(payload, dtype=np.uint8), flag)
        if image is None:
            return None
        if (image.shape[1], image.shape[0]) != target:
            image = cv2.resize(image, target, interpolation=cv2.INTER_AREA)
        ok, encoded = cv2.imencode(".jpg", image, [int(cv2.IMWRITE_JPEG_QUALITY), self._quality])
        if not ok:
            return None
        return bytes(encoded)


@dataclass
class _JournalEntry:
    frames: int = 0
    total_ms: float = 0.0
    worst_ms: float = 0.0
    bytes_in: int = 0
    bytes_out: int = 0


# Ключ сводки: поток и размеры до и после — два сеанса могут просить разное.
_JournalKey = tuple[str, tuple[int, int], tuple[int, int]]


class ResizeJournal:
    """Сводка уменьшений для журнала узла: строка на поток и размер раз в минуту."""

    def __init__(self, period_s: float = RESIZE_JOURNAL_PERIOD_S) -> None:
        self._lock = threading.Lock()
        self._period_s = period_s
        self._entries: dict[_JournalKey, _JournalEntry] = {}
        self._failed: dict[str, int] = {}
        self._window_started: Optional[float] = None

    def note(self, topic: str, outcome: ResizeOutcome, bytes_in: int, now: float) -> list[str]:
        """Учесть кадр. Returns: строки для журнала, когда окно закрылось (иначе пусто)."""
        with self._lock:
            if self._window_started is None:
                self._window_started = now
            if outcome.failed:
                self._failed[topic] = self._failed.get(topic, 0) + 1
            elif outcome.target is not None and outcome.source is not None:
                entry = self._entries.setdefault((topic, outcome.source, outcome.target), _JournalEntry())
                entry.frames += 1
                entry.total_ms += outcome.elapsed_ms
                entry.worst_ms = max(entry.worst_ms, outcome.elapsed_ms)
                entry.bytes_in += bytes_in
                entry.bytes_out += len(outcome.payload)
            if now - self._window_started < self._period_s:
                return []
            lines = self._lines(now - self._window_started)
            self._entries = {}
            self._failed = {}
            self._window_started = now
            return lines

    def _lines(self, window_s: float) -> list[str]:
        lines: list[str] = []
        for key in sorted(self._entries):
            topic, source, target = key
            entry = self._entries[key]
            lines.append(
                "quest: stream_resize topic=%s %dx%d->%dx%d frames=%d window=%.0fs "
                "ms=%.1f/%.1f kb=%.0f->%.0f"
                % (
                    topic,
                    source[0],
                    source[1],
                    target[0],
                    target[1],
                    entry.frames,
                    window_s,
                    entry.total_ms / entry.frames,
                    entry.worst_ms,
                    entry.bytes_in / entry.frames / 1000.0,
                    entry.bytes_out / entry.frames / 1000.0,
                )
            )
        for topic in sorted(self._failed):
            lines.append(
                "quest: stream_resize topic=%s failed=%d window=%.0fs — кадры ушли как есть"
                % (topic, self._failed[topic], window_s)
            )
        return lines


class StreamSizer:
    """Размеры кадров всех сессий сервера: кто какую ширину просил и уменьшение под неё.

    Сервер зовёт: ``open_session`` / ``close_session`` на вход и выход сессии,
    ``subscribe`` / ``unsubscribe`` на SUBSCRIBE / UNSUBSCRIBE и ``frame`` на
    каждый кадр потока — из него сессия берёт свой вариант кадра.
    """

    def __init__(
        self,
        quality: int = DEFAULT_RESIZE_JPEG_QUALITY,
        emit: Callable[[str], None] = lambda line: None,
    ) -> None:
        self._sessions: dict[str, StreamSizeLimits] = {}
        self.resizer = JpegResizer(quality=quality)
        self.journal = ResizeJournal()
        self._emit = emit

    def open_session(self, session_id: str) -> None:
        self._sessions[session_id] = StreamSizeLimits()

    def close_session(self, session_id: str) -> None:
        self._sessions.pop(session_id, None)

    def session_count(self) -> int:
        return len(self._sessions)

    def limit(self, session_id: str, topic: str) -> Optional[int]:
        """Действующая ширина сессии на потоке; ``None`` — кадр как есть."""
        limits = self._sessions.get(session_id)
        return None if limits is None else limits.limit(topic)

    def subscribe(self, session_id: str, topic: str, raw_max_width: Any) -> dict[str, int]:
        """SUBSCRIBE: запомнить ширину (повторный SUBSCRIBE без поля её снимает).

        Ширина действует только на потоках камер и только когда сервер умеет
        уменьшать (cv2); иначе кадры идут как есть, и клиент видит это по ack.

        Returns: поля для ``subscribe_ack`` — ``{"max_width": N}`` либо пусто.
        """
        max_width = parse_max_width(raw_max_width)
        if max_width is not None and not (is_image_stream(topic) and self.resizer.available()):
            max_width = None
        limits = self._sessions.get(session_id)
        if limits is None:
            # Сессии нет — запомнить некуда, значит и обещать в ack нечего.
            return {}
        limits.set_limit(topic, max_width)
        return {} if max_width is None else {"max_width": max_width}

    def unsubscribe(self, session_id: str, topic: str) -> None:
        limits = self._sessions.get(session_id)
        if limits is not None:
            limits.remove(topic)

    def frame(self, topic: str, payload: bytes) -> "SizedFrame":
        """Кадр потока для рассылки: каждая сессия возьмёт из него свой размер."""
        return SizedFrame(self, topic, payload)

    def note(self, topic: str, outcome: ResizeOutcome, bytes_in: int) -> None:
        for line in self.journal.note(topic, outcome, bytes_in, time.monotonic()):
            self._emit(line)


class SizedFrame:
    """Один кадр потока на время рассылки: уменьшенные варианты по ширине.

    Одинаковая ширина у нескольких сессий — одно перекодирование; сессия без
    ``max_width`` получает исходные байты. Не уменьшается (не JPEG, не шире,
    нет cv2, сбой) — тоже исходные байты.
    """

    def __init__(self, sizer: StreamSizer, topic: str, payload: bytes) -> None:
        self._sizer = sizer
        self._topic = topic
        self._payload = payload
        self._resized: dict[int, bytes] = {}

    def for_session(self, session_id: str) -> bytes:
        max_width = self._sizer.limit(session_id, self._topic)
        if max_width is None:
            return self._payload
        cached = self._resized.get(max_width)
        if cached is not None:
            return cached
        outcome = self._sizer.resizer.resize(self._payload, max_width)
        self._resized[max_width] = outcome.payload
        self._sizer.note(self._topic, outcome, len(self._payload))
        return outcome.payload
