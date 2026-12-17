"""Рамки детекций на главном экране мостика (#6037): ``VisionEvent`` → поток ``person_detections`` (0x1301).

Источник — ``/vision/hailo/events`` (``vision_hailo_node``): одно сообщение — одна детекция, рамка уже нормирована к кадру
[0, 1] (центр и размер). Камера та же, что на главном экране (``camera_rear`` = ``/camera/camera/color/image_raw``),
поэтому рамки ложатся на видео без пересчёта.

Кадр детекций — события с одним ``stamp``: детектор публикует детекции кадра подряд. Кадр уходит шлему, когда пришло
событие со следующим ``stamp`` или по таймеру узла через :data:`FRAME_LINGER_S` после последнего события; не чаще
:data:`MIN_PERIOD_S` (5 Гц). Детектор сказал «в кадре никого» (``/vision/frame_clear``, реальный пустой кадр) — пустой
кадр уходит сразу, рамки гаснут; на случай тишины без этого сигнала — пустой кадр после :data:`SILENCE_S`. События
``stub`` (заглушка без кадра) и без рамки (``scene``) не рисуются.

Формат — контракт ``person_detections`` (meta-quest-api.md §4), MessagePack
``{ts_ms, detections: [{id, cls, x, y, z, w, h, conf}]}``: ``x, y`` — центр, ``w, h`` — размер (доли кадра), ``z`` —
расстояние, м (−1 — неизвестно), ``cls`` — класс детектора (COCO, англ.; ``face`` — лицо, с ``name``, если узнано),
``id`` — номер детекции в кадре. У узнанного лица ещё ``pid`` — id человека в базе лиц (``embedding_id``): по нему
шлем показывает карточку «кто перед роботом» (#5767) — снимок и сводку берёт у владельца лиц своими командами.
Подписка ROS — по требованию: пока шлем смотрит поток (``ros_demand.py``).

Отдельный модуль, а не методы ``QuestNode``: класс-бюджет ADR-0145.
"""

from __future__ import annotations

import math
import time
from typing import Any, Callable, Optional

from ..protocol.topics import encode_person_detections

#: Кадры шлему не чаще, с (5 Гц): рамки не видео, глазу хватает, Wi-Fi и шлем не грузим.
MIN_PERIOD_S = 0.2
#: Кадр без продолжения уходит через столько, с после его последнего события.
FRAME_LINGER_S = 0.15
#: Столько без событий — пустой кадр (рамки гаснут), с.
SILENCE_S = 1.0
#: Детекций в кадре не больше: рамки читаются, сообщение маленькое.
MAX_DETECTIONS = 24
#: id человека в кадре не длиннее (``embedding_id`` хранилища лиц — hex; длиннее — мусор, кадр не раздуваем).
PERSON_ID_MAX = 64
#: События без кадра за ними (ADR-0089 §2.2) и без рамки.
_SKIP_TYPES = frozenset({"stub", "scene"})


def _number(value: Any, default: float) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return default
    return number if math.isfinite(number) else default


def detection_of(msg: Any, index: int) -> Optional[dict]:
    """``VisionEvent`` → детекция кадра; без рамки, заглушка или мусор — ``None``."""
    if str(getattr(msg, "event_type", "") or "") in _SKIP_TYPES:
        return None
    w = _number(getattr(msg, "bbox_w", -1.0), -1.0)
    h = _number(getattr(msg, "bbox_h", -1.0), -1.0)
    if w <= 0.0 or h <= 0.0:
        return None
    x = min(1.0, max(0.0, _number(getattr(msg, "bbox_cx", 0.5), 0.5)))
    y = min(1.0, max(0.0, _number(getattr(msg, "bbox_cy", 0.5), 0.5)))
    distance = _number(getattr(msg, "distance_m", -1.0), -1.0)
    event_type = str(getattr(msg, "event_type", "") or "")
    cls = "face" if event_type == "face" else str(getattr(msg, "class_name", "") or event_type or "?")
    detection = {
        "id": index,
        "cls": cls,
        "x": round(x, 4),
        "y": round(y, 4),
        "z": round(distance, 2) if distance > 0 else -1.0,
        "w": round(min(1.0, w), 4),
        "h": round(min(1.0, h), 4),
        "conf": round(min(1.0, max(0.0, _number(getattr(msg, "confidence", 0.0), 0.0))), 3),
    }
    name = str(getattr(msg, "display_name", "") or "")
    if name:
        detection["name"] = name
    person_id = str(getattr(msg, "embedding_id", "") or "") if cls == "face" else ""
    if person_id:
        detection["pid"] = person_id[:PERSON_ID_MAX]
    return detection


def _stamp_key(msg: Any) -> tuple[int, int]:
    stamp = getattr(msg, "stamp", None)
    return int(getattr(stamp, "sec", 0) or 0), int(getattr(stamp, "nanosec", 0) or 0)


class DetectionFrames:
    """События детектора → кадры рамок для шлема: сборка по ``stamp``, 5 Гц, пустой кадр после тишины."""

    def __init__(
        self,
        publish: Callable[[bytes], None],
        *,
        clock: Callable[[], float] = time.monotonic,
        wall_ms: Callable[[], int] = lambda: int(time.time() * 1000),
    ) -> None:
        self._publish = publish
        self._clock = clock
        self._wall_ms = wall_ms
        self._stamp: Optional[tuple[int, int]] = None
        self._pending: list[dict] = []
        self._last_event_at: Optional[float] = None
        self._last_sent_at = -math.inf
        self._shown = False

    def on_event(self, msg: Any) -> None:
        """Колбэк ROS ``/vision/hailo/events``."""
        now = self._clock()
        stamp = _stamp_key(msg)
        if self._stamp is not None and stamp != self._stamp:
            self._flush(now)
        self._stamp = stamp
        self._last_event_at = now
        if len(self._pending) < MAX_DETECTIONS:
            detection = detection_of(msg, len(self._pending))
            if detection is not None:
                self._pending.append(detection)

    def on_clear(self, _msg: Any = None) -> None:
        """Колбэк ``/vision/frame_clear``: в реальном кадре никого — рамки гаснут сразу, а не через :data:`SILENCE_S`."""
        self._pending, self._stamp = [], None
        self._last_event_at = self._clock()
        if self._shown:
            self._send([])

    def tick(self) -> None:
        """Таймер узла: кадр без продолжения — шлему; долгая тишина — пустой кадр."""
        if self._last_event_at is None:
            return
        quiet = self._clock() - self._last_event_at
        if self._stamp is not None and quiet >= FRAME_LINGER_S:
            self._flush(self._clock())
        if quiet >= SILENCE_S and self._shown:
            self._send([])

    def _flush(self, now: float) -> None:
        detections, self._pending, self._stamp = self._pending, [], None
        if not detections and not self._shown:
            return
        if detections and now - self._last_sent_at < MIN_PERIOD_S:
            return
        self._send(detections)

    def _send(self, detections: list[dict]) -> None:
        self._publish(encode_person_detections(ts_ms=self._wall_ms(), detections=detections))
        self._last_sent_at = self._clock()
        self._shown = bool(detections)


#: Очередь подписки: как у издателя (``vision_hailo_node``, depth 10, reliable, volatile).
VISION_EVENTS_DEPTH = 10
#: Служебный ключ спроса: подписка на «пустой кадр» живёт, пока смотрят рамки (``detections_demand``).
FRAME_CLEAR_DEMAND = "person_detections:frame_clear"


def detections_demand(has_demand: Callable[[str], bool]) -> Callable[[str], bool]:
    """Спрос для ``DemandDrivenSubscriptions``: «пустой кадр» нужен, пока смотрят поток рамок."""

    def demand(ui_name: str) -> bool:
        return has_demand("person_detections" if ui_name == FRAME_CLEAR_DEMAND else ui_name)

    return demand


def subscribe_frame_clear(node: Any, callback: Callable[[Any], None]) -> Any:
    """Подписка на «в кадре никого» детектора (``std_msgs/String`` JSON; содержимое не нужно — важен сам факт)."""
    from std_msgs.msg import String  # noqa: PLC0415

    return node.create_subscription(String, "/vision/frame_clear", callback, VISION_EVENTS_DEPTH)


def subscribe_vision_events(node: Any, callback: Callable[[Any], None]) -> Any:
    """Подписка ROS на детекции (по требованию, ``ros_demand.py``); тип грузится здесь, чтобы узел жил без пакета."""
    from rob_box_perception_msgs.msg import VisionEvent  # noqa: PLC0415

    # Имя темы и профиль — в вызове: тест белого списка шлюза (tests/unit/docker/test_site_gateway.py) ищет их так.
    return node.create_subscription(VisionEvent, "/vision/hailo/events", callback, VISION_EVENTS_DEPTH)
