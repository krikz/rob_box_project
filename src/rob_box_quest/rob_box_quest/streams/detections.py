"""Рамки детекций на главном экране мостика (#6037): ``VisionEvent`` → поток ``person_detections`` (0x1301).

Источник — ``/vision/hailo/events``: одно сообщение — одна детекция, рамка уже нормирована к кадру [0, 1] (центр и
размер). Камера та же, что на главном экране (``camera_rear`` = ``/camera/camera/color/image_raw``), поэтому рамки
ложатся на видео без пересчёта.

Детекторов два: ``vision_face`` — лица и портреты, ``vision_hailo`` — люди и предметы. Кадры у них свои, поэтому
лица и остальное собираются порознь, а шлему уходят вместе (#6955). Кадр детектора — события с одним ``stamp``. Он собран, когда пришло
событие со следующим ``stamp`` или после :data:`FRAME_LINGER_S` тишины. Шлему — не чаще :data:`MIN_PERIOD_S` (5 Гц):
собранное раньше срока ждёт следующей отправки, а не теряется.

Детектор никого не нашёл (``/vision/frame_clear``) — сразу гаснут рамки тех, кого нет: их называет поле ``absent``.
«Нет лиц» не гасит человека, который стоит спиной. Замолчал детектор — его рамки гаснут через :data:`SILENCE_S`.
События ``stub`` (заглушка без кадра) и без рамки (``scene``) не рисуются.

Формат — контракт ``person_detections`` (meta-quest-api.md §4), MessagePack
``{ts_ms, detections: [{id, cls, x, y, z, w, h, conf}]}``: ``x, y`` — центр, ``w, h`` — размер (доли кадра), ``z`` —
расстояние, м (−1 — неизвестно), ``cls`` — класс детектора (COCO, англ.; ``face`` — лицо, с ``name``, если узнано),
``id`` — номер детекции в кадре. У узнанного лица ещё ``pid`` — id человека в базе лиц (``embedding_id``): по нему
шлем показывает карточку «кто перед роботом» (#5767) — снимок и сводку берёт у владельца лиц своими командами.
Подписка ROS — по требованию: пока шлем смотрит поток (``ros_demand.py``).

Отдельный модуль, а не методы ``QuestNode``: класс-бюджет ADR-0145.
"""

from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Optional

from ..protocol.topics import encode_person_detections

#: Кадры шлему не чаще, с (5 Гц): рамки не видео, глазу хватает, Wi-Fi и шлем не грузим.
MIN_PERIOD_S = 0.2
#: Кадр детектора без продолжения собран через столько, с после его последнего события.
FRAME_LINGER_S = 0.15
#: Столько детектор молчит — его рамки гаснут, с.
SILENCE_S = 1.0
#: Детекций в кадре не больше: рамки читаются, сообщение маленькое.
MAX_DETECTIONS = 24
#: id человека в кадре не длиннее (``embedding_id`` хранилища лиц — hex; длиннее — мусор, кадр не раздуваем).
PERSON_ID_MAX = 64
#: Класс рамки лица: и ``event_type`` события, и ``cls`` в кадре, и ``absent`` пустого кадра.
FACE = "face"
#: Лицо, которое не шелохнётся, — картинка (``rob_box_perception.portrait_watch``): детектор и кадр те же, что у лиц.
PORTRAIT = "portrait"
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
    cls = FACE if event_type == FACE else str(getattr(msg, "class_name", "") or event_type or "?")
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
    person_id = str(getattr(msg, "embedding_id", "") or "") if cls == FACE else ""
    if person_id:
        detection["pid"] = person_id[:PERSON_ID_MAX]
    return detection


def _stamp_key(msg: Any) -> tuple[int, int]:
    stamp = getattr(msg, "stamp", None)
    return int(getattr(stamp, "sec", 0) or 0), int(getattr(stamp, "nanosec", 0) or 0)


def _clear_of(msg: Any) -> Optional[tuple[str, tuple[int, int]]]:
    """``/vision/frame_clear`` → (кого нет в кадре, ``stamp`` кадра); не сказано или не разобрать — ``None``."""
    try:
        fact = json.loads(msg.data)
        return str(fact["absent"]), (int(fact["stamp"]["sec"]), int(fact["stamp"]["nanosec"]))
    except (AttributeError, KeyError, TypeError, ValueError):
        return None


@dataclass
class _Part:
    """Рамки одного детектора: кадр, который собирается, и последний собранный."""

    #: Кадр, который собирается, и его рамки.
    stamp: Optional[tuple[int, int]] = None
    boxes: list[dict] = field(default_factory=list)
    #: Кадр ещё не собран.
    open: bool = False
    #: Рамки последнего собранного кадра: их видит шлем.
    shown: list[dict] = field(default_factory=list)
    #: Когда детектор говорил последний раз.
    touched_at: float = -math.inf

    def begin(self, stamp: tuple[int, int]) -> None:
        self.stamp, self.boxes, self.open = stamp, [], True

    def finish(self) -> None:
        self.shown, self.open = list(self.boxes), False

    def drop(self) -> None:
        self.stamp, self.boxes, self.open, self.shown = None, [], False, []


class DetectionFrames:
    """События детекторов → кадры рамок для шлема: сборка по ``stamp``, 5 Гц, рамки замолчавшего детектора гаснут."""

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
        self._faces = _Part()
        self._others = _Part()
        self._last_sent_at = -math.inf
        self._due = False
        self._on_screen = False

    def on_event(self, msg: Any) -> None:
        """Колбэк ROS ``/vision/hailo/events``."""
        now = self._clock()
        part = self._part_of(str(getattr(msg, "event_type", "") or ""))
        self._open(part, _stamp_key(msg), now)
        # Событие собранного кадра опоздало: дописать и показать кадр ещё раз.
        part.open = True
        detection = detection_of(msg, len(part.boxes))
        if detection is not None and len(part.boxes) < MAX_DETECTIONS:
            part.boxes.append(detection)
        self._send_if_due(now)

    def on_clear(self, msg: Any = None) -> None:
        """Колбэк ``/vision/frame_clear``: рамки тех, кого детектор не нашёл, гаснут сразу."""
        now = self._clock()
        fact = _clear_of(msg)
        if fact is None:  # Vision до #6955 не говорит, чей кадр пуст: гаснет всё
            self._faces.drop()
            self._others.drop()
            self._send(now)
            return
        absent, stamp = fact
        part = self._part_of(absent)
        if part.stamp is not None and stamp < part.stamp:
            return  # опоздало: рамки уже от следующего кадра
        self._open(part, stamp, now)
        left = [box for box in part.shown if box["cls"] != absent]
        if len(left) < len(part.shown):
            part.shown = left
            self._send(now)

    def tick(self) -> None:
        """Таймер узла: кадр без продолжения собран; рамки замолчавшего детектора гаснут."""
        now = self._clock()
        for part in (self._faces, self._others):
            quiet = now - part.touched_at
            if quiet >= SILENCE_S:
                self._due = self._due or bool(part.shown)
                part.drop()
            elif quiet >= FRAME_LINGER_S:
                self._finish(part)
        self._send_if_due(now)

    def _part_of(self, kind: str) -> _Part:
        return self._faces if kind in (FACE, PORTRAIT) else self._others

    def _open(self, part: _Part, stamp: tuple[int, int], now: float) -> None:
        """Детектор сказал что-то о кадре ``stamp``: новый кадр закрывает прежний."""
        part.touched_at = now
        if stamp != part.stamp:
            self._finish(part)
            part.begin(stamp)

    def _finish(self, part: _Part) -> None:
        if part.open:
            part.finish()
            self._due = True

    def _send_if_due(self, now: float) -> None:
        if self._due and now - self._last_sent_at >= MIN_PERIOD_S:
            self._send(now)

    def _send(self, now: float) -> None:
        self._due = False
        boxes = (self._faces.shown + self._others.shown)[:MAX_DETECTIONS]
        if not boxes and not self._on_screen:
            return
        detections = [{**box, "id": index} for index, box in enumerate(boxes)]
        self._publish(encode_person_detections(ts_ms=self._wall_ms(), detections=detections))
        self._last_sent_at = now
        self._on_screen = bool(detections)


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
    """Подписка на «в кадре никого» детекторов (``std_msgs/String``, JSON с полями ``absent`` и ``stamp``)."""
    from std_msgs.msg import String  # noqa: PLC0415

    return node.create_subscription(String, "/vision/frame_clear", callback, VISION_EVENTS_DEPTH)


def subscribe_vision_events(node: Any, callback: Callable[[Any], None]) -> Any:
    """Подписка ROS на детекции (по требованию, ``ros_demand.py``); тип грузится здесь, чтобы узел жил без пакета."""
    from rob_box_perception_msgs.msg import VisionEvent  # noqa: PLC0415

    # Имя темы и профиль — в вызове: тест белого списка шлюза (tests/unit/docker/test_site_gateway.py) ищет их так.
    return node.create_subscription(VisionEvent, "/vision/hailo/events", callback, VISION_EVENTS_DEPTH)
