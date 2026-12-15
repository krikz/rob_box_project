"""Точки активной карты темой ``/navigation/waypoints`` - чтобы их было видно на карте мостика (#5694).

Слово владельца 13.12.2026 (TG 14:33Z): «было бы прикольно выводить на карте эти точки как-то визуально, чтобы можно
было говорить, куда ехать». Реестр точек держит этот узел (``WaypointAdapter``), тулы ``save_waypoint`` /
``delete_waypoint`` меняют его по слову человека; наружу список до сих пор отдавал только тул ``list_waypoints`` -
по вызову модели. Тема отдаёт его всем, кто рисует карту.

Контракт (согласован с мостиком, доска 13.12 14:59Z)::

    /navigation/waypoints   std_msgs/String (JSON), RELIABLE + TRANSIENT_LOCAL, depth 1
    {"version": 1, "map": "<имя активной карты реестра>", "frame_id": "map", "stamp": <unix, с>,
     "waypoints": [{"name": "столовая", "x": 5.96, "y": -2.38, "yaw": -1.5}]}

Сообщение уходит при изменении списка и не реже раза в :data:`PUBLISH_EVERY_S`: площадка за шлюзом истории тем не
получает (ADR-0178 §2.5), ей нужен повтор. Активной карты нет - ``"map": ""`` и пустой список, а не молчание: слой на
карте гаснет сам. Реестр читается раз в :data:`CHECK_EVERY_S` (один запрос sqlite на два десятка строк).
"""

from __future__ import annotations

import json
import time
from typing import Any, Callable, Dict, List, Optional

TOPIC = "/navigation/waypoints"
VERSION = 1
#: Кадр точек реестра: ``save_waypoint`` пишет позу в ``map`` (#4390), навигация едет в нём же.
FRAME = "map"
#: Не реже этого сообщение повторяется без изменений, с.
PUBLISH_EVERY_S = 5.0
#: Как часто сверяется реестр, с: изменение уходит не позже этого.
CHECK_EVERY_S = 1.0
#: Знаков после запятой у координат (мм) и угла.
DIGITS = 3


def snapshot(adapter: Any) -> Dict[str, Any]:
    """Имя активной карты и её точки - то, что меняется; без времени."""
    active = adapter.get_active_map()
    if not active:
        return {"map": "", "waypoints": []}
    points: List[Dict[str, Any]] = [
        {
            "name": str(point["name"]),
            "x": round(float(point["x"]), DIGITS),
            "y": round(float(point["y"]), DIGITS),
            "yaw": round(float(point["theta"]), DIGITS),
        }
        for point in adapter.list_waypoints()
    ]
    return {"map": str(active.get("name") or ""), "waypoints": points}


def payload(snap: Dict[str, Any], stamp: float) -> str:
    """JSON сообщения темы."""
    return json.dumps(
        {"version": VERSION, "map": snap["map"], "frame_id": FRAME, "stamp": round(float(stamp), 3),
         "waypoints": snap["waypoints"]},
        ensure_ascii=False,
    )


class WaypointsTopic:
    """Издатель списка точек: при изменении и раз в :data:`PUBLISH_EVERY_S`."""

    def __init__(self, publish: Callable[[str], None], adapter: Any, *, clock: Callable[[], float] = time.time,
                 log: Optional[Callable[[str], None]] = None) -> None:
        self._publish = publish
        self._adapter = adapter
        self._clock = clock
        self._log = log
        self._last: Optional[Dict[str, Any]] = None
        self._sent_at: Optional[float] = None
        self._failed = False

    def tick(self) -> bool:
        """Сверить реестр; сообщение ушло - ``True``. Сбой чтения реестра - строка в журнал один раз, без публикации."""
        now = self._clock()
        try:
            snap = snapshot(self._adapter)
        except Exception as exc:  # noqa: BLE001 - реестр занят или сломан: тема молчит, узел жив
            if not self._failed and self._log is not None:
                self._log(f"📍 [waypoints_topic] реестр точек не читается: {type(exc).__name__}: {exc}")
            self._failed = True
            return False
        self._failed = False
        due = self._sent_at is None or now - self._sent_at >= PUBLISH_EVERY_S
        if snap == self._last and not due:
            return False
        if snap != self._last and self._log is not None:
            self._log(f"📍 [waypoints_topic] карта '{snap['map'] or '-'}': точек {len(snap['waypoints'])}")
        self._publish(payload(snap, now))
        self._last, self._sent_at = snap, now
        return True


def attach(node: Any, adapter: Any) -> WaypointsTopic:
    """Завести издателя и таймер сверки на узле, что держит реестр. Первое сообщение уходит сразу."""
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy  # noqa: PLC0415
    from std_msgs.msg import String  # noqa: PLC0415

    qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST, depth=1)
    publisher = node.create_publisher(String, TOPIC, qos)

    def publish(text: str) -> None:
        message = String()
        message.data = text
        publisher.publish(message)

    topic = WaypointsTopic(publish, adapter, log=node.get_logger().info)
    topic.tick()
    node.create_timer(CHECK_EVERY_S, topic.tick)
    return topic
