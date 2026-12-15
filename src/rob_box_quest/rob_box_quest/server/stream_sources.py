"""Потоки каталога, у которых на этой консоли есть источник (issue #5752).

Каталог потоков (``rob_box_core.bridge_protocol.STREAMS``) общий для всех сборок и шире того, что узел консоли умеет
отдать: ``camera_front`` (такой камеры нет), ``lidar_3d`` и ``person_detections`` (Phase 2) никто не издаёт, а
``camera_oak_color`` читается в процессе узла через depthai — в образе ``quest`` его нет, поток камеры при старте
завершается. Раньше узел подтверждал подписку на любой поток каталога: клиент получал ``subscribe_ack`` и ждал кадров,
которых не будет, — «подписан» и «источника нет» были для него неразличимы (ADR-0018: неизвестно ≠ есть).

Здесь — правило «есть ли источник»:

* поток, который узел отдаёт из ROS (своя подписка или фабрика подписки по требованию), — есть;
* камера в процессе узла (``CAMERA_DIRECT``) — есть, пока её открытие не провалилось (до первой попытки — есть:
  отказ до попытки был бы догадкой);
* прочие потоки каталога — нет.

На подписку к потоку без источника узел отвечает ``subscribe_nack{reason:"no_source"}``, в ``stream_list`` у каждого
потока — ``has_source``. Узел ставит правило серверу после создания (``WSSServer.stream_sources``); без правила сервер
ведёт себя как раньше (всё «есть») — так живут тесты сервера.
"""

from __future__ import annotations

from typing import Any, Callable, Iterable, Optional

from rob_box_core.bridge_protocol import get_stream

NO_SOURCE = "no_source"

# Потоки, которые узел консоли отдаёт из ROS всегда, без фабрики по требованию (quest_node: подписки /scan и
# /rtabmap/map, сводка robot_status по таймеру, voice_state из событий голоса). Камеры и слои навигации — фабрики по
# требованию (``QuestNode._camera_factories``), их узел передаёт сам.
ROS_STREAMS_ALWAYS = ("lidar_2d", "map_2d", "robot_status", "voice_state")


class StreamSources:
    """Есть ли у потока источник на этой консоли."""

    def __init__(
        self,
        served: Iterable[str],
        direct: Iterable[str] = (),
        direct_failed: Callable[[str], bool] = lambda _name: False,
    ) -> None:
        self._served = frozenset(served)
        self._direct = frozenset(direct)
        self._direct_failed = direct_failed

    def has_source(self, ui_name: str) -> bool:
        if ui_name in self._served:
            return True
        return ui_name in self._direct and not self._direct_failed(ui_name)


def no_source_nack(server: Any, session: Any, payload: Any) -> Optional[dict[str, Any]]:
    """Отказ SUBSCRIBE, если у потока нет источника; иначе None — подписку разбирает сервер как раньше.

    Неаутентифицированный сеанс, битый или незнакомый ``topic`` — тоже None: на них сервер отвечает своей ошибкой.
    """
    sources = getattr(server, "stream_sources", None)
    if sources is None or getattr(getattr(session, "state", None), "value", None) != "authenticated":
        return None
    topic = payload.get("topic") if isinstance(payload, dict) else None
    if not isinstance(topic, str) or get_stream(topic) is None or sources.has_source(topic):
        return None
    return {"type": "subscribe_nack", "topic": topic, "reason": NO_SOURCE}


def with_sources(server: Any, items: Iterable[dict[str, Any]]) -> list[dict[str, Any]]:
    """Строки ``stream_list`` с признаком ``has_source`` (без правила — как раньше, без признака)."""
    sources = getattr(server, "stream_sources", None)
    if sources is None:
        return list(items)
    return [dict(item, has_source=sources.has_source(str(item.get("topic", "")))) for item in items]
