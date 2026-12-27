"""Реестры для хода Личности (rob_box_project#6159): точки карты, имена знакомых лиц и клички предметов карты - темами
в порты ``V2Ports``.

Ход сверяет до вопроса «Поехать: …?» и до выезда (ядро 0.7.138 и 0.7.140): поездку к точке, которой нет на карте
(``command._check_waypoints``; стенд HIL 18.12.2026 00:22Z - «кабинет начальника»), и поиск человека по имени, которого
нет у знакомых (``command._check_people``; 01:40Z - ``find_person(начальник)``). Темы:

* :data:`WAYPOINTS_TOPIC` - издатель ``mcp_server`` (``rob_box_mcp_tools.waypoints_topic``, #5694);
* :data:`PEOPLE_TOPIC` - издатель ``vision_face_node`` (``rob_box_perception.people_names_topic``, #6188).

Третья - клички предметов карты (#4369): по ним ход открывает тулы предметов на «поезжай к Барсику», где слова «диван»
нет (ядро 0.7.244, ``tools_view.map_item_tools``):

* :data:`MAP_ITEMS_TOPIC` - издатель ``map_layer`` (``rob_box_perception.map_layer.runner``), на Main Pi.

Эти три - ``TRANSIENT_LOCAL``, depth 1: подписка той же QoS получает последнее сообщение сразу. Точки и имена приходят
при изменении и не реже раза в 5 с, предметы карты - только при изменении. Разбор и свежесть - в ядре
(``rob_box_dialog_host.waypoint_registry``, ``people_registry``: тема молчит дольше 15 с или пусто - ход не сверяет;
``map_item_registry`` - без срока). Подписки создаёт хост (``dialog_node``) с константами тем.

Так же приходит остаток пути идущей поездки (ADR-0165 §9.5) - «далеко ещё?», «Ещё метров 15 — и столовая.»:

* :data:`TRIP_LEFT_TOPIC` - издатель ``mcp_server`` (``rob_box_mcp_tools.trip_left_topic``), раз в секунду, пока робот
  едет; прошлое сообщение подписчику не нужно - QoS обычная. Разбор - ``rob_box_dialog_host.trip_left``.
"""

from __future__ import annotations

from typing import Any, Callable

WAYPOINTS_TOPIC = "/navigation/waypoints"
PEOPLE_TOPIC = "/perception/people/names"
MAP_ITEMS_TOPIC = "/map_layer/items"
TRIP_LEFT_TOPIC = "/navigation/trip_left"


def latched_qos() -> Any:
    """Профиль издателей тем: подписчик, пришедший позже (перезапуск голоса), получает список сразу."""
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: PLC0415 - модуль без ROS в тестах

    return QoSProfile(reliability=ReliabilityPolicy.RELIABLE, depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def feeder(registry: Any) -> Callable[[Any], None]:
    """Колбэк подписки: текст сообщения (``std_msgs/String.data``) - в реестр хода."""
    return lambda message: registry.feed(getattr(message, "data", None))


__all__ = ["MAP_ITEMS_TOPIC", "PEOPLE_TOPIC", "TRIP_LEFT_TOPIC", "WAYPOINTS_TOPIC", "feeder", "latched_qos"]
