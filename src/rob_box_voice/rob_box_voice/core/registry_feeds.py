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

* :data:`TRIP_LEFT_TOPIC` - издатель ``mcp_server`` (``rob_box_mcp_tools.trip_left_topic``): «поехал», потом раз в
  секунду остаток, пока робот едет; прошлое сообщение подписчику не нужно - QoS обычная. Разбор -
  ``rob_box_dialog_host.trip_left``.

И где робот стоит (ADR-0165 §9.7) - «съезди в холл и вернись сюда» ведёт обратно по этому месту:

* :data:`POSE_TOPIC` - издатель ``rtabmap``, ``geometry_msgs/PoseWithCovarianceStamped`` в кадре ``map``, около раза в
  секунду. Свежесть и «ещё не локализован» - ``rob_box_dialog_host.robot_pose``.

И дела на потом (ADR-0182), чей срок подошёл, - «через пять минут поезжай в столовую», «Напоминаю: …»:

* :data:`LATER_TOPIC` - издатель ``mcp_server`` (тул ``later``), по событию. Ход начинает ``rob_box_dialog_host.later_turns``;
* :data:`LATER_PLAN_TOPIC` - он же, весь список при каждом изменении, ``TRANSIENT_LOCAL``: на «больше не надо» и «сколько
  осталось?» ход знает, что запланировано (``rob_box_dialog_host.later_registry``).

Обратно, от диалога тулу ``later``, идёт ``/dialog/met`` - кого робот видит и слышит, пока ждёт встречи: «когда придёт Маша, передай
ей…» (``core.meet_feed``, ``rob_box_dialog_host.meet_watch``).
"""

from __future__ import annotations

from typing import Any, Callable

from rob_box_dialog_host.robot_pose import yaw

WAYPOINTS_TOPIC = "/navigation/waypoints"
PEOPLE_TOPIC = "/perception/people/names"
MAP_ITEMS_TOPIC = "/map_layer/items"
TRIP_LEFT_TOPIC = "/navigation/trip_left"
POSE_TOPIC = "/rtabmap/localization_pose"
LATER_TOPIC = "/dialog/later"
LATER_PLAN_TOPIC = "/dialog/later/list"


def latched_qos() -> Any:
    """Профиль издателей тем: подписчик, пришедший позже (перезапуск голоса), получает список сразу."""
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: PLC0415 - модуль без ROS в тестах

    return QoSProfile(reliability=ReliabilityPolicy.RELIABLE, depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def feeder(registry: Any) -> Callable[[Any], None]:
    """Колбэк подписки: текст сообщения (``std_msgs/String.data``) - в реестр хода."""
    return lambda message: registry.feed(getattr(message, "data", None))


def pose_feeder(pose: Any) -> Callable[[Any], None]:
    """Колбэк подписки на :data:`POSE_TOPIC`: место, курс и дисперсия ``x`` - в ``RobotPose``."""

    def feed(message: Any) -> None:
        spot, turned = message.pose.pose.position, message.pose.pose.orientation
        pose.feed(spot.x, spot.y, yaw(turned.x, turned.y, turned.z, turned.w), message.pose.covariance[0])

    return feed


__all__ = [
    "LATER_PLAN_TOPIC",
    "LATER_TOPIC",
    "MAP_ITEMS_TOPIC",
    "PEOPLE_TOPIC",
    "POSE_TOPIC",
    "TRIP_LEFT_TOPIC",
    "WAYPOINTS_TOPIC",
    "feeder",
    "latched_qos",
    "pose_feeder",
]
