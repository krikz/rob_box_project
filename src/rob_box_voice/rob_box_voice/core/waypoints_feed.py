"""Реестр точек карты для хода Личности (rob_box_project#6159): тема ``/navigation/waypoints`` → ``V2Ports.waypoints``.

Ход сверяет точки поездок по реестру (ядро 0.7.138, ``command._check_waypoints``): поездка к точке, которой нет на
карте, - нарушение до вопроса «Поехать: …?» и до выезда (стенд HIL 18.12.2026 00:22Z: «кабинет начальника», вереница
встала вторым шагом, поручение «доложи» пропало). Издатель - ``mcp_server`` (``rob_box_mcp_tools.waypoints_topic``,
#5694): ``TRANSIENT_LOCAL``, depth 1, при изменении и не реже раза в 5 с; подписка той же QoS получает последнее
сообщение сразу. Разбор и свежесть - в ядре (``rob_box_dialog_host.waypoint_registry``: тема молчит дольше 15 с или
карты нет - ход точки не сверяет). Подписку создаёт хост (``dialog_node``) с константой темы.
"""

from __future__ import annotations

from typing import Any, Callable

TOPIC = "/navigation/waypoints"


def latched_qos() -> Any:
    """Профиль издателя темы: подписчик, пришедший позже (перезапуск голоса), получает список сразу."""
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: PLC0415 - модуль без ROS в тестах

    return QoSProfile(reliability=ReliabilityPolicy.RELIABLE, depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def feeder(registry: Any) -> Callable[[Any], None]:
    """Колбэк подписки: текст сообщения (``std_msgs/String.data``) - в реестр точек хода."""
    return lambda message: registry.feed(getattr(message, "data", None))


__all__ = ["TOPIC", "feeder", "latched_qos"]
