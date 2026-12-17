"""Штатная остановка узла ROS на Sound Pi без трассы: закрыть контекст rclpy, если его ещё не закрыл обработчик SIGINT.

Журнал робота на каждой выкатке (16.12.2026 22:18Z, 17.12 00:35:05Z): ``supervisor_node`` (avatar-supervisor),
``arbiter_node`` (avatar-arbiter) и ``telegram_node`` (telegram-bot) падали на ``rclpy.shutdown()`` /
``try_shutdown()`` в ``main`` с ``RCLError: failed to shutdown: rcl_shutdown already called`` - «Process exited with
failure 1». Обработчик SIGINT rclpy закрывает контекст в своём потоке, rmw_zenoh закрывает сессию не мгновенно: на
``ok()`` контекст ещё жив, к ``shutdown()`` - уже закрыт. Та же гонка у узлов голоса (#6050,
``rob_box_mcp_tools.ros_exit``); в образах supervisor и telegram-bot пакета инструментов нет, а этот пакет есть в
обоих. Отказ ровно с этой причиной - штатная остановка; любая другая ошибка летит дальше.

Модуль без ROS: ``rclpy`` узел передаёт сам (тесты - заглушку).
"""

from __future__ import annotations

from typing import Any

#: Причина отказа rcl, когда контекст уже закрыт (``RCL_RET_ALREADY_SHUTDOWN``, ``rcl/src/rcl/init.c``).
ALREADY_SHUT_DOWN = "rcl_shutdown already called"


def shutdown_rclpy(rclpy: Any) -> None:
    """Закрыть контекст rclpy по умолчанию, если он ещё открыт; закрыл обработчик сигнала раньше - тихо."""
    try:
        rclpy.try_shutdown()
    except Exception as exc:  # noqa: BLE001 - тип RCLError лежит в приватном rclpy._rclpy_pybind11
        if ALREADY_SHUT_DOWN not in str(exc):
            raise
