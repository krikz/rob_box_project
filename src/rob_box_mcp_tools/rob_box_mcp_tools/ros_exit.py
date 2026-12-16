"""Штатная остановка узла ROS: закрыть контекст rclpy, если его ещё не закрыл обработчик SIGINT.

#5988 поставил в ``main`` узлов voice-assistant ``rclpy.try_shutdown()`` вместо ``rclpy.shutdown()``. Журнал робота
16.12.2026 18:56:35Z (переключение стенда HIL, SIGINT от launch): все девять узлов всё равно упали с ``RCLError: failed
to shutdown: rcl_shutdown already called on the given context`` и «process has died … exit code 1» - уже из
``Context.try_shutdown``. Обработчик SIGINT rclpy закрывает контекст в своём потоке, а rmw_zenoh закрывает сессию не
мгновенно: на проверке ``ok()`` контекст ещё жив, к ``shutdown()`` - уже закрыт. Эту гонку ``try_shutdown`` не
закрывает. Отказ ровно с этой причиной - штатная остановка (контекст закрыт, чего и хотели); любая другая ошибка летит
дальше.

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
