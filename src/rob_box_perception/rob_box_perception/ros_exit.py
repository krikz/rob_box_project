"""Штатная остановка узла ROS на Main Pi без трассы: закрыть контекст rclpy, если его ещё не закрыл обработчик SIGINT.

Журнал робота на каждой выкатке и переключении стенда (16-17.12.2026): узлы ``rob_box_perception`` падали на ``rclpy.shutdown()``
в ``main`` с ``RCLError: failed to shutdown: rcl_shutdown already called`` - «process has died … exit code 1».
Обработчик SIGINT rclpy закрывает контекст в своём потоке, rmw_zenoh закрывает сессию не мгновенно: ``if rclpy.ok()``
и даже ``try_shutdown`` гонку не закрывают. Та же гонка у узлов голоса (#6050, ``rob_box_mcp_tools.ros_exit``) - в
образе perception пакета инструментов нет, поэтому копия. Отказ ровно с этой причиной - штатная остановка; любая другая
ошибка летит дальше. Последняя публикация на остановке (стоп колёс) - :func:`publish_on_exit`.

Модуль без ROS: ``rclpy`` узел передаёт сам (тесты - заглушку).
"""

from __future__ import annotations

from typing import Any, Callable

#: Причина отказа rcl, когда контекст уже закрыт (``RCL_RET_ALREADY_SHUTDOWN``, ``rcl/src/rcl/init.c``).
ALREADY_SHUT_DOWN = "rcl_shutdown already called"
#: Причина отказа публикации, когда контекст узла уже закрыт (``rcl/src/rcl/publisher.c``).
CONTEXT_INVALID = "context is invalid"


def shutdown_rclpy(rclpy: Any) -> None:
    """Закрыть контекст rclpy по умолчанию, если он ещё открыт; закрыл обработчик сигнала раньше - тихо."""
    try:
        rclpy.try_shutdown()
    except Exception as exc:  # noqa: BLE001 - тип RCLError лежит в приватном rclpy._rclpy_pybind11
        if ALREADY_SHUT_DOWN not in str(exc):
            raise


def publish_on_exit(publish: Callable[[], Any]) -> bool:
    """Последняя публикация узла на остановке: контекст мог уже закрыть обработчик SIGINT - публиковать некуда, это
    штатная остановка, а не падение узла. ``True`` - опубликовано; любая другая ошибка летит дальше."""
    try:
        publish()
    except Exception as exc:  # noqa: BLE001 - тип RCLError лежит в приватном rclpy._rclpy_pybind11
        if CONTEXT_INVALID not in str(exc):
            raise
        return False
    return True
