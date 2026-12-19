"""Штатная остановка узла сима без трассы: закрыть контекст rclpy, если его ещё не закрыл обработчик сигнала.

Тот же разбег, что у узлов робота (#6050, #6200): обработчик SIGINT rclpy закрывает контекст в своём потоке, rmw_zenoh
закрывает сессию не мгновенно, и ``rclpy.try_shutdown()`` в ``finally`` узла падает с ``RCLError: failed to shutdown:
rcl_shutdown already called`` - «process has died … exit code 1» в журнале ``ros2 launch``. Замер 18.12.2026 на образе
``rob_box_sim:hil-9931a27-hilstate`` (rmw_zenoh_cpp 0.1.11): ``clock_relay`` под SIGINT - 6 остановок из 6 с этой трассой
и кодом 1.

Образ сима собирает только ``rob_box_description`` и ``rob_box_sim`` (``docker/sim/Dockerfile``), помощников голоса и
восприятия в нём нет, поэтому копия ``rob_box_perception.ros_exit``. Отказ ровно с этой причиной - штатная остановка;
любая другая ошибка летит дальше. Последняя публикация на остановке - :func:`publish_on_exit`.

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
    """Последняя публикация узла на остановке: контекст мог уже закрыть обработчик сигнала - публиковать некуда, это
    штатная остановка, а не падение узла. ``True`` - опубликовано; любая другая ошибка летит дальше."""
    try:
        publish()
    except Exception as exc:  # noqa: BLE001 - тип RCLError лежит в приватном rclpy._rclpy_pybind11
        if CONTEXT_INVALID not in str(exc):
            raise
        return False
    return True
