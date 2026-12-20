"""Штатная остановка узла ROS на Sound Pi без трассы и без падения: поток сигналов rclpy и закрытие контекста.

Два разбега остановки, оба - с потоком rclpy, который обрабатывает сигнал.

**Закрытие контекста** (``shutdown_rclpy``). Журнал робота на каждой выкатке (16.12.2026 22:18Z, 17.12 00:35:05Z):
``supervisor_node`` (avatar-supervisor), ``arbiter_node`` (avatar-arbiter) и ``telegram_node`` (telegram-bot) падали на
``rclpy.shutdown()`` / ``try_shutdown()`` в ``main`` с ``RCLError: failed to shutdown: rcl_shutdown already called`` -
«Process exited with failure 1». Обработчик SIGINT rclpy закрывает контекст в своём потоке, rmw_zenoh закрывает сессию
не мгновенно: на ``ok()`` контекст ещё жив, к ``shutdown()`` - уже закрыт. Та же гонка у узлов голоса (#6050,
``rob_box_mcp_tools.ros_exit``); в образах supervisor и telegram-bot пакета инструментов нет, а этот пакет есть в
обоих. Отказ ровно с этой причиной - штатная остановка; любая другая ошибка летит дальше.

**Разбор исполнителя** (``quiet_signals``, Lyrical, #6302). Поток сигналов rclpy 10 сначала закрывает контексты, потом
будит исполнители через их guard condition'ы и только после этого дочитывает их список (``signal_handler.cpp``:
``shutdown_contexts(); trigger_guard_conditions();``). Список ничем не защищён от главного потока: тот просыпается от
первого же guard condition, доходит до ``executor.shutdown()``, снимает guard condition с учёта и освобождает сам
список - поток сигналов читает уже освобождённую память и падает в ``rcl_trigger_guard_condition`` (SIGSEGV). Нужна
занятая машина: будящий поток должен уступить процессор разбуженному. Проба хода 20.12.2026: на одном процессоре 8
остановок ``supervisor_node`` из 22 кончились SIGSEGV (код 245), четыре трассы ``faulthandler`` одинаковы - главный
поток уже в ``uninstall_signal_handlers`` (ждёт поток сигналов), поток сигналов - в ``rcl_trigger_guard_condition``.
На Humble порядок в потоке сигналов обратный (сначала будит, потом закрывает), и разбег не достигался.

Узел, который в ``finally`` сам останавливает исполнитель, первой строкой зовёт ``quiet_signals``: поток сигналов
дочитывает список и выходит, и только потом исполнитель разбирается. Узлу на ``rclpy.spin(node)`` это не нужно: его
исполнитель общий, guard condition живёт до ``rclpy.try_shutdown()``, а тот ждёт поток сигналов сам.

Модуль без ROS: ``rclpy`` узел передаёт сам (тесты - заглушку).
"""

from __future__ import annotations

import signal
from typing import Any

#: Причина отказа rcl, когда контекст уже закрыт (``RCL_RET_ALREADY_SHUTDOWN``, ``rcl/src/rcl/init.c``).
ALREADY_SHUT_DOWN = "rcl_shutdown already called"
#: Сколько раз ``quiet_signals`` повторяет себя, если SIGINT прервал её саму (второй подряд - уже редкость).
QUIET_ATTEMPTS = 3


def quiet_signals(rclpy: Any, signals: Any = signal) -> None:
    """Дождаться потока сигналов rclpy и заглушить повторный SIGINT - первой строкой ``finally``, до разбора узла.

    ``uninstall_signal_handlers`` возвращает обработчики процесса и ждёт поток сигналов: тот успевает закрыть контекст
    и разбудить исполнитель, пока guard condition'ы целы. Дальше SIGINT достался бы Python и стал ``KeyboardInterrupt``
    посреди разбора (на Lyrical второй SIGINT шлёт сама обёртка ``ros2 run``), поэтому до конца процесса он
    игнорируется. ``signal.signal`` перед сменой обработчика сам поднимает ожидающий ``KeyboardInterrupt`` - тогда
    повтор: поток сигналов уже остановлен, остаётся заглушить.
    """
    for _ in range(QUIET_ATTEMPTS):
        try:
            rclpy.signals.uninstall_signal_handlers()
            signals.signal(signals.SIGINT, signals.SIG_IGN)
            return
        except KeyboardInterrupt:
            continue


def shutdown_rclpy(rclpy: Any) -> None:
    """Закрыть контекст rclpy по умолчанию, если он ещё открыт; закрыл обработчик сигнала раньше - тихо."""
    try:
        rclpy.try_shutdown()
    except Exception as exc:  # noqa: BLE001 - тип RCLError лежит в приватном rclpy._rclpy_pybind11
        if ALREADY_SHUT_DOWN not in str(exc):
            raise
