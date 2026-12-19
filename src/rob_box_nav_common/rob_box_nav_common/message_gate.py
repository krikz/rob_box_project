"""message_gate — подписка, из которой исполнитель берёт одно сообщение на запрос (#5301).

Зачем. Python-узлу нужно редкое значение из частого топика: напряжение батареи раз в полсекунды
из ``/dynamic_joint_states`` (50 Гц). Обычная подписка будит исполнитель rclpy на каждое
сообщение, и дорог именно этот подъём, а не разбор. Замер на Main Pi 09.12.2026, узел с одной
подпиской на ``/dynamic_joint_states``, доля одного ядра:

* обычная подписка — 7.5 %;
* сырая (``raw=True``), разбор двух сообщений в секунду — 5.8 %;
* ворота, два сообщения в секунду — 1.5 % (узел без подписки — 0.4 %).

Как. Исполнитель rclpy кладёт в ожидание только те сущности, чья группа обратных вызовов
отвечает ``can_execute`` — так устроена ``MutuallyExclusiveCallbackGroup``. Группа-ворота отвечает
«нет», пока её не открыли: подписка в ожидание не попадает, сообщения копятся в очереди
подписки (глубина 1 — остаётся самое свежее) и узел не будят. ``open()`` пускает ровно одно
сообщение и ворота закрываются.

Применение::

    from rclpy.callback_groups import CallbackGroup

    self._gate = gated_callback_group(CallbackGroup)
    self.create_subscription(Msg, '/fast_topic', self.on_message, 1, callback_group=self._gate)
    self.create_timer(0.5, self._gate.open)   # или open() из своего таймера

Глубина очереди — 1, иначе исполнитель возьмёт самое старое из накопленных.

:class:`MessageGate` — сама логика, без ROS: её проверяют обычные тесты. Модуль rclpy не
импортирует: базу групп (``rclpy.callback_groups.CallbackGroup``) узел передаёт сам.

Пакет ``rob_box_nav_common`` (#4932): модуль жил в ``rob_box_core``, но ядру диалога он не нужен.
"""

from __future__ import annotations

import threading
from typing import Any


class MessageGate:
    """Ворота: ``open()`` → исполнитель берёт одно сообщение → закрыто."""

    def __init__(self) -> None:
        self._gate_open = False
        self._gate_lock = threading.Lock()

    def open(self) -> None:
        """Пустить следующее сообщение. Повторный вызов до его прихода ничего не добавляет."""
        with self._gate_lock:
            self._gate_open = True

    @property
    def is_open(self) -> bool:
        return self._gate_open

    # -- то, что спрашивает исполнитель rclpy у группы обратных вызовов --------------------------
    def can_execute(self, entity: Any) -> bool:
        """Класть ли сущность в ожидание. Закрыто — нет: узел на сообщения не будят."""
        return self._gate_open

    def beginning_execution(self, entity: Any) -> bool:
        """Взять сообщение. Закрывает ворота; второй поток исполнителя получит отказ."""
        with self._gate_lock:
            if not self._gate_open:
                return False
            self._gate_open = False
            return True

    def ending_execution(self, entity: Any) -> None:
        """Обратный вызов отработал. Ворота открывает только :meth:`open`."""


def gated_callback_group(callback_group_base: type):
    """Группа обратных вызовов rclpy с воротами :class:`MessageGate`.

    ``callback_group_base`` — ``rclpy.callback_groups.CallbackGroup``: от неё узлу нужен учёт
    сущностей (``add_entity``), решения принимают ворота.
    """

    class GatedCallbackGroup(MessageGate, callback_group_base):
        """``CallbackGroup`` rclpy, решения которой принимает :class:`MessageGate`."""

        def __init__(self) -> None:
            callback_group_base.__init__(self)
            MessageGate.__init__(self)

    return GatedCallbackGroup()
