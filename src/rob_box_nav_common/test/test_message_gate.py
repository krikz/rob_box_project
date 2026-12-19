"""Ворота подписки (#5301): исполнитель берёт одно сообщение на ``open()``.

Модель исполнителя ниже повторяет договор rclpy с группой обратных вызовов: сущность кладётся в
ожидание только при ``can_execute``, перед обратным вызовом спрашивается ``beginning_execution``,
после — ``ending_execution`` (``rclpy/executors.py``, ``_wait_for_ready_callbacks`` и
``_make_handler``). На живом rclpy то же проверено замером на Main Pi 09.12.2026:
50 сообщений в секунду на входе — два обратных вызова в секунду на выходе.
"""

from __future__ import annotations

import pytest

from rob_box_nav_common.message_gate import MessageGate, gated_callback_group


class _Subscription:
    """Очередь глубины 1: остаётся самое свежее сообщение, как у подписки с QoS depth=1."""

    def __init__(self, gate, callback):
        self.callback_group = gate
        self.callback = callback
        self._latest = None

    def receive(self, message):
        self._latest = message

    def spin_once(self) -> bool:
        """Один оборот исполнителя: разбудили ли узел ради этой подписки."""
        if self._latest is None or not self.callback_group.can_execute(self):
            return False
        if not self.callback_group.beginning_execution(self):
            return False
        message, self._latest = self._latest, None
        try:
            self.callback(message)
        finally:
            self.callback_group.ending_execution(self)
        return True


def test_closed_gate_keeps_the_subscription_out_of_the_wait_set():
    gate = MessageGate()
    assert gate.is_open is False
    assert gate.can_execute(object()) is False
    assert gate.beginning_execution(object()) is False


def test_open_lets_exactly_one_message_through():
    gate = MessageGate()
    gate.open()
    assert gate.can_execute(object()) is True
    assert gate.beginning_execution(object()) is True
    assert gate.can_execute(object()) is False
    assert gate.beginning_execution(object()) is False


def test_opening_twice_is_still_one_message():
    gate = MessageGate()
    gate.open()
    gate.open()
    assert gate.beginning_execution(object()) is True
    assert gate.beginning_execution(object()) is False


def test_finished_callback_does_not_reopen_the_gate():
    gate = MessageGate()
    gate.open()
    gate.beginning_execution(object())
    gate.ending_execution(object())
    assert gate.can_execute(object()) is False


def test_fifty_messages_a_second_wake_the_node_twice_and_it_sees_the_latest():
    """Секунда потока 50 Гц при воротах 2 Гц: два обратных вызова, оба — со свежим сообщением."""
    gate = MessageGate()
    seen = []
    subscription = _Subscription(gate, seen.append)
    wakeups = 0
    for index in range(50):
        if index in (0, 25):
            gate.open()  # таймер узла, раз в полсекунды
        subscription.receive(index)
        wakeups += subscription.spin_once()
    assert wakeups == 2
    assert seen == [0, 25]


def test_gate_opened_with_messages_already_queued_delivers_the_newest_one():
    gate = MessageGate()
    seen = []
    subscription = _Subscription(gate, seen.append)
    for index in range(10):
        subscription.receive(index)
        assert subscription.spin_once() is False
    gate.open()
    assert subscription.spin_once() is True
    assert seen == [9]


def test_failed_callback_leaves_the_gate_closed_until_the_next_open():
    gate = MessageGate()

    def broken(_message):
        raise RuntimeError("разбор не удался")

    subscription = _Subscription(gate, broken)
    gate.open()
    subscription.receive("сообщение")
    with pytest.raises(RuntimeError):
        subscription.spin_once()
    assert gate.can_execute(subscription) is False
    gate.open()
    assert gate.can_execute(subscription) is True


def test_gated_callback_group_is_an_rclpy_callback_group():
    """Группа наследует базу rclpy (её ``add_entity`` зовёт узел) и решения ворот."""

    class _CallbackGroup:
        def __init__(self):
            self.entities = set()

        def add_entity(self, entity):
            self.entities.add(entity)

        def can_execute(self, entity):
            raise NotImplementedError

        def beginning_execution(self, entity):
            raise NotImplementedError

        def ending_execution(self, entity):
            raise NotImplementedError

    group = gated_callback_group(_CallbackGroup)
    assert isinstance(group, _CallbackGroup) and isinstance(group, MessageGate)
    group.add_entity("подписка")
    assert group.entities == {"подписка"}
    assert group.can_execute("подписка") is False
    group.open()
    assert group.beginning_execution("подписка") is True
    assert group.ending_execution("подписка") is None
    assert group.can_execute("подписка") is False
