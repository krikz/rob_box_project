"""Unit-тесты TeleopController (без rclpy)."""

from rob_box_quest.core.teleop import (
    DEADMAN_TIMEOUT_S,
    MAX_ANGULAR_RAD_S,
    MAX_LINEAR_M_S,
    STOP_TAIL_S,
    TeleopController,
)


def test_consume_with_deadman_returns_twist():
    c = TeleopController()
    twist = c.consume(linear=0.5, angular=0.2, deadman=True, now_monotonic=100.0)
    assert twist is not None
    assert twist.linear_x == 0.5
    assert twist.angular_z == 0.2


def test_consume_without_deadman_returns_none_and_clears_last():
    c = TeleopController()
    c.consume(linear=0.5, angular=0.0, deadman=True, now_monotonic=100.0)
    twist = c.consume(linear=0.5, angular=0.0, deadman=False, now_monotonic=100.1)
    assert twist is None
    # Tick сразу после release → тоже None (last_input сброшен).
    assert c.tick(now_monotonic=100.2) is None


def test_tick_repeats_twist_within_deadman_window():
    c = TeleopController()
    c.consume(linear=0.5, angular=0.1, deadman=True, now_monotonic=100.0)
    # В пределах окна — повторяем.
    twist = c.tick(now_monotonic=100.0 + DEADMAN_TIMEOUT_S - 0.05)
    assert twist is not None
    assert twist.linear_x == 0.5
    assert twist.angular_z == 0.1


def test_tick_returns_none_after_deadman_timeout():
    c = TeleopController()
    c.consume(linear=0.5, angular=0.1, deadman=True, now_monotonic=100.0)
    # За пределами окна — None.
    assert c.tick(now_monotonic=100.0 + DEADMAN_TIMEOUT_S + 0.01) is None


def test_emergency_stop_locks_consume_and_tick():
    c = TeleopController()
    c.consume(linear=0.5, angular=0.1, deadman=True, now_monotonic=100.0)
    c.emergency_stop()
    # consume → None
    assert c.consume(linear=0.5, angular=0.1, deadman=True, now_monotonic=101.0) is None
    # tick → None
    assert c.tick(now_monotonic=101.0) is None
    assert c.is_emergency is True


def test_reset_after_emergency_allows_normal_flow():
    c = TeleopController()
    c.consume(linear=0.5, angular=0.1, deadman=True, now_monotonic=100.0)
    c.emergency_stop()
    c.reset()
    assert c.is_emergency is False
    twist = c.consume(linear=0.2, angular=0.0, deadman=True, now_monotonic=102.0)
    assert twist is not None
    assert twist.linear_x == 0.2


def test_linear_clamped_to_max():
    c = TeleopController()
    twist = c.consume(linear=10.0, angular=0.0, deadman=True, now_monotonic=0.0)
    assert twist.linear_x == MAX_LINEAR_M_S


def test_linear_clamped_to_min():
    c = TeleopController()
    twist = c.consume(linear=-10.0, angular=0.0, deadman=True, now_monotonic=0.0)
    assert twist.linear_x == -MAX_LINEAR_M_S


def test_angular_clamped_to_max():
    c = TeleopController()
    twist = c.consume(linear=0.0, angular=10.0, deadman=True, now_monotonic=0.0)
    assert twist.angular_z == MAX_ANGULAR_RAD_S


def test_angular_clamped_to_min():
    c = TeleopController()
    twist = c.consume(linear=0.0, angular=-10.0, deadman=True, now_monotonic=0.0)
    assert twist.angular_z == -MAX_ANGULAR_RAD_S


def test_last_twist_property_returns_copy():
    c = TeleopController()
    c.consume(linear=0.5, angular=0.1, deadman=True, now_monotonic=0.0)
    t = c.last_twist
    assert t.linear_x == 0.5
    assert t.angular_z == 0.1
    # Изменение копии не должно влиять на state.
    t.linear_x = 99.0
    assert c.last_twist.linear_x == 0.5


def test_constants_are_safe():
    """Guard: safety belt не уехал в небезопасное значение."""
    assert 0.1 <= DEADMAN_TIMEOUT_S <= 1.0
    assert 0.5 <= MAX_LINEAR_M_S <= 3.0
    assert 1.0 <= MAX_ANGULAR_RAD_S <= 5.0
    # Хвост нулей короче срока входа quest в twist_mux (0,5 с): иначе хвост сам держал бы вход живым дольше,
    # чем сама остановка. И не короче трёх тиков 30 Гц: один потерянный ноль не должен оставить робота без стопа.
    assert 0.1 <= STOP_TAIL_S <= 0.5


# ── хвост остановки: нули после срока dead-man, потом тишина ────────────────────────────────────


def test_no_stop_tail_while_the_command_is_fresh():
    c = TeleopController()
    c.consume(linear=0.5, angular=0.0, deadman=True, now_monotonic=100.0)
    assert c.stop_tail_active(100.0 + DEADMAN_TIMEOUT_S - 0.01) is False


def test_stop_tail_right_after_the_deadman_timeout():
    """Команды кончились: роботу идут нули, чтобы он встал сразу, а не по сроку контроллера."""
    c = TeleopController()
    c.consume(linear=0.5, angular=0.0, deadman=True, now_monotonic=100.0)
    assert c.tick(100.0 + DEADMAN_TIMEOUT_S + 0.01) is None
    assert c.stop_tail_active(100.0 + DEADMAN_TIMEOUT_S + 0.01) is True
    assert c.stop_tail_active(100.0 + DEADMAN_TIMEOUT_S + STOP_TAIL_S) is True


def test_stop_tail_ends_and_the_node_goes_silent():
    """Хвост прошёл — публиковать нечего: вход quest в twist_mux гаснет, Nav2 снова может вести робота."""
    c = TeleopController()
    c.consume(linear=0.5, angular=0.0, deadman=True, now_monotonic=100.0)
    assert c.stop_tail_active(100.0 + DEADMAN_TIMEOUT_S + STOP_TAIL_S + 0.01) is False
    assert c.stop_tail_active(100.0 + 3600.0) is False


def test_no_stop_tail_when_the_operator_never_sent_a_command():
    """Сеанс просто открыт (вкладка консоли, шлем без взвода): узел в cmd_vel_quest не пишет ничего."""
    c = TeleopController()
    assert c.tick(100.0) is None
    assert c.stop_tail_active(100.0) is False
    assert c.stop_tail_active(100.0 + 60.0) is False


def test_new_command_after_the_tail_starts_a_new_cycle():
    c = TeleopController()
    c.consume(linear=0.5, angular=0.0, deadman=True, now_monotonic=100.0)
    assert c.stop_tail_active(102.0) is False
    c.consume(linear=0.0, angular=0.0, deadman=True, now_monotonic=110.0)
    assert c.tick(110.1) is not None, "взвод со стиком в нуле: нули клиента идут как команда"
    assert c.stop_tail_active(110.0 + DEADMAN_TIMEOUT_S + 0.05) is True


def test_no_stop_tail_under_emergency_lock():
    """Аварийный стоп шлёт свой ноль и cmd_vel_emergency сам; хвоста после него нет."""
    c = TeleopController()
    c.consume(linear=0.5, angular=0.0, deadman=True, now_monotonic=100.0)
    c.emergency_stop()
    assert c.stop_tail_active(100.0 + DEADMAN_TIMEOUT_S + 0.05) is False


def test_tick_with_stop_tail_gives_command_then_zeros_then_nothing():
    """Один вопрос на тик: что публиковать роботу. Команда, пока свежа; ноль в хвосте; потом ничего."""
    c = TeleopController()
    assert c.tick_with_stop_tail(100.0) is None, "команд не было — публиковать нечего"

    c.consume(linear=0.5, angular=0.1, deadman=True, now_monotonic=100.0)
    fresh = c.tick_with_stop_tail(100.0 + DEADMAN_TIMEOUT_S - 0.05)
    assert (fresh.linear_x, fresh.angular_z) == (0.5, 0.1)

    tail = c.tick_with_stop_tail(100.0 + DEADMAN_TIMEOUT_S + STOP_TAIL_S / 2)
    assert (tail.linear_x, tail.angular_z) == (0.0, 0.0)

    assert c.tick_with_stop_tail(100.0 + DEADMAN_TIMEOUT_S + STOP_TAIL_S + 0.05) is None
