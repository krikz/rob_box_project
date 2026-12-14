"""Unit-тесты streams.status (StatusAggregator)."""

import msgpack

from rob_box_quest.streams.status import StatusAggregator


def test_default_payload_has_sentinel_values():
    s = StatusAggregator()
    payload = s.payload()
    decoded = msgpack.unpackb(payload, raw=False)
    # Defaults: battery_pct=-1 (no source), wifi_rssi=0, mode='idle', vel=0.
    assert decoded["battery_pct"] == -1
    assert decoded["wifi_rssi"] == 0
    assert decoded["mode"] == "idle"
    assert decoded["vel_linear"] == 0.0
    assert decoded["vel_angular"] == 0.0
    assert "ts_ms" in decoded


def test_update_velocity_changes_payload():
    s = StatusAggregator()
    s.update_velocity(0.5, 0.1)
    payload = s.payload()
    decoded = msgpack.unpackb(payload, raw=False)
    assert decoded["vel_linear"] == 0.5
    assert decoded["vel_angular"] == 0.1


def test_set_mode_changes_payload():
    s = StatusAggregator()
    s.set_mode("teleop_active")
    payload = s.payload()
    decoded = msgpack.unpackb(payload, raw=False)
    assert decoded["mode"] == "teleop_active"


def test_real_battery_and_wifi_overrides_sentinel():
    s = StatusAggregator()
    s.battery_pct = 75
    s.wifi_rssi = -55
    payload = s.payload()
    decoded = msgpack.unpackb(payload, raw=False)
    assert decoded["battery_pct"] == 75
    assert decoded["wifi_rssi"] == -55


def test_ts_ms_is_recent():
    s = StatusAggregator()
    payload = s.payload()
    decoded = msgpack.unpackb(payload, raw=False)
    # Не проверяем точное значение — только что > 2025-01-01.
    assert decoded["ts_ms"] > 1_700_000_000_000


def test_update_battery_accepts_pct_and_volts():
    s = StatusAggregator()
    s.update_battery(pct=77.4, volts=24.1)
    decoded = msgpack.unpackb(s.payload(), raw=False)
    assert decoded["battery_pct"] == 77
    assert decoded["battery_v"] == 24.1


def test_update_battery_none_does_not_clear_known_value():
    # Источники приходят вразнобой: VESC даёт вольты, BMS — проценты.
    s = StatusAggregator()
    s.update_battery(pct=80)
    s.update_battery(volts=23.5)
    decoded = msgpack.unpackb(s.payload(), raw=False)
    assert decoded["battery_pct"] == 80
    assert decoded["battery_v"] == 23.5


def test_battery_v_is_null_without_source():
    s = StatusAggregator()
    decoded = msgpack.unpackb(s.payload(), raw=False)
    # None, а не 0.0 — клиент должен отличать "нет источника" от "0 вольт".
    assert decoded["battery_v"] is None


def test_update_wifi_sets_and_clears():
    s = StatusAggregator()
    s.update_wifi(-61)
    assert msgpack.unpackb(s.payload(), raw=False)["wifi_rssi"] == -61
    s.update_wifi(None)
    assert msgpack.unpackb(s.payload(), raw=False)["wifi_rssi"] == 0


def test_battery_state_is_the_primary_source_and_fallbacks_do_not_override_it():
    """После ``/battery_state`` запасные источники (JSON-снапшот, VESC) заряд не перебивают (#5558)."""
    s = StatusAggregator()
    # Пока основного источника нет, запасной работает.
    s.update_battery(pct=40, volts=38.0)
    assert (s.battery_pct, s.battery_v) == (40, 38.0)

    s.update_battery(pct=90.6, volts=41.1, primary=True)
    assert (s.battery_pct, s.battery_v) == (91, 41.1)

    s.update_battery(pct=12, volts=30.0)
    assert (s.battery_pct, s.battery_v) == (91, 41.1)

    decoded = msgpack.unpackb(s.payload(), raw=False)
    assert decoded["battery_pct"] == 91
    assert decoded["battery_v"] == 41.1


def test_primary_source_without_data_does_not_lock_out_the_fallbacks():
    """``/battery_state`` с NaN (напряжение устарело) — это «нет данных»: запасной источник остаётся в деле."""
    s = StatusAggregator()
    s.update_battery(pct=None, volts=None, primary=True)
    s.update_battery(pct=55, volts=39.0)
    assert (s.battery_pct, s.battery_v) == (55, 39.0)


def test_battery_state_message_fills_the_status():
    """Сообщение ``/battery_state`` с робота (замер 12.12.2026) -> заряд в robot_status."""
    from types import SimpleNamespace

    s = StatusAggregator()
    s.on_battery_state(SimpleNamespace(voltage=41.099998474121094, percentage=0.9064837694168091))
    decoded = msgpack.unpackb(s.payload(), raw=False)
    assert decoded["battery_pct"] == 91
    assert round(decoded["battery_v"], 1) == 41.1


def test_robot_age_is_unknown_until_the_first_odometry():
    """Одометрии ещё не было — возраст неизвестен (-1), а не «только что» (#5768)."""
    s = StatusAggregator()
    assert s.robot_age_ms(now_monotonic=100.0) == -1
    assert msgpack.unpackb(s.payload(now_monotonic=100.0), raw=False)["robot_age_ms"] == -1


def test_robot_age_counts_from_the_last_odometry_message():
    s = StatusAggregator()
    s.update_velocity(0.1, 0.0, now_monotonic=100.0)
    assert s.robot_age_ms(now_monotonic=100.0) == 0
    assert s.robot_age_ms(now_monotonic=100.25) == 250
    assert msgpack.unpackb(s.payload(now_monotonic=103.5), raw=False)["robot_age_ms"] == 3500

    # Новое сообщение — отсчёт заново.
    s.update_velocity(0.0, 0.0, now_monotonic=104.0)
    assert s.robot_age_ms(now_monotonic=104.04) == 40


def test_robot_age_is_never_negative():
    """Часы узла монотонны, но отметка и «сейчас» берутся в разных вызовах: отрицательного возраста в payload нет."""
    s = StatusAggregator()
    s.update_velocity(0.0, 0.0, now_monotonic=100.0)
    assert s.robot_age_ms(now_monotonic=99.9) == 0


def test_odometry_without_an_explicit_clock_marks_the_robot_as_just_seen():
    """Так узел и зовёт: update_velocity из обработчика /odom, payload из таймера — оба по time.monotonic()."""
    s = StatusAggregator()
    s.update_velocity(0.2, 0.0)
    age = msgpack.unpackb(s.payload(), raw=False)["robot_age_ms"]
    assert 0 <= age < 1000
