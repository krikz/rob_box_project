#!/usr/bin/env python3
"""test_wheel_trip_4283.py - «как моторы?»: сводка последней поездки по журналу колёс (#4283).

Строки ``wheel_telemetry`` - вида, что пишет vesc_nexus (образец - Loki, 22.12.2026). Сети и ROS тесты не трогают.
"""

from __future__ import annotations

import pytest

from rob_box_mcp_tools import wheel_trip as wt

NOW = 1_800_000_000.0
#: Строка запуска драйвера: под запрос журнала не попадает, но и попав, поездкой не считается.
START_LINE = "[INFO] [VescSystemHardwareInterface]: wheel_telemetry line every 15 s of motion"
WHEELS = ("left_front", "right_front", "left_rear", "right_rear")


def line(currents, moving=15.0, vbat=40.9, **extra):
    """Строка сводки: ток четырёх колёс (``None`` - колесо стояло), ``extra`` - прочие поля."""
    fields = [f"window_s=15.0 moving_s={moving}", f"vbat={vbat}" if vbat else ""]
    for wheel, current in zip(WHEELS, currents):
        if current is not None:
            fields.append(f"{wheel}_w=1.750 {wheel}_i={current} {wheel}_ipk={abs(current) + 1.0:.2f}")
    fields += [f"{key}={value}" for key, value in extra.items()]
    return "[INFO] [1766422857.12] [VescSystemHardwareInterface]: wheel_telemetry " + " ".join(f for f in fields if f)


def trip_of(*rows):
    """Поездка из строк ``(секунд назад, строка)``."""
    return wt.last_trip([(NOW - ago, text) for ago, text in rows], NOW)


def test_window_is_read_by_wheel_and_foreign_lines_are_not():
    window = wt.parse_window(NOW, line((0.13, -0.14, None, 0.2), right_rear_sat=0.05, right_rear_dips=3))
    assert (window.moving_s, window.battery_v) == (15.0, 40.9)
    assert set(window.wheels) == {"front_left", "front_right", "rear_right"}
    assert window.wheels["front_right"]["i"] == -0.14
    assert window.wheels["rear_right"] == {"i": 0.2, "ipk": 1.2, "sat": 0.05, "dips": 3.0}
    assert wt.parse_window(NOW, START_LINE) is None and wt.parse_window(NOW, "") is None


def test_loki_answer_becomes_rows_and_an_empty_one_does_not_break():
    values = [["1766422857000000000", "a"], ["1766422872000000000", "b"]]
    body = {"data": {"result": [{"stream": {}, "values": values}]}}
    assert wt.rows_from_loki(body) == [(1766422857.0, "a"), (1766422872.0, "b")]
    assert wt.rows_from_loki({}) == []


def test_only_the_last_trip_counts():
    """Пауза длиннее TRIP_GAP_S делит поездки; порядок строк не важен."""
    trip = trip_of(
        (4000, line((5.0, 5.0, 5.0, 5.0), vbat=30.0)),
        (100, line((0.1, 0.1, 0.1, 0.1), moving=10.0, vbat=40.5)),
        (115 + wt.TRIP_GAP_S - 16, line((0.1, 0.1, 0.1, 0.1), vbat=40.7)),
    )
    assert (trip["ended_ago_s"], trip["moving_s"], trip["battery_min_v"]) == (100, 25.0, 40.5)
    assert trip["wheels"]["front_left"]["current_a"] == 0.1
    assert trip_of() is None and trip_of((5, START_LINE)) is None


def test_current_is_weighted_by_motion_and_taken_without_sign():
    """Минус - колесо тормозило (до vesc_nexus 2.5.1 - и ехало назад): в среднее идёт величина, короткое окно
    весит меньше длинного."""
    trip = trip_of((10, line((-0.4, 0.1, 0.1, 0.1), moving=5.0)), (25, line((0.2, 0.1, 0.1, 0.1), moving=15.0)))
    assert trip["wheels"]["front_left"]["current_a"] == 0.25
    assert trip["wheels"]["front_left"]["peak_a"] == 1.4


@pytest.mark.parametrize(
    ("currents", "tight"),
    [
        ({"front_left": 0.13, "front_right": 0.15, "rear_left": 0.35, "rear_right": 0.18}, ("rear_left", 2.3)),
        ({"front_left": 0.13, "front_right": 0.15, "rear_left": 0.2, "rear_right": 0.18}, None),
        ({"front_left": 0.01, "front_right": 0.01, "rear_left": 0.04, "rear_right": 0.01}, None),
        ({"front_left": 0.0, "front_right": 0.0, "rear_left": 0.3, "rear_right": 0.0}, ("rear_left", None)),
        ({"front_left": 0.1, "rear_left": 0.9}, None),
        ({}, None),
    ],
    ids=["живой ряд 22.12", "ровный ток", "разница в сотых ампера", "у остальных ноль", "два колеса", "пусто"],
)
def test_tight_wheel(currents, tight):
    assert wt.tight_wheel(currents) == tight


def test_message_names_the_tight_wheel_with_numbers_of_the_code():
    text = wt.trip_message(trip_of((9000, line((0.12, 0.14, 0.3, 0.18), moving=193.3))))
    assert text.splitlines() == [
        "Колёса крутились 3 мин, последний раз 2 ч 30 мин назад, батарея не ниже 40.9 В.",
        "Средний ток: левое переднее 0.12 А, правое переднее 0.14 А, левое заднее 0.3 А, правое заднее 0.18 А.",
        "Тугое колесо: левое заднее, ток в 2.1 раза больше, чем у остальных.",
    ]


def test_message_says_which_wheels_stood_and_which_hit_the_regulator_limit():
    text = wt.trip_message(trip_of((30, line((0.12, 0.14, None, 0.18), vbat=None, right_rear_sat=0.25))))
    assert text.startswith("Колёса крутились 15 с, последний раз 30 с назад.")
    assert "Не крутились: левое заднее." in text and "Ток ровный, тугого колеса не видно." in text
    assert "У потолка регулятора (доля хода): правое заднее 25%." in text


def test_one_wheel_gives_no_verdict():
    """Крутили одно колесо (motor_probe): сравнивать не с чем - ни «тугое», ни «ровный ток»."""
    text = wt.trip_message(trip_of((30, line((None, None, 0.9, None)))))
    assert "левое заднее 0.9 А" in text and "Тугое" not in text and "Ток ровный" not in text


def test_no_trips_in_the_journal_is_said_plainly():
    assert wt.trip_message(None) == "За последние 24 ч в журнале нет сводок хода: похоже, колёса не крутились."
