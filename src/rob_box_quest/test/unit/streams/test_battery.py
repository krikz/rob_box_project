"""Unit-тесты streams.battery (разбор телеметрии заряда)."""

import math

from rob_box_quest.streams.battery import battery_state_fields


class TestBatteryStateFields:
    """``sensor_msgs/BatteryState`` -> заряд для таблицы статуса мостика (#5558)."""

    def test_the_robot_message_of_12_12_2026(self):
        # Замер на роботе: voltage 41.099998474121094, percentage 0.9064837694168091.
        pct, volts = battery_state_fields(0.9064837694168091, 41.099998474121094)
        assert round(pct) == 91
        assert volts == 41.099998474121094

    def test_percentage_is_a_fraction_of_one(self):
        assert battery_state_fields(0.0, 36.0) == (0.0, 36.0)
        assert battery_state_fields(1.0, 42.0) == (100.0, 42.0)

    def test_unknown_values_are_nan_and_mean_no_data(self):
        # battery_state_publisher шлёт NaN, пока напряжения нет или оно устарело.
        assert battery_state_fields(math.nan, math.nan) == (None, None)
        pct, volts = battery_state_fields(math.nan, 40.2)
        assert pct is None and volts == 40.2

    def test_out_of_range_is_no_data_not_a_made_up_number(self):
        assert battery_state_fields(1.7, 0.0) == (None, None)
        assert battery_state_fields(-0.2, -3.0) == (None, None)
        assert battery_state_fields(87, 41.0) == (None, 41.0)  # проценты вместо доли — не угадываем

    def test_missing_fields_are_no_data(self):
        assert battery_state_fields(None, None) == (None, None)

    def test_numeric_strings_are_accepted_and_bool_is_not_a_number(self):
        assert battery_state_fields("0.5", " 40.0 ") == (50.0, 40.0)
        assert battery_state_fields(True, True) == (None, None)
