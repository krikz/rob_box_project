"""Батарея из ros2_control: напряжение из BatteryState и поля BatteryState (#4001, #4002).

Чистая логика без ROS: ``rob_box_perception.battery_state``. Напряжение приходит
полями ``sensor_msgs/BatteryState`` (``present``, ``voltage``) - и от
``battery_state_broadcaster``, и из нашего ``/battery_state``. Разбор
``control_msgs/DynamicJointState`` убран: в Lyrical этот топик не публикуется (#6302).

Запуск:
    python -m pytest src/rob_box_perception/test/unit/test_battery_state.py -v --no-cov
"""

from __future__ import annotations

import importlib
import math
import sys
from pathlib import Path

import pytest

_HERE = Path(__file__).resolve()
_PKG_ROOT = _HERE.parents[2]
_CORE_ROOT = _HERE.parents[3] / 'rob_box_core'
for _root in (_PKG_ROOT, _CORE_ROOT):
    if str(_root) not in sys.path:
        sys.path.insert(0, str(_root))

bs = importlib.import_module('rob_box_perception.battery_state')


# ---------------------------------------------------------------------------
# voltage_from_battery_state: читатель BatteryState (#5301, #6302)
# ---------------------------------------------------------------------------

def test_reader_takes_voltage_of_present_battery():
    assert bs.voltage_from_battery_state(True, 41.0) == 41.0


def test_reader_takes_broadcaster_message_without_measurement_as_no_data():
    """battery_state_broadcaster: present=True всегда, нет замера - NaN в voltage."""
    assert bs.voltage_from_battery_state(True, float('nan')) is None


def test_reader_ignores_voltage_when_not_present():
    """present=False - издатель сказал «данных нет»; число в voltage не читаем."""
    assert bs.voltage_from_battery_state(False, 41.0) is None
    assert bs.voltage_from_battery_state(False, float('nan')) is None


@pytest.mark.parametrize('bad', [0.0, -3.0, float('nan'), float('inf'), None])
def test_reader_rejects_meaningless_voltage(bad):
    assert bs.voltage_from_battery_state(True, bad) is None


def test_reader_understands_what_publisher_says():
    """Круг: поля издателя (battery_fields) читаются обратно тем же модулем."""
    fresh = bs.battery_fields(41.0, age_s=0.5)
    assert bs.voltage_from_battery_state(fresh.present, fresh.voltage) == 41.0
    stale = bs.battery_fields(41.0, age_s=60.0)
    assert bs.voltage_from_battery_state(stale.present, stale.voltage) is None


# ---------------------------------------------------------------------------
# battery_fields: кривая берётся из rob_box_core.battery (одно место знания)
# ---------------------------------------------------------------------------

def test_curve_is_imported_from_core_not_duplicated():
    core = importlib.import_module('rob_box_core.battery')
    assert bs.voltage_to_fraction is core.voltage_to_fraction
    assert bs.valid_voltage is core.valid_voltage
    assert not hasattr(bs, 'DISCHARGE')


def test_fields_fresh_voltage_card_example_41v():
    f = bs.battery_fields(41.0, age_s=0.5)
    assert f.present is True
    assert f.voltage == 41.0
    assert f.percentage == 1.0  # на проводе


def test_fields_percentage_from_smoothed_voltage_voltage_stays_raw():
    f = bs.battery_fields(38.0, 0.1, smoothed=41.0)
    assert f.voltage == 38.0
    assert f.percentage == 1.0


def test_fields_invalid_smoothed_falls_back_to_raw():
    assert bs.battery_fields(41.0, 0.1, smoothed=float('nan')).percentage == 1.0
    assert bs.battery_fields(41.0, 0.1, smoothed=None).percentage == 1.0


@pytest.mark.parametrize('volts, age', [
    (None, None),            # данных ещё не было
    (None, 0.1),
    (0.0, 0.1),              # ноль вольт - не «разряжена», а «нет данных»
    (float('nan'), 0.1),
    (41.0, None),            # возраст неизвестен - не верим
    (41.0, 5.01),            # устарело
])
def test_fields_without_fresh_voltage_are_not_present(volts, age):
    f = bs.battery_fields(volts, age, smoothed=41.0)
    assert f.present is False
    assert math.isnan(f.voltage)
    assert math.isnan(f.percentage)


def test_fields_stale_boundary_and_custom_timeout():
    assert bs.battery_fields(41.0, 5.0).present is True
    assert bs.battery_fields(41.0, 5.01).present is False
    assert bs.battery_fields(41.0, 10.0, stale_s=15.0).present is True


def test_no_data_is_never_full_battery():
    f = bs.battery_fields(None, None)
    assert not (f.percentage == 1.0)
    assert f.present is False


# ---------------------------------------------------------------------------
# Сглаживание напряжения (EMA): провалы под нагрузкой не прыгают процентом
# ---------------------------------------------------------------------------

def test_ema_first_sample_has_no_delay():
    assert bs.ema_step(None, 41.0, dt_s=1.0, tau_s=45.0) == 41.0


def test_ema_disabled_when_tau_zero():
    assert bs.ema_step(41.0, 38.0, dt_s=1.0, tau_s=0.0) == 38.0


def test_ema_zero_dt_keeps_previous():
    assert bs.ema_step(41.0, 38.0, dt_s=0.0, tau_s=45.0) == 41.0


def test_ema_moves_toward_sample_by_time_constant():
    # за dt = tau проходит 1 - 1/e ~ 63.2 % пути
    v = bs.ema_step(41.0, 37.0, dt_s=45.0, tau_s=45.0)
    assert v == pytest.approx(41.0 + (37.0 - 41.0) * (1.0 - math.exp(-1.0)))
    assert 37.0 < v < 41.0


def test_ema_does_not_depend_on_sample_rate():
    """Одна выборка за 10 с = десять за 1 с (то же значение на постоянном входе)."""
    one = bs.ema_step(41.0, 38.0, 10.0, 45.0)
    many = 41.0
    for _ in range(10):
        many = bs.ema_step(many, 38.0, 1.0, 45.0)
    assert many == pytest.approx(one)


def test_smoother_first_sample_immediate_then_smooths_sag():
    sm = bs.VoltageSmoother(tau_s=45.0)
    assert sm.update(41.0, 100.0) == 41.0
    # просадка под нагрузкой на 3 В на 2 секунды: сглаженное почти не двигается
    sagged = sm.update(38.0, 102.0)
    assert 40.8 < sagged < 41.0
    # и процент почти не прыгает (сырой 38 В дал бы половину)
    raw_pct = bs.voltage_to_fraction(38.0)
    smooth_pct = bs.voltage_to_fraction(sagged)
    assert raw_pct < 0.50 < 0.98 < smooth_pct


def test_smoother_follows_a_lasting_change():
    sm = bs.VoltageSmoother(tau_s=45.0)
    sm.update(41.0, 0.0)
    v = 41.0
    for t in range(1, 301):  # 5 минут устойчиво 39 В
        v = sm.update(39.0, float(t))
    assert v == pytest.approx(39.0, abs=0.05)


def test_smoother_reset_makes_next_sample_immediate():
    sm = bs.VoltageSmoother(tau_s=45.0)
    sm.update(41.0, 0.0)
    sm.reset()
    assert sm.value is None
    assert sm.update(36.0, 1.0) == 36.0


def test_smoother_tau_zero_is_passthrough():
    sm = bs.VoltageSmoother(tau_s=0.0)
    sm.update(41.0, 0.0)
    assert sm.update(38.0, 1.0) == 38.0


# ---------------------------------------------------------------------------
# VoltageLog: строка напряжения в журнал раз в период (ряд разряда в Loki, 21.12.2026)
# ---------------------------------------------------------------------------

def test_voltage_log_writes_once_per_period_with_min_max_and_count():
    log = bs.VoltageLog(period_s=60.0)
    for i, volts in enumerate((38.4, 37.1, 38.2)):
        log.add(volts, 100.0 + 20.0 * i)
    assert log.take(159.9, smoothed=38.3, fraction=0.55) is None
    line = log.take(160.0, smoothed=38.3, fraction=0.55)
    assert line == ('батарея 38.20 В (сглаженное 38.30 В, 55 %); '
                    'за 60 с мин 37.10, макс 38.40 В, замеров 3')
    # Копилка пуста: без новых замеров строки нет, следующий период - от первого нового замера.
    assert log.take(400.0) is None
    log.add(36.5, 401.0)
    assert log.take(460.0) is None
    assert log.take(461.0).startswith('батарея 36.50 В (сглаженное ?, ?); за 60 с мин 36.50')


def test_voltage_log_is_silent_without_samples_and_when_disabled():
    """Нет батареи (сим, стенд без VESC) - журнал не засоряется; период 0 - выключено."""
    assert bs.VoltageLog(period_s=60.0).take(10_000.0) is None
    off = bs.VoltageLog(period_s=0.0)
    off.add(41.0, 0.0)
    assert off.take(10_000.0) is None


def test_voltage_log_marks_unknown_percent():
    log = bs.VoltageLog(period_s=1.0)
    log.add(41.0, 0.0)
    assert '(сглаженное 41.00 В, ?)' in log.take(1.0, smoothed=41.0, fraction=float('nan'))


# ---------------------------------------------------------------------------
# Предупреждения о разряде (#5396): по настоящему ряду 27.12.2026
# ---------------------------------------------------------------------------

#: Журнал узла 27.12.2026, строка в минуту: (секунд от снятия провода, сырые вольты, сглаженные). Платы погасли через
#: 34 минуты, 08:34:40Z.
DISCHARGE_LOG = (
    (0, 41.0, 41.09), (60, 38.9, 40.65), (120, 38.8, 39.32), (180, 38.7, 38.86), (240, 38.5, 38.66), (300, 38.5, 38.55),
    (420, 38.3, 38.41), (540, 38.3, 38.30), (660, 38.2, 38.23), (780, 38.1, 38.17), (900, 38.1, 38.10),
    (1020, 38.0, 38.04), (1140, 38.0, 37.97), (1200, 37.9, 37.92), (1260, 37.9, 37.90), (1320, 37.9, 37.87),
    (1380, 37.8, 37.83), (1440, 37.8, 37.79), (1500, 37.7, 37.75), (1560, 37.7, 37.71), (1620, 37.6, 37.66),
    (1680, 37.6, 37.60), (1740, 37.4, 37.52), (1800, 37.3, 37.42), (1860, 37.3, 37.32), (1920, 37.1, 37.20),
    (1980, 36.8, 37.03), (2040, 36.5, 36.76),
)
WENT_DOWN_S = 2051


def _every_second(log=DISCHARGE_LOG):
    """Тот же ряд посекундно: между минутными строками вольты идут по прямой."""
    for (at, volts, smoothed), (next_at, next_volts, next_smoothed) in zip(log, log[1:]):
        for second in range(at, next_at):
            share = (second - at) / (next_at - at)
            yield second, volts + share * (next_volts - volts), smoothed + share * (next_smoothed - smoothed)


def _replay(watch, log=DISCHARGE_LOG):
    """Что робот сказал бы (секунда, слова) и на какой секунде стал бы гаснуть сам."""
    said, off = [], []
    for at, volts, smoothed in _every_second(log):
        advice = watch.step(volts, smoothed, at)
        if advice.words is not None:
            said.append((at, advice.words))
        if advice.power_off:
            off.append(at)
    return said, off


def test_the_real_discharge_gives_two_warnings_in_time_and_a_clean_end():
    said, off = _replay(bs.DrainWatch())
    assert [words for _, words in said] == [*(words for _, words in bs.WARNINGS), bs.EMPTY_WORDS]
    first, last, empty = (at for at, _ in said)
    assert len(off) == 1, 'платы просят погасить один раз'
    # Слова обещают «минут через десять» и «через пять минут» - до того, как робот погаснет сам.
    assert 9 * 60 <= off[0] - first <= 12 * 60
    assert 4 * 60 <= off[0] - last <= 6 * 60
    assert off[0] - empty == bs.EMPTY_GRACE_S
    # Выключение трёх плат - до 13 с, голос гаснет ещё на 4 с позже: запас до пропажи питания не меньше полуминуты.
    assert WENT_DOWN_S - off[0] >= 30 + 13 + 4


def test_the_charger_ends_the_story_and_the_next_discharge_starts_a_new_one():
    watch = bs.DrainWatch()
    _replay(watch)
    # Провод виден по сырым вольтам сразу: сглаженные доползли бы до сорока за минуту.
    assert watch.step(40.7, 36.8, 3000.0) == bs.Advice(bs.CHARGING_AGAIN)
    assert watch.step(40.8, 37.2, 3001.0) == bs.Advice()
    said, off = _replay(watch)
    assert len(said) == 3 and len(off) == 1


def test_the_wire_put_in_after_the_last_words_keeps_the_robot_on():
    """«Через полминуты выключусь. Вставьте провод» - вставили: выключаться не надо."""
    watch = bs.DrainWatch()
    assert watch.step(37.0, 37.0, 0.0) == bs.Advice()
    assert watch.step(37.0, 37.0, bs.EMPTY_HOLD_S) == bs.Advice(bs.EMPTY_WORDS)
    assert watch.step(40.7, 37.1, 40.0) == bs.Advice(bs.CHARGING_AGAIN)
    assert not any(watch.step(40.8, 38.0, 41.0 + second).power_off for second in range(120))


def test_after_the_last_words_only_the_wire_keeps_the_robot_on():
    """Робот встал, вольты отпустило: слова уже сказаны, он гаснет в обещанный срок."""
    watch = bs.DrainWatch()
    watch.step(37.0, 37.0, 0.0)
    watch.step(37.0, 37.0, 15.0)
    assert [at for at in range(16, 200) if watch.step(37.8, 37.6, float(at)).power_off] == [15 + bs.EMPTY_GRACE_S]


def test_a_short_sag_does_not_switch_the_robot_off():
    watch = bs.DrainWatch()
    assert watch.step(37.8, 37.84, 0.0).words == bs.WARNINGS[0][1]
    dip = [watch.step(36.9, 37.1, 10.0 + second) for second in range(14)]
    assert dip == [bs.Advice()] * 14
    assert watch.step(37.8, 37.75, 25.0) == bs.Advice()
    assert watch.step(36.9, 37.1, 26.0) == bs.Advice(), 'отсчёт пошёл заново'


def test_nothing_is_said_on_the_wire_or_without_data():
    watch = bs.DrainWatch()
    quiet = [watch.step(volts, volts, 0.0) for volts in (41.1, 40.6, None, float('nan'), 0.0)]
    assert quiet == [bs.Advice()] * 5


def test_a_bench_without_our_battery_is_left_alone():
    """VESC от лабораторного блока или от USB: это не севшая батарея робота."""
    watch = bs.DrainWatch()
    assert {watch.step(volts, volts, 100.0 * at) for at, volts in enumerate((24.0, 24.0, 5.0, 5.0))} == {bs.Advice()}


def test_a_robot_switched_on_almost_empty_says_only_the_last_warning():
    watch = bs.DrainWatch()
    assert watch.step(37.5, 37.5, 0.0).words == bs.WARNINGS[-1][1]
    assert watch.step(37.4, 37.4, 1.0) == bs.Advice()


def test_a_robot_switched_on_empty_does_not_promise_five_minutes():
    watch = bs.DrainWatch()
    said = [watch.step(37.1, 37.1, float(at)).words for at in range(20)]
    assert [words for words in said if words] == [bs.EMPTY_WORDS]


def test_a_wobble_around_the_mark_is_said_once():
    watch = bs.DrainWatch()
    assert watch.step(37.8, 37.84, 0.0).words == bs.WARNINGS[0][1]
    assert [watch.step(volts, volts, 1.0) for volts in (37.95, 37.84, 38.1, 37.8)] == [bs.Advice()] * 4
