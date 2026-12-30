"""Вода, газ, жар и вставший кулер: когда робот говорит, что именно и когда молчит."""

import pytest

from rob_box_perception import hazard_watch as hw
from rob_box_perception.hazard_watch import HazardWatch, Reading
from rob_box_perception.sensor_hub import messages as m
from rob_box_perception.sensor_hub.session import HubSession

CLEAN = 30000


class Robot:
    """Показания раз в секунду и всё, что робот на них сказал и написал."""

    def __init__(self):
        self.watch = HazardWatch()
        self.now_s = 1000.0
        self.spoken = []
        self.written = []

    def live(self, seconds, **reading):
        """Прожить ``seconds`` с одними показаниями; вернуть (сказано, написано) за это время."""
        self.spoken, self.written = [], []
        for _ in range(seconds):
            self.now_s += 1.0
            for notice in self.watch.step(Reading(**reading), self.now_s):
                if notice.spoken is not None:
                    self.spoken.append(notice.spoken)
                if notice.written is not None:
                    self.written.append(notice.written)
        return self.spoken, self.written


@pytest.fixture
def robot():
    return Robot()


def air(raw=CLEAN, battery_c=25.0, heated_s=3600):
    return {'gas_raw': raw, 'gas_heated_s': heated_s, 'battery_c': battery_c}


def test_silence_while_all_is_well(robot):
    quiet = {'water': (False, False), 'fans_stalled': (False, False), **air()}
    assert robot.live(600, **quiet) == ([], [])


def test_silence_on_a_board_without_the_new_sensors(robot):
    """Прошивка старше 3.5 и плата без датчиков: нет показаний - нет и слов."""
    assert robot.live(600) == ([], [])


# ------------------------------------------------------------------ вода


def test_water_is_told_at_once_and_repeated_until_dry(robot):
    spoken, written = robot.live(1, water=(True, False))
    assert spoken == [hw.WATER_WORDS]
    assert len(written) == 1 and 'у батареи' in written[0]

    spoken, written = robot.live(250, water=(True, False))
    assert spoken == [hw.WATER_WORDS] * 2, 'раз в две минуты: первый раз могли не услышать'
    assert written == [], 'в чат - один раз'

    spoken, written = robot.live(300, water=(False, False))
    assert spoken == [] and written == ['💧 Внутри робота снова сухо.']


def test_second_wet_sensor_is_news(robot):
    robot.live(1, water=(True, False))
    _, written = robot.live(3, water=(True, True))
    assert len(written) == 1 and 'сзади' in written[0] and 'у батареи' not in written[0]


# ------------------------------------------------------------------ газ и жар


def test_a_smell_asks_to_look_and_does_not_scare(robot):
    robot.live(120, **air())
    spoken, written = robot.live(30, **air(raw=CLEAN - 3000))
    assert spoken == [hw.LEVEL_WORDS[hw.Level.SMELL]]
    assert len(written) == 1 and '25 °C' in written[0] and '−29' in written[0]


def test_perfume_that_goes_away_ends_with_a_calm_note(robot):
    robot.live(120, **air())
    robot.live(30, **air(raw=CLEAN - 3000))
    spoken, written = robot.live(90, **air())
    assert spoken == []
    assert len(written) == 1 and 'спокойно' in written[0] and 'не осмотрели' not in written[0]


def test_strong_gas_is_an_alarm_that_does_not_stop(robot):
    robot.live(120, **air())
    spoken, written = robot.live(60, **air(raw=CLEAN - 9000))
    assert set(spoken) == {hw.LEVEL_WORDS[hw.Level.DANGER]}
    assert len(spoken) in (3, 4), 'раз в двадцать секунд'
    assert len(written) == 1 and '112' in written[0]


def test_smell_with_heat_is_an_alarm(robot):
    robot.live(120, **air())
    spoken, _ = robot.live(10, **air(raw=CLEAN - 3000, battery_c=52.0))
    assert spoken == [hw.LEVEL_WORDS[hw.Level.DANGER]]


def test_smell_with_a_warming_battery_is_an_alarm(robot):
    robot.live(120, **air())
    said = []
    for second in range(40):
        said += robot.live(1, **air(raw=CLEAN - 3000, battery_c=25.0 + second * 0.1))[0]
    assert hw.LEVEL_WORDS[hw.Level.DANGER] in said


def test_battery_running_away_without_a_gas_sensor(robot):
    robot.live(60, battery_c=41.0)
    said = []
    for second in range(60):
        said += robot.live(1, battery_c=41.0 + second * 0.2)[0]
    assert hw.LEVEL_WORDS[hw.Level.DANGER] in said


def test_robot_that_came_from_the_frost_is_not_on_fire(robot):
    robot.live(60, battery_c=-5.0)
    for second in range(120):
        assert robot.live(1, battery_c=-5.0 + second * 0.2) == ([], [])


def test_hot_battery_asks_to_unplug_and_boiling_is_an_alarm(robot):
    robot.live(120, **air(battery_c=49.0))
    assert robot.live(20, **air(battery_c=50.5))[0] == [hw.LEVEL_WORDS[hw.Level.HOT]]
    assert robot.live(10, **air(battery_c=70.5))[0] == [hw.LEVEL_WORDS[hw.Level.DANGER]]


def test_after_danger_the_battery_must_be_looked_at(robot):
    robot.live(120, **air())
    robot.live(30, **air(raw=CLEAN - 9000, battery_c=60.0))
    robot.live(65, **air(battery_c=55.0))   # тревога сменилась «горячо»: об этом отдельно не говорим
    assert robot.written == []
    _, written = robot.live(65, **air(battery_c=45.0))
    assert len(written) == 1 and 'не осмотрели' in written[0]


def test_one_odd_reading_is_not_a_smell(robot):
    robot.live(120, **air())
    assert robot.live(4, **air(raw=CLEAN - 12000)) == ([], [])
    assert robot.live(120, **air()) == ([], [])


def test_warming_sensor_is_not_believed(robot):
    """Нагреватель датчика только включили: отсчёт падает и растёт сам."""
    assert robot.live(20, **air(raw=34000, heated_s=5)) == ([], [])
    assert robot.live(20, **air(raw=20000, heated_s=40)) == ([], [])
    assert robot.live(60, **air(raw=29500, heated_s=70)) == ([], [])


def test_slow_drift_of_the_sensor_is_not_a_smell(robot):
    """Датчик плывёт на тысячи за сутки: основа идёт за ним."""
    for hour in range(24):
        assert robot.live(3600, **air(raw=CLEAN - hour * 200)) == ([], [])


# ------------------------------------------------------------------ кулеры


def test_stalled_fan_is_named_once(robot):
    spoken, written = robot.live(300, fans_stalled=(True, False))
    assert len(spoken) == 1 and 'левый кулер' in spoken[0]
    assert len(written) == 1
    assert 'правый кулер' in robot_after_quiet(robot, fans_stalled=(False, True))[0]


def test_both_stalled_fans_are_worse(robot):
    spoken, _ = robot.live(5, fans_stalled=(True, True))
    assert spoken == ['Встали оба кулера. Выключите меня, пока я не перегрелся.']


def test_flickering_fan_does_not_flood_the_chat(robot):
    robot.live(1, fans_stalled=(True, False))
    for _ in range(100):
        assert robot.live(1, fans_stalled=(False, False)) == ([], [])
        assert robot.live(1, fans_stalled=(True, False)) == ([], [])


def robot_after_quiet(robot, **reading):
    robot.live(int(hw.FAN_QUIET_S), fans_stalled=(False, False))
    return robot.live(1, **reading)[0]


# ------------------------------------------------------------------ показания из обмена с платой


def test_reading_takes_the_battery_thermometer_and_the_stall_flags():
    session = HubSession()
    assert hw.reading_of(session) == Reading()
    session.hazard = m.Hazard((False, True), 29000, 90)
    session.temps = m.Temps((21.0, 22.0, 33.5, None, None, None, None, None), (None,) * 8)
    stalled = m.Fan(rpm=0, duty=200, automatic=True, stalled=True, failsafe=False)
    session.fans = m.Fans((stalled, stalled))
    assert hw.reading_of(session) == Reading((False, True), 29000, 90, 33.5, (True, True))
