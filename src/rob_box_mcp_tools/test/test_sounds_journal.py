"""Журнал звуков (#7608): минута на одном месте - строка; на ходу и без карты ничего не пишется."""

import json
import math
import sqlite3

import pytest

from rob_box_nav_common import heard_status
from rob_box_nav_common.heard_status import HeardStatus
from rob_box_mcp_tools.sightings_runner import LazyStore
from rob_box_mcp_tools.sounds_runner import SECTORS, SoundsRunner, sectors_of
from rob_box_mcp_tools.sounds_store import SoundsStore


class Clock:
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now


class Shelf:
    """Хранилище в памяти."""

    def __init__(self, map_id="дом"):
        self.map_id = map_id
        self.rows = []

    def active_map_id(self):
        return self.map_id

    def add(self, map_id, row):
        self.rows.append((map_id, row))


def angles(at_deg):
    share = [0.0] * 180
    share[int(at_deg // 2)] = 1.0
    return tuple(share)


def stand(runner, clock, seconds, x=1.0, y=2.0, yaw=0.0, dba=-60.0, at_deg=90.0, sounds=()):
    """Робот стоит и слушает: поза раз в секунду, ухо - раз в пять."""
    for second in range(int(seconds)):
        clock.now += 1.0
        runner.on_pose(x, y, yaw)
        if second % 5 == 4:
            status = HeardStatus(clock.now, 4.0, dba, True, angles(at_deg), sounds)
            runner.on_heard(heard_status.payload(status))


@pytest.fixture
def desk():
    clock, shelf, lines = Clock(), Shelf(), []
    return clock, shelf, lines, SoundsRunner(shelf, lambda level, line: lines.append((level, line)), clock)


def test_a_minute_in_one_place_is_one_row(desk):
    clock, shelf, _, runner = desk
    stand(runner, clock, 65)
    ((map_id, row),) = shelf.rows
    assert map_id == "дом" and row["clips"] == 13
    assert (row["robot_x"], row["robot_y"]) == (1.0, 2.0)
    assert row["level_dba"] == row["quiet_dba"] == row["loud_dba"] == -60.0
    assert row["sectors"].index(max(row["sectors"])) == 9, "звук слева: 90 градусов - девятый кусок круга"
    assert row["t_end"] - row["t_start"] == pytest.approx(60.0, abs=5.0)


def test_loudness_is_averaged_as_noise_is_measured(desk):
    """Пятнадцать секунд пылесоса на минуту тишины - громкая минута: складываем мощности, а не децибелы."""
    clock, shelf, _, runner = desk
    stand(runner, clock, 50, dba=-70.0)
    stand(runner, clock, 15, dba=-30.0)
    row = shelf.rows[0][1]
    assert row["level_dba"] == pytest.approx(-30.0 + 10 * math.log10(3 / 13), abs=0.1)
    assert (row["quiet_dba"], row["loud_dba"]) == (-70.0, -30.0)


def test_what_sounded_is_counted(desk):
    """У раковины минута воды и один раз лай: по журналу видно, кто шумел, а не только сколько."""
    clock, shelf, _, runner = desk
    stand(runner, clock, 10, sounds=("bark", "water"))
    stand(runner, clock, 55, sounds=("water",))
    row = shelf.rows[0][1]
    assert row["sounds"] == {"water": 13, "bark": 2} and row["clips"] == 13


def test_a_moving_robot_hears_only_itself(desk):
    clock, shelf, _, runner = desk
    for step in range(120):
        clock.now += 1.0
        runner.on_pose(step * 0.3, 0.0, 0.0)
        runner.on_heard(heard_status.payload(HeardStatus(clock.now, 4.0, -40.0, True, angles(0.0))))
    runner.flush()
    assert shelf.rows == []


def test_a_new_place_is_a_new_row(desk):
    clock, shelf, _, runner = desk
    stand(runner, clock, 30)
    stand(runner, clock, 30, x=4.0)
    runner.flush()
    assert [row["robot_x"] for _, row in shelf.rows] == [1.0, 4.0]
    assert all(row["clips"] >= 4 for _, row in shelf.rows)


def test_an_unknown_place_is_not_written(desk):
    clock, shelf, lines, runner = desk
    runner.on_heard(heard_status.payload(HeardStatus(clock.now, 4.0, -40.0, True, angles(0.0))))
    runner.on_heard("не JSON")
    runner.flush()
    assert shelf.rows == []
    shelf.map_id = None
    stand(runner, clock, 130)
    assert shelf.rows == []
    assert len([line for level, line in lines if level == "warning"]) == 1, "об отсутствии карты - один раз"


def test_the_circle_is_cut_into_equal_parts():
    share = sectors_of(tuple([1 / 180] * 180))
    assert len(share) == SECTORS and all(part == pytest.approx(1 / SECTORS) for part in share)


def test_the_journal_lives_next_to_the_registry_and_forgets_the_old(tmp_path):
    registry = tmp_path / "waypoints.db"
    store = SoundsStore(str(registry), keep_days=10)
    assert store.active_map_id() is None, "реестра ещё нет - и карты нет"
    assert not registry.exists(), "чужую базу не заводим"
    with sqlite3.connect(registry) as conn:
        conn.execute("CREATE TABLE maps (map_id TEXT, is_active INTEGER, created_at REAL)")
        conn.execute("INSERT INTO maps VALUES ('дом', 1, 5.0)")
    conn.close()
    assert store.active_map_id() == "дом"
    clock = Clock()
    runner = SoundsRunner(store, lambda level, line: None, clock)
    stand(runner, clock, 65, sounds=("water",))
    assert store.minutes("дом", 0.0, clock.now + 1)[0]["sounds"] == {"water": 13}
    clock.now += 9 * 86400.0
    stand(runner, clock, 65, dba=-50.0)
    assert [row["level_dba"] for row in store.minutes("дом", 0.0, clock.now + 1)] == [-60.0, -50.0]
    clock.now += 5 * 86400.0
    stand(runner, clock, 65, dba=-40.0)
    rows = store.minutes("дом", 0.0, clock.now + 1)
    assert [row["level_dba"] for row in rows] == [-50.0, -40.0]
    assert len(rows[0]["sectors"]) == SECTORS and json.dumps(rows[0]["sectors"])
    assert store.minutes("дача", 0.0, clock.now + 1) == []


def test_a_base_that_does_not_open_stops_only_the_journal():
    lines = []

    def broken():
        raise sqlite3.OperationalError("нет места")

    clock = Clock()
    runner = SoundsRunner(LazyStore(broken, lambda level, line: lines.append(line), "звуков"), lambda level, line: None, clock)
    stand(runner, clock, 130)
    assert len(lines) == 1 and "журнала звуков" in lines[0]
