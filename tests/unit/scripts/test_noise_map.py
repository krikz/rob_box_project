"""scripts/survey/noise_map.py: журнал звуков робота - в карту шума и «что изменилось». Квартира и шум выдуманы."""

from __future__ import annotations

import ast
import importlib.util
import math
import sqlite3
import sys
from datetime import datetime
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "scripts" / "survey" / "noise_map.py"
spec = importlib.util.spec_from_file_location("noise_map", SCRIPT)
noise = importlib.util.module_from_spec(spec)
sys.modules["noise_map"] = noise
spec.loader.exec_module(noise)

NOON = datetime(2027, 1, 20, 12, 0).timestamp()
DAY = noise.DAY_S


def minute(level: float, x: float = 1.0, y: float = 1.0, at: float = NOON, **sounds: float):
    return noise.Minute(at, x, y, level, sounds)


def journal(path: Path, rows, sounds: str = "{}") -> Path:
    """Журнал с теми колонками, что нужны рисовальщику: ``(карта, когда, x, y, дБА от полной шкалы)``, в минуте 12 отрезков."""
    with sqlite3.connect(path) as base:
        base.execute(
            "CREATE TABLE sounds (map_id TEXT, t_end REAL, robot_x REAL, robot_y REAL, level_dba REAL, clips INTEGER, sounds TEXT)"
        )
        base.executemany("INSERT INTO sounds VALUES (?, ?, ?, ?, ?, 12, ?)", [(*row, sounds) for row in rows])
    base.close()
    return path


def test_loudness_adds_powers_not_decibels() -> None:
    assert noise.loudness([60.0, 60.0]) == pytest.approx(60.0)
    assert noise.loudness([60.0, 30.0]) == pytest.approx(57.0, abs=0.05), "минута пылесоса и минута тишины"


def test_minutes_of_one_place_are_one_place() -> None:
    found = noise.places([minute(40.0), minute(40.0, x=1.2), minute(50.0, x=4.0)])
    assert [(place.minutes, round(place.level_dba)) for place in found] == [(2, 40), (1, 50)]
    assert found[0].x == pytest.approx(1.1)


@pytest.mark.parametrize(("hour", "night"), [(6, True), (7, False), (22, False), (23, True)])
def test_night_is_from_eleven_to_seven(hour: int, night: bool) -> None:
    assert minute(40.0, at=datetime(2027, 1, 20, hour, 30).timestamp()).night is night


def week(until: float, fridge: float):
    """Неделя у кухни и в зале: холодильник гудит треть времени, по вечерам телевизор; робот стоит по часу то там, то там."""
    minutes = []
    for number in range(7 * 24 * 12):
        at = until - (number + 1) * 300.0
        hour = datetime.fromtimestamp(at).hour
        if (number // 12) % 2:
            minutes.append(minute(fridge if number % 3 == 0 else 30.0, x=9.0, at=at))
        else:
            minutes.append(minute(62.0 if 19 <= hour < 22 else 44.0, x=2.0, at=at))
    return minutes


def test_a_fridge_that_began_to_hum_is_found_day_and_night() -> None:
    found = noise.changes(week(NOON - 7 * DAY, fridge=36.0), week(NOON, fridge=42.0))
    assert [(round(place.x), round(by), night) for place, by, night in found] == [(9, 6, False), (9, 6, True)]
    place, by, night = found[1]
    assert noise.said(place, by, night).startswith("(9.0, 1.0) ночью стало громче на 6 дБ: 42 дБА")


def test_an_hour_is_compared_with_the_same_hour() -> None:
    """На прошлой неделе робот стоял в зале по утрам, на этой - вечером у телевизора: это не перемена."""
    morning, evening = (datetime(2027, 1, 20, hour).timestamp() for hour in (9, 20))
    before = [minute(40.0, at=morning - 8 * DAY + number * 60) for number in range(30)]
    after = [minute(62.0, at=evening - DAY + number * 60) for number in range(30)]
    assert noise.changes(before, after) == []


def test_a_couple_of_minutes_is_not_enough_to_judge() -> None:
    assert noise.changes([minute(30.0, at=NOON - 8 * DAY)] * 2, [minute(60.0)] * 20) == []


def test_reads_the_last_map_and_only_the_asked_days(tmp_path: Path) -> None:
    rows = [("мастерская", NOON - 9 * DAY, 0.0, 0.0, -80.0), ("дом", NOON - 8 * DAY, 1.0, 1.0, -80.0), ("дом", NOON - DAY, 1.0, 1.0, -75.0)]
    path = journal(tmp_path / "sounds.db", rows)
    (one,) = noise.read(path, NOON - 7 * DAY, NOON, zero=123.0)
    assert one.level_dba == pytest.approx(48.0)


def test_a_place_is_named_after_what_sounds_there_often() -> None:
    sink = [minute(50.0, вода=1.0)] * 3 + [minute(40.0, лай=0.5)] + [minute(40.0)] * 16
    door = [minute(40.0, x=6.0, лай=0.5)] + [minute(40.0, x=6.0)] * 19
    assert [place.who for place in noise.places(sink + door)] == ["вода", ""]
    assert noise.sounded(sink) == [("вода", 3.0), ("лай", 0.5)]


def test_names_are_told_place_by_place(tmp_path: Path, capsys) -> None:
    rows = [("дом", NOON - 60.0 * number, 1.0, 1.0, -75.0) for number in range(1, 9)]
    path = journal(tmp_path / "sounds.db", rows, sounds='{"water": 6, "bark": 1}')
    assert noise.main(["names", str(path), "--until", str(NOON)]) == 0
    assert capsys.readouterr().out == "(1.0, 1.0): вода - 4 мин, лай - 1 мин\n"


def test_colour_goes_from_green_to_dark_red() -> None:
    assert noise.colour(20.0) == noise.STEPS[0][1] and noise.colour(90.0) == noise.STEPS[-1][1]
    red, green, _blue = noise.colour(45.0)
    assert red > 150 and green > 150, "между «норма» и «разговор» - жёлтый"


def test_draws_day_and_night(tmp_path: Path) -> None:
    pytest.importorskip("numpy")
    pillow = pytest.importorskip("PIL.Image")
    night = datetime(2027, 1, 20, 2, 0).timestamp()
    rows = [("дом", at, x, 1.0, level) for at, level in ((NOON - 60, -75.0), (night, -90.0)) for x in (1.0, 3.0)]
    out = tmp_path / "noise.png"
    path = journal(tmp_path / "sounds.db", rows)
    assert noise.main(["draw", str(path), "--out", str(out), "--until", str(NOON)]) == 0
    with pillow.open(out) as picture:
        assert picture.width >= 1180 and picture.height > 200


def test_an_empty_journal_says_so(tmp_path: Path, capsys) -> None:
    path = journal(tmp_path / "sounds.db", [])
    assert noise.main(["changes", str(path), "--until", str(NOON)]) == 1
    assert "пусто" in capsys.readouterr().err


def test_the_robot_writes_the_columns_this_script_reads() -> None:
    """Журнал пишет ``rob_box_mcp_tools.sounds_store``: переименуют колонку там - узнаем здесь."""
    source = (ROOT / "src" / "rob_box_mcp_tools" / "rob_box_mcp_tools" / "sounds_store.py").read_text(encoding="utf-8")
    values = {
        node.targets[0].id: ast.literal_eval(node.value)
        for node in ast.parse(source).body
        if isinstance(node, ast.Assign) and node.targets[0].id in ("COLUMNS", "TABLE", "FILE_NAME")
    }
    assert values["TABLE"] == "sounds" and values["FILE_NAME"] == "sounds.db"
    assert {"map_id", "t_end", "robot_x", "robot_y", "level_dba", "clips", "sounds"} <= set(values["COLUMNS"])
    assert math.isclose(noise.ZERO_DBA, 123.0)


def test_every_sound_the_robot_knows_has_a_word() -> None:
    source = (ROOT / "src" / "rob_box_voice" / "rob_box_voice" / "core" / "sound_tags.py").read_text(encoding="utf-8")
    (table,) = [node.value for node in ast.parse(source).body if isinstance(node, ast.AnnAssign) and node.target.id == "SOUNDS"]
    assert {key.value for key in table.keys} | {"chirp"} == set(noise.WORDS), "редкий писк узнаёт не модель, а core/chirp.py"
