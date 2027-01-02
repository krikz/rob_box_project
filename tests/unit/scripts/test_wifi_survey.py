"""scripts/survey/wifi_survey.py: что робот слышал и где он был - в карту Wi-Fi.

Робот, эфир и ROS здесь не нужны: ответы ``wpa_cli`` записаны с платы Sound 30.12.2026 (адреса и имена заменены),
проезд выдуман.
"""

from __future__ import annotations

import base64
import importlib.util
import json
import math
import sys
import zlib
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[3] / "scripts" / "survey" / "wifi_survey.py"
spec = importlib.util.spec_from_file_location("wifi_survey", SCRIPT)
survey = importlib.util.module_from_spec(spec)
sys.modules["wifi_survey"] = survey
spec.loader.exec_module(survey)

ON_BOARD, HOME_NEAR, HOME_FAR, NEIGHBOUR = (f"02:00:00:00:00:0{index}" for index in range(1, 5))
NAMES = {ON_BOARD: "Робот", HOME_NEAR: "Дом", HOME_FAR: "Дом", NEIGHBOUR: "Соседи"}

BSS_REPLY = f"""bssid={ON_BOARD}
freq=2437
level=-26
age=0
ssid=Робот
bssid={HOME_NEAR}
freq=5660
level=-43
age=11
ssid=Дом
bssid={NEIGHBOUR}
freq=2412
level=-64
age=0
ssid=
"""


def sample(x: float, y: float, **levels: int):
    """Опрос в точке: уровни по именам констант."""
    keys = {"board": ON_BOARD, "near": HOME_NEAR, "far": HOME_FAR, "neighbour": NEIGHBOUR}
    return survey.Sample(x, y, 0.0, {keys[name]: level for name, level in levels.items()})


def test_bss_reply_is_split_into_access_points() -> None:
    heard = survey.parse_bss(BSS_REPLY)
    assert [(item.bssid, item.freq, item.level, item.age, item.ssid) for item in heard] == [
        (ON_BOARD, 2437, -26, 0, "Робот"),
        (HOME_NEAR, 5660, -43, 11, "Дом"),
        (NEIGHBOUR, 2412, -64, 0, ""),
    ]


@pytest.mark.parametrize("reply", ["", "FAIL\n", "id=5\n", "bssid=02:00:00:00:00:09\nfreq=2412\n"])
def test_broken_reply_gives_nothing(reply: str) -> None:
    assert survey.parse_bss(reply) == []


@pytest.mark.parametrize(
    ("pose", "since", "expected"),
    [
        ((0.0, 0.0, 0.0), 60.0, False),  # стоит
        ((0.3, 0.0, 0.0), 2.0, True),  # проехал
        ((0.3, 0.0, 0.0), 1.0, False),  # проехал, но прошлый ответ ещё не отличить от нового
        ((0.0, 0.0, math.radians(50)), 2.0, True),  # повернулся
        ((0.0, 0.0, 0.0), 301.0, True),  # давно стоит
    ],
)
def test_listens_when_the_robot_moved_turned_or_stood_long(pose, since: float, expected: bool) -> None:
    assert survey.should_listen(pose, (0.0, 0.0, 0.0), since) is expected


def test_first_place_is_always_listened() -> None:
    assert survey.should_listen((5.0, 5.0, 1.0), None, 0.0)


def test_turn_is_counted_across_the_half_circle() -> None:
    assert survey.turned(math.radians(179), math.radians(-179)) == pytest.approx(math.radians(2))


def test_network_takes_its_loudest_transmitter_and_silence_counts() -> None:
    samples = [sample(0, 0, near=-50, far=-70), sample(1, 0, far=-60), sample(2, 0, neighbour=-80)]
    assert [level for _x, _y, level in survey.network_levels(samples, NAMES, "Дом")] == [-50, -60, survey.SILENT_DBM]


def test_router_of_the_robot_itself_is_not_offered() -> None:
    samples = [sample(0, 0, board=-26, near=-50, neighbour=-80), sample(3, 0, board=-29, near=-66)]
    assert survey.loudest_networks(samples, NAMES, 5) == ["Дом", "Соседи"]


def test_colour_changes_smoothly_and_gets_worse() -> None:
    shades = [survey.colour(level) for level in range(-100, -29)]
    steps = [max(abs(a - b) for a, b in zip(first, second)) for first, second in zip(shades, shades[1:])]
    assert max(steps) <= 20
    assert shades[-1] == survey.SCALE_STEPS[0][1]
    assert shades[0] == survey.SCALE_STEPS[-1][1]


def test_share_of_the_way_good_for_video() -> None:
    samples = [sample(0, 0, near=-50), sample(1, 0, near=-67), sample(2, 0, near=-68)]
    points = survey.network_levels(samples, NAMES, "Дом")
    assert survey.good_share(points) == pytest.approx(2 / 3)


def test_colour_does_not_go_through_a_wall_or_far_from_the_track() -> None:
    np = pytest.importorskip("numpy")
    xs, ys = np.arange(0.0, 4.0, 0.1), np.arange(4.0, 0.0, -0.1)
    walls = np.zeros((len(ys), len(xs)), dtype=bool)
    walls[:, 20] = True  # стена при x = 2.0
    field = survey.spread([(1.6, 2.0, -60.0)], xs, ys, walls, reach_m=0.9)
    row = int(np.argmin(abs(ys - 2.0)))
    assert field[row, 16] == pytest.approx(-60.0)
    assert field[row, 9] == pytest.approx(-60.0)
    assert math.isnan(field[row, 5])  # дальше 0,9 м
    assert math.isnan(field[row, 20]) and math.isnan(field[row, 23])  # стена и за стеной


def test_record_is_drawn(tmp_path: Path, capsys: pytest.CaptureFixture) -> None:
    pytest.importorskip("numpy")
    pytest.importorskip("PIL")
    cells = base64.b64encode(zlib.compress(bytes(40 * 30))).decode("ascii")
    grid = {"width": 40, "height": 30, "resolution": 0.1, "origin": [0.0, 0.0, 0.0], "cells": cells}
    lines = [{"t": 0, "map": grid}]
    for index in range(8):
        heard = [[HOME_NEAR, 2412, -50 - 4 * index, "Дом"], [ON_BOARD, 2437, -26, "Робот"]]
        lines.append({"t": index, "pose": [0.4 * index, 1.5, 0.0], "heard": heard})
    record = tmp_path / "wifi.jsonl"
    record.write_text("\n".join(json.dumps(line, ensure_ascii=False) for line in lines), encoding="utf-8")
    picture = tmp_path / "wifi.png"
    assert survey.main(["draw", str(record), "--out", str(picture), "--title", "Проба"]) == 0
    assert picture.read_bytes().startswith(b"\x89PNG")
    assert "опросов 8, сетей 1" in capsys.readouterr().out


@pytest.mark.parametrize(
    ("heard", "arguments", "reason"),
    [
        ([], [], "ни одного опроса"),
        ([[ON_BOARD, 2437, -26, "Робот"]], [], "роутер самого робота"),
        ([[HOME_NEAR, 2412, -60, "Дом"]], ["--network", "Нет такой"], "таких сетей в записи нет"),
    ],
)
def test_nothing_to_draw_is_said_aloud(tmp_path: Path, capsys, heard: list, arguments: list, reason: str) -> None:
    record = tmp_path / "wifi.jsonl"
    record.write_text(json.dumps({"t": 0, "pose": [0, 0, 0], "heard": heard}) + "\n" if heard else "", encoding="utf-8")
    assert survey.main(["draw", str(record), "--out", str(tmp_path / "wifi.png"), *arguments]) == 1
    assert reason in capsys.readouterr().err
