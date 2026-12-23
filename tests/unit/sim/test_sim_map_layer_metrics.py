"""Записи проездов → планки ADR-0169 §7.2 (#4369): каждая планка и держится, и проваливается."""

from __future__ import annotations

import numpy as np
import pytest
from rob_box_nav_common import map_layer_status
from rob_box_nav_common.map_layer_status import CONFIRMED, GONE, STALE
from rob_box_sim.geometry2d import Pose2D
from rob_box_sim.loc_metrics import Sample
from rob_box_sim.map_layer_lap import Lap
from rob_box_sim.map_layer_metrics import evaluate, main, report
from rob_box_sim.map_layer_scene import furnished
from rob_box_sim.truth_detections import IMAGE_WIDTH, Sight, View

SCENE = furnished()
PLACES = {box.name: (box.cx, box.cy) for box in SCENE.boxes if box.name in SCENE.classes}
CHAIR, DESK, OTHER_DESK = "room_203_chair", "room_204_desk", "room_210_desk"
STANDING = {CHAIR: CONFIRMED, DESK: CONFIRMED, OTHER_DESK: CONFIRMED}
#: Стол вдоль x — 1,4 м: до края от середины 0,7 м.
DESK_HALF_M = 0.7


def _item(name, state=CONFIRMED, item_id=None, dx=0.0, **times):
    x, y = PLACES[name]
    seen = {"first_seen": 1.0, "last_seen": 1.0, "last_missed": None, **times}
    return {
        "item_id": item_id or name,
        "class_name": SCENE.classes[name],
        "state": state,
        "x": x + dx,
        "y": y,
        **seen,
    }


def _lap(scenario, *messages, **fields):
    """Проезд, за который слой рассказал это: сообщение — список предметов."""
    lap = Lap(scenario, **fields)
    for items in messages:
        lap.heard(map_layer_status.payload(0.0, "building", True, "", items))
    return lap


def _told(states):
    return [_item(name, state) for name, state in states.items()]


def _failed(*laps):
    """Что не прошло в последнем сценарии."""
    last = laps[-1].scenario
    return [row.what for scenario, row in evaluate(laps) if scenario == last and not row.ok]


BEFORE = _lap("S1", _told(STANDING), shown=dict.fromkeys(STANDING, 7))


# ── S1 ───────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize(
    "items, failed",
    [
        ([], []),
        ([_item(DESK, item_id="twin")], ["двойников"]),
        ([_item(DESK, item_id="ghost", dx=DESK_HALF_M + 1.1)], ["ложных предметов"]),
    ],
    ids=["exact", "twin", "ghost"],
)
def test_first_lap(items, failed):
    assert _failed(_lap("S1", _told(STANDING) + items, shown=dict.fromkeys(STANDING, 7))) == failed


def test_first_lap_measures_the_place_to_the_edge_of_the_item():
    items = [_item(DESK), _item(OTHER_DESK, dx=DESK_HALF_M + 0.31)]
    [(_, place), *_] = evaluate([_lap("S1", items)])
    assert (place.what, place.got, place.ok) == ("ошибка места, p95", "0.31 м", False)


def test_first_lap_counts_only_items_shown_long_enough():
    lap = _lap("S1", [_item(DESK)], shown={DESK: 7, OTHER_DESK: 6})
    assert _failed(lap) == []
    lap.shown[OTHER_DESK] = 7
    assert _failed(lap) == ["найдено из показанных"]


def test_empty_layer_passes_nothing():
    assert _failed(_lap("S1", shown=dict.fromkeys(STANDING, 7))) == ["ошибка места, p95", "найдено из показанных"]


# ── S2 ───────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize(
    "items, failed",
    [
        (_told(STANDING), []),
        ([*_told({CHAIR: CONFIRMED, DESK: CONFIRMED}), _item(OTHER_DESK, item_id="new")], ["те же ``item_id``"]),
        (_told({**STANDING, OTHER_DESK: STALE}), ["те же ``item_id``"]),
        ([*_told(STANDING), _item(DESK, item_id="twin")], ["двойников"]),
    ],
    ids=["same", "found anew", "aged", "twin"],
)
def test_restart(items, failed):
    assert _failed(BEFORE, _lap("S2", items)) == failed


def test_restart_of_an_empty_layer_is_not_a_pass():
    assert _failed(_lap("S1"), _lap("S2")) == ["те же ``item_id``"]


# ── S3 ───────────────────────────────────────────────────────────────────────────────────────


def _drives(*states, **fields):
    return [_lap("S3", _told({**STANDING, **one}), **fields) for one in states]


def test_chair_ages_at_once_and_desk_by_the_third_lap():
    states = {CHAIR: STALE}, {CHAIR: GONE}, {CHAIR: GONE, DESK: STALE}
    assert _failed(BEFORE, *_drives(*states, without=[CHAIR, DESK])) == []


@pytest.mark.parametrize(
    "states, extra",
    [
        (({}, {CHAIR: STALE}), []),
        (({CHAIR: STALE}, {}), ["ложных предметов"]),
        (({}, {}), ["ложных предметов"]),
    ],
    ids=["too late", "came back", "never"],
)
def test_chair_that_does_not_age_in_time_fails(states, extra):
    failed = _failed(BEFORE, *_drives(*states, without=[CHAIR]))
    assert failed == [f"``{CHAIR}``: на старом месте не стоит", *extra]


def test_item_that_was_not_on_the_map_cannot_be_judged():
    before = _lap("S1", _told({DESK: CONFIRMED}))
    drives = [_lap("S3", _told({DESK: CONFIRMED}), without=[CHAIR])]
    assert _failed(before, *drives) == [f"``{CHAIR}``: на старом месте не стоит"]


def test_moved_desk_must_be_found_on_the_new_place():
    moved = {"moved": {DESK: [0.0, 2.0]}}
    states = dict.fromkeys((DESK,), STALE)
    here = {**_item(DESK, item_id="new"), "y": PLACES[DESK][1] + 2.0}
    assert _failed(BEFORE, _lap("S3", [*_told({**STANDING, **states}), here], **moved)) == []
    assert _failed(BEFORE, *_drives(states, **moved)) == [f"``{DESK}``: стоит на новом месте"]


@pytest.mark.parametrize("last", [{}, {OTHER_DESK: STALE}], ids=["and came back", "for good"])
def test_untouched_item_must_never_age(last):
    states = {CHAIR: STALE, OTHER_DESK: STALE}, {CHAIR: STALE, **last}
    assert _failed(BEFORE, *_drives(*states, without=[CHAIR])) == ["состарено из нетронутых"]


def test_untouched_item_must_not_be_lost():
    lap = _lap("S3", _told({CHAIR: STALE, DESK: CONFIRMED}), without=[CHAIR])
    assert _failed(BEFORE, lap) == ["состарено из нетронутых"]


# ── S4 ───────────────────────────────────────────────────────────────────────────────────────

HERE, THERE = (30.0, 0.0, 0.0), (45.0, 0.0, 0.0)
#: До t=2 робот знает, где он; с t=3 стоит в другом месте, а думает, что в прежнем; с t=5 нашёл себя.
KIDNAP = [
    Sample(1.0, HERE, HERE),
    Sample(2.0, HERE, HERE),
    Sample(3.0, THERE, HERE),
    Sample(4.0, THERE, HERE),
    Sample(5.0, THERE, THERE),
]


@pytest.mark.parametrize(
    "item, failed",
    [
        (_item(DESK, last_seen=5.0), []),
        (_item(DESK, last_seen=3.0), ["вкладов и промахов по ним"]),
        (_item(DESK, last_missed=4.0), ["вкладов и промахов по ним"]),
        (_item(DESK, item_id="new", first_seen=4.0, last_seen=5.0), ["новых предметов по ним"]),
        (_item(DESK, state=STALE, last_missed=5.0), ["состарено из стоявших"]),
    ],
    ids=["after it found itself", "seen", "missed", "born", "aged"],
)
def test_kidnap(item, failed):
    others = _told({CHAIR: CONFIRMED, OTHER_DESK: CONFIRMED})
    told = [*others, item] if item["item_id"] == DESK else [*_told(STANDING), item]
    assert _failed(BEFORE, _lap("S4", told, samples=KIDNAP)) == failed


def test_kidnap_that_did_not_happen_is_not_a_pass():
    assert _failed(BEFORE, _lap("S4", _told(STANDING), samples=KIDNAP[:2])) == ["кадров с неверной позой"]


# ── Записи ───────────────────────────────────────────────────────────────────────────────────


def test_scenario_is_compared_with_the_one_before_it():
    first = _lap("S1", _told({DESK: CONFIRMED}))
    kidnap = _lap("S4", _told({DESK: CONFIRMED, OTHER_DESK: STALE}), samples=KIDNAP)
    assert _failed(first, kidnap) == []
    assert _failed(first, _lap("S2", _told({DESK: CONFIRMED, OTHER_DESK: CONFIRMED})), kidnap) == [
        "состарено из стоявших"
    ]


def test_saved_laps_give_the_same_table(tmp_path, capsys):
    laps = [BEFORE, _lap("S4", _told(STANDING), samples=KIDNAP), *_drives({CHAIR: STALE}, without=[CHAIR])]
    for number, lap in enumerate(laps):
        lap.save(tmp_path / f"{number:02d}-{lap.scenario}.json")
    assert main([str(tmp_path)]) == 0
    table = capsys.readouterr().out.strip()
    assert table == report(evaluate(laps))
    assert [line.split("|")[1].strip() for line in table.splitlines()[2:]].count("S4") == 4


def test_failed_bar_or_no_laps_fail_the_run(tmp_path, capsys):
    assert main([str(tmp_path)]) == 1
    _lap("S1", shown={DESK: 5}).save(tmp_path / "01-s1.json")
    assert main([str(tmp_path)]) == 1
    assert "✗" in capsys.readouterr().out


def test_item_is_shown_when_it_is_whole_and_where_the_layer_expects_it():
    lap = Lap("S1")
    for share, depth_m in ((1.0, 2.0), (0.5, 2.0), (1.0, 0.9), (1.0, 4.1)):
        sight = Sight(DESK, SCENE.classes[DESK], IMAGE_WIDTH / 2, 100.0, depth_m, share)
        lap.saw(1.0, Pose2D(0.0, 0.0), None, View((sight,), np.empty(0)))
    assert lap.shown == {DESK: 1}


def test_foreign_message_is_an_error():
    with pytest.raises(ValueError, match=map_layer_status.TOPIC):
        Lap("S1").heard('{"v": 999}')
