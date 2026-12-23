"""Старение Предметов: промах, новый проезд, возвращение, подозрение на локализацию (ADR-0169 §2.3–2.4, #4369)."""

from __future__ import annotations

import math

import pytest

from rob_box_perception.map_layer import CANDIDATE, CONFIRMED, GONE, STALE, Blocker

from .scene import Room, free_grid, kinds, pose

#: Два места, откуда видно всё, что стоит у (2…3; 0).
NEAR = pose(0.0, 0.0)
SIDE = pose(0.0, 0.8, -10.0)
#: Спиной к предметам, дальше полутора метров от них обоих.
AWAY = pose(-1.6, 0.0, 180.0)


def _misses(room: Room, *names: str) -> list:
    return [room.item(name).misses for name in names]


def _room(*names: str, grid=None) -> Room:
    """Комната, где предметы уже подтверждены: стоят в ряд поперёк взгляда."""
    room = Room(grid=grid)
    for index, name in enumerate(names):
        room.put(name, 2.8, 1.0 * (index - (len(names) - 1) / 2.0))
    room.drive_by(NEAR, SIDE)
    assert {room.state(name) for name in names} == {CONFIRMED}
    return room


def test_couch_taken_away_goes_stale_then_gone():
    room = _room("couch")
    room.take("couch")
    history = [kinds(room.drive_by(camera)) for camera in (NEAR, SIDE) * 3]
    assert history == [[], [], ["stale"], [], [], ["gone"]]


def test_chair_goes_after_one_pass():
    room = _room("chair")
    room.take("chair")
    assert [kinds(room.drive_by(camera)) for camera in (NEAR, SIDE)] == [["stale"], ["gone"]]


def test_standing_before_an_empty_place_is_one_miss():
    room = _room("couch")
    room.take("couch")
    room.drive_by(NEAR, frames=3000)
    assert (room.state("couch"), room.item("couch").misses) == (CONFIRMED, 1)


def test_two_looks_in_a_row_are_one_pass():
    room = _room("couch")
    room.take("couch")
    room.drive_by(NEAR, SIDE)
    assert room.item("couch").misses == 1


def test_the_same_route_every_day_ages_too():
    """Место промаха каждый раз то же, но робот уезжал: это новый проезд."""
    room = _room("couch")
    room.take("couch")
    history = [kinds(room.drive_by(camera)) for camera in (NEAR, AWAY) * 3]
    assert history == [[], [], [], [], ["stale"], []]


def test_looking_aside_is_not_a_new_pass():
    room = _room("couch")
    room.take("couch")
    for _ in range(5):
        room.drive_by(NEAR, pose(-1.4, 0.0, 90.0))
    assert (room.state("couch"), room.item("couch").misses) == (CONFIRMED, 1)


def test_time_alone_ages_nothing():
    room = _room("chair")
    room.take("chair")
    for _ in range(20):
        room.drive_by(pose(0.0, 0.0, 180.0), pose(-1.0, 0.0, 120.0))
    assert room.state("chair") == CONFIRMED


def test_short_blindness_of_the_detector_is_not_a_miss():
    """Замер мастерской: самая длинная серия пропусков стула на месте — 6 кадров."""
    room = _room("chair")
    for _ in range(10):
        room.drive_by(NEAR, frames=8, blind=True)
        room.look(NEAR, frames=1)
    assert room.state("chair") == CONFIRMED


@pytest.mark.parametrize(
    "frame_sec, frames, noticed",
    [(0.2, 11, False), (0.2, 14, True), (0.5, 5, False), (0.5, 6, True), (1.0, 4, False), (1.0, 5, True)],
)
def test_a_miss_takes_both_frames_and_seconds(frame_sec, frames, noticed):
    """Детектор на роботе отдаёт 2 кадра в секунду, стенд — 5, и один кадр может пропасть."""
    room = _room("chair")
    room.take("chair")
    room.drive_by(NEAR, frames=1)
    room.frame_sec = frame_sec
    room.look(NEAR, frames=frames)
    assert (room.state("chair") == STALE) is noticed


def _ages(room: Room, camera=NEAR, **how) -> bool:
    """Стул убрали: заметит ли это такой проезд."""
    room.take("chair")
    room.drive_by(camera, **how)
    return room.state("chair") == STALE


def test_the_plain_pass_is_noticed():
    assert _ages(_room("chair"))


@pytest.mark.parametrize(
    "blocker, hides",
    [
        (Blocker(0.0, 0.2, 1.5), True),
        (Blocker(0.0, 0.2, 3.0), True),
        (Blocker(0.0, 0.2, 3.6), False),
        (Blocker(0.0, 0.2), True),
        (Blocker(0.5, 0.2, 1.5), False),
    ],
    ids=["спереди", "сидит на нём", "позади", "дальность неизвестна", "в стороне"],
)
def test_person_hides_the_place(blocker, hides):
    assert _ages(_room("chair"), blockers=(blocker,)) is not hides


@pytest.mark.parametrize("value", [100, -1], ids=["стена", "не снято"])
def test_place_behind_a_wall_or_unknown_floor_is_not_searched(value):
    room = _room("chair")
    room.grid = free_grid([(1.5, 0.05 * step, value) for step in range(-10, 11)])
    assert not _ages(room)


def test_cells_of_the_item_itself_do_not_hide_it():
    room = _room("chair")
    room.grid = free_grid([(2.5, 0.0, 100), (2.8, 0.0, 100)])
    assert _ages(room)


@pytest.mark.parametrize(
    "camera",
    [pose(0.0, 0.0, 28.0), pose(2.0, 0.0), pose(-1.5, 0.0)],
    ids=["у края поля", "вплотную", "далеко"],
)
def test_place_not_seen_whole_is_not_searched(camera):
    assert not _ages(_room("chair"), camera)


def test_smeared_frames_of_a_fast_turn_are_not_searched():
    room = _room("chair")
    room.take("chair")
    room.now += 60.0
    for step in range(60):
        room.look(pose(0.0, 0.0, 14.0 * math.sin(step)), frames=1)
    assert room.state("chair") == CONFIRMED


def test_part_of_the_item_at_the_edge_is_not_a_miss():
    """Диван сдвинули к краю кадра: рамка обрезана, место по ней неверно, но он тут."""
    camera = pose(0.0, 0.0, -20.0)
    room = _room("couch")
    room.put("couch", 2.8, 0.9)
    room.drive_by(camera)
    assert (room.item("couch").misses, room.item("couch").y) == (0, 0.0)
    room.take("couch")
    room.drive_by(camera)
    assert room.item("couch").misses == 1


def test_without_the_map_nothing_ages():
    room = _room("chair")
    room.grid = None
    assert not _ages(room)


def test_stale_item_seen_again_is_the_same_one():
    room = _room("chair")
    before = room.item("chair").item_id
    room.take("chair")
    room.drive_by(NEAR)
    room.put("chair", 2.8, 0.0)
    assert kinds(room.drive_by(SIDE)) == ["returned"]
    assert (room.item("chair").item_id, room.state("chair")) == (before, CONFIRMED)


def test_item_back_from_the_archive_keeps_its_id():
    """Диван увезли и вернули: это снова он — с прежним id, а значит, и с кличкой."""
    room = _room("couch")
    before = room.item("couch")
    room.take("couch")
    room.drive_by(*(NEAR, SIDE) * 3)
    for _ in range(5):
        room.drive_by(NEAR), room.drive_by(SIDE)
    assert room.state("couch") == GONE
    room.put("couch", 2.9, 0.1)
    assert kinds(room.drive_by(NEAR, SIDE)) == ["returned"]
    after = room.item("couch")
    assert (after.item_id, after.first_seen, after.state) == (before.item_id, before.first_seen, CONFIRMED)


def test_two_missing_things_put_the_pose_in_doubt():
    """Ни дивана, ни кровати, и ничего знакомого: скорее робот не там, чем вынесли обе вещи."""
    room = _room("couch", "bed")
    before = room.layer.items()
    room.take("couch", "bed")
    room.put("stranger", 2.8, 0.0, class_name="refrigerator")
    events = [event for camera in (NEAR, SIDE) * 4 for event in room.drive_by(camera)]
    assert kinds(events) == ["suspicion"]
    assert "couch" in events[0].detail and "bed" in events[0].detail
    assert room.layer.items() == before


def test_familiar_thing_ends_the_doubt():
    room = _room("couch", "bed", "tv")
    room.take("couch", "bed")
    with_tv = room.things.pop("tv")
    assert kinds(room.drive_by(NEAR)) == ["suspicion"]
    room.things["tv"] = with_tv
    assert kinds(room.drive_by(SIDE)) == ["trusted"]
    history = [event.kind for camera in (NEAR, SIDE) * 3 for event in room.drive_by(camera)]
    assert history.count("stale") == 2 and "suspicion" not in history


def test_misses_come_back_with_the_familiar_thing():
    """Мебель и правда переставили: поза была верна, и проезд не пропал даром. Стоянка — всё тот же один промах."""
    room = _room("couch", "bed", "tv")
    tv = room.things["tv"]
    room.take("couch", "bed", "tv")
    assert kinds(room.drive_by(NEAR)) == ["suspicion"]
    assert _misses(room, "couch", "bed") == [0, 0]
    room.things["tv"] = tv
    room.look(NEAR, frames=1)
    assert _misses(room, "couch", "bed") == [1, 1]
    room.look(NEAR, frames=300)
    assert _misses(room, "couch", "bed") == [1, 1]


def test_misses_of_a_lost_robot_do_not_come_back():
    room = _room("couch", "bed", "tv")
    tv = room.things["tv"]
    room.take("couch", "bed", "tv")
    assert kinds(room.drive_by(NEAR)) == ["suspicion"]
    room.layer.localization_restored()
    room.things["tv"] = tv
    room.look(NEAR, frames=1)
    assert _misses(room, "couch", "bed") == [0, 0]


def test_who_is_found_with_the_familiar_thing_is_not_missed():
    """Заслонявший ушёл: стул снова виден — он никуда не девался. Дивана как не было, так и нет."""
    room = _room("chair", "couch", "bed")
    before = dict(room.things)
    room.take("chair", "couch", "bed")
    assert kinds(room.drive_by(NEAR)) == ["stale", "suspicion", "returned"]
    room.things.update(chair=before["chair"], bed=before["bed"])
    assert kinds(room.look(NEAR, frames=1)) == ["trusted"]
    assert room.state("chair") == CONFIRMED
    assert _misses(room, "chair", "couch", "bed") == [0, 1, 0]


def test_chair_missed_in_doubt_goes_stale_with_the_trust():
    room = _room("chair", "couch", "bed")
    bed = room.things["bed"]
    room.put("tv", 2.0, 0.0)
    room.drive_by(NEAR, SIDE)
    room.take("chair", "couch", "bed", "tv")
    assert kinds(room.drive_by(NEAR)) == ["stale", "suspicion", "returned"]
    room.things["bed"] = bed
    assert kinds(room.look(NEAR, frames=1)) == ["trusted", "stale"]
    assert room.state("chair") == STALE


def test_known_thing_between_the_misses_leaves_no_doubt():
    room = _room("couch", "bed", "tv")
    room.take("couch", "bed")
    events = [event for camera in (NEAR, SIDE) * 3 for event in room.drive_by(camera)]
    assert kinds(events).count("stale") == 2 and "suspicion" not in kinds(events)


def test_doubt_does_not_last_forever():
    """Комнату и правда обставили заново: через десять минут слой верит глазам."""
    room = _room("couch", "bed")
    room.take("couch", "bed")
    history = [event.kind for camera in (NEAR, SIDE) * 12 for event in room.drive_by(camera)]
    assert history.count("suspicion") == 1 and history.count("trusted") == 1
    assert [room.state("couch"), room.state("bed")] != [CONFIRMED, CONFIRMED]


def test_misses_do_not_come_back_with_time():
    """Срок вышел, а знакомого так и не видно: верна ли была поза тогда, не узнать."""
    room = _room("couch", "bed")
    room.take("couch", "bed")
    assert kinds(room.drive_by(NEAR)) == ["suspicion"]
    room.now += 600.0
    assert kinds(room.look(NEAR, frames=1)) == ["trusted"]
    assert _misses(room, "couch", "bed") == [0, 0]


def test_nothing_is_added_in_doubt_until_the_position_is_found():
    room = _room("couch", "bed")
    room.take("couch", "bed")
    room.put("tv", -2.8, 0.0)
    back = pose(0.0, 0.0, 180.0)
    assert kinds(room.drive_by(NEAR)) == ["suspicion"]
    room.drive_by(back)
    assert "tv" not in {item.class_name for item in room.layer.items()}
    room.layer.localization_restored()
    room.drive_by(back)
    assert room.state("tv") == CANDIDATE


def test_moved_chairs_are_no_reason_for_doubt():
    room = Room()
    room.put("one", 2.8, 1.0, class_name="chair")
    room.put("two", 2.8, -1.0, class_name="chair")
    room.drive_by(NEAR, SIDE)
    room.take("one", "two")
    assert kinds(room.drive_by(NEAR)) == ["stale", "stale"]
