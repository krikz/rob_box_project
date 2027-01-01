"""Надписи на карте (#7302): место, сторона, знакомая ли, сменили ли листок — и дорога от чтения до файла и темы."""

from __future__ import annotations

import json
import math
from dataclasses import replace

import pytest

from rob_box_perception.map_layer.model import Pose
from rob_box_perception.map_layer.signs import (
    NEW,
    READ_AGAIN,
    REPLACED,
    CameraTrack,
    Reading,
    Sighting,
    SignBoard,
    reading_of,
    same_text,
)

from .test_runner_4369 import DACHA, HOME, Node, node  # noqa: F401 - стенд слоя и его фикстура

STEP = Sighting("Осторожно, ступенька", "табличка на стене", 2.0, 0.0, math.pi, 0.4, 0.2)


def spot(ahead_m=2.0, right_m=0.0, slope=0.0, up_m=0.2):
    return {"ahead_m": ahead_m, "right_m": right_m, "up_m": up_m, "width_m": 0.4, "slope": slope}


def result(stamp=100.0, text="Осторожно, ступенька", **where):
    """Сообщение темы чтения."""
    row = {"text": text, "place": "табличка на стене", "box": [0.4, 0.4, 0.6, 0.6], "spot": spot(**where)}
    return json.dumps({"request_id": "read-1", "ok": True, "reason": "", "texts": [row], "stamp": stamp})


def track(*frames):
    seen = CameraTrack()
    for stamp, pose in frames or [(100.1, Pose(0.0, 0.0, 0.0))]:
        seen.put(stamp, pose)
    return seen


# --- место и сторона ---


@pytest.mark.parametrize(
    "camera, where, place, facing",
    [
        (Pose(0.0, 0.0, 0.0), spot(), (2.0, 0.0), 180.0),
        (Pose(0.0, 0.0, 0.0), spot(right_m=0.5), (2.0, -0.5), 180.0),
        (Pose(1.0, 1.0, math.pi / 2.0), spot(right_m=0.5), (1.5, 3.0), -90.0),
        # на метр вправо уходит на метр вдаль: читают её слева, со стороны (-1, -1)
        (Pose(0.0, 0.0, 0.0), spot(slope=1.0), (2.0, 0.0), -135.0),
        (Pose(0.0, 0.0, 0.0), spot(right_m=2.0, slope=None), (2.0, -2.0), 135.0),
    ],
    ids=["прямо", "правее", "камера смотрит на север", "повёрнута на 45°", "наклон не измерен"],
)
def test_a_sign_gets_its_place_and_side(camera, where, place, facing):
    body = json.loads(result())
    body["texts"][0]["spot"] = where
    reading = reading_of(json.dumps(body), track((100.1, camera)))
    (seen,) = reading.sightings
    assert (seen.x, seen.y) == pytest.approx(place)
    assert math.degrees(seen.facing) % 360.0 == pytest.approx(facing % 360.0)
    assert (seen.text, seen.place, seen.width_m, seen.up_m) == ("Осторожно, ступенька", "табличка на стене", 0.4, 0.2)
    assert (reading.stamp, reading.trouble) == (100.1, "")


@pytest.mark.parametrize(
    "message, seen, trouble",
    [
        (result(stamp=200.0), track(), "где стояла камера, неизвестно"),
        (
            result(),
            track((99.6, Pose(0, 0, 0)), (99.9, Pose(0.3, 0, 0))),
            "робот ехал, когда читал, а следующего кадра нет",
        ),
        (result(), track((99.8, Pose(0, 0, 0)), (100.3, Pose(0, 0, 0.5))), "робот поворачивал, когда читал"),
        (result(ahead_m=7.0), track(), "глубины у надписей нет"),
        (
            json.dumps(
                {"ok": True, "stamp": 100.0, "texts": [{"text": "Склад", "spot": {"trouble": "depth_invalid"}}]}
            ),
            track(),
            "глубины у надписей нет",
        ),
    ],
    ids=["кадр забыт", "ехал", "поворачивался", "далеко", "без глубины"],
)
def test_a_sign_without_a_place_says_why(message, seen, trouble):
    reading = reading_of(message, seen)
    assert (reading.sightings, reading.trouble) == ((), trouble)


@pytest.mark.parametrize("stamp, ahead", [(99.8, 0.0), (99.9, 0.05), (100.0, 0.1), (100.3, 0.25)])
def test_a_sign_read_on_the_way_gets_the_place_of_its_own_frame(stamp, ahead):
    """Робот ехал 0,5 м/с: кадр чтения - между двумя кадрами детектора, и камера - между двумя их местами."""
    seen = track((99.8, Pose(0.0, 0.0, 0.0)), (100.3, Pose(0.25, 0.0, 0.0)), (100.8, Pose(0.5, 0.0, 0.0)))
    reading = reading_of(result(stamp=stamp), seen)
    assert reading.sightings[0].x == pytest.approx(2.0 + ahead)
    assert reading.stamp in (99.8, 100.3), "ворота знают только кадры детектора"


@pytest.mark.parametrize(
    "message",
    ["{", "[]", json.dumps({"ok": False, "reason": "busy"}), json.dumps({"ok": True, "texts": [], "stamp": 1.0})],
    ids=["обрывок", "не запись", "отказ", "надписей нет"],
)
def test_nothing_read_is_not_a_reading(message):
    assert reading_of(message, track()) is None


# --- доска ---


def put(board, *sightings, at=100.0):
    return [event.kind for event in board.put(Reading(at, sightings))]


def test_the_same_sign_read_twice_is_one_sign():
    """Место уточняется, номер прежний; одну букву модель может прочесть иначе."""
    board = SignBoard()
    assert put(board, STEP) == [NEW]
    (first,) = board.signs()
    again = replace(STEP, text="Осторожно ступеньки", x=2.4, facing=3.0)
    assert put(board, again, at=160.0) == [READ_AGAIN]
    (sign,) = board.signs()
    assert (sign.sign_id, sign.reads, sign.first_read, sign.last_read) == (first.sign_id, 2, 100.0, 160.0)
    assert sign.x == pytest.approx(2.2) and sign.text == "Осторожно ступеньки" and sign.facing == 3.0


@pytest.mark.parametrize(
    "one, other, same",
    [
        ("Осторожно, ступенька", "ОСТОРОЖНО СТУПЕНЬКА", True),
        ("Щётки", "Щетки", True),
        ("Каб. 312", "Каб. 313", False),
        ("Кабинет заведующего 312", "Кабинет заведующего 313", False),
        ("Склад", "Аптечка", False),
    ],
)
def test_letters_may_differ_and_numbers_may_not(one, other, same):
    assert same_text(one, other, 0.85) is same


def test_the_same_words_elsewhere_are_another_sign():
    board = SignBoard()
    assert put(board, STEP, replace(STEP, x=4.0)) == [NEW, NEW]
    assert put(board, replace(STEP, x=4.1)) == [READ_AGAIN]
    assert sorted(sign.reads for sign in board.signs()) == [1, 2]


@pytest.mark.parametrize("partly", ["Каб. 31?", "?б. 3?2", "Кабин?"])
def test_a_letter_not_made_out_does_not_erase_the_sign(partly):
    """В этот раз разобрал не всё: табличка та же, и прочитанный раньше номер остаётся."""
    board = SignBoard()
    put(board, replace(STEP, text="Каб. 312"))
    assert put(board, replace(STEP, text=partly), at=160.0) == [READ_AGAIN]
    assert [(sign.text, sign.reads) for sign in board.signs()] == [("Каб. 312", 2)]


def test_a_number_read_from_afar_gets_its_caption_and_keeps_it():
    """Издали робот прочёл номер, вблизи - и подпись, потом снова один номер: надпись та же, подпись остаётся."""
    board = SignBoard()
    number, whole = replace(STEP, text="201"), replace(STEP, text="201 АУДИТОРИЯ", up_m=0.16)
    assert [put(board, one) for one in (number, whole, number)] == [[NEW], [READ_AGAIN], [READ_AGAIN]]
    [sign] = board.signs()
    assert (sign.text, sign.reads) == ("201 АУДИТОРИЯ", 3)
    assert put(board, replace(STEP, text="207")) == [NEW, REPLACED], "другой номер - другая табличка"


def test_the_sign_is_read_to_the_end_next_time():
    board = SignBoard()
    put(board, replace(STEP, text="Каб. 31?"))
    assert put(board, replace(STEP, text="Каб. 312"), at=160.0) == [READ_AGAIN]
    assert [sign.text for sign in board.signs()] == ["Каб. 312"]


def test_a_new_sheet_takes_the_place_of_the_old_one():
    board = SignBoard()
    put(board, STEP)
    assert put(board, replace(STEP, text="Ступеньку починили", x=2.1), at=500.0) == [NEW, REPLACED]
    assert [sign.text for sign in board.signs()] == ["Ступеньку починили"]


@pytest.mark.parametrize(
    "neighbour",
    [
        replace(STEP, text="Каб. 312", up_m=0.5),
        replace(STEP, text="Каб. 312", facing=0.0),
        replace(STEP, text="Каб. 312", y=0.5),
    ],
    ids=["выше", "с другой стороны двери", "рядом"],
)
def test_neighbours_do_not_push_each_other_out(neighbour):
    board = SignBoard()
    put(board, STEP)
    assert put(board, neighbour, at=500.0) == [NEW]
    assert len(board.signs()) == 2


def test_the_board_forgets_what_was_read_long_ago():
    board = SignBoard()
    limit = board._params.max_signs
    for number in range(limit + 3):
        put(board, replace(STEP, text=f"Полка {number}", x=2.0 * number), at=float(number))
    assert len(board.signs()) == limit and board.signs()[0].text == "Полка 3"


# --- дорога до темы и файла ---


def read(node: Node, text="Осторожно, ступенька", think_s=8.0, link=True, **where) -> None:  # noqa: F811
    """Робот стоит и читает: кадр, модель думает ``think_s``, приходит итог."""
    node.now += 0.5  # кадр снят после последней привязки: верна ли его поза, скажет следующая
    stamp = node.now
    node.frame(link=False)
    for _ in range(round(think_s * 2.0)):
        node.frame(link=False)
        node.wait(0.3)
    node.runner.on_reading(result(stamp, text, **where))
    node.wait()
    if link:
        node.frame()


def test_a_sign_goes_to_the_topic_and_survives_a_restart(node, tmp_path):  # noqa: F811
    node.localize()
    read(node)
    (sign,) = node.said[-1]["signs"]
    assert (sign["text"], sign["place"], sign["reads"]) == ("Осторожно, ступенька", "табличка на стене", 1)
    assert (sign["x"], sign["y"]) == pytest.approx((2.0, 0.0))
    assert "новая надпись: табличка на стене в (2.00, 0.00)" in node.told("info")
    node.runner.stop()
    reborn = Node(tmp_path)
    reborn.wait()
    assert reborn.said[-1]["signs"] == [sign]


def test_a_sign_just_read_is_on_the_map_at_once_but_not_in_its_file(node, tmp_path):  # noqa: F811
    """Стенд 27.12: робот прочёл девять надписей и, пока стоял, отвечал «ни одной ещё не прочитал»."""
    node.localize()
    read(node, link=False)
    (draft,) = node.said[-1]["signs"]
    assert (draft["text"], draft["x"]) == ("Осторожно, ступенька", pytest.approx(2.0))
    said = len(node.said)
    node.wait()
    assert len(node.said) == said  # черновик не меняется - и тема молчит
    node.runner.stop()
    beside = Node(tmp_path)
    beside.wait()
    assert beside.said[-1]["signs"] == []
    node.frame()
    assert node.said[-1]["signs"] == [draft]


def test_a_sign_read_with_a_wrong_pose_stays_off_the_map(node):  # noqa: F811
    node.localize()
    read(node, link=False)
    node.runner.on_pose_set(node.now)
    node.wait()
    assert node.said[-1]["signs"] == []
    node.frame()
    node.frame()
    assert node.said[-1]["signs"] == []
    assert "прочитанное на карту не положил: поза кадра не подтвердилась" in node.told("info")


def test_every_map_has_its_own_signs(node):  # noqa: F811
    node.localize()
    read(node)
    node.map = DACHA
    node.wait()
    assert (node.said[-1]["map"], node.said[-1]["signs"]) == ("dacha", [])
    node.map = HOME
    node.wait()
    assert [sign["text"] for sign in node.said[-1]["signs"]] == ["Осторожно, ступенька"]
