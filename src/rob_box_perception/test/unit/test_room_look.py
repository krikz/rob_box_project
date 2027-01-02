"""Взгляд на комнату на обходе: кадр, ответ модели по схеме и снимок, который отдадут хозяину."""

import json

import numpy as np
import pytest

from rob_box_perception import observe_runner as runner
from rob_box_perception import room_look
from rob_box_perception.read_text import View

pytestmark = pytest.mark.unit

CLEAN = {"window": "no", "water": "no", "light": "no"}


class Budget:
    def __init__(self, left=9):
        self.left = left

    def try_acquire(self, _now):
        self.left -= 1
        return self.left >= 0


def a_look(rgb=None, describe=lambda jpeg, prompt, schema: json.dumps(CLEAN), budget=None, enumerate_things=None):
    ticks = iter(range(100))
    view = None if rgb is None else View(rgb=rgb, stamp=1.0)
    return room_look.RoomLook(
        view=lambda: view,
        describe=describe,
        budget=budget or Budget(),
        enumerate_things=enumerate_things,
        clock=lambda: float(next(ticks)),
        sleep=lambda _seconds: None,
        log=lambda _line: None,
    )


def a_scene(top):
    """Комната с ярким пятном: самые светлые точки - ``top``."""
    rgb = np.full((90, 160, 3), top // 4, np.uint8)
    rgb[20:60, 30:80] = top
    return rgb


def test_a_dark_room_is_brightened_and_a_lit_one_is_left_as_it_is():
    dark, lit = a_scene(12), a_scene(200)
    seen = room_look.brightened(dark)
    assert seen.dtype == np.uint8 and seen.shape == dark.shape
    assert seen.max() > 230 and seen[5, 5, 0] > dark[5, 5, 0] * 5
    assert room_look.brightened(lit) is lit


@pytest.mark.parametrize(("said", "answers"), [
    ('{"window": "yes", "water": "no", "light": "not_visible"}', {"window": "yes", "water": "no", "light": "not_visible"}),
    ('```json\n{"window": "no", "water": "no", "light": "yes"}\n```', {"window": "no", "water": "no", "light": "yes"}),
    ('{"window": "наверное", "light": "yes"}', {"window": "not_visible", "water": "not_visible", "light": "yes"}),
    ('{"window": ["yes"], "light": null}', {"window": "not_visible", "water": "not_visible", "light": "not_visible"}),
    ("Окно открыто", None),
    ("{битый", None),
    ("[1]", None),
])
def test_only_answers_from_the_scheme_count(said, answers):
    assert room_look.parse_answers(said) == answers


def test_a_shot_is_a_jpeg_and_a_silent_camera_is_none():
    assert a_look(a_scene(200)).shoot()[:2] == b"\xff\xd8"
    assert a_look().shoot() is None


def test_the_answer_goes_with_the_photo_the_owner_can_get(tmp_path):
    asked = []

    def describe(jpeg, prompt, schema):
        asked.append((jpeg, prompt, schema))
        return json.dumps({**CLEAN, "window": "yes"})

    archive = runner.Archive(str(tmp_path), "обход кухня", 1_767_052_800.0)
    result = a_look(describe=describe).judge(b"\xff\xd8room", archive)
    assert result["ok"] and result["answers"] == {**CLEAN, "window": "yes"}
    (jpeg, prompt, schema), = asked
    assert jpeg == b"\xff\xd8room" and all(question in prompt for question in schema)
    ok, _reason, info, photo = runner.clip_reply(str(tmp_path), result["id"], runner.CLIP_VIDEO)
    assert ok and photo == b"\xff\xd8room" and info["kind"] == "mosaic"
    assert result["id"].endswith("Z_обход_кухня")


def test_a_lost_answer_is_asked_for_once_more():
    replies = [TimeoutError("20 с"), "не знаю", json.dumps(CLEAN)]

    def describe(*_):
        reply = replies.pop(0)
        if isinstance(reply, Exception):
            raise reply
        return reply

    lost = a_look(describe=describe).judge(b"room", None)
    assert (lost["ok"], lost["reason"]) == (False, room_look.REASON_BAD_ANSWER), "две попытки, не больше"
    assert a_look(describe=describe).judge(b"room", None)["answers"] == CLEAN
    replies[:] = [TimeoutError("20 с"), json.dumps(CLEAN)]
    assert a_look(describe=describe).judge(b"room", None)["ok"]


BAG = {"name": "рюкзак", "look": "чёрный с жёлтым кантом", "place": "слева у стены"}


@pytest.mark.parametrize(("said", "things"), [
    (json.dumps({"things": [BAG, {"name": "дрель"}]}), [BAG, {"name": "дрель", "look": "", "place": ""}]),
    ('{"things": []}', []),
    ('{"things": [{"look": "синяя"}, "сумка", {"name": 7, "place": null}]}', [{"name": "7", "look": "", "place": ""}]),
    ('{"things": "рюкзак"}', []),
    ('{"window": "no"}', []),
    ("Вещей не вижу", []),
])
def test_things_are_taken_as_the_scheme_says(said, things):
    assert room_look.parse_things(said) == things


def test_things_come_with_the_answers_and_never_instead_of_them():
    def things(jpeg, prompt, schema):
        assert jpeg == b"room" and "ключ" not in prompt and set(schema["things"][0]) == set(BAG)
        return json.dumps({"things": [BAG]})

    seen = a_look(enumerate_things=things).judge(b"room", None)
    assert seen["answers"] == CLEAN and seen["things"] == [BAG]

    def broken(*_):
        raise TimeoutError("20 с")

    assert a_look(enumerate_things=broken).judge(b"room", None) == {"ok": True, "reason": "", "answers": CLEAN, "things": []}
    blind = a_look(describe=broken, enumerate_things=things).judge(b"room", None)
    assert not blind["ok"] and blind["things"] == [BAG], "окон не разглядел, а вещи назвал - вещи не пропадают"


def test_every_trouble_is_named_and_keeps_the_photo(tmp_path):
    def broken(*_):
        raise TimeoutError("20 с")

    looks = [
        (a_look(describe=None), runner.REASON_NO_MODEL),
        (a_look(budget=Budget(0)), runner.REASON_BUDGET),
        (a_look(describe=broken), room_look.REASON_MODEL_FAILED),
        (a_look(describe=lambda *_: "не знаю"), room_look.REASON_BAD_ANSWER),
    ]
    for second, (look, reason) in enumerate(looks):
        archive = runner.Archive(str(tmp_path), "обход", 1_767_052_800.0 + second)
        result = look.judge(b"\xff\xd8room", archive)
        assert (result["ok"], result["reason"]) == (False, reason)
        assert runner.clip_reply(str(tmp_path), result["id"], runner.CLIP_VIDEO)[0]
