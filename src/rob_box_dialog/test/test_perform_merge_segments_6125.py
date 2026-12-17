"""Лишние сегменты выступления склеивает код, а не отвергает (rob_box_project#6125, живой робот 17.12 14:02Z).

Человек включил роботу длинную аудио-историю; робот спросил «Рассказать эту историю целиком, как сказку?», на «да
робот расскажи» DeepSeek прислал сказку-пересказ в 25 сегментов (роли ``['', '', 'Робот', '', '', '', 'Владелец', '',
'Робот', '', 'Мэри', '', …]``), на повторе — 13 при пределе ``SEGMENTS_MAX`` 12: ``invalid:bad_segments`` дважды,
прозвучало «Не понял, как это сделать. Скажи ещё раз?». Теперь код склеивает соседние сегменты: сначала реплики одного
говорящего, потом реплику героя с рассказчиком, — пока сегментов больше предела и склейка не длиннее
``SEGMENT_MAX_CHARS``.
"""

import pytest

from rob_box_dialog import command as cm
from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import Command, Invalid, parse, validate

ALL = tuple(kn.TOOL_CLASSES)
POOL = cm.Busy(voices=("alena", "jane", "zahar", "filipp", "ermil"),
               voice_genders=(("alena", "female"), ("jane", "female"), ("zahar", "male"), ("filipp", "male"),
                              ("ermil", "male")))
CAST = [{"name": "Робот", "gender": "male"}, {"name": "Владелец", "gender": "male"},
        {"name": "Мэри", "gender": "female"}, {"name": "Судья", "gender": "male"}]
#: Роли 25 сегментов: начало — дословно из лога 14:02:52Z, дальше — в том же духе (рассказчик кусками,
#: герои вперемешку).
ROLES_25 = ["", "", "Робот", "", "", "", "Владелец", "", "Робот", "", "Мэри", "", "Робот", "", "", "Судья", "",
            "Робот", "", "Мэри", "", "", "Робот", "", ""]
TALE_25 = [f"Часть {i + 1}: робот снова вспоминал свою деревянную лошадку и думал о том, что значит быть человеком."
           for i in range(25)]


def _validate(perform, kind="tale", cast=CAST):
    body = {"kind": kind, **perform}
    if cast is not None:
        body["cast"] = cast
    return validate(parse({"perform": body}), ALL, busy=POOL)


def test_live_25_segment_retelling_is_merged_not_rejected():
    cmd = _validate({"segments": TALE_25, "role_per_segment": ROLES_25})
    assert isinstance(cmd, Command), cmd
    perf = cmd.perform
    assert len(perf.segments) <= kn.SEGMENTS_MAX
    assert all(len(segment) <= kn.SEGMENT_MAX_CHARS for segment in perf.segments)
    assert " ".join(perf.segments) == " ".join(TALE_25), "склейка не теряет и не переставляет текст"
    assert len(perf.role_per_segment) == len(perf.voice_per_segment) == len(perf.segments)
    assert f"perform.segments[25->{len(perf.segments)}:merged]" in cmd.dropped


def test_same_speaker_neighbours_are_merged_first():
    """Повтор 14:02:56Z — 13 сегментов: хватает одной склейки, и это два соседних куска рассказчика."""
    segments = TALE_25[:13]
    roles = ["", "Робот", "", "Мэри", "", "", "Робот", "", "Мэри", "", "Робот", "", "Мэри"]
    cmd = _validate({"segments": segments, "role_per_segment": roles})
    assert isinstance(cmd, Command), cmd
    assert cmd.perform.segments[4] == f"{segments[4]} {segments[5]}"
    assert cmd.perform.role_per_segment == tuple(roles[:5] + roles[6:])


def test_hero_line_goes_to_the_narrator_only_when_needed():
    """Герои и рассказчик строго через один: склеить можно только разных — реплику читает рассказчик."""
    segments = TALE_25[:13]
    roles = ["", "Робот", "", "Мэри", "", "Робот", "", "Мэри", "", "Робот", "", "Мэри", ""]
    cmd = _validate({"segments": segments, "role_per_segment": roles})
    assert isinstance(cmd, Command), cmd
    assert len(cmd.perform.segments) == kn.SEGMENTS_MAX
    assert cmd.perform.role_per_segment.count("") == roles.count("")


def test_too_much_text_is_still_bad_segments():
    """Склейка длиннее SEGMENT_MAX_CHARS не делается: такой пересказ модель сокращает сама (подсказка повтора)."""
    long_segment = "а" * (kn.SEGMENT_MAX_CHARS // 2 + 1)
    res = _validate({"segments": [long_segment] * (kn.SEGMENTS_MAX + 1), "role_per_segment": [""] * 13})
    assert isinstance(res, Invalid) and res.reason == "bad_segments", res
    hint = cm.explain(res)
    assert "перескажи короче" in hint and str(kn.SEGMENT_MAX_CHARS) in hint


def test_rap_lines_are_merged_by_line_breaks():
    lines = [f"строка {i + 1} про енота" for i in range(kn.SEGMENTS_MAX + 2)]
    cmd = _validate({"segments": lines, "backing": "beat"}, kind="rap", cast=None)
    assert isinstance(cmd, Command), cmd
    assert len(cmd.perform.segments) == kn.SEGMENTS_MAX
    assert "\n".join(cmd.perform.segments) == "\n".join(lines)


def test_faces_follow_the_merged_segments():
    faces = [{"emotion": "happy" if i % 2 else "sad"} for i in range(13)]
    roles = [""] * 13
    cmd = _validate({"segments": TALE_25[:13], "role_per_segment": roles, "expression_per_segment": faces})
    assert isinstance(cmd, Command), cmd
    assert len(cmd.perform.expression_per_segment) == len(cmd.perform.segments) == kn.SEGMENTS_MAX


@pytest.mark.parametrize("count", [kn.SEGMENTS_MAX, kn.SEGMENTS_MIN])
def test_valid_count_is_not_touched(count):
    cmd = _validate({"segments": TALE_25[:count], "role_per_segment": ROLES_25[:count]})
    assert isinstance(cmd, Command), cmd
    assert cmd.perform.segments == tuple(TALE_25[:count])
    assert not any(":merged]" in note for note in cmd.dropped)


def test_merged_command_survives_a_second_validation_unchanged():
    first = _validate({"segments": TALE_25, "role_per_segment": ROLES_25})
    again = validate(first, ALL, busy=POOL)
    assert isinstance(again, Command) and again.perform == first.perform


def test_merge_rank_order():
    """Цена склейки: один говорящий < герой с рассказчиком < два героя < последняя реплика героя; голоса уже решены
    (перепроверка готовой команды) - разные голоса не склеиваются."""
    assert cm._merge_rank(["", "Робот"], ["", "zahar"], 0) is None
    assert cm._merge_rank(["", ""], ["", ""], 0) == 0
    assert cm._merge_rank(["рассказчик", "Робот", "Робот"], None, 0) == 1
    assert cm._merge_rank(["Робот", "Мэри", "Робот", "Мэри"], None, 0) == 2
    assert cm._merge_rank(["", "Мэри"], None, 0) == 3


def test_every_hero_keeps_a_voice_when_the_merge_allows():
    """Пересказ 14:02Z: у Владельца и Судьи по одной реплике - их склейка в последнюю очередь, герои не замолкают."""
    cmd = _validate({"segments": TALE_25, "role_per_segment": ROLES_25})
    assert isinstance(cmd, Command), cmd
    assert {"Робот", "Владелец", "Мэри", "Судья"} <= set(cmd.perform.role_per_segment)
