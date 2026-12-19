"""Поправка идущей поездки без глагола движения (rob_box_project#6052, остаток #5756).

Сеанс владельца на стенде 15.12.2026 15:47:09Z: робот ехал в аудиторию 207 с поручением «патруль», владелец поправил:
«робот только не с патрулём, а троллить … пошутить над кем-нибудь». Модель ответила верно - та же поездка с новым
``then``, - но ``invalid:tool_not_available``: тулы движения открывает только глагол человека, а в поправке его нет.
Повтор кончился «Не понял, как это сделать». Пока робот в пути, слова замены и дополнения открывают тулы поездки.

Срез и валидатор - настоящие, модели нет.
"""

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import Invalid, parse, validate
from rob_box_dialog.owners import OWNERS
from rob_box_dialog.session import SessionSnapshot
from rob_box_dialog.tools_view import available_tools, motion_named, trip_amended

TRIP = "navigate_to_waypoint"
#: Поправка владельца дословно (стенд 15.12.2026 15:47:09Z).
HEARD = "робот только не с патрулём, а троллить пошутить над кем-нибудь"


def _names(text, moving):
    snap = SessionSnapshot(agent="personality", session_id="t", epoch=0, started_at=0.0, owners=OWNERS)
    return [tool.name for tool in available_tools(snap, text=text, moving=moving)]


@pytest.mark.parametrize("text", [
    HEARD, "лучше в аудиторию 208", "вместо деканата в столовую", "я передумал, в холл",
    "и там ещё спроси, как у них дела", "заодно поздравь всех с праздником",
])
def test_in_transit_a_correction_without_a_verb_sees_the_trip(text):
    assert not motion_named(text) and trip_amended(text)
    names = _names(text, moving=True)
    assert TRIP in names and kn.STOP_TOOL in names and len(names) <= kn.TOOLS_VISIBLE_MAX


def test_standing_still_the_same_words_do_not_drive():
    """Робот стоит: «не …, а …» - обычная речь, ехать по ней нечего."""
    assert TRIP not in _names(HEARD, moving=False)


@pytest.mark.parametrize("text", ["расскажи анекдот", "сколько времени", "что ты видишь"])
def test_in_transit_other_words_keep_only_the_stop(text):
    assert not trip_amended(text)
    names = _names(text, moving=True)
    assert kn.STOP_TOOL in names and TRIP not in names


def test_in_transit_music_keeps_its_request():
    names = _names("включи музыку", moving=True)
    assert "request_music" in names and TRIP not in names


def test_the_same_trip_with_a_new_brief_is_a_valid_answer():
    """Ответ модели из сеанса: та же поездка с новым поручением - валиден в срезе хода поправки."""
    command = parse({"actions": [{"tool": TRIP, "args": {"waypoint": "аудитория 207"},
                                  kn.STOP_BRIEF_FIELD: "пошути над кем-нибудь"}]})
    verdict = validate(command, _names(HEARD, moving=True))
    assert not isinstance(verdict, Invalid), verdict
    assert isinstance(validate(command, _names(HEARD, moving=False)), Invalid), "стоя - тула поездки нет, как раньше"


@pytest.mark.parametrize("text, amended", [
    ("не с патрулём, а троллить", True),
    ("не надо", False),
    ("а теперь не туда", False),
    ("Лучше В 208", True),
])
def test_correction_words(text, amended):
    assert trip_amended(text) is amended
