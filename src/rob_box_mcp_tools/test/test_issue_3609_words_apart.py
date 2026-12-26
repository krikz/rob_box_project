"""#3609 — слова заказа стоят в каталоге только порознь: одно из них пьесу не назовёт, название узнаёт LLM.

Пробы 25.12: «сыграй мэри поппинс» → «Merry Christmas», «massive attack» → «Massive» чужой группы, «my name is jonas» →
песня Йонаса Мюрина. Архив рингтонов здесь настоящий, каталог партитур — свой, LLM — фейковая.
"""

from __future__ import annotations

from functools import partial

import pytest
from rob_box_music.request_slots import RequestSlots

from rob_box_mcp_tools.core.rtttl_library import RtttlLibrary, _default_archive
from rob_box_mcp_tools.engine.engine_tools import instead_of
from rob_box_mcp_tools.engine.request_slots import doubt_text, missing_title

from .test_issue_3609_title_by_words import Model, _order, _parse, _title, piece_chain, score_catalog, slot_parser

pytestmark = pytest.mark.unit

ELOCHKA = "V Lesu Rodilas' Elochka"
NOTES = (
    ("pdmx:elochka", ELOCHKA, "Л.Бекман", (4, 4)),
    ("pdmx:ipanema", "The Girl from Ipanema", "", (4, 4)),
)
JONAS = "my name is jonas"


@pytest.fixture(scope="module")
def archive(tmp_path_factory):
    return RtttlLibrary(str(tmp_path_factory.mktemp("apart") / "voice_memory.db"), str(_default_archive()))


@pytest.fixture(scope="module")
def scores(tmp_path_factory):
    return score_catalog(tmp_path_factory.mktemp("apart_scores"), NOTES)


@pytest.fixture
def pieces(archive, scores):
    return piece_chain(archive, scores)


@pytest.fixture
def parser_of(archive, scores, pieces):
    return partial(slot_parser, archive, scores, pieces)


# ── Название узнаёт LLM ───────────────────────────────────────────────────────────────────────────────────────────


def test_the_model_names_the_piece(parser_of, pieces):
    """«Merry» и «poppins» архив знает, но порознь: вместе их называет LLM."""
    text = "сыграй merry poppins"
    model = Model({text: {"work": "Mary Poppins"}})
    assert _title(_order(parser_of(model), pieces, text)) == "Supercalifragilistic"
    assert model.calls == [(text, False)]


def test_the_name_said_whole_is_heard_without_the_model(parser_of, pieces):
    """«Мэри» по буквам — «merry» и «meri», а «мэри поппинс» целиком звучит как Mary Poppins — и модель не нужна."""
    model = Model()
    assert _title(_order(parser_of(model), pieces, "сыграй мэри поппинс")) == "Supercalifragilistic"
    assert model.calls == []


@pytest.mark.parametrize(("heard", "answer"), [
    ("merry poppins", {}),
    ("massive attack", {"composer": "Massive Attack"}),  # группу архив не знает
])
def test_one_word_of_the_order_is_not_the_piece(parser_of, pieces, heard, answer):
    """LLM не помогла: «Merry Christmas» вместо «Мэри Поппинс» не играет — переспрос словами человека."""
    text = f"сыграй {heard}"
    result = _order(parser_of(Model({text: answer}, {text: answer})), pieces, text)
    assert (result.success, result.data["reason"]) == (False, "not_found")
    assert result.data["message"] == doubt_text(heard)


@pytest.mark.parametrize("text", [
    "сыграй happy new year",  # вместе — в архиве
    "сыграй girl from ipanema",  # вместе — в названии партитуры
    "сыграй марио и тетрис",  # «марио» библиотека знает сама
    "сыграй ace of base",  # имя исполнителя: поиск по словам «ace» и «base» находит чужие записи
    "сыграй баха вивальди",  # авторы
    "сыграй музыку из фильма титаник",  # «фильм» — о группе песен, а не о названии
    "сыграй космический титаник",  # пожелание
])
def test_a_clear_order_does_not_ask(parser_of, text):
    model = Model()
    slots = _parse(parser_of(model), text)
    assert (slots.source, slots.doubt, model.calls) == ("code", "", [])


# ── Автор есть, а такой пьесы у него нет ──────────────────────────────────────────────────────────────────────────


def test_a_missing_song_of_a_known_group(parser_of, pieces):
    """«My Name Is Jonas» группы Weezer архив не знает: играет другая песня Weezer, и голос назовёт замену. Слова
    названия рядом с именем группы не ищутся — «Jonas Myrin» не она."""
    text = f"сыграй {JONAS}"
    model = Model({text: {"work": "My Name Is Jonas", "composer": "Weezer"}})
    parser = parser_of(model)
    slots = _parse(parser, text)
    assert (slots.query, slots.composer, slots.work_confirmed, slots.doubt) == ("Weezer", "Weezer", False, "")
    result = _order(parser, pieces, text)
    assert result.success, result.message
    assert result.data["played"]["replacement_for"] == JONAS


@pytest.mark.parametrize(("slots", "missing"), [
    (RequestSlots("Weezer", work=JONAS, composer="Weezer", rejected=("work=My Name Is Jonas",)), JONAS),
    (RequestSlots("Weezer", work="weezer", composer="Weezer"), ""),
    (RequestSlots("jonas", work=JONAS, rejected=("work=My Name Is Jonas",)), ""),
    (RequestSlots("Buddy Holly", work="buddy holly", composer="Weezer", work_confirmed=True,
                  rejected=("work=Buddy",)), ""),
])
def test_when_the_title_is_missing(slots, missing):
    """Замену объявляем, только когда автор известен, а названной пьесы у каталога нет."""
    assert missing_title(slots) == missing


@pytest.mark.parametrize(("played", "missing", "said"), [
    ({"replacement_for": "щедрик"}, JONAS, "щедрик"),
    ({}, JONAS, JONAS),
    ({"named": True}, JONAS, None),
    ({"named": True}, "", None),
    ({}, "", None),
])
def test_instead_of_what_it_plays(played, missing, said):
    """Название нашла сама цепочка пьес или пьеса названа — замены нет."""
    assert instead_of(played, missing) == said
