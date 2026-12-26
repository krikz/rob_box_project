"""#3609 — «сыграй музыку из фильма X»: «фильм» говорит, откуда пьеса, а не как она называется.

Проба 25.12, 95 заказов: «из фильма матрица» играло «Я шагаю по Москве», «из фильма челюсти» — «Smiling». Каталог слова
«фильма» не знает, и верный ответ LLM из одного слова («The Matrix») выглядел потерей второго. Архив рингтонов здесь
настоящий, каталог партитур — свой, LLM — фейковая.
"""

from __future__ import annotations

from functools import partial

import pytest

from rob_box_mcp_tools.core.rtttl_library import RtttlLibrary, _default_archive
from rob_box_mcp_tools.core.title_kind import bare_title, title_forms
from rob_box_mcp_tools.engine.full_names import called
from rob_box_mcp_tools.engine.known_piece import knows_order
from rob_box_mcp_tools.engine.request_slots import doubt_text
from rob_box_mcp_tools.engine.search import terms

from .test_issue_3609_title_by_words import Model, _order, _parse, _title, piece_chain, score_catalog, slot_parser

pytestmark = pytest.mark.unit

NOTES = (("pdmx:ipanema", "The Girl from Ipanema", "", (4, 4)),)


@pytest.fixture(scope="module")
def archive(tmp_path_factory):
    return RtttlLibrary(str(tmp_path_factory.mktemp("films") / "voice_memory.db"), str(_default_archive()))


@pytest.fixture(scope="module")
def scores(tmp_path_factory):
    return score_catalog(tmp_path_factory.mktemp("films_scores"), NOTES)


@pytest.fixture
def pieces(archive, scores):
    return piece_chain(archive, scores)


@pytest.fixture
def parser_of(archive, scores, pieces):
    return partial(slot_parser, archive, scores, pieces)


# ── Название без слов рода ────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize(("work", "bare"), [
    ("из фильма матрица", "матрица"),
    ("саундтрек к фильму интерстеллар", "интерстеллар"),
    ("из старого советского фильма верные друзья", "верные друзья"),  # описание уходит вместе со словом рода
    ("из компьютерной игры соник", "соник"),
    ("марио из игры", "марио из игры"),  # после «игры» ничего не названо
    ("из аниме наруто", "наруто"),
])
def test_the_kind_is_not_in_the_title(work, bare):
    assert bare_title(work) == bare


@pytest.mark.parametrize("work", [
    "лунную сонату",
    "из игры престолов",
    "из голодных игр",
    "призрак оперы",
    "группы кино",
    "песню про рекламу",
    "из фильма",  # больше ничего не названо
    "саундтрек",
])
def test_a_title_stays_whole(work):
    """«Игра», «опера», «кино» бывают и названием; про рекламу — о ней, а не из неё."""
    assert bare_title(work) == work


@pytest.mark.parametrize(("title", "forms"), [
    ("Twin Peaks Theme", ("Twin Peaks Theme", "Twin Peaks")),
    ("(I've Had) The Time of My Life", ("(I've Had) The Time of My Life", "The Time of My Life")),
    ("Jaws (Theme)", ("Jaws (Theme)", "Jaws")),
    ("Love Theme", ("Love Theme",)),  # «Love» есть в любой песне
    ("Main Title (Star Wars)", ("Main Title (Star Wars)",)),  # «Main Title» — у любого фильма
    ("The Matrix", ("The Matrix",)),
])
def test_forms_of_the_model_title(title, forms):
    assert title_forms(title) == forms


@pytest.mark.parametrize(("film", "title", "artist", "same"), [
    ("титаник", "Titanic", "Celine Dion", True),
    ("титаник", "Theme V1.0", "Titanic", True),
    ("титаник", "Never An Absolution (From Titanic)", "James Horner", False),
    ("супермен", "Starlight", "Supermen Lovers", False),
])
def test_a_record_with_the_name_of_the_film(archive, film, title, artist, same):
    """Архив зовёт музыку именем фильма или подписывает им — ровно этими словами, без лишних."""
    assert called(terms(archive, film), {"title": title, "artist": artist}) is same


# ── Заказ целиком ─────────────────────────────────────────────────────────────────────────────────────────────────


def _said(result):
    """Что голос говорит о пьесе: название и исполнитель."""
    assert result.success, result.message
    return result.data["message"].lower()


@pytest.mark.parametrize(("text", "answer", "played"), [
    ("сыграй музыку из фильма матрица", "The Matrix", "matrix"),
    ("сыграй мелодию из сериала твин пикс", "Twin Peaks Theme", "twin peaks"),
    ("сыграй тему из фильма супермен", "Superman", "superman"),  # «супермен» архив слышит как «Supermen Lovers»
])
def test_the_model_knows_the_film(parser_of, pieces, text, answer, played):
    """Названия из одного слова довольно: «фильма» — не второе слово заказа. Думать ещё раз незачем."""
    model = Model({text: {"work": answer}})
    assert played in _said(_order(parser_of(model), pieces, text))
    assert model.calls == [(text, False)]


@pytest.mark.parametrize(("text", "answer", "heard"), [
    ("сыграй музыку из фильма рэмбо", {"work": "Rambo"}, "рэмбо"),  # в каталоге его нет
    ("сыграй песню из сериала зачарованные", {}, "зачарованные"),  # имя сериала, а не пожелание
])
def test_an_unknown_film_is_not_another_song(parser_of, pieces, text, answer, heard):
    """Раньше вместо такого фильма играла песня из любого советского."""
    result = _order(parser_of(Model({text: answer}, {text: answer})), pieces, text)
    assert (result.success, result.data["reason"]) == (False, "not_found")
    assert result.data["message"] == doubt_text(heard)


def test_the_archive_signs_the_music_with_the_film(parser_of, pieces):
    """«Theme — Charmed»: модель назвала сериал, подумав, — играет запись, подписанная им, и зовётся его именем."""
    text = "сыграй песню из сериала зачарованные"
    assert _title(_order(parser_of(Model({}, {text: {"work": "Charmed"}})), pieces, text)) == "Charmed"


@pytest.mark.parametrize("text", ["сыграй музыку из фильма титаник", "сыграй музыку из фильма терминатор"])
def test_a_film_of_the_archive_does_not_ask(parser_of, text):
    """Запись зовётся ровно так или подписана фильмом — модель не нужна, заказ понятен сразу."""
    model = Model()
    slots = _parse(parser_of(model), text)
    assert (slots.source, slots.doubt, model.calls) == ("code", "", [])


@pytest.mark.parametrize(("text", "known"), [
    ("сыграй музыку из сериала альф", True),  # записи с таким названием довольно одной: речь о музыке
    ("сыграй альф", False),
    ("включи фильм альф", False),  # не о музыке
])
def test_the_order_is_clear_at_once(parser_of, pieces, text, known):
    assert knows_order(parser_of(Model()), pieces, text) is known
