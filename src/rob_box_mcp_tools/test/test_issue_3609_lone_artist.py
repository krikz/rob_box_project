"""#3609 — «сыграй Queen»: исполнитель одним словом — играет его песня, а не «God Save The Queen».

Проба 25.12, 48 заказов: «Kiss» играл «Kiss Kiss», «Prince» — «Fresh Prince», «Sting» — «Chestnuts Roasting», а «песню
группы Queen» кончалась переспросом. Архив рингтонов здесь настоящий, каталог партитур — свой, LLM — фейковая.
"""

from __future__ import annotations

from functools import partial

import pytest

from rob_box_mcp_tools.core.rtttl_library import RtttlLibrary, _default_archive, named_records
from rob_box_mcp_tools.core.title_kind import performer
from rob_box_mcp_tools.engine.full_names import FULL_MAX, artist_only, of_performer, whole_order
from rob_box_mcp_tools.engine.known_piece import knows_order
from rob_box_mcp_tools.engine.piece import OneName, own_scores
from rob_box_mcp_tools.engine.same_piece import signed_alone
from rob_box_music.works import WorkRef, WorkWord

from .test_issue_3609_title_by_words import Model, _order, _parse, _title, piece_chain, score_catalog, slot_parser

pytestmark = pytest.mark.unit

#: Партитуры: ``(id, название, автор, размер)`` — своя у Police и чужие, где имя из заказа стоит рядом с другим словом.
NOTES = (
    ("pdmx:breath", "Every Breath You Take", "The Police Arr. Alfons Gutiérrez", (4, 4)),
    ("pdmx:wish", "Wish You Were Here", "Pink Floyd", (4, 4)),
    ("pdmx:aloha", "Aloha Oe", "Queen Liliuokalani", (4, 4)),
)


@pytest.fixture(scope="module")
def archive(tmp_path_factory):
    return RtttlLibrary(str(tmp_path_factory.mktemp("artists") / "voice_memory.db"), str(_default_archive()))


@pytest.fixture(scope="module")
def scores(tmp_path_factory):
    return score_catalog(tmp_path_factory.mktemp("artists_scores"), NOTES)


@pytest.fixture
def pieces(archive, scores):
    return piece_chain(archive, scores)


@pytest.fixture
def parser_of(archive, scores, pieces):
    return partial(slot_parser, archive, scores, pieces)


# ── Кого назвал заказ ─────────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize(("work", "name"), [
    ("группы kiss", "kiss"),
    ("из репертуара queen", "queen"),
    ("английской группы queen", "queen"),
    ("певицы мадонны", "мадонны"),
    ("queen", ""),
    ("группа", ""),  # имени нет
    ("звезда группы кино", ""),  # перед «группы» — название
])
def test_the_order_says_who_performs(work, name):
    assert performer(work) == name


@pytest.mark.parametrize(("work", "artist"), [
    ("queen", "Queen"), ("kiss", "Kiss"), ("the doors", "Doors"), ("the calling", "Calling"),
    ("стинга", "Sting"), ("мадонну", "Madonna"), ("аббу", "Abba"),  # падеж
    ("квин", "Queen"),  # точного написания нет, звучит так же
    ("группы blue", "Blue"), ("группу квин", "Queen"),  # что это исполнитель, сказано
])
def test_one_word_is_the_artist(archive, work, artist):
    assert artist_only(archive, work) == artist


@pytest.mark.parametrize("work", [
    "blue",  # песня Eiffel 65
    "titanic",  # и фильм, и песня Celine Dion
    "calling",  # без артикля — песня Geri Halliwell
    "moon",  # подписана одна запись, а в названиях слово стоит шестнадцать раз
    "сонату", "луну",  # певица Sonata и дуэт Loona: записей одна и две
    "зельда", "simpsons",  # игра и сериал: их именем подписана «Theme»
    "никель",  # только начало имени — Nickelback
    "марио", "mario",  # мелодию с таким именем библиотека знает сама
    "космос",  # тема, а не группа Space
    "группы крови", "абырвалг", "",
])
def test_one_word_is_not_the_artist(archive, work):
    assert artist_only(archive, work) == ""


def test_known_songs_come_first(archive):
    """Из десятков записей исполнителя в отбор идут разные песни, и раньше те, что люди набирали чаще."""
    _words, records = of_performer(archive, "beatles")
    titles = [record["title"] for record in records]
    assert len(titles) == FULL_MAX and "Hey Jude" in titles[:3] and any("Yesterday" in title for title in titles[:3])
    assert {record["artist"] for record in of_performer(archive, "queen")[1]} == {"Queen"}


def test_the_name_needs_no_search(archive):
    """Обычный поиск по «queen» находит «God Save The Queen» — его и не спрашиваем: в отборе только песни Queen."""
    hits = whole_order(lambda: archive, lambda work: pytest.fail("обычный поиск"))("queen")
    records = {record["name"]: record["artist"] for record in named_records(archive, [["queen"]])}
    assert hits.names and {records[name] for name in hits.names} == {"Queen"}


# ── Что играет ────────────────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize(("text", "artist"), [
    ("сыграй Queen", "Queen"), ("сыграй стинга", "Sting"), ("сыграй Pink", "Pink"),
    ("сыграй песню группы Kiss", "Kiss"), ("сыграй что-нибудь из репертуара Queen", "Queen"),
])
def test_the_artist_plays_without_the_model(parser_of, pieces, text, artist):
    """Чья песня, ясно сразу: ни «God Save The Queen», ни «Pink Floyd», ни вопроса модели."""
    model = Model({text: {"work": "Something Else"}})
    result = _order(parser_of(model), pieces, text)
    assert _title(result) and result.data["played"]["composer"] == artist
    assert model.calls == []


def test_the_score_of_the_artist_is_better_than_a_ringtone(parser_of, pieces):
    assert _title(_order(parser_of(Model()), pieces, "сыграй The Police")) == "Every Breath You Take"


def test_the_slots_name_no_piece(parser_of):
    """Пьесу выбирает ``Chooser``: подтверждённого произведения в заказе нет."""
    slots = _parse(parser_of(Model()), "сыграй Queen")
    assert (slots.source, slots.query, slots.work_confirmed, slots.doubt) == ("code", "queen", False, "")


@pytest.mark.parametrize("answer", [{"composer": "The Beatles"}, {"work": "Beatles"}])
def test_the_model_may_name_the_artist(parser_of, pieces, answer):
    """Имя, которого архив на слух не узнал, переводит модель — дальше тот же путь. Перепутала поле — второй раз не
    спрашиваем: одно слово бывает и названием."""
    text = "сыграй битлов"
    model = Model({text: answer})
    result = _order(parser_of(model), pieces, text)
    assert result.success and result.data["played"]["composer"] in ("Beatles", "The Beatles")
    assert model.calls == [(text, False)]


def test_one_word_of_the_model_is_a_title_first(parser_of):
    """«Rocky» подписывает «Eye Of The Tiger», но модель назвала пьесу, и каталог её знает: играет «Rocky Theme»."""
    text = "сыграй музыку рокки бальбоа"
    slots = _parse(parser_of(Model({text: {"work": "Rocky"}})), text)
    assert (slots.work, slots.work_confirmed) == ("Rocky", True)


@pytest.mark.parametrize(("name", "composer", "own"), [
    ("abba", "ABBA arr. DAP", True),
    ("abba", "Written by ABBA", True),
    ("police", "The Police Arr. Alfons Gutiérrez", True),
    ("pink", "Pink Floyd", False),
    ("danny", "Danny Elfman", False),
    ("steps", "Two Steps From Hell", False),
    ("bach", "Johann Sebastian Bach (1685-1750)", True),  # композитора пишут с именем
    ("queen", "", False),
])
def test_whose_score_it_is(name, composer, own):
    assert signed_alone(WorkWord((name,), (name,), name), composer) is own


def test_only_the_scores_of_the_artist(scores):
    """Каталог находит «Pink» и в «Pink Floyd»: заказу одного имени чужие ноты не нужны, а «Pink Floyd» — нужны."""
    pink, floyd = (WorkWord((name,), (name,), name) for name in ("pink", "floyd"))
    assert own_scores(scores, OneName((pink,)), ()) == []
    assert [c.title for c in own_scores(scores, WorkRef((pink, floyd)), ())] == ["Wish You Were Here"]


# ── До основной модели ────────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize(("text", "known"), [
    ("сыграй Queen", True),
    ("сыграй дип пёрпл", True),  # имя записано русскими буквами
    ("сыграй битлов", False),  # такого имени архив и на слух не знает
    ("включи песню группы Queen", True),
    ("включи Prince", False),  # не о музыке
    ("сыграй Titanic", False),
])
def test_the_order_is_clear_at_once(parser_of, pieces, text, known):
    assert knows_order(parser_of(Model()), pieces, text) is known
