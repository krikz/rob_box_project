"""#3609 — «сыграй Billie Jean»: кто автор, а что название, говорит запись, где стоят все слова заказа.

Слова заказа делит каталог партитур: чаще в поле «композитор» — автор, чаще в названиях — название. «Jean» — имя многих
авторов, и вместо «Billie Jean» играла «Mirage» Жан-Люка Понти; «Spice» и «Girls» стоят в названиях, и вместо «Holler»
этой группы — «Spice Up Your Life». Здесь — настоящий архив рингтонов и партитуры, из-за которых звучало чужое.
"""

from __future__ import annotations

from functools import partial

import pytest

from rob_box_mcp_tools.core.rtttl_library import RtttlLibrary
from rob_box_mcp_tools.engine.piece import in_catalog

from .test_issue_3609_title_by_words import Model, _order, piece_chain, score_catalog, slot_parser

pytestmark = pytest.mark.unit

#: Партитуры ``(id, название, автор, размер)``: слова заказов стоят у чужих пьес — в имени автора или в названии.
NOTES = (
    ("pdmx:mirage", "Mirage", "Jean Luc Ponty", (4, 4)),
    ("pdmx:sonata", "Sonata No. 16", "Wolfgang Amadeus Mozart", (4, 4)),
    ("pdmx:rondo", "Rondo alla Turca", "Wolfgang Amadeus Mozart", (4, 4)),
    ("pdmx:band", "Mozart Sonata for Band", "Misc tunes", (4, 4)),
    ("pdmx:katyusha", "Katyusha", "Igor Solovyov", (4, 4)),
    ("pdmx:firebird", "The Firebird", "Igor Stravinsky", (4, 4)),
    ("pdmx:overture", "Prince Igor Overture", "Alexander Borodin", (4, 4)),
    ("pdmx:spice", "Spice Up Your Life", "Spice Girls", (4, 4)),
    ("pdmx:girls", "Girls Just Want to Have Fun", "Cyndi Lauper", (4, 4)),
    ("pdmx:raymonda", "Raymonda", "Alexander Glazunov", (4, 4)),
    ("pdmx:cello", "Cello Suite No. 1", "J.S. Bach", (4, 4)),
)


@pytest.fixture(scope="module")
def archive(tmp_path_factory):
    return RtttlLibrary(db_path=str(tmp_path_factory.mktemp("own_title") / "voice_memory.db"))


@pytest.fixture(scope="module")
def scores(tmp_path_factory):
    return score_catalog(tmp_path_factory.mktemp("own_title_scores"), NOTES)


@pytest.fixture
def pieces(archive, scores):
    return piece_chain(archive, scores)


@pytest.fixture
def parser_of(archive, scores, pieces):
    return partial(slot_parser, archive, scores, pieces)


def _divided(pieces, work, key=""):
    """``(слова автора, слова названия)`` — как их поделил заказ."""
    ref = pieces.candidates(work, key)[0]
    return {word.said for word in ref.composer}, {word.said for word in ref.title}


@pytest.mark.parametrize(("text", "title", "artist"), [
    ("сыграй billie jean", "Billie Jean", "Michael Jackson"),
    ("сыграй billie jean michael jackson", "Billie Jean", "Michael Jackson"),
    ("сыграй rock me amadeus", "Rock Me Amadeus", "Falco"),
    ("сыграй holler spice girls", "Holler", "Spice Girls"),
])
def test_the_named_song_plays(parser_of, pieces, text, title, artist):
    result = _order(parser_of(Model()), pieces, text)
    assert result.success, result.message
    assert (result.data["title"], result.data["played"]["composer"]) == (title, artist)


@pytest.mark.parametrize(("work", "composer", "title"), [
    ("billie jean", set(), {"billie", "jean"}),  # слово названия — не автор, хотя партитуры знают его как имя
    ("holler spice girls", {"spice", "girls"}, {"holler"}),  # имя группы — не название
    ("prince igor overture", set(), {"prince", "igor", "overture"}),  # записи нет, но так зовётся партитура
    ("pet shop", {"pet", "shop"}, set()),  # назван один исполнитель, и тот не полностью
])
def test_the_record_tells_the_author_from_the_title(pieces, work, composer, title):
    assert _divided(pieces, work) == (composer, title)


@pytest.mark.parametrize(("work", "composer", "title"), [
    ("sonata mozart", {"mozart"}, {"sonata"}),  # такая пьеса у автора есть, хоть кто-то и вписал его в название
    ("вальс глазунова", {"глазунова"}, {"вальс"}),  # такой нет ни у него, ни у кого — играет его «Раймонда»
    ("bach", {"bach"}, set()),  # назван один автор: «Mundian To Bach Ke» его слово в названии ничего не решает
])
def test_the_words_stay_as_the_scores_divided_them(pieces, work, composer, title):
    assert _divided(pieces, work) == (composer, title)


def test_the_key_does_not_hide_the_piece(pieces, scores):
    """У рингтона тональности в названии нет — это не повод считать, что такой пьесы у автора нет."""
    assert _divided(pieces, "sonata mozart", "C major") == ({"mozart"}, {"sonata"})
    ref, _candidates, _records = pieces.candidates("sonata mozart", "C major")
    assert ref.key == "C major" and in_catalog(ref, scores, {})
