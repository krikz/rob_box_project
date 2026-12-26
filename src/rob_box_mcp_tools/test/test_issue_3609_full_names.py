"""#3609 — «сыграй мне доктор дре стил»: в заказе короткие слова или одно имя исполнителя, а играть надо названное.

Живой заказ владельца 24.12: поиск бросил «дре» и «стил» за краткость, осталось «доктор» — и заиграл «Doctor Gradus ad
Parnassum» Клементи, хотя «Still Dre» в архиве есть. В тот же вечер «карлу збл» спел этюд Черни «School Of Velocity».
Здесь — настоящий архив рингтонов, каталог партитур с этими чужими пьесами и фейковая LLM.
"""

from __future__ import annotations

from functools import partial
from types import SimpleNamespace

import pytest

from rob_box_mcp_tools.core.rtttl_catalog import add_melody
from rob_box_mcp_tools.core.rtttl_library import RtttlLibrary, artist_named, named_records
from rob_box_mcp_tools.engine import request_slots, slot_answers
from rob_box_mcp_tools.engine.engine_tools import theme_finders
from rob_box_mcp_tools.engine.full_names import (
    artist_only, divided, every_word, named_in_full, same_artist, with_full_names,
)
from rob_box_mcp_tools.engine.piece import work_ref
from rob_box_mcp_tools.engine.request_slots import Catalog, doubt_text
from rob_box_mcp_tools.engine.search import terms

from .test_issue_3609_title_by_words import (UNPLAYED, Model, _order, _parse, _title, piece_chain, score_catalog,
                                             slot_parser)

pytestmark = pytest.mark.unit

#: Чужие пьесы, которые звучали вместо заказанных, и свои: ``(id, название, автор, размер)``.
NOTES = (
    ("pdmx:gradus", "Doctor Gradus ad Parnassum", "Muzio Clementi", (4, 4)),
    ("pdmx:velocity", "School Of Velocity", "Carl Czerny", (4, 4)),
    ("pdmx:carol", "Carol of the Bells", "Mykola Leontovych", (4, 4)),
    ("pdmx:bluesky", "Mr. Blue Sky", "Electric Light Orchestra", (4, 4)),
    ("pdmx:macabre", "Danse Macabre", "Camille Saint-Saens", UNPLAYED),
    ("pdmx:aquarium", "Aquarium", "Camille Saint-Saens", (4, 4)),
    ("pdmx:reel", "Saint Anne's Reel", "", (4, 4)),
    ("pdmx:james", "Saint James Infirmary", "", (4, 4)),
    ("pdmx:patrick", "Saint Patrick's Day", "", (4, 4)),
)
STILL_DRE = {"stilldre", "stilldre_2", "stilldre_3"}


@pytest.fixture(scope="module")
def archive(tmp_path_factory):
    return RtttlLibrary(db_path=str(tmp_path_factory.mktemp("full_names") / "voice_memory.db"))


@pytest.fixture(scope="module")
def scores(tmp_path_factory):
    return score_catalog(tmp_path_factory.mktemp("full_names_scores"), NOTES)


@pytest.fixture
def pieces(archive, scores):
    return piece_chain(archive, scores)


@pytest.fixture
def parser_of(archive, scores, pieces):
    return partial(slot_parser, archive, scores, pieces)


def _played(result):
    """``(название, исполнитель)`` того, что заиграло."""
    return _title(result), result.data["played"]["composer"]


def _letters(name):
    """Имя без знаков и пробелов: в архиве одного зовут и «Dr. Dre», и «DR Dre»."""
    return "".join(ch for ch in name.lower() if ch.isalnum())


# ── Архив: целые слова названия и исполнителя ─────────────────────────────────────────────────────────────────────


def test_a_short_word_is_a_whole_word(archive):
    """«Dre» — не «Dream» и не «Andre»: коротких подстрок полно в чужих именах."""
    records = named_records(archive, [["dre"]])
    assert STILL_DRE < {record["name"] for record in records}
    names = (f"{record['title']} {record['artist']}".lower() for record in records)
    assert all("dre" in "".join(ch if ch.isalnum() else " " for ch in name).split() for name in names)


def test_every_word_must_stand_in_the_record(archive):
    found = {record["name"] for record in named_records(archive, [["доктор", "doctor", "dr"], ["dre"], ["still"]])}
    assert found == STILL_DRE
    assert named_records(archive, [["dre"], ["abyrvalg"]]) == named_records(archive, []) == []


@pytest.mark.parametrize(("name", "letters"), [
    ("Dr. Dre", "drdre"), ("R.E.M.", "rem"), ("AC/DC", "acdc"), ("U2", "u2"), ("Massive Attack", ""), ("Dre", ""),
    ("", ""),
])
def test_an_artist_is_known_by_the_letters_of_the_name(archive, name, letters):
    assert _letters(artist_named(archive, name)) == letters


def test_a_new_artist_is_known_at_once(tmp_path):
    library = RtttlLibrary(db_path=str(tmp_path / "melodies.db"))
    assert artist_named(library, "A.B.Y.R.") == ""
    add_melody(library, "Novaya:d=4,o=5,b=120:c,e,g,c6", "novaya", title="Novaya", artist="Abyr", source="web")
    assert artist_named(library, "A.B.Y.R.") == "Abyr"


def test_one_name_is_not_a_part_of_another():
    assert same_artist("Cat Stevens", "Yusuf / Cat Stevens")
    assert not same_artist("Twenty One Pilots", "Stone Temple Pilots")


# ── Слова заказа ──────────────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize(("work", "said", "short"), [
    ("доктор дре стил", ["доктор", "дре", "стил"], True),  # «стил» — не служебное «стиль»
    ("u 2 one", ["u2", "one"], True),  # так грамматика отдаёт «U2 One»
    ("u 2", ["u2"], True),
    ("iron maiden", ["iron", "maiden"], False),
    ("калинка", [], False),  # одно слово ищет обычный поиск
    ("доктор абырвалг", [], False),  # такого слова в архиве нет
])
def test_words_of_the_order(archive, work, said, short):
    words, is_short = every_word(archive, work)
    assert ([term.word for term in words], is_short) == (said, short)


@pytest.mark.parametrize(("work", "letters"), [
    ("доктора дре", "drdre"), ("deep purple", "deeppurple"), ("mister president", "mrpresident"),
    ("доктор джонс", ""), ("star wars", ""), ("мистер бин", ""), ("доктор дре стил", ""),
])
def test_only_the_artist_is_named(archive, work, letters):
    """Имя исполнителя и больше ничего — а не название («Doctor Jones») и не то, что зовётся и так, и так."""
    assert _letters(artist_only(archive, work)) == letters


@pytest.mark.parametrize(("order", "signed"), [
    ("доктор дре стил", (["доктор", "дре"], ["стил"])),
    ("doctor jones", ([], ["doctor", "jones"])),  # так зовётся песня
    ("deep purple", (["deep", "purple"], [])),  # так зовётся группа
    ("star wars", None),  # и фильм, и его темы
])
def test_whose_name_and_whose_title(archive, order, signed):
    words, _short = every_word(archive, order)
    parts = divided(words, named_in_full(archive, words))
    assert (parts and tuple([term.word for term in part] for part in parts)) == signed


def test_long_words_that_are_not_a_name_are_found_as_before(archive):
    """«Hotel California» обычный поиск знает и сам — порядок его находок не трогаем."""
    hits = theme_finders(lambda: archive, None)[1]("hotel california")
    assert with_full_names(archive, "hotel california", hits) is hits


def test_only_the_single_piece_looks_for_every_word(archive):
    """Тема сета, мост ожидания и клубный трек ищут как прежде."""
    of_set, of_piece, bridge, of_track = theme_finders(lambda: archive, None)
    assert of_piece("доктор дре стил").names[0] in STILL_DRE
    for find in (of_set, bridge, of_track):
        assert not STILL_DRE & set(find("доктор дре стил").names)


# ── Что играет ────────────────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize(("text", "titles", "artist"), [
    ("сыграй мне доктор дре стил", {"Still Dre", "Still D R E"}, "Dr. Dre"),
    ("сыграй doctor jones", {"Doctor Jones", "Dr Jones", "Dr. Jones"}, "Aqua"),
    ("сыграй U2 One", {"One"}, "U2"),
])
def test_the_named_piece_plays(parser_of, pieces, text, titles, artist):
    """Каждое слово заказа стоит в записи — играет она, что бы ни ответила модель."""
    wrong = {text: {"composer": "Muzio Clementi", "work": "Doctor Gradus ad Parnassum"}}
    title, played = _played(_order(parser_of(Model(wrong, wrong)), pieces, text))
    assert title in titles and _letters(played) == _letters(artist)


@pytest.mark.parametrize(("text", "artist"), [
    ("сыграй что-нибудь из доктора дре", "Dr. Dre"), ("сыграй дип пёрпл", "Deep Purple"),
    ("сыграй iron maiden", "Iron Maiden"),
])
def test_an_order_of_the_artist_plays_the_artist(parser_of, pieces, text, artist):
    """Назван один исполнитель — играет его пьеса, а не чужая: у «No Diggity» Дре в гостях, «How Deep Is Your Love» —
    просто похожее слово."""
    assert _letters(_played(_order(parser_of(Model()), pieces, text))[1]) == _letters(artist)


def test_an_address_is_not_the_author(archive):
    """«Mr» и «Dr» стоят в сотнях имён поля «композитор» партитур — «Mr. Blue Sky» от этого не чья-то пьеса."""
    everyone = SimpleNamespace(composer_role=lambda word: True, composer_core=lambda words: words)
    ref = work_ref(terms(archive, "mister blue sky"), "", everyone, {})
    assert [word.said for word in ref.title] == ["mister"]


# ── Что ответила модель ───────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize(("name", "letters"), [
    ("Dr. Dre", "drdre"), ("AC/DC", "acdc"), ("Muzio Clementi", "clementi"), ("Massive Attack", ""),
    ("Twenty One Pilots", ""),
])
def test_the_author_is_the_whole_name(archive, scores, name, letters):
    """Подпись сверяется с именем целиком: «Attack» стоит и в чужом имени, «Pilots» — у Stone Temple Pilots."""
    assert _letters(Catalog(lambda: archive, scores).composer(name)) == letters


def test_a_double_surname_does_not_get_into_the_title(parser_of, pieces):
    """«Saint» чаще стоит в названиях и искалось в них: «Aquarium» Сен-Санса сходил за «Danse Macabre». Её ноты не
    собираются — играет другая пьеса автора, но замена названа."""
    text = "сыграй пляску смерти"
    told = {text: {"composer": "Camille Saint-Saens", "work": "Danse Macabre"}}
    parser = parser_of(Model(told, told))
    assert _parse(parser, text).query == "Saens Danse Macabre"
    result = _order(parser, pieces, text)
    assert _title(result) == "Aquarium" and result.data["played"]["replacement_for"]


def test_the_artist_in_the_title_field_leaves_the_title_open(parser_of, pieces):
    """Модель записала в «произведение» имя исполнителя, а слова названия остались непонятыми — спрашиваем ещё раз."""
    text = "сыграй доктор дре абырвалг"
    model = Model({text: {"work": "Dr. Dre"}}, {text: {"composer": "Dr. Dre", "work": "Still Dre"}})
    assert _title(_order(parser_of(model), pieces, text)) in {"Still Dre", "Still D R E"}
    assert model.calls == [(text, False), (text, True)]


def test_the_model_is_asked_about_an_order_with_an_address(parser_of):
    """Архив знает и «доктор», и «марио», но обращение ничего не называет: в поиск без ответа модели идёт «марио»."""
    text, model = "сыграй доктор марио", Model()
    assert _parse(parser_of(model), text).query == "mario"
    assert model.calls[0] == (text, False)


def test_a_short_name_said_in_russian_letters(parser_of, pieces):
    """«Сам 41» и «мистер вэйн» раньше переспрашивались: понятым был один обрывок. Целиком они звучат как Sum 41 и
    «Mr. Vain»."""
    model = Model()
    assert _played(_order(parser_of(model), pieces, "сыграй сам 41"))[1] == "Sum 41"
    assert _played(_order(parser_of(model), pieces, "сыграй мистер вэйн"))[0] == "Mr. Vain"
    assert model.calls == []


# ── Переспрос вместо чужой пьесы ──────────────────────────────────────────────────────────────────────────────────


def _no_answer(*_question, think=True):
    return "error", None, "timeout"


@pytest.mark.parametrize("ask", [Model, lambda: _no_answer, lambda: None], ids=["не узнала", "молчит", "модели нет"])
def test_the_rest_of_the_order_does_not_play(parser_of, pieces, ask):
    """Понятого слова мало, чтобы назвать пьесу: «карлу» сыграл бы чужую (Черни — тоже Карл)."""
    result = _order(parser_of(ask()), pieces, "сыграй карлу збл")
    assert (result.success, result.data["reason"]) == (False, "not_found")
    assert result.data["message"] == doubt_text("карлу збл")


@pytest.mark.parametrize(("text", "limit_s"), [
    ("сыграй карлу збл", request_slots.THINK_DOUBT_S),
    ("давай вагнера полет волкирий ебанем", 1.5),
])
def test_the_answer_is_awaited_longer_when_nothing_else_can_play(parser_of, monkeypatch, text, limit_s):
    """Без ответа модели «карлу збл» играть нечем — ждём до срока переспроса; «валькирий» хватает и без него."""
    waits = []
    monkeypatch.setattr(slot_answers, "later", lambda spawn, run: lambda s: (bool(waits.append(s)), None))
    _parse(parser_of(Model()), text, wait_s=1.5)
    assert waits[0] == pytest.approx(limit_s, abs=1.0) and waits[0] <= limit_s
