"""#3609 — заказ любой песни из группы: «сыграй новогоднюю песню», «что-нибудь из мультфильма», «спой хором детскую».

Ни одной песни такой заказ не называет, и поиск по словам не находил ничего. Группу задают метки, авторы и фильмы файла
песен (:mod:`rob_box_mcp_tools.core.ru_song_groups`), а песню из неё выбирает кубик: модели выбирать не из чего.
"""

from __future__ import annotations

import random
from collections import Counter
from types import SimpleNamespace

import pytest

from rob_box_mcp_tools.core.rtttl_library import RtttlLibrary, _default_archive
from rob_box_mcp_tools.core.rtttl_ru import slug, songs
from rob_box_mcp_tools.core.ru_song_groups import called, group, ru_group
from rob_box_mcp_tools.engine.choir_find import asked_piece, piece_of
from rob_box_mcp_tools.engine.chooser_model import ChainModel
from rob_box_mcp_tools.engine.known_piece import knows_order
from rob_box_music.choice import DeterministicChooser

from .test_issue_3609_title_by_words import Model, _order, _parse, piece_chain, score_catalog, slot_parser

pytestmark = pytest.mark.unit

SONGS = {slug(song["names"][0]): song for song in songs()}
#: Новогодние рингтоны архива — в той же группе.
CAROLS = {"jinglebe_6", "lastchri_5", "letitsno_2", "wewishyo"}
#: Партитуры каталога — ``(id, название, автор, размер)``: на групповой заказ они не отвечают.
NOTES = (("pdmx:carol", "Carol of the Bells", "Mykola Leontovych", (4, 4)),)


@pytest.fixture(scope="module")
def library(tmp_path_factory):
    return RtttlLibrary(db_path=str(tmp_path_factory.mktemp("groups") / "voice_memory.db"))


@pytest.fixture
def pieces(library, tmp_path):
    return piece_chain(library, score_catalog(tmp_path, NOTES))


@pytest.fixture
def model():
    return Model()


@pytest.fixture
def parser(library, pieces, model):
    return slot_parser(library, None, pieces, model)


def _tagged(*tags, without=()):
    """Песни файла со всеми метками ``tags`` и ни с одной из ``without``."""
    return {name for name, song in SONGS.items() if {*tags} <= {*song["tags"]} and not {*without} & {*song["tags"]}}


# ── Слова группы ──────────────────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize(("tag", "orders"), [
    ("christmas", ["новогоднюю песню", "что-нибудь новогоднее", "песню на новый год", "рождественскую мелодию",
                   "песню про зиму", "песенку про ёлку", "ещё одну новогоднюю песню", "новогоднюю для гостей"]),
    ("kids", ["детскую песенку", "песню для детей", "что-нибудь детское", "какую-нибудь весёлую детскую песню"]),
    ("tv", ["песню из мультфильма", "музыку из мультика", "что-нибудь из мультфильмов"]),
    ("movie", ["песню из фильма", "мелодию из кинофильма", "песню из кино"]),
    ("war", ["песню военных лет", "военную песню", "песню про войну"]),
    ("folk", ["народную песню", "застольную песню"]),
])
def test_the_words_call_every_song_of_the_kind(tag, orders):
    """Новогодние — только по слову о них: летом «детскую песенку» не ждут от «Ёлочки»."""
    expected = _tagged(tag) | CAROLS if tag == "christmas" else _tagged(tag, without=["christmas"])
    assert len(expected) >= 5
    assert {order: set(group(order)) for order in orders} == dict.fromkeys(orders, expected)


def test_a_russian_song_is_a_song_for_grown_ups():
    ours = _tagged(without=["world", "kids", "christmas"])
    assert set(group("русскую песню")) == ours
    assert set(group("советскую песню")) == {name for name in ours if SONGS[name]["artist"]}
    assert set(group("русскую народную песню")) == _tagged("folk", without=["world", "christmas"])


@pytest.mark.parametrize(("said", "artists"), [
    ("шаинского", {"Владимир Шаинский"}),
    ("песню владимира шаинского", {"Владимир Шаинский"}),
    ("что-нибудь композитора зацепина", {"Александр Зацепин"}),
    ("максима дунаевского", {"Максим Дунаевский"}),
    ("дунаевского", {"Максим Дунаевский", "Исаак Дунаевский"}),
    ("листова", {"Константин Листов"}),
    ("песню пахмутовой", {"Александра Пахмутова"}),
    ("цоя", {"Виктор Цой"}),
])
def test_an_author_calls_his_songs(said, artists):
    assert set(group(said)) == {name for name, song in SONGS.items() if song["artist"] in artists}


@pytest.mark.parametrize(("said", "film"), [
    ("из бриллиантовой руки", "Бриллиантовая рука"),
    ("песню из фильма бриллиантовая рука", "Бриллиантовая рука"),
    ("из электроника", "Приключения Электроника"),
    ("из ивана васильевича", "Иван Васильевич меняет профессию"),
    ("песню из иронии судьбы", "Ирония судьбы"),
    ("из ну погоди", "Ну, погоди"),
    ("мультик ну погоди", "Ну, погоди"),
    ("операция ы", "Операция Ы"),
    ("песню из операции", "Операция Ы"),
    ("из простоквашино", "Простоквашино"),
    ("мэри поппинс", "Мэри Поппинс"),
    ("песню из мэри поппинс", "Мэри Поппинс, до свидания"),
])
def test_a_film_calls_its_songs(said, film):
    """Песня там одна и новогодняя — играет она, хотя о Новом годе не сказано."""
    assert set(group(said)) == {name for name, song in SONGS.items() if film in song.get("from", ())}


def test_the_words_add_up():
    assert set(group("детскую новогоднюю песню")) == _tagged("kids", "christmas")
    assert set(group("новогоднюю песню из мультика")) == _tagged("tv", "christmas")
    assert group("военную песню из мультика") == group("военную песню")  # такой нет: мультфильм — пожелание


@pytest.mark.parametrize("said", [
    "зиму", "зиму вивальди", "времена года зима",  # пьеса, а не «про зиму»
    "русскую классику", "русский рок", "русский танец", "военный марш", "детский альбом",  # не песни
    "какую-нибудь песню", "любимую песню", "что-нибудь", "песню", "музыку", "",  # группа не названа
    "катюшу", "русскую песню калинку", "голубой вагон", "из бременских музыкантов",  # песня названа
    "кино", "из группы кино", "электронику", "александра", "томаса",  # исполнитель, жанр, имя
    "из винни пуха",  # таких песен нет
    "в детской",  # комната
    "что-нибудь из весёлых",  # и название фильма — не из одних общих слов: «Весёлые ребята»
    "листа", "на пианино листа", "хорал", "крылатые", "петра",  # не Листов, Хоралов, Крылатов, Петров
    "песню про погоду", "операцию",  # не «Ну, погоди» и не «Операция Ы»
])
def test_other_words_call_no_group(said):
    assert group(said) == ()


@pytest.mark.parametrize(("name", "names"), [
    ("чунга чангу", (slug("Чунга-чанга"),)),
    ("jingle bells", ("jinglebe_6",)),  # рингтон архива
    ("новогодняя песня", group("новогоднюю песню")),  # любая из них
    ("щедрик", ()),
    ("choir", ()),
])
def test_a_name_calls_its_song_or_the_whole_group(name, names):
    """По имени готового хора: какая это песня."""
    assert called(name) == names


def test_a_library_of_its_own_archive_has_only_its_songs(tmp_path):
    own = RtttlLibrary(str(tmp_path / "voice_memory.db"), str(_default_archive()))
    assert ru_group(own, "детскую песенку") == ()
    assert set(ru_group(own, "новогоднюю песню")) == CAROLS


# ── Заказ ─────────────────────────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize(("text", "work"), [
    ("сыграй новогоднюю песню", "новогоднюю песню"),
    ("включи песенку из мультфильма", "песенку из мультфильма"),
    ("сыграй что-нибудь шаинского", "шаинского"),
    ("сыграй народную песню на балалайке", "народную песню"),
])
def test_any_song_of_the_group_plays_and_the_model_is_not_asked(parser, pieces, model, monkeypatch, text, work):
    monkeypatch.setattr(pieces, "_chooser", SimpleNamespace(order=lambda question: pytest.fail("спросили модель")))
    result = _order(parser, pieces, text)
    assert result.success and result.data["melody_id"] in group(work)
    assert model.calls == []


def test_the_slots_name_no_song(parser):
    slots = _parse(parser, "сыграй новогоднюю песню")
    assert (slots.source, slots.query, slots.work_confirmed, slots.doubt) == ("code", "новогоднюю песню", False, "")


def test_a_song_played_lately_gives_way_to_the_others(pieces):
    """Жалоба владельца 24.12: «новогодняя выбирается всегда одна»."""
    pieces._dice = DeterministicChooser(ChainModel((), rng=random.Random(5)))
    before = Counter(pieces.play("новогоднюю песню", "", 5, None)[0].melody_id for _ in range(40))
    favourite, times = before.most_common(1)[0]
    assert len(before) > 5
    pieces.memory.remember({"melody_name": favourite})
    after = Counter(pieces.play("новогоднюю песню", "", 5, None)[0].melody_id for _ in range(40))
    assert after[favourite] < times / 2


@pytest.mark.parametrize(("text", "known"), [
    ("сыграй новогоднюю песню", True),
    ("включи детскую песню", True),
    ("включи песню из мультфильма", True),
    ("сыграй шаинского", True),
    ("включи детскую", False),  # комната или песня — решает модель
    ("включи свет в детской", False),
])
def test_the_robot_knows_such_an_order(parser, pieces, text, known):
    assert knows_order(parser, pieces, text) is known


# ── Хор ───────────────────────────────────────────────────────────────────────────────────────────────────────────────


def test_the_choir_sings_any_song_of_the_group(parser, pieces):
    """Каждая песня группы — та, о которой просили: судью находок спрашивать не о чем. А слова просьбы не становятся её
    названием, иначе готовой всегда бралась бы она одна."""
    tool = SimpleNamespace(_slots=parser, _pieces=pieces, _seed=lambda: 5)
    pick, _played = asked_piece(tool, "детскую песенку", lambda name, found: pytest.fail("спросили судью"))
    piece = piece_of(tool, pick, ["детскую песенку"])
    assert piece.source_id in group("детскую песенку")
    assert piece.names and not any(map(group, piece.names))
