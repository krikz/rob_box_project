"""#3609 — русские песни библиотеки: «сыграй голубой вагон», «спойте хором маленькой ёлочке холодно зимой».

24.12.2026 хор четырнадцать раз ответил «не нашёл ноты»: архив рингтонов русских песен почти не знает. Песни лежат в
``data/rtttl_ru.jsonl`` (:mod:`rob_box_mcp_tools.core.rtttl_ru`), узнаёт их указатель имён
(:mod:`rob_box_mcp_tools.core.ru_song_names`), а играет тот же путь, что любую пьесу.
"""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from rob_box_mcp_tools.core.rtttl_library import RtttlLibrary, _default_archive
from rob_box_mcp_tools.core.rtttl_ru import SOURCE, records, slug, songs
from rob_box_mcp_tools.core.ru_song_names import named, ru_song
from rob_box_mcp_tools.engine.choir_order import asked_piece, piece_of
from rob_box_mcp_tools.engine.known_piece import knows_order
from rob_box_mcp_tools.engine.request_slots import Catalog
from rob_box_mcp_tools.engine.search import find
from rob_box_music.arrange.hook import from_rtttl
from rob_box_music.rtttl import parse_rtttl, rtttl_meter

from .test_issue_3609_title_by_words import Model, _order, _parse, _title, piece_chain, score_catalog, slot_parser

pytestmark = pytest.mark.unit

#: Партитуры каталога — ``(id, название, автор, размер)``: русской песни среди них нет.
NOTES = (("pdmx:carol", "Carol of the Bells", "Mykola Leontovych", (4, 4)),)


@pytest.fixture(scope="module")
def library(tmp_path_factory):
    return RtttlLibrary(db_path=str(tmp_path_factory.mktemp("russian") / "voice_memory.db"))


@pytest.fixture(scope="module")
def pieces(library, tmp_path_factory):
    return piece_chain(library, score_catalog(tmp_path_factory.mktemp("russian_scores"), NOTES))


@pytest.fixture
def model():
    return Model()


@pytest.fixture
def parser(library, pieces, model):
    return slot_parser(library, None, pieces, model)


# ── Файл песен ────────────────────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize("song", songs(), ids=lambda song: slug(song["names"][0]))
def test_a_song_is_a_whole_melody(song):
    """Ноты читаются, темп человеческий, такты полные: обрывок такта сбил бы повтор мелодии."""
    _name, bpm, notes = parse_rtttl(records()[slug(song["names"][0])]["rtttl"])
    beats = {"4/4": 4, "3/4": 3}[song["meter"]]
    assert 60 <= bpm <= 180
    assert sum(pitch is not None for pitch, _length in notes) >= 16
    assert sum(length for _pitch, length in notes) % beats == pytest.approx(0)


def test_every_song_has_its_own_record():
    assert len(records()) == len(songs())


def test_the_notes_say_the_meter():
    """По нему хук сета знает: пауза в начале записи — место первой ноты в такте."""
    said = {name: rtttl_meter(record["rtttl"]) for name, record in records().items()}
    assert said == {slug(song["names"][0]): tuple(map(int, song["meter"].split("/"))) for song in songs()}


def test_a_set_puts_the_strong_beat_under_the_kick():
    """«В ле-су ро-ди-лась»: на «раз» — «ле-», а не затакт «в». Раньше так сдвигались 49 песен из 101."""
    hook, _key = from_rtttl(records()["v_lesu_rodilas_yolochka"]["rtttl"], "x", 100, 0, "major")
    top = hook.notes[0].midi
    assert [(note.beat, note.midi - top) for note in hook.notes[:4]] == [(0.0, 0), (0.5, 0), (1.0, -2), (1.5, 0)]


# ── Имена ─────────────────────────────────────────────────────────────────────────────────────────────────────────────


def _bare(name):
    """Как пишет STT: строчными, без «ё» и знаков."""
    return " ".join("".join(ch if ch.isalnum() else " " for ch in name.lower().replace("ё", "е")).split())


@pytest.mark.parametrize("spelled", [str, _bare, lambda name: slug(name).replace("_", " ")],
                         ids=["as_written", "as_heard", "latin"])
def test_every_name_calls_its_song(spelled):
    wrong = [name for song in songs() for name in song["names"] if named(spelled(name)) != slug(song["names"][0])]
    assert wrong == []


@pytest.mark.parametrize(("said", "title"), [
    ("голубого вагона", "Голубой вагон"),
    ("нашу любимую детскую песенку голубой вагон", "Голубой вагон"),
    ("ещё раз голубой вагон", "Голубой вагон"),
    ("голубой вагон из крокодила гены", "Голубой вагон"),
    ("из крокодила гены голубой вагон", "Голубой вагон"),
    ("белогривых лошадок", "Облака"),
    ("облака белогривые лошадки", "Облака"),
    ("постой паровоз не стучите колеса", "Постой, паровоз"),
    ("антошка пойдем копать картошку", "Антошка"),
    ("ваше благородие", "Ваше благородие, госпожа Удача"),
    ("лесу родилась елочка", "В лесу родилась ёлочка"),
    ("семь сорок", "Семь сорок"),
    ("песенку чебурашки", "Песенка Чебурашки"),
    ("песенку про 5 минут", "Пять минут"),
    ("если у вас нет тети", "Если у вас нету тёти"),
    ("про белых медведей", "Песенка о медведях"),
    ("ехали на тройке", "Дорогой длинною"),
    ("миллион алых роз пугачевой", "Миллион алых роз"),
    ("группу крови цоя", "Группа крови"),
    ("марш прощание славянки", "Прощание славянки"),
    ("матросский танец яблочко", "Яблочко"),
    ("хэппи нью йер группы абба", "Happy New Year"),
    ("happy new year abba", "Happy New Year"),
    ("коня группы любэ", "Выйду ночью в поле с конём"),
    ("зиму эдуарда хиля", "Потолок ледяной, дверь скрипучая"),
    ("издалека долго течёт река волга", "Течёт река Волга"),
    ("ветер перемен из мэри поппинс", "Ветер перемен"),
    ("ухнем", "Эй, ухнем"),
])
def test_a_name_is_heard_in_human_words(said, title):
    """Имя склоняют, договаривают строчку или называют половину."""
    assert named(said) == slug(title)


@pytest.mark.parametrize("said", [
    "в семь сорок",  # время
    "на день победы",  # повод
    "все равно",  # слова короткие и ходовые — не половина имени «А нам всё равно»
    "на пять минут",  # срок
    "вальс снежинок",  # Чайковский, а не «Песня о снежинке»
    "к новому году",  # повод, а не «Новый год к нам мчится»
    "катюша маслова",  # не та Катюша
    "кони привередливые",  # Высоцкий, а не «Конь»
    "зима",  # Вивальди, а не Эдуард Хиль
    "какой прекрасный мир",  # Армстронг, а не «Как прекрасен этот мир»
    "бродячие артисты группы веселые ребята",  # исполнитель, а не марш
    "песня",
    "вальс",
    "день рождения",
    "",
])
def test_other_words_call_no_song(said):
    assert named(said) == ""


# ── Библиотека ────────────────────────────────────────────────────────────────────────────────────────────────────────


def test_a_song_is_a_record_but_not_a_part_of_the_archive(library):
    """Песню отдаёт ``get`` по имени записи; в поиск и словарь архива её слова не попадают — чужих заказов не меняют."""
    record = library.get("goluboy_vagon")
    assert (record["title"], record["artist"], record["source"]) == ("Голубой вагон", "Владимир Шаинский", SOURCE)
    assert all(found["source"] != SOURCE for found in library.search("голубой вагон", limit=50))
    assert find(library, "голубой вагон").record == record


def test_a_library_of_its_own_archive_has_no_songs(tmp_path):
    library = RtttlLibrary(str(tmp_path / "voice_memory.db"), str(_default_archive()))
    assert ru_song(library, "голубой вагон") is None


# ── Заказ ─────────────────────────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize(("text", "title"), [
    ("сыграй голубой вагон", "Голубой вагон"),
    ("сыграй в лесу родилась ёлочка", "В лесу родилась ёлочка"),
    ("включи песенку про белогривых лошадок", "Облака"),
    ("сыграй танец маленьких утят", "Танец маленьких утят"),
    ("сыграй катюшу на органе", "Катюша"),
])
def test_the_song_plays_and_the_model_is_not_asked(parser, pieces, model, text, title):
    assert _title(_order(parser, pieces, text)) == title
    assert model.calls == []


def test_the_slots_say_the_song_is_named(parser):
    slots = _parse(parser, "сыграй голубой вагон")
    assert (slots.source, slots.query, slots.work_confirmed, slots.doubt) == ("code", "голубой вагон", True, "")


def test_the_model_may_name_the_song_too(library):
    """«Катюшу на баяне» модель переписывает латиницей — это та же песня, а не выдумка."""
    catalog = Catalog(lambda: library, None)
    assert catalog.work("Katyusha", "")
    assert not catalog.work("Katyusha Maslova", "")


@pytest.mark.parametrize(("text", "known"), [
    ("сыграй голубой вагон", True),
    ("включи голубой вагон", True),
    ("сыграй облака", True),
    ("включи облака", False),  # одно слово без «сыграй» — может быть и не о музыке
])
def test_the_robot_knows_such_an_order(parser, pieces, model, text, known):
    assert knows_order(parser, pieces, text) is known


def test_the_choir_finds_the_notes(parser, pieces, model):
    """Живой отказ 24.12: «Не нашёл ноты «маленькой ёлочке холодно зимой»»."""
    tool = SimpleNamespace(_slots=parser, _pieces=pieces, _seed=lambda: 5)
    pick, _played = asked_piece(tool, "маленькой ёлочке холодно зимой")
    piece = piece_of(tool, pick, ["маленькой ёлочке холодно зимой"])
    assert piece.title == "Маленькой ёлочке холодно зимой"
    assert piece.record == records()["malenkoy_yolochke_holodno_zimoy"]
    assert model.calls == []
