"""Народные песни хором со словами (#5542): «Калинку» хор пел на «на-на».

Таблица ``data/folk_words.json`` проверяется целиком: слогов в куплете столько же, сколько нот в мелодии, аккорды
кончаются вместе с ней. Партитур в репозитории нет, их мелодии здесь заменяет ровная линия из стольких же нот.
"""

from __future__ import annotations

import json
import re
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from rob_box_mcp_tools.core.rtttl_ru import records
from rob_box_mcp_tools.engine import choir_find as cf
from rob_box_mcp_tools.engine.classic import ClassicPick
from rob_box_mcp_tools.engine.gen.choir import ChoirPiece, name_key
from rob_box_mcp_tools.engine.gen.choir_notes import order_song
from rob_box_mcp_tools.engine.gen.folk_form import TOP, chords_of, folk_form, tolled
from rob_box_mcp_tools.engine.gen.folk_words import TABLE, FolkSong, folk_song, folk_songs, laid, slots
from rob_box_music.arrange.choir import ChoirSong, Sound
from rob_box_music.arrange.choir_form import sing_form
from rob_box_music.works import SCORE

pytestmark = pytest.mark.unit

SONGS = {song.names[0]: song for song in folk_songs()}
every_song = pytest.mark.parametrize("song", list(SONGS.values()), ids=list(SONGS))


def line(count, per_bar=4.0, start=0.0) -> ChoirSong:
    """Ровная мелодия четвертями с доли ``start``."""
    notes = tuple((60 + index % 5, start + index, 1.0) for index in range(count))
    return ChoirSong(120.0, per_bar, 0, "major", notes, chords=((0.0, start + count, (0, 4, 7)),))


def tune_of(song: FolkSong) -> ChoirSong:
    if song.score:
        return line(song.notes)
    record = records()[song.record]
    return order_song({"record": record, "title": record["title"]})


def sung(song: FolkSong, tune: ChoirSong):
    """Форма песни, где звук каждого слога — он сам, а тянется он на «-»."""
    told = laid(tune, song)
    words = tuple(tuple((note[1], Sound(dict((at, text) for at, text, _last in verse).get(note[1], "-")))
                        for note in told.song.lead) for verse in told.song.lyrics)
    return folk_form(replace(told, song=replace(told.song, words=words)), song)


# --- таблица ---


@every_song
def test_every_verse_fits_its_tune(song):
    told = laid(tune_of(song), song)
    assert told is not None and len(told.song.lyrics) == len(song.verses)
    syllables = [text for verse in told.song.lyrics for _at, text, _last in verse]
    assert [text for text in syllables if len(re.findall("[аеёиоуыэюя]", text.lower())) != 1] == []
    assert song.by and bool(song.record) != bool(song.score) and (not song.score or song.title and song.notes)


@every_song
def test_the_words_are_written_as_people_write_them(song):
    """Они едут подписью к файлу песни: буквы те же, а знаков слогов и нот нет."""
    letters = re.compile("[а-яё]", re.IGNORECASE)
    assert letters.findall(song.text) == letters.findall("".join(song.verses))
    assert not set("_=|") & set(song.text) and len(song.text.split("\n\n")) == len(song.verses)
    assert ChoirPiece("песня", "record:x", folk=song).lyrics == song.text


def test_the_choir_and_a_new_sentence_start_a_new_line():
    assert SONGS["во поле берёза стояла"].text.splitlines()[:3] == [
        "Во поле берёза стояла, во поле кудрявая стояла.", "Люли, люли, стояла, люли, люли, стояла.",
        "Некому берёзу заломати, некому кудряву заломати."]
    assert SONGS["из за острова на стрежень"].text.startswith("Из-за острова на стрежень, на простор речной волны")


@every_song
def test_the_written_chords_end_with_the_tune(song):
    if song.chords:
        tune = tune_of(song)
        written = chords_of(song.chords)
        assert sum(beats for _at, beats, _tones in written) == tune.bars * tune.per_bar
        assert len(written) == len(song.chords.split())  # ни один аккорд не прочитан наполовину


@every_song
def test_the_song_is_sung_within_the_voices(song):
    form = sung(song, tune_of(song))
    heights = [midi for part in form.parts for midi, _at, _beats in part.melody]
    assert max(heights) <= TOP and "loud" in {part.kind for part in form.parts}
    assert sing_form(form, song.style).under_lead  # слова слышно: хор под солистом тише


def test_one_name_is_one_song():
    keys = [name_key(name) for song in folk_songs() for name in song.names]
    assert len(keys) == len(set(keys))
    assert json.loads(TABLE.read_text(encoding="utf-8"))[0]["names"]


# --- запись куплета ---


@pytest.mark.parametrize("verse, notes", [
    ("Ка-лин-ка мо-я!", [["Ка"], ["лин"], ["ка"], ["мо"], ["я"]]),
    ("мо_-я", [["мо"], [], ["я"]]),
    ("бе-рё=зу", [["бе"], ["рё", "зу"]]),
    ("в рожь — к ми-ло-му", [["в.рожь"], ["к.ми"], ["ло"], ["му"]]),
    ("вас я =в не-доб=рый час", [["вас"], ["я", "в.не"], ["доб", "рый"], ["час"]]),
])
def test_how_a_verse_is_written(verse, notes):
    assert [[text for text, _last in slot.syllables] for slot in slots(verse)] == notes


def test_the_choir_joins_at_the_bar():
    assert [slot.turn for slot in slots("Ой да | лю-ли | ой")] == [None, None, True, None, False]
    assert [slot.turn for slot in slots("| Лю-ли")] == [True, None]


def test_two_syllables_share_a_note_and_the_others_hold_it():
    """Второй куплет делит ноту, и у первого слог тянется на обе половины."""
    told = laid(line(3), FolkSong(("п",), ("раз два три", "раз два=три шесть"), "народная", record="r"))
    assert [note[1:] for note in told.song.lead] == [(0.0, 1.0), (1.0, 0.5), (1.5, 0.5), (2.0, 1.0)]
    assert [at for at, _text, _last in told.song.lyrics[0]] == [0.0, 1.0, 2.0]
    assert [(at, text) for at, text, _last in told.song.lyrics[1]] == [
        (0.0, "раз"), (1.0, "два"), (1.5, "три"), (2.0, "шесть")]


def test_a_word_is_not_broken_by_a_pause():
    """Рингтон отрывист: «яб | лоч-ко». Между словами вдох остаётся."""
    notes = ((60, 0.0, 1.0), (62, 1.5, 0.5), (64, 2.0, 0.5), (65, 3.0, 1.0))
    told = laid(replace(line(4), melody=notes), FolkSong(("п",), ("яб-лоч-ко я",), "народная", record="r"))
    assert [note[1:] for note in told.song.lead] == [(0.0, 1.5), (1.5, 0.5), (2.0, 0.5), (3.0, 1.0)]


def test_a_changed_tune_is_left_without_words():
    assert laid(line(4), FolkSong(("п",), ("раз два три",), "народная", record="r")) is None


# --- песня по кускам ---


def test_the_soloist_starts_and_the_choir_joins():
    """Запев — солист, со второго куплета женский голос; затакт припева звучит до его такта."""
    song = FolkSong(("п",), ("раз два три раз два | три раз два три",) * 2, "народная", record="r", again=False)
    form = sung(song, line(9, start=2.0))
    assert [(part.kind, part.bars, part.solo) for part in form.parts[1:]] == [
        ("quiet", 1, "male"), ("loud", 1, "male"), ("build", 1, "female"), ("loud", 1, "female")]
    solo, choir = form.parts[1:3]
    assert [at for _midi, at, _beats in solo.melody] == [-2.0, -1.0, 0.0, 1.0, 2.0]
    assert [at for _midi, at, _beats in choir.melody] == [-1.0, 0.0, 1.0, 2.0]
    assert [word.text for word in choir.words] == ["три", "раз", "два", "три"]


def test_the_bell_tolls_under_the_evening_bells():
    """«Вечерний звон»: бас бьёт на первую и третью долю — основной тон и квинта."""
    song = SONGS["вечерний звон"]
    form = sung(song, tune_of(song))
    first = form.parts[1]
    assert [(at, beats) for _midi, at, beats in first.bass[:3]] == [(0.0, 2.0), (2.0, 2.0), (4.0, 2.0)]
    assert (first.bass[1][0] - first.bass[0][0]) % 12 == 7
    plan = tolled(sing_form(form, song.style))
    bass = {note[3].text for voice in plan.voices if voice.group == "bass" for note in voice.clip.notes}
    assert song.bell and bass == {"бом"} and not SONGS["калинка"].bell


def test_the_refrain_returns_at_the_end():
    form = sung(SONGS["калинка"], tune_of(SONGS["калинка"]))
    assert [part.kind for part in form.parts] == ["intro", "loud", "quiet", "loud"] and form.parts[1] == form.parts[3]


# --- откуда хор её берёт ---


def search(found=None):
    """Тул заказа: поиск нашёл ``found``, записи — из ``data/rtttl_ru.jsonl``, партитура одна."""
    def source(material_id):
        return {SONGS["калинка"].score: (Path("kalinka.json"), "folk")}[material_id]

    chain = SimpleNamespace(asked=lambda *_args: (found, {}) if found else None, record=lambda name: records()[name])
    return SimpleNamespace(_slots=None, _pieces=chain, _dj=SimpleNamespace(_scores=SimpleNamespace(source=source)),
                           _seed=lambda: 5)


@pytest.mark.parametrize("name", ["калинку", "Калинка-малинка"])
def test_a_folk_song_is_sung_with_its_words(name):
    """Нот поиск не нашёл или нашёл другие — хор поёт те, под которые записаны слова."""
    for found in (None, ClassicPick(name, True, melody_id="pdmx:other", title="Kalinka", source=SCORE, work="Kalinka")):
        tool = search(found)
        pick, _played = cf.asked_piece(tool, name)
        piece = cf.piece_of(tool, pick, (name,))
        assert pick.found == (found is not None)
        assert (piece.title, piece.source_id, piece.score) == ("Калинка", SONGS["калинка"].score, "kalinka.json")
        assert {name, "калинка"} <= set(piece.names)  # любое из названий потом найдёт готовый хор
        order = json.loads(json.dumps(piece.order(Path("choir.mp3"))))
        assert FolkSong(**order["folk"]).verses == list(piece.folk.verses)


def test_the_tune_found_by_the_search_is_enough():
    """«Спой хором эх яблочко»: названия в таблице нет, а мелодия — та самая."""
    pick = ClassicPick("танец матросов", True, melody_id="yablochko", title="Яблочко", work="Яблочко")
    piece = cf.piece_of(search(pick), pick, ("танец матросов",))
    assert piece.folk is SONGS["яблочко"] and piece.record == records()["yablochko"]


def test_without_the_score_the_song_is_sung_as_before():
    song = SONGS["очи чёрные"]
    pick = ClassicPick("очи чёрные", True, melody_id="dark_eyes", title="Очи чёрные", work="Очи чёрные")
    tool = search(pick)
    tool._pieces.record = lambda name: {"name": name, "title": "Очи чёрные"}
    piece = cf.piece_of(tool, pick, ("очи чёрные",))
    assert folk_song(("очи черные",)) is song and piece.folk is None and piece.source_id == "dark_eyes"


def test_another_song_is_not_touched():
    assert folk_song(("катюша", "подмосковные вечера"), "pdmx:other") is None
