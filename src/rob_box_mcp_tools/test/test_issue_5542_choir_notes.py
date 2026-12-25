"""Ноты заказа хора (#5542): новая песня звучит столько, сколько просили, и ложится на известную мелодию.

Живые просьбы 24.12.2026: «… на две минуты» прозвучала один раз за 89 секунд — дека повторяет песню только целиком, и
срок теперь закладывается в саму песню; «… под доктор дре» пелась на свою мелодию. Здесь — что решает робот: на сколько
раз поделить срок, чьи это ноты и лягут ли на них слова. Форму песни проверяет ядро, звук — соседний
``test_issue_5542_choir_sound``: ему нужна scipy, этому файлу — нет.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
from types import SimpleNamespace

import pytest

from rob_box_mcp_tools.engine.gen import choir_notes as cn
from rob_box_mcp_tools.engine.gen.audio import play_seconds, repeated
from rob_box_mcp_tools.engine.gen.choir import ChoirPiece
from rob_box_mcp_tools.engine.gen.choir_words import song_piece
from rob_box_music.arrange.verse import STRESS_MARK
from rob_box_music.material import ScoreMaterial, to_json
from rob_box_music.model import AudioTrack, Key, PitchEvent

pytestmark = pytest.mark.unit

#: Гамма рингтоном: записи каталога хватает нот и темпа.
SCALE = {"id": "scale", "name": "Scale", "title": "Scale", "artist": "",
         "rtttl": "Scale:d=4,o=5,b=120:c,d,e,f,g,a,b,c6,b,a,g,f,e,d,c,c"}
SCALE_STEPS = [2, 2, 1, 2, 2, 2, 1, -1, -2, -2, -2, -1, -2, -2, 0]
VOWELS = "аеёиоуыэюя"
#: Слова новой песни; ударение — знаком после гласной, как их отдаёт ``arrange.song_words``.
WORDS = {"title": "Ёлка до небес", **{part: [line.replace("'", STRESS_MARK) for line in lines] for part, lines in {
    "verse": ("На'ша ёлка до небе'с", "К не'й пришёл дрему'чий ле'с",
              "Ку'рит тру'бку Де'д Моро'з", "Нам пода'рки он принёс"),
    "chorus": ("Э'й ребя'та вы'ше но'с", "К на'м прие'хал Де'д Моро'з",
               "Кто' не спря'тался тот на'ш", "Подпева'й весёлый ма'рш"),
    "second": ("Снегови'к метёт поро'г", "За'яц е'ст большо'й пиро'г",
               "Во'лк танцу'ет с фонарём", "Мы' сейча'с ещё споём"),
}.items()}}
#: Насколько файл длиннее песни: тишина до первой доли и хвост зала.
AROUND_S = 0.8


def spoken(line):
    """Ответ движка на ``syllables``: слог на гласную, предлог из одной согласной — со следующим словом."""
    items, onset = [], []
    for word in line.lower().split():
        for letter in word:
            if letter == STRESS_MARK:
                items[-1]["nucleus"]["stress"] = 1
            elif letter in VOWELS:
                items.append({"text": letter, "onset": onset, "nucleus": {"ipa": letter, "stress": 0}, "coda": [],
                              "wordEnd": False, "phraseEnd": False})
                onset = []
            else:
                onset.append({"ipa": letter})
        if len(word) > 1:
            items[-1]["coda"], items[-1]["wordEnd"], onset = onset, True, []
    items[-1]["phraseEnd"] = True
    return items


def score_file(folder, meter=(3, 4)):
    """Файл библиотеки: мелодия и бас без аккордов, по умолчанию — вальс."""
    melody = tuple(PitchEvent(64 + (i * 2) % 7, float(i), 1.0, 2) for i in range(36))
    bass = tuple(PitchEvent(43 + i % 5, i * 3.0, 3.0, 2) for i in range(12))
    path = folder / f"score_{meter[0]}.json"
    path.write_text(to_json(ScoreMaterial("pdmx:w", "Waltz", "", "s", "PD", meter, 120, Key(0, "major"), melody, (),
                                          bass=bass)), encoding="utf-8")
    return str(path)


SYLLABLES = {line: spoken(line) for part in ("verse", "chorus", "second") for line in WORDS[part]}


def _form(**order):
    return cn.song_form({"words": WORDS, "seed": 4, **order}, SYLLABLES)


# ── срок ──

@pytest.mark.parametrize("asked, turns", [(120.0, 1), (170.0, 1), (300.0, 2), (600.0, 4)])
def test_the_song_is_as_long_as_it_was_asked_for(asked, turns):
    """Одна песня — до трёх минут; просят дольше — она звучит несколько раз, и вместе это тот же срок."""
    form = _form(seconds=asked)
    assert turns * cn.form_seconds(form) == pytest.approx(asked, abs=cn.NEAR_S * turns)
    file_s = cn.form_seconds(form) + AROUND_S
    track = AudioTrack("t", os.path.abspath("song.wav"), file_s, bpm_nominal=round(form.bpm))
    assert repeated(track, asked).passes == turns  # столько же раз её сыграет и дека
    assert play_seconds(repeated(track, asked)) == pytest.approx(asked, abs=5.0 * turns)


def test_without_a_time_the_song_is_as_long_as_it_likes():
    assert _form() == _form(seconds=None) and 60 < cn.form_seconds(_form()) < 120


def _songs_of(longest, shortest=0.0):
    """Мелодия, на которую споёшь от ``shortest`` до ``longest`` секунд; ``asked`` — какие сроки примеряли."""
    asked = []

    def form(seconds):
        asked.append(seconds)
        bars = min(max(seconds, shortest), longest) / 2 - 1  # такт — 2 с, последний — выкрик
        return SimpleNamespace(parts=[SimpleNamespace(bars=bars)], per_bar=4.0, bpm=120.0, seconds=seconds)
    return form, asked


@pytest.mark.parametrize("longest, asked, tried", [
    (180.0, 100.0, [100.0]), (180.0, 400.0, [400.0 / 3]),
    (114.0, 300.0, [150.0, 100.0]),  # быстрый вальс на полторы минуты не растянуть — споёт трижды
])
def test_a_short_tune_is_sung_more_times(longest, asked, tried):
    form, seen = _songs_of(longest)
    assert cn.lasting(form, asked).seconds == tried[-1] and seen == tried


def test_no_length_fits_and_the_closest_is_taken():
    form, seen = _songs_of(50.0, 50.0)
    assert cn.lasting(form, 120.0).seconds == 60.0  # дважды по 50 — ближе, чем один раз или трижды
    assert seen == [120.0, 60.0, 40.0, 30.0]


# ── на известную мелодию ──

def _intervals(notes):
    heights = [note[0] for note in notes]
    return [after - before for before, after in zip(heights, heights[1:])]


def test_the_words_lie_on_the_notes_of_the_known_song():
    form, own = _form(under={"title": "Scale", "record": SCALE}), _form()
    assert _intervals(form.parts[0].melody) == SCALE_STEPS  # вступление — сама мелодия, её и узнают
    assert any(part.tune for part in form.parts) and not any(part.tune for part in own.parts)


def test_the_words_on_a_known_song_last_as_long_as_asked(tmp_path):
    for notes in ({"record": SCALE}, {"score": score_file(tmp_path)}):
        assert cn.form_seconds(_form(under=notes, seconds=100.0)) == pytest.approx(100.0, abs=cn.NEAR_S)


@pytest.mark.parametrize("notes, carries", [
    ({"record": SCALE}, True), ({"record": {**SCALE, "rtttl": "Beep:d=4,o=5,b=120:c,c,c,c"}}, False),
    ({"score": (3, 4)}, True), ({"score": (5, 4)}, False)])
def test_the_robot_knows_beforehand_whether_the_words_will_lie(tmp_path, notes, carries):
    """Обещание вслух — до счёта голосов: гудок на одной ноте и размер 5/4 слов не несут."""
    if "score" in notes:
        notes = {"score": score_file(tmp_path, notes["score"])}
    assert cn.carries_words(ChoirPiece("Песня", "x", **notes)) is carries


# ── заказ ──

def test_the_order_comes_through_the_file_whole():
    song = cn.order_text({"words": WORDS})
    order = song_piece(song, "ёлка", 120.0).order(Path("song.mp3"))
    assert cn.order_text(json.loads(json.dumps(order))) == song


def test_an_order_without_notes_is_said():
    with pytest.raises(ValueError, match="нет ни рингтона, ни партитуры"):
        cn.order_song({"title": "x"})
