"""#3609 — «сыграй чардаш на пять минут»: срок в заказе пьесы или трека — сколько звучать, а не слова названия.

Срок снимают со слов заказа и с реплики хода (``asked_time``), переводят в доли (``play_beats``), а конец трека
отсчитывает ``PlayerOwner`` — здесь на симуляторе клока.
"""

from __future__ import annotations

import json
from types import SimpleNamespace

import pytest

from rob_box_mcp_tools.engine.play_time import asked_time, play_beats
from rob_box_music.source import Route

from .test_engine_classic import _picker
from .test_engine_classic import _tools as classic_tools
from .test_engine_player_owner import FakeAdapter, _owner, _program
from .test_engine_request_music import _tools
from .test_engine_session import _rig, _started

pytestmark = pytest.mark.unit


# ── Сколько долей звучать ─────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize(("seconds", "beats"), [
    (300, 640.0),  # 4,7 прохода — пять
    (100, 256.0),  # полтора с лишним — два
    (90, 128.0),  # чуть меньше полутора — один
    (64, 128.0),
    (62, 128.0),  # не хватило двух секунд — пьеса доигрывает
    (30, 64.0),  # меньше прохода — до конца фразы
    (1, 16.0),
    (None, None),
])
def test_a_piece_ends_where_a_pass_or_a_phrase_ends(seconds, beats):
    """Проход формы здесь — 128 долей, 64 секунды."""
    assert play_beats(SimpleNamespace(form_beats=128.0, bpm=120.0, bar_beats=4.0), seconds) == beats


@pytest.mark.parametrize(("seconds", "beats"), [(1, 12.0), (30, 60.0), (47, 96.0), (100, 192.0)])
def test_a_waltz_ends_on_its_own_phrase(seconds, beats):
    """Фраза вальса — четыре его такта, 12 долей: на 16-й доле срок обрывал бы такт. Проход — 96 долей, 48 секунд."""
    assert play_beats(SimpleNamespace(form_beats=96.0, bpm=120.0, bar_beats=3.0), seconds) == beats


def test_a_phrase_does_not_go_beyond_the_form():
    assert play_beats(SimpleNamespace(form_beats=100.0, bpm=120.0, bar_beats=4.0), 49) == 100.0


# ── Срок в словах заказа ──────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize(("text", "heard", "expected"), [
    ("чардаш", "сыграй чардаш на пять минут", (300.0, "чардаш", "сыграй чардаш")),
    ("чардаш на пять минут", "сыграй чардаш на пять минут", (300.0, "чардаш", "сыграй чардаш")),
    ("чардаш на полчаса", None, (1800.0, "чардаш", None)),
    ("Csárdás", "сыграй чардаш на пять минут", (300.0, "Csárdás", "сыграй чардаш")),  # модель назвала по-своему
    ("чардаш", "сыграй чардаш на пять минут, а потом калинку", (300.0, "чардаш", "сыграй чардаш, а потом калинку")),
    ("калинка", "сыграй калинку на балалайке и на пять минут", (300.0, "калинка", "сыграй калинку на балалайке и")),
    ("чардаш", "сыграй чардаш на час и пусть чардаш будет весёлым",
     (3600.0, "чардаш", "сыграй чардаш и пусть чардаш будет весёлым")),
    ("ёлочка", "сыграй ёлочку на пять минут", (300.0, "ёлочка", "сыграй ёлочку")),
    ("музыка", "включи музыку на пять минут", (300.0, "музыка", "включи музыку")),
])
def test_the_time_is_not_a_part_of_the_title(text, heard, expected):
    assert asked_time(text, heard) == expected


@pytest.mark.parametrize(("text", "heard"), [
    ("чардаш", "сыграй чардаш"),
    ("чардаш", None),
    ("чардаш", ""),
    ("пять минут", "сыграй пять минут"),  # песня из «Карнавальной ночи»
    ("калинка", "сыграй чардаш на пять минут, а потом калинку"),
    ("чардаш", "покажи огонь на десять секунд и сыграй чардаш"),
    ("включи музыку", "поставь будильник на час и включи музыку"),
    ("ёлочка", "помолчи на десять секунд, а потом сыграй ёлочку"),
])
def test_an_order_without_a_time_of_its_own_stays_as_said(text, heard):
    """Срока нет или он у другой просьбы: слова заказа отделены от него союзом."""
    assert asked_time(text, heard) == (None, text, heard)


# ── Что звучит ────────────────────────────────────────────────────────────────────────────────────────────────────


def _playing(rig):
    """Трек встал: ``(событие started, факты снимка)``."""
    rig.clock.run_until(rig.clock.beat + 2)
    return _started(rig)[0], json.loads(rig.states[-1])["dj"]


def _ends_at(rig, beat):
    rig.clock.run_until(beat - 1)
    assert [event["event"] for event in rig.events] == ["started"]
    rig.clock.run_until(beat + 1)
    assert [event["event"] for event in rig.events] == ["started", "finished"]
    assert json.loads(rig.states[-1])["state"] == "idle"


@pytest.mark.parametrize(("time", "beats"), [
    ("на пять минут", 14 * 36),  # 500 долей при 100 ударах — почти 14 проходов
    ("на пять секунд", 16),
])
def test_a_piece_plays_as_long_as_asked(time, beats):
    """«Калинка» — проход 36 долей, 22 секунды: раньше после него наступала тишина."""
    rig, asked = _rig(), []
    _dj, request = classic_tools(rig, _picker(asked))
    result = request.execute(intent="melody", text=f"калинку {time}", heard_text=f"сыграй калинку {time}")
    assert result.success and asked == ["калинку"]
    started, facts = _playing(rig)
    assert (started["form_beats"], facts["length_s"]) == (36.0, beats * 60 / 100)
    _ends_at(rig, started["start_beat"] + beats)


def test_a_track_of_a_style_ends_too():
    """Без срока клубный трек идёт по кругу до стопа, и длины у него нет (``test_engine_request_music``)."""
    rig = _rig()
    _dj, request = _tools(rig)
    said = "включи клубняк на десять минут"
    assert request.execute(intent="track", text=said, heard_text=said).success
    started, facts = _playing(rig)
    pass_s = started["form_beats"] * 60 / started["bpm"]
    assert abs(facts["length_s"] - 600) <= pass_s / 2 and facts["length_s"] > pass_s
    _ends_at(rig, started["start_beat"] + facts["length_s"] * started["bpm"] / 60)


def test_the_owner_counts_from_the_first_beat_of_the_track():
    """Трек встал на 256-й доле: конец — через названные доли от неё, а не от запуска."""
    adapter, ends = FakeAdapter(), []
    adapter.at = lambda beat, _finish: ends.append(beat)
    owner, states, _events, _now = _owner(adapter)
    owner.play(_program(), once=True, beats=640.0)
    adapter.fire()
    assert ends == [896.0]
    assert json.loads(states[-1])["dj"]["length_s"] == round(640 * 60 / 132, 1)


# ── Кому срок отдаётся словами ────────────────────────────────────────────────────────────────────────────────────


def test_the_choir_hears_the_time_itself():
    _dj, request = _tools(_rig())
    request.choir = SimpleNamespace(start=lambda _tool, *asked, chat=None: asked)
    text, heard = "калинку на пять минут", "спой хором калинку на пять минут"
    assert request.order("melody", text, heard_text=heard) == (text, heard, None)


def test_a_song_is_ordered_with_the_words_of_the_person():
    _dj, request = _tools(_rig())
    request._source = SimpleNamespace(route=lambda ask, **_facts: Route("generate", "generate:robot_song", ask))
    request._song_order = SimpleNamespace(handles=lambda _route: True, start=lambda _ask, said, *_rest: said)
    said = "спой песню про кота на две минуты"
    assert request.order("track", said, heard_text=said) == ("track", said, None, None, None, said)


def test_a_bridge_waits_for_the_song_and_not_for_the_time():
    """Мост звучит, пока песня пишется: «на пять секунд» просили её, а не ожидание."""
    rig = _rig(tracks=1)
    _dj, request = _tools(rig)
    assert request.order("track", "клубняк на пять секунд", gen_failed="pending").success
    bridge, facts = _playing(rig)
    rig.clock.run_until(bridge["start_beat"] + 3 * bridge["form_beats"])
    assert rig.owner.now_playing()["track_id"] == bridge["track_id"] and "length_s" not in facts
    assert [event for event in rig.events if event["event"] == "finished"] == []
