"""«Хором спой эту песню» после рэпа (#5542): хор поёт то, что робот только что читал.

Раньше просьба без названия брала с полки давно не петый хор: посреди рэпа робот пел прошлую песню. Что он читал,
приносит ход (``recited``, ``llm_adapter.TURN_CONTEXT_ARGS``). Стенд — ``test_issue_5542_choir_compose``; слова хору
раскладывает ядро (``given_words`` и его тесты).
"""

from __future__ import annotations

import pytest

from rob_box_mcp_tools.engine import choir_order as co
from rob_box_mcp_tools.engine.backing_deck import BackingDeck
from rob_box_mcp_tools.engine.engine_tools import music_busy
from rob_box_music.arrange.new_song import SongText

from .test_backing_deck import _confirm
from .test_issue_5542_choir_compose import CHAT, COMPOSE, SONG, studio  # noqa: F401 — фикстура
from .test_issue_5542_choir_order import _choir, stand  # noqa: F401 — фикстура

pytestmark = pytest.mark.unit

RAP = "Шифу держит плату\nЯ держу провода\nМы собрали хату\nИ зажгли города"
RAP_SONG = SongText(("раз строка",), ("припев",), ("три строка",), title="Провода")
THIS = "робот хором спой эту песню"
PROMISE = "Перекладываю это на голоса — через минуту-другую спою хором."


@pytest.fixture
def recital(studio, monkeypatch):  # noqa: F811
    """Робот только что читал рэп: ``given`` — что ушло раскладывать на голоса."""
    studio.given = []

    def sing(ask, said, given):
        studio.given.append((ask, said, given))
        return RAP_SONG

    monkeypatch.setattr(co, "sing_given", sing)
    return studio


def _ask(recital, text, recited=RAP, turn=None, chat=None):
    return recital.req.execute(intent="melody", text=text, heard_text=text, turn_id=turn, chat=chat, recited=recited)


@pytest.mark.parametrize("text", [THIS, "спой это хором", "теперь хором", "спой хором этот рэп",
                                  "а теперь спой хором то же самое", "спой хором то что ты только что читал"])
def test_the_choir_sings_what_the_robot_has_just_read(recital, text):
    _choir(recital.lib, "Калинка", ["калинка"])  # с полки её больше не берут
    result = _ask(recital, text)
    assert result.success and result.data["pending"] == co.NEW_SONG and result.data["title"] == ""
    assert result.data["source_message"] == PROMISE
    recital.jobs.pop()()
    assert recital.given == [("модель", text, RAP)] and not recital.wrote
    assert recital.said == ["Назвал: «Провода». Распеваемся."]
    assert recital.render.orders[0]["words"]["verse"] == list(RAP_SONG.verse)


def test_the_same_words_are_not_put_to_voices_twice(recital):
    _ask(recital, THIS, turn="1")
    recital.jobs.pop()()
    again = _ask(recital, "спой этот рэп хором", turn="2")
    assert again.data["library_id"] == recital.maker.shelf()[0]["id"] and not recital.jobs
    assert _ask(recital, THIS, recited=RAP + "\nИ едем домой", turn="3").data["pending"] == co.NEW_SONG


def test_it_is_said_and_sent_where_it_was_asked_for(recital):
    result = _ask(recital, THIS + " на две минуты и пришли файл", chat=CHAT)
    assert result.data["source_message"] == PROMISE + " Файл пришлю сюда."
    recital.jobs.pop()()
    assert recital.posts[0] == (CHAT, "Назвал: «Провода». Распеваемся.") and len(recital.posts) == 2
    assert recital.render.orders[0]["seconds"] == 120.0


@pytest.mark.parametrize("text", ["спой хором калинку", "спой хором эту калинку"])
def test_a_named_song_is_that_song(recital, text):
    ready = _choir(recital.lib, "Калинка", ["калинка", "эту калинку"])
    assert _ask(recital, text).data["library_id"] == ready
    assert not recital.jobs


def test_a_new_song_is_not_the_old_words(recital):
    _ask(recital, COMPOSE)
    recital.jobs.pop()()
    assert not recital.given and recital.said == [f"Придумал: «{SONG.title}». Распеваемся."]


def test_once_more_is_the_last_choir(recital):
    ready = _choir(recital.lib, "Калинка", ["калинка"])
    _ask(recital, "спой хором калинку", turn="1")
    assert _ask(recital, "спой это хором ещё раз", turn="2").data["library_id"] == ready


def test_the_tune_on_the_deck_is_this_song(recital):
    """Рэп дочитан, играют «Валькирии»: «эту песню» — уже о них."""
    recital.req.execute(intent="melody", text="сыграй валькирии", heard_text="сыграй валькирии", turn_id="1")
    recital.rig.clock.run_until(recital.rig.clock.beat + 2)
    result = _ask(recital, THIS, turn="2")
    assert result.data["pending"] == co.KIND and result.data["melody_id"] == "rideofth"
    recital.jobs.pop()()
    assert not recital.given


@pytest.mark.parametrize("recited", [None, ""])
def test_without_a_recital_a_choir_comes_from_the_shelf(recital, recited):
    ready = _choir(recital.lib, "Калинка", ["калинка"])
    assert _ask(recital, THIS, recited=recited).data["library_id"] == ready


def test_a_song_being_made_is_waited_for(recital):
    _ask(recital, COMPOSE, turn="1")
    result = _ask(recital, THIS, turn="2")
    assert not result.success and result.data["message"] == "Ещё сочиняю «про снег во дворе», подожди немного."


# ── бит рэпа на деке ──

def _with_beat(recital):
    """Рэп под бит: ``(номер бита, снять его, как снимает конец чтения)``."""
    deck = BackingDeck(recital.rig.owner, recital.rig.adapter, lambda mood: recital.req._stage_club("", mood),
                       _confirm(recital.rig), lambda: music_busy(recital.rig.owner, recital.dj), log=recital.rig.log)
    recital.req.backing = deck
    beat = recital.req.execute(intent="backing", text="", mood="groove", min_seconds=30.0)
    assert beat.success, beat
    return beat.data["track_id"], deck


def test_the_choir_ordered_over_the_beat_comes_in_when_the_beat_is_gone(recital):
    track_id, deck = _with_beat(recital)
    assert recital.rig.owner.now_playing()["track_id"] == track_id
    assert _ask(recital, THIS).data["source_message"] == PROMISE  # бит — не песня, о которой просят
    deck.outro()
    recital.rig.clock.run_until(recital.rig.clock.beat + 8)
    assert not recital.rig.owner.is_playing()
    recital.jobs.pop()()
    assert recital.maker.shelf()[0]["last_played_at"]


def test_the_choir_takes_the_deck_from_the_beat_of_a_long_rap(recital):
    _with_beat(recital)
    _ask(recital, THIS)
    recital.jobs.pop()()
    assert recital.maker.shelf()[0]["last_played_at"]


def test_music_ordered_after_the_rap_is_not_pushed_out(recital):
    _track, deck = _with_beat(recital)
    _ask(recital, THIS, turn="1")
    deck.outro()
    recital.rig.clock.run_until(recital.rig.clock.beat + 8)
    other = _choir(recital.lib, "Калинка", ["калинка"])
    _ask(recital, "спой хором калинку", turn="2")
    recital.rig.clock.run_until(recital.rig.clock.beat + 8)
    recital.jobs.pop()()
    assert other[:8] in recital.rig.owner.now_playing()["track_id"]
