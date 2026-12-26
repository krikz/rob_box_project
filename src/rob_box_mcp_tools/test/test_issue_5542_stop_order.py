"""«Стоп», пока хор готовится (#5542): заказ отменяется и сам уже не запевает.

Робот обещал «через минуту-другую спою хором» и молчал, пока голоса считались. «Стоп» в этой тишине гасить было
нечего, и через минуту хор вступал. Настоящие ``request_music``, ``PlayerOwner``, ``stop_music`` и библиотека; счёт
голосов — подставной процесс, готовый по команде теста.
"""

from __future__ import annotations

import subprocess
import sys
import threading
import time
from types import SimpleNamespace

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.interrupt import on_interrupt
from rob_box_dialog.music_state import music_ref
from rob_box_dialog.session import Session
from rob_box_dialog_host.music_player_state import parse_music_state
from rob_box_mcp_tools.engine import choir_order as co
from rob_box_mcp_tools.engine.coming_order import ComingOrders
from rob_box_mcp_tools.engine.gen import choir as gc

from ._ros_stubs import RosStubs
from .test_issue_5542_choir_compose import CHAT, COMPOSE, _songs, studio  # noqa: F401 — песни «модели»
from .test_issue_5542_choir_order import (LACRIMOSA, RIDE_HEARD, _ask, _choir, _ordered_lacrimosa,  # noqa: F401
                                          stand)

with RosStubs():
    from rob_box_mcp_tools.tools.music import CANCELLED_TEXT, GetMusicStateTool, StopMusicTool

pytestmark = pytest.mark.unit

STOP = "робот стоп"


def _node(stand):  # noqa: F811
    def stop_deck(reason):  # как ``MCPServer._stop_deck``
        stand.dj.close_set(reason)
        if stand.rig.owner.is_playing():
            stand.rig.owner.stop(reason)

    log = SimpleNamespace(info=lambda *a, **k: None, warning=lambda *a, **k: None)
    return SimpleNamespace(_player_owner=stand.rig.owner, _dj_set_tool=stand.dj, _stop_deck=stop_deck,
                           get_logger=lambda: log)


def _stop(stand):  # noqa: F811
    return StopMusicTool(_node(stand)).execute()


def _music(stand):  # noqa: F811
    """Музыка, какой её видит диалог: последний снимок плеера → снимок сессии."""
    return music_ref(parse_music_state(stand.rig.states[-1]))


def _tools(stand, text):  # noqa: F811
    """Что диалог сделает на ``text`` по этому снимку."""
    session = Session("personality", wake_words=("робот",))
    session.set_music(_music(stand))
    return [call.tool for call in on_interrupt(text, session.snapshot).music]


@pytest.fixture
def quiet(stand):  # noqa: F811
    """«Спой хором лакримозу» в тишине: синту она не по силам, и пока голоса считаются, дека молчит."""
    stand.scores.materials[LACRIMOSA.material_id] = LACRIMOSA
    result = _ask(stand, "спой хором лакримозу")
    assert result.success and result.data["pending"] == gc.KIND and not stand.rig.owner.is_playing(), result
    return stand


def test_the_dialog_sees_the_order_and_its_stop_cancels_it(quiet):
    title = _music(quiet).preparing
    assert title and _music(quiet).state == "idle"
    assert _tools(quiet, STOP) == ["stop_music"]
    result = _stop(quiet)
    assert result.data == {"was_playing": False, kn.ORDER_CANCELLED_FIELD: True} and result.message == CANCELLED_TEXT
    assert _music(quiet).preparing == "" and _tools(quiet, STOP) == []
    quiet.jobs[0]()
    assert not quiet.rig.owner.is_playing() and quiet.said == []
    assert quiet.maker.named([title]) is not None, "песня не пропала: попросят снова - зазвучит сразу"


def test_the_choir_nobody_stopped_comes_in_and_is_not_prepared_any_more(quiet):
    title = _music(quiet).preparing
    state = GetMusicStateTool(_node(quiet), SimpleNamespace(available=True)).execute()
    assert state.data["preparing"] == title and f"Готовлю «{title}»" in state.message
    quiet.jobs[0]()
    assert quiet.rig.owner.is_playing() and _music(quiet).preparing == ""
    quiet.rig.clock.run_until(quiet.rig.clock.beat + 2)
    assert _music(quiet).state == "playing" and _music(quiet).song, "дека поёт: «хватит петь» - о ней"
    assert _tools(quiet, "робот хватит петь") == ["stop_music"]


def test_a_stop_without_an_order_says_what_it_said(stand):  # noqa: F811
    result = _stop(stand)
    assert result.data == {"was_playing": False} and "не играла" in result.message
    _choir(stand.lib, "Калинка", ["калинка"])
    _ask(stand, "спой хором калинку")
    assert _stop(stand).data == {"was_playing": True}


def test_a_failed_order_that_was_cancelled_is_not_talked_about(quiet):
    quiet.render.answer = {"ok": False, "error": "chimera: boom"}
    _stop(quiet)
    quiet.jobs[0]()
    assert quiet.said == [] and not quiet.rig.owner.is_playing()


def test_the_stop_of_the_playing_music_cancels_the_order_over_it_too(stand):  # noqa: F811
    _ordered_lacrimosa(stand)
    assert _music(stand).state == "playing" and _music(stand).preparing
    result = _stop(stand)
    assert result.data == {"was_playing": True, kn.ORDER_CANCELLED_FIELD: True}
    stand.jobs[0]()
    assert not stand.rig.owner.is_playing()


def test_the_melody_that_waits_for_the_choir_stops_together_with_it(stand):  # noqa: F811
    _ask(stand, RIDE_HEARD)
    stand.rig.clock.run_until(stand.rig.clock.beat + 2)
    assert _music(stand).state == "playing" and _music(stand).preparing
    _stop(stand)
    stand.jobs[0]()
    assert not stand.rig.owner.is_playing() and stand.maker.named(["валькирии"]) is not None


def test_other_music_took_the_deck_and_the_order_is_not_promised_any_more(quiet):
    _ask(quiet, "сыграй валькирии")
    quiet.rig.clock.run_until(quiet.rig.clock.beat + 2)
    assert _music(quiet).state == "playing" and _music(quiet).preparing == ""
    assert _stop(quiet).data == {"was_playing": True}


def test_a_beat_taken_away_by_the_reading_keeps_the_choir(quiet):
    """Рэп кончается и снимает свой бит по номеру трека: это не «стоп» человека."""
    StopMusicTool(_node(quiet)).execute(track_id="beat:1")
    assert _music(quiet).preparing
    quiet.jobs[0]()
    assert quiet.rig.owner.is_playing()


# ── песня, слова которой ещё сочиняются ──

def test_a_song_cancelled_while_its_words_are_written_is_neither_announced_nor_sung(studio):  # noqa: F811
    result = _ask(studio, "сочини и спой хором песню про кота")
    assert result.success and _music(studio).preparing, result
    _stop(studio)
    studio.jobs[0]()
    assert studio.said == [] and studio.render.orders == [] and studio.maker.shelf() == []


def test_the_record_that_the_chat_waits_for_is_finished_though_the_room_said_stop(studio):  # noqa: F811
    text = f"{COMPOSE} и пришли мне файл"
    assert studio.req.execute(intent="melody", text=text, heard_text=text, chat=CHAT).success
    _stop(studio)
    other = _ask(studio, COMPOSE)
    assert "подожди" in other.data["message"], "голоса заняты песней для чата: она ещё нужна"
    studio.jobs[0]()
    assert not studio.rig.owner.is_playing() and studio.said == []
    assert [kind for _chat, _song, kind in _songs(studio.posts)] == [co.SONG_FILE]


# ── голоса заняты отменённой песней ──

def test_the_next_song_does_not_wait_for_the_cancelled_one(quiet, monkeypatch):
    left = []
    monkeypatch.setattr(quiet.maker, "abandon", lambda: left.append(quiet.maker.busy()) or quiet.jobs.pop(0)() or True)
    _stop(quiet)
    result = _ask(quiet, RIDE_HEARD)
    assert left and result.success and result.data["pending"] == gc.KIND, result
    assert _music(quiet).preparing and len(quiet.jobs) == 1


def test_voices_that_are_not_free_yet_are_said_so_and_the_ordered_song_is_not_promised(quiet, monkeypatch):
    monkeypatch.setattr(gc, "ABANDON_WAIT_S", 0.0)
    assert "подожди" in _ask(quiet, RIDE_HEARD).data["message"], "заказ никто не отменял: голоса заняты делом"
    _stop(quiet)
    result = _ask(quiet, RIDE_HEARD)
    assert not result.success and result.data["message"] == co.CANCELLED_TEXT


def test_abandoned_render_is_killed_and_frees_the_maker():
    def long_render(_cmd, **options):
        return gc.run_render([sys.executable, "-c", "import time; time.sleep(60)"], **options)

    maker = gc.ChoirMaker(lambda: SimpleNamespace(), host=SimpleNamespace(refusal=lambda: ""), run=long_render)
    done = []
    assert maker.launch("Катюша", lambda: gc.ChoirPiece("Катюша", "k"), None, done.append)
    started = time.monotonic()
    assert maker.abandon() and time.monotonic() - started < gc.ABANDON_WAIT_S
    while not done and time.monotonic() - started < 5:
        time.sleep(0.01)
    assert done[0].reason == "render" and maker.busy() == ""


def test_the_render_answers_as_before_and_a_long_one_is_cut():
    answer = gc.run_render([sys.executable, "-c", "print('{}'); import sys; sys.stderr.write('шум')"], timeout=30.0,
                           stop=threading.Event())
    assert answer.stdout.split() == [b"{}"] and answer.returncode == 0 and answer.stderr
    with pytest.raises(subprocess.SubprocessError, match="дольше"):
        gc.run_render([sys.executable, "-c", "import time; time.sleep(60)"], timeout=0.3, stop=threading.Event())


# ── учёт заказов ──

class Deck:
    def __init__(self, free=True):
        self.free, self.played, self.failed = free, [], 0

    def on_deck(self):
        return self.free

    def deliver(self, track_id, title="", **length):
        self.played.append((track_id, length))
        return self.free

    def fail(self):
        self.failed += 1
        return self.free


def test_two_orders_are_kept_apart():
    told, orders = [], ComingOrders(lambda: told.append(orders.title))
    choir, beat = orders.begin("Катюша", Deck()), orders.begin("битбокс", Deck())
    assert orders.facts() == {kn.MUSIC_PREPARING: "битбокс"}
    assert beat.deliver("t1", "битбокс", seconds=40.0) and orders.title == "Катюша"
    assert orders.drop() and not choir.wanted and orders.facts() == {}
    assert told == ["Катюша", "битбокс", "Катюша", ""]
    assert not orders.drop() and told[-1] == ""


def test_a_cancelled_order_lets_its_deck_go_without_playing():
    orders, deck = ComingOrders(lambda: None), Deck()
    order = orders.begin("Катюша", deck)
    orders.drop()
    assert not order.deliver("t1") and deck.played == [] and deck.failed == 1
