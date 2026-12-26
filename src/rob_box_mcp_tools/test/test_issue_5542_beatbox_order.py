"""«Зачитай битбокс» и рэп под битбокс (#5542): заказ, полка записей и петля на деке.

Настоящие ``request_music`` + ``BackingDeck`` + ``PlayerOwner`` на симуляторе клока Renardo и настоящая библиотека
генераций; счёт голосов — подставной процесс, фон запускает тест.
"""

from __future__ import annotations

import json
import random
import wave
from functools import partial
from pathlib import Path
from types import SimpleNamespace

import pytest

from rob_box_dialog import knowledge as dkn
from rob_box_mcp_tools.engine import beatbox_order as bo
from rob_box_mcp_tools.engine import choir_order as co
from rob_box_mcp_tools.engine.backing_deck import BackingDeck
from rob_box_mcp_tools.engine.engine_tools import SOURCE_DECLINED, DjSetTool, RequestMusicTool, music_busy
from rob_box_mcp_tools.engine.gen import beatbox as gb
from rob_box_mcp_tools.engine.gen import library
from rob_box_mcp_tools.engine.gen.audio import SERVER_WAV, audio_track, pass_seconds, repeated
from rob_box_mcp_tools.engine.gen.library_play import play_library_track
from rob_box_mcp_tools.engine.gen.song_post import SONG_FILE
from rob_box_mcp_tools.engine.search import ThemeHits
from rob_box_mcp_tools.engine.source_route import cache_tracks
from rob_box_mcp_tools.registry import MCPToolRegistry
from rob_box_mcp_tools.tool_outcome import tool_outcome_line
from rob_box_music import knowledge as kn
from rob_box_music.model import AudioTrack

from .test_adr0158_pr8_gen_set import _lib, fake_ffmpeg
from .test_adr0158_song_bridge_hold import _events
from .test_backing_deck import _confirm
from .test_engine_session import _rig

pytestmark = pytest.mark.unit

LOOP_S = 16 * 4 * 60 / 90
ASK = "робот зачитай битбокс"


class Host:
    """Движок голосов: ``why`` — почему он не работает."""

    def __init__(self):
        self.why = ""

    def refusal(self):
        return self.why


class Render:
    """Подставной ``choir_render``: помнит заказы, пишет «mp3» и wav деки или отвечает отказом."""

    def __init__(self):
        self.orders, self.fault = [], ""

    def __call__(self, cmd, **_options):
        order = json.loads(Path(cmd[-1]).read_text(encoding="utf-8"))
        self.orders.append(order)
        asked = order["beatbox"]
        seconds = LOOP_S if asked["loop"] else asked.get("seconds", 40.0)
        if self.fault:
            answer = {"ok": False, "error": self.fault}
        else:
            Path(order["out"]).write_bytes(f"MP3:{seconds}:{asked}".encode())
            if "wav" in order:
                _silence(Path(order["wav"]), seconds)
            answer = {"ok": True, "seconds": round(seconds, 1), "bpm": 90, "voices": 20, "spent": {}}
        return SimpleNamespace(stdout=json.dumps(answer).encode(), stderr=b"")


def _silence(path, seconds):
    with wave.open(str(path), "wb") as out:
        out.setnchannels(2)
        out.setsampwidth(2)
        out.setframerate(16000)
        out.writeframes(bytes(4 * int(seconds * 16000)))


@pytest.fixture
def stand(tmp_path, monkeypatch):
    """``request_music`` с битбоксом; счёт ждёт в ``jobs``."""
    stamps = iter(range(1000, 9000))  # у часов Windows шаг 15 мс: в тесте записи «звучат» в один и тот же миг
    monkeypatch.setattr(library, "utc_iso", lambda: str(next(stamps)))
    lib, rig = _lib(tmp_path), _rig(tracks=1)
    dj = DjSetTool(None, rig.owner, melodies=lambda ids: {}, finder=lambda theme: ThemeHits(), seed=lambda: 4242)
    node = SimpleNamespace(_player_owner=rig.owner, _dj_set_tool=dj, _music_confirm=None)
    ticks = iter(range(1, 1000))
    made = SimpleNamespace(rig=rig, lib=lib, jobs=[], said=[], sent=[], render=Render(), host=Host(), dj=dj, played=[])

    def play(track_id, hold=None, seconds=None):
        made.played.append((track_id, seconds))
        return play_library_track(node, lib, track_id, clock=lambda: next(ticks), run=fake_ffmpeg, hold=hold,
                                  seconds=seconds)

    def maker(kind):
        return kind(lambda: lib, host=made.host, run=lambda *a, **k: made.render(*a, **k), spawn=made.jobs.append)

    made.numbers, made.loops = maker(gb.BeatMaker), maker(gb.LoopMaker)
    made.order = bo.BeatboxOrder(made.numbers, made.loops, play, made.said.append, lambda: lib,
                                 post=lambda *what: made.sent.append(what), chance=random.Random(7))
    made.req = RequestMusicTool(None, rig.owner, dj, melodies=lambda ids: {}, seed=lambda: 5, records=lambda ids: {},
                                words=lambda word: ThemeHits(), gen_library=lambda: lib, play_cached=play)
    made.req.beatbox = made.order
    made.req.backing = BackingDeck(rig.owner, rig.adapter, partial(_stage, made.req), _confirm(rig),
                                   lambda: music_busy(rig.owner, dj), log=rig.log)
    return made


def _stage(request, mood):
    """То же, что ``mcp_server._stage_backing``: сервер без ROS не импортируется."""
    return request.beatbox.stage() if mood == dkn.BEATBOX_MOOD else request._stage_club("", mood)


def _ask(stand, text=ASK, turn=None, chat=None):
    return stand.req.execute(intent="melody", text=text, heard_text=text, turn_id=turn, chat=chat)


def _work(stand):
    """Весь фон до конца: полка пополняется по одной записи."""
    while stand.jobs:
        stand.jobs.pop(0)()


def _number(stand, style="groove", seed=1, seconds=None):
    """Готовый номер на полке."""
    return stand.numbers.make(gb.BeatPiece(style, seed, seconds)).track_id


# ── что просят ──

@pytest.mark.parametrize("text, asked", [
    ("зачитай битбокс", bo.BeatRequest()),
    ("робот быстрый битбокс на минуту", bo.BeatRequest("fast", 60.0)),
    ("давай битбокс бутсы и кошки", bo.BeatRequest("house")),
    ("качающий битбокс и пришли сюда файл", bo.BeatRequest("groove", file=True)),
    ("повтори битбокс", bo.BeatRequest(again=True)),
    ("ещё раз битбокс", bo.BeatRequest(again=True)),
    ("ещё битбокс", bo.BeatRequest()),  # другой, а не тот же
    ("сделай битбокс, я зачитаю", bo.BeatRequest(reader=True)),
    ("битбокс под мой рэп на две минуты", bo.BeatRequest("groove", 120.0, reader=True)),
])
def test_the_words_of_the_man(text, asked):
    assert bo.beat_request(text) == asked


# ── номер ──

def test_the_first_number_is_sung_and_takes_the_deck_itself(stand):
    result = _ask(stand, turn="t1")
    assert result.success and result.data["pending"] == gb.KIND and result.data["source_message"] == bo.SOON_TEXT
    assert tool_outcome_line("request_music", True, result.data, None).endswith("принят, готовится: beatbox")
    again = _ask(stand, turn="t1")  # модель позвала тул второй раз за ход
    assert again.data["pending"] == gb.KIND and len(stand.jobs) == 1
    assert not _ask(stand, turn="t2").success and stand.numbers.busy()
    stand.jobs.pop(0)()
    row = stand.numbers.last()
    assert row["kind"] == gb.KIND and row["title"] in gb.TITLES.values() and stand.said == []
    stand.rig.clock.run_until(stand.rig.clock.beat + 8)
    assert stand.rig.owner.now_playing()["title"] == row["title"]
    assert _events(stand.rig, "started")[-1]["content"] == dkn.MUSIC_SONG  # чтение вслух номеру уступает


def test_a_ready_number_plays_at_once_and_the_next_one_is_new(stand):
    """Готовый звучит сразу; пока он звучит, поётся следующий: два раза подряд одно и то же не играет."""
    first = _number(stand)
    result = _ask(stand)
    assert result.success and result.data["library_id"] == first and "pending" not in result.data
    assert result.data["source_message"] == bo.READY_TEXT and stand.jobs
    _work(stand)
    second = _ask(stand)
    assert second.data["library_id"] != first


def test_the_style_and_the_time_are_the_ones_asked(stand):
    slow, fast = _number(stand, "groove"), _number(stand, "fast")
    minute = _number(stand, "groove", 2, 60.0)
    assert _ask(stand, "быстрый битбокс").data["library_id"] == fast
    assert _ask(stand, "битбокс на минуту").data["library_id"] == minute
    assert _ask(stand, "качающий битбокс").data["library_id"] == slow
    asked = _ask(stand, "битбокс на две минуты")
    assert asked.data.get("pending") == gb.KIND  # такого на полке нет: поётся под срок, а не режется
    stand.jobs[-1]()
    assert stand.render.orders[-1]["beatbox"]["seconds"] == 120.0


def test_a_number_made_for_a_time_is_not_the_usual_one(stand):
    _number(stand, "groove", 2, 180.0)
    assert _ask(stand).data.get("pending") == gb.KIND


def test_again_is_the_same_number(stand):
    both = {_number(stand), _number(stand, seed=2)}
    first = _ask(stand).data["library_id"]
    assert _ask(stand, "повтори битбокс").data["library_id"] == first
    assert _ask(stand, "ещё битбокс").data["library_id"] == (both - {first}).pop()


def test_a_disliked_number_is_not_offered(stand):
    bad, good = _number(stand), _number(stand, seed=2)
    stand.lib.meta.set_rating(bad, -1)
    assert _ask(stand).data["library_id"] == good


def test_the_file_goes_to_the_chat_that_asked(stand):
    first = _number(stand)
    said = _ask(stand, "зачитай битбокс и пришли сюда файл", chat="42").data["source_message"]
    (chat, song, kind), = stand.sent
    assert (chat, kind, json.loads(song)["id"]) == ("42", SONG_FILE, first) and said.endswith("Файл пришлю сюда.")


def test_no_engine_is_an_honest_refusal_and_the_music_goes_on(stand):
    stand.host.why = "missing_binary"
    result = _ask(stand)
    assert not result.success and result.data["reason"] == SOURCE_DECLINED and not stand.jobs
    assert result.data["message"] == co.refusal_text("missing_binary")


def test_a_failed_number_is_told_and_not_repeated_forever(stand):
    stand.render.fault = "chimera: boom"
    _ask(stand)
    _work(stand)
    assert stand.said == [co.refusal_text("render")] and len(stand.render.orders) == 1
    stand.order.stock()
    _work(stand)
    assert len(stand.render.orders) == 2  # полка впрок: одна попытка, а не цикл


def test_the_order_without_the_word_beatbox_goes_its_way(stand):
    result = stand.req.execute(intent="track", text="поставь трек", heard_text="поставь трек")
    assert result.success and not stand.jobs and "pending" not in result.data


def test_beatbox_does_not_play_as_a_song_of_the_library(stand):
    """«Включи музыку» и сет голоса робота не берут: у битбокса своя просьба."""
    _number(stand)
    stand.loops.make(gb.BeatPiece("groove", 0, loop=True))
    assert cache_tracks(stand.lib) == ()


# ── полка ──

def test_the_shelf_is_filled_one_by_one(stand):
    """После запуска: петли под рэп, затем по номеру каждого стиля. Больше ничего не нужно — фон кончается."""
    stand.order.stock()
    assert len(stand.jobs) == 1
    _work(stand)
    asked = [order["beatbox"] for order in stand.render.orders]
    assert [(row["loop"], row["seed"]) for row in asked[:2]] == [(True, seed) for seed in bo.LOOP_SEEDS]
    assert sorted(row["style"] for row in asked[2:]) == sorted(gb.TITLES) and not any(row["loop"] for row in asked[2:])
    stand.order.stock()
    assert not stand.jobs


def test_old_played_numbers_leave_the_disk_and_loved_ones_stay(stand):
    _loops(stand)
    numbers = [_number(stand, seed=seed) for seed in range(bo.KEPT + 3)]
    for track_id in numbers:
        stand.lib.increment_play_count(track_id)
    stand.lib.meta.set_rating(numbers[0], 5)
    stand.order.stock()
    left = {str(row["id"]) for row in stand.numbers.shelf()}
    assert left == {numbers[0], *numbers[4:]}


def test_no_library_yet_is_not_an_error(stand):
    late = bo.BeatboxOrder(gb.BeatMaker(lambda: None, host=stand.host), gb.LoopMaker(lambda: None, host=stand.host),
                           lambda *a, **k: None, stand.said.append, lambda: None)
    late.stock()
    assert late.stage()["reason"] == "not_ready"


# ── петля под рэп ──

def _loops(stand):
    return [stand.loops.make(gb.BeatPiece("groove", seed, loop=True)).track_id for seed in bo.LOOP_SEEDS]


def _backing(stand, seconds=60.0, mood=dkn.BEATBOX_MOOD):
    """Бит заказывает код выступления — через реестр, как на роботе: с проверкой параметров тула."""
    registry = MCPToolRegistry()
    registry.register(stand.req)
    return registry.execute("request_music", intent="backing", text="", mood=mood, min_seconds=seconds)


def test_rap_goes_over_the_loop_and_the_grid_is_its_bars(stand):
    loops = _loops(stand)
    data = _backing(stand).data
    assert data["started"] and data["mood"] == dkn.BEATBOX_MOOD and data["bpm"] == 90 and data["bar_beats"] == 4
    assert data["form_beats"] == 64  # ровно такты петли: тишины между проходами нет
    assert (data["end_beat"] - data["start_beat"]) / 64 == 2  # шестьдесят секунд — два прохода по 42,7
    program = stand.rig.owner.now_playing()
    assert program["backing"] and program["source"] == "generated"
    assert "content" not in _events(stand.rig, "started")[-1]  # фон, чтение ему не уступает
    stand.rig.clock.run_until(data["end_beat"] + 0.01)
    assert not stand.rig.owner.is_playing()
    _backing(stand)
    used = [row for row in stand.loops.shelf() if row["last_played_at"]]
    assert {str(row["id"]) for row in used} == set(loops)  # второму рэпу — другая петля


def test_no_loop_yet_is_refused_so_the_plain_beat_takes_over(stand):
    """Диалог по отказу ставит второе настроение (``PERFORM_BACKING_MOODS``), а петля поётся к следующему разу."""
    result = _backing(stand)
    assert not result.success and result.data["reason"] == "not_ready" and len(stand.jobs) == 1
    fallback = dkn.PERFORM_BACKING_MOODS["beatbox"][1]
    assert _backing(stand, mood=fallback).success


def test_the_tool_takes_every_mood_of_the_performance_and_the_model_sees_only_its_own(stand):
    """На роботе 26.12 рэп под битбокс брал синт: проверка параметров отвергала ``beatbox`` до самого тула."""
    moods = {mood for chain in dkn.PERFORM_BACKING_MOODS.values() for mood in chain}
    checked = {mood: stand.req.validate_parameters(intent="backing", text="", mood=mood) for mood in moods}
    assert set(checked.values()) == {(True, None)}, checked
    assert dkn.BEATBOX_MOOD not in repr(stand.req.to_openai_tool_format())
    played = stand.req.execute(intent="track", text="поставь трек", mood=dkn.BEATBOX_MOOD)
    assert played.success and played.data["energy"] == kn.ENERGY_WAVE[0]  # у обычного трека такого настроения нет


def test_a_beat_for_the_man_who_reads_lasts_and_repeats_without_a_gap(stand):
    _loops(stand)
    result = _ask(stand, "сделай битбокс, я зачитаю рэп")
    assert result.success and result.data["source_message"] == bo.READER_TEXT
    assert stand.played[-1][1] == bo.READER_S
    stand.rig.clock.run_until(stand.rig.clock.beat + 8)
    started = _events(stand.rig, "started")[-1]
    assert started["form_beats"] == 4 * 64 and "content" not in started


def test_the_loop_has_a_deck_file_and_the_number_has_not(stand):
    """Такты петли ровно держит свой wav: mp3 прибавил бы к краям доли секунды."""
    loop, number = _loops(stand)[0], _number(stand)
    folders = [stand.lib.root_dir / track_id for track_id in (loop, number)]
    assert [(folder / SERVER_WAV).exists() for folder in folders] == [True, False]
    track = audio_track(stand.lib.get_track_info(loop), "t", run=fake_ffmpeg)
    assert track.loop and track.duration_s == pytest.approx(LOOP_S, abs=1e-3)
    assert pass_seconds(track) == pytest.approx(LOOP_S)
    assert repeated(track, 180.0).passes == 4


def test_a_song_still_ends_its_pass_on_the_next_bar():
    song = AudioTrack("song", str(Path("/x/track.wav").absolute()), 41.0, bpm_nominal=90)
    assert pass_seconds(song) == pytest.approx(LOOP_S)
