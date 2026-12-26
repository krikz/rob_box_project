"""«Следующий трек» под сетом (rob_box_project#6949): сет уходит с играющего трека сейчас, а не в конце его формы.

Живой прогон 26.12: «Робот, следующий трек» — робот сказал «Следующий по плану — «Control». Переключаюсь.» и ничего не
сделал: действия не было. Настоящие ``DjSetTool``, ``EditMusicTool``, ``SetSession``, ``PlayerOwner``,
``RenardoAdapter`` и ``compose``/``render`` на симуляторе клока; кэш записей настоящий, Suno поддельный.
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as dkn
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.session import MusicStateRef, Session
from rob_box_dialog.turn import TurnEngine
from rob_box_dialog_host.music_player_state import parse_music_state
from rob_box_mcp_tools.engine.cut_in import CUT_IN_CUE_BEATS, PHRASE_BARS, cut_in_leave, phrase_beat
from rob_box_mcp_tools.engine.gen import gen_session as gs
from rob_box_mcp_tools.engine.session import NEARLY_LEAD_BEATS, SetSession, _start_thread
from rob_box_mcp_tools.engine.set_break import NOW_TEXT, set_waits
from rob_box_mcp_tools.engine.sing_route import SingRouteHost
from rob_box_music import knowledge as kn
from rob_box_music.choice import DeterministicChooser
from rob_box_music.next_track import NEXT_ROUTE
from rob_box_music.render.audio import xfade_beats

from .test_adr0158_file_bridge_cut_in import _wait
from .test_edit_music_4029 import _events
from .test_engine_session import _started
from .test_render_mode_6949 import (LIVE, MIX, READY, SetPorts, _build_in_place, _clean, _hear, _next, _side, _sides,
                                    _snap, _start, _studio, _tempos)
from .test_set_break_6949 import LIVE_SET, RECORDS, _files_sound, _order, _show
from .test_sing_route_host_4079 import NoModel

pytestmark = pytest.mark.unit

__all__ = ["_build_in_place", "_files_sound"]  # фикстуры сборки на месте и поддельных файлов — и для этих тестов

BAR, PHRASE = 4, PHRASE_BARS * 4
SAID = kn.NEXT_PHRASES


def _ask(rig, words="Робот, следующий трек", **args):
    """Просьба исполнена: ``(успех, исход, фраза)``."""
    result = rig.edit.execute(heard_text=words, **args)
    assert result.data["heard"] is False
    return result.success, result.data["place"], result.data["message"]


def _into(rig, started, beats=20.3):
    """Клок — внутрь прохода играющего трека; доля клока."""
    rig.clock.run_until(started["start_beat"] + beats)
    return rig.clock.beat


def _fades(rig):
    """Огибающие деки, ушедшие в scsynth: ``(доля клока, секунд, что гаснет)``."""
    sent, send = [], rig.adapter._send_osc

    def tap(*args):
        if len(args) > 2 and args[2] == "fadeT":
            sent.append((rig.clock.beat, args[3], args[4]))
        return send(*args)

    rig.adapter._send_osc = tap
    return sent


# --- сет уходит на следующий трек сейчас -----------------------------------------------------------------------------


def test_a_live_set_moves_on_at_the_next_phrase(tmp_path):
    """Живой код — на границе фразы, встык, с начала формы и в том же темпе; играющий снят с деки. Дальше сет идёт как
    шёл: номера подряд, следующий стык — блэнд."""
    rig = _studio(tmp_path)
    first = _start(rig, LIVE_SET)
    now = _into(rig, first)

    assert _ask(rig) == (True, "now", SAID["now"])

    second = _next(rig)
    assert (second["start_beat"] - first["start_beat"]) % PHRASE == 0 and second["phase_in_form"] == 0
    assert CUT_IN_CUE_BEATS <= second["start_beat"] - now <= PHRASE + CUT_IN_CUE_BEATS
    assert _snap(rig, "track_no", "tracks", "bpm") == (2, 4, first["bpm"]) and _side(rig) == LIVE
    rig.clock.run_until(second["start_beat"] + 1)
    assert not rig.adapter._leaving and set(rig.adapter._live_slots) <= set(kn.DECK_SLOTS["B"])
    assert any(f"deck A free track_id={first['track_id']}" in text for _level, text in rig.log.lines)
    third = _next(rig)
    assert _snap(rig, "track_no") == (3,) and third["start_beat"] < second["start_beat"] + second["form_beats"]
    fourth = _next(rig)
    rig.clock.run_until(fourth["start_beat"] + fourth["form_beats"] + 1)
    assert rig.dj.status()["ended"] and _tempos(rig) == [first["bpm"]] and _clean(rig)


def test_a_record_fades_under_the_next_one(tmp_path):
    """У записи такта на клоке нет: следующая входит на ближайшем такте, а эта гаснет огибающей своей деки. Стопом
    плеера её не снять — нота файла звучит всю свою длину."""
    rig = _studio(tmp_path)
    first = _start(rig, RECORDS)
    now, fades = _into(rig, first), _fades(rig)

    assert _ask(rig) == (True, "now", SAID["now"])

    second = _next(rig)
    assert second["start_beat"] - now <= BAR + CUT_IN_CUE_BEATS and second["phase_in_form"] == 0
    assert _side(rig) == READY and _snap(rig, "track_no", "tracks") == (2, 4)
    rig.clock.run_until(second["start_beat"] + 2)
    beat, seconds, what = fades[0]
    assert len(fades) == 1 and what == "fadeA" and 0 <= beat - second["start_beat"] < 1
    # звук следующей сдвинут внутри такта на остаток прохода этой, и гаснет она на столько же дольше: дыры нет
    assert first["bpm"] == 60 and seconds == pytest.approx(150 - first["form_beats"]) and seconds > kn.GEN_XFADE_S
    assert _sides(rig, 3) == [READY] * 3 and _clean(rig)


@pytest.mark.parametrize("order,way,sides", [
    (RECORDS, "дальше вживую", (READY, LIVE)), (LIVE_SET, "верни готовые", (LIVE, READY)),
])
def test_the_other_side_of_the_set_comes_in_the_same_way(tmp_path, order, way, sides):
    """Запись за синтом и синт за записью: живой трек после записи входит в своём темпе, запись — в темпе сета."""
    rig = _studio(tmp_path)
    first = _start(rig, order)
    _hear(rig, way)
    now, fades = _into(rig, first), _fades(rig)
    assert _side(rig) == sides[0] and _ask(rig)[1] == "now"
    second = _next(rig)
    assert _side(rig) == sides[1] and second["start_beat"] - now <= PHRASE + CUT_IN_CUE_BEATS
    assert second["phase_in_form"] == 0 and _snap(rig, "track_no", "tracks") == (2, 4)
    assert len(set(_tempos(rig))) == (2 if sides[0] == READY else 1)
    rig.clock.run_until(second["start_beat"] + 2)
    assert len(fades) == (1 if sides[0] == READY else 0)
    third = _next(rig)
    assert third["bpm"] == second["bpm"] and _clean(rig)


def test_taking_turns_goes_on_after_a_skip(tmp_path):
    rig = _studio(tmp_path)
    first = _start(rig, "поставь сет на пять треков")
    _hear(rig, "чередуй")
    _into(rig, first)
    assert _ask(rig)[1] == "now"
    _next(rig)
    assert _sides(rig, 4) == [LIVE, READY, LIVE, READY] and _snap(rig, "track_no", "tracks") == (5, 5) and _clean(rig)


def test_again_and_again(tmp_path):
    """«Следующий… следующий…»: каждый раз — на один трек. Просьба до того, как трек вступил, второго не сдвигает."""
    rig = _studio(tmp_path)
    _into(rig, _start(rig, RECORDS))
    assert _ask(rig)[1] == "now" and _ask(rig, "следующий") == (True, "coming", SAID["coming"])
    second = _next(rig)
    assert _snap(rig, "track_no") == (2,)
    _into(rig, second, 5.0)
    assert _ask(rig, "переключи трек")[1] == "now"
    _next(rig)
    assert _snap(rig, "track_no") == (3,) and len(_started(rig)) == 3 and _clean(rig)


def test_the_blend_that_has_begun_goes_on(tmp_path):
    """Следующий уже поставлен на свою долю: просьба его не переставляет."""
    rig = _studio(tmp_path)
    first = _start(rig, LIVE_SET)
    end = first["start_beat"] + first["form_beats"]
    rig.clock.run_until(end - NEARLY_LEAD_BEATS + 0.5)
    assert rig.owner.now_playing()["pending"] and _ask(rig)[1] == "coming"
    assert end - NEARLY_LEAD_BEATS < _next(rig)["start_beat"] <= end and _clean(rig)


def test_the_last_track_has_no_next(tmp_path):
    rig = _studio(tmp_path)
    first = _start(rig, "поставь сет на два трека")
    _into(rig, first)
    _ask(rig)
    second = _next(rig)
    _into(rig, second)
    assert _ask(rig) == (False, "last", SAID["last"])
    assert rig.owner.now_playing()["track_id"] == second["track_id"] and rig.dj.running
    rig.clock.run_until(second["start_beat"] + second["form_beats"] + 1)
    assert rig.dj.status()["ended"] and len(_started(rig)) == 2


# --- следующий ещё собирается или пишется ----------------------------------------------------------------------------


def test_a_track_still_being_built_comes_in_as_soon_as_it_is_ready(tmp_path, monkeypatch):
    """Мутация: не войти после сборки — следующий ждал бы конца формы, а человек уже услышал «включу сразу»."""
    builds = []
    monkeypatch.setitem(SetSession.__init__.__kwdefaults__, "submit", builds.append)
    rig = _studio(tmp_path)
    first = _start(rig, LIVE_SET)
    _into(rig, first)
    assert _ask(rig) == (True, "building", SAID["building"]) and len(builds) == 1
    now = _into(rig, first, 40.0)
    assert len(_started(rig)) == 1
    builds.pop()()
    second = _next(rig)
    assert second["start_beat"] - now <= PHRASE + CUT_IN_CUE_BEATS and _snap(rig, "track_no") == (2,)
    builds.pop()()
    third = _next(rig)  # дальше — как обычно: просьба была на один трек
    assert third["start_beat"] > second["start_beat"] + second["form_beats"] - NEARLY_LEAD_BEATS and _clean(rig)


@pytest.fixture
def _being_written(monkeypatch):
    """Записи пишут, пока тест не допишет их сам; сборка ждёт по-настоящему, в своём потоке."""
    jobs = []
    monkeypatch.setitem(gs.GenSet.__init__.__kwdefaults__, "spawn", jobs.append)
    monkeypatch.setitem(SetSession.__init__.__kwdefaults__, "submit", _start_thread)
    return jobs


def test_a_record_being_written_is_not_waited_for_when_there_is_another(tmp_path, _being_written):
    """В кэше одна запись, вторую пишут, а в библиотеке лежит близкая по теме: просят следующий — играет она."""
    rig = _studio(tmp_path, cached=1, style="club")
    rig.lib.save_track(b"MP3:150.0", prompt="techno", title="Из запаса", is_instrumental=True, kind="instrumental",
                       style_key="techno", genre="techno", task_id="SPARE", variant=0, duration_ms=150000, theme="")
    first = _start(rig, "поставь клубный сет на три трека")
    assert _side(rig) == READY and len(_being_written) == 1 and rig.owner._queued is None
    reserve = [item.title for item in rig.dj.render._last.records._pool._reserve]
    _into(rig, first)
    place = _ask(rig)[1]
    if reserve:
        _wait(lambda: rig.owner.now_playing()["pending"])
        _next(rig)
        assert place == "building" and _snap(rig, "name", "track_no") == (reserve[0], 2)
    else:  # чужой стиль в запас не берётся: ждём свою
        assert place == "building" and not rig.owner.now_playing()["pending"]


def test_with_nothing_else_to_play_the_new_record_comes_in_the_moment_it_is_written(tmp_path, _being_written):
    """Сыгранное вместо неё не повторяем: музыка на деке есть, а «следующий» — не то же самое ещё раз."""
    rig = _studio(tmp_path, cached=1)
    first = _start(rig, "поставь сет на три трека")
    assert len(_being_written) == 1
    _into(rig, first)
    assert _ask(rig) == (True, "building", SAID["building"])
    now = _into(rig, first, 45.0)
    assert not rig.owner.now_playing()["pending"] and not rig.said

    _being_written.pop()()

    _wait(lambda: rig.owner.now_playing()["pending"])
    second = _next(rig)
    assert second["start_beat"] - now <= BAR + CUT_IN_CUE_BEATS + 1
    assert _snap(rig, "track_no", "source") == (2, "generated") and not rig.said and _clean(rig)


def test_beside_a_live_side_a_live_track_takes_the_place(tmp_path, _being_written):
    """Попросили готовые, их ещё пишут, просят следующий: живой трек, собранный раньше, — сразу; нет его — соберётся
    и войдёт, записи не дождавшись."""
    rig = _studio(tmp_path, cached=0)
    first = _start(rig, LIVE_SET)
    _wait(lambda: rig.owner._queued is not None)
    _hear(rig, "верни готовые")
    _wait(lambda: len(_being_written) == 1)
    _into(rig, first)
    assert _ask(rig)[1] == "now"
    second = _next(rig)
    assert _side(rig) == LIVE and _snap(rig, "track_no", "tracks") == (2, 4)
    _into(rig, second)
    assert _ask(rig)[1] == "building"
    _wait(lambda: rig.owner.now_playing()["pending"])
    _next(rig)
    assert _side(rig) == LIVE and _snap(rig, "track_no", "tracks") == (3, 4) and not rig.said


# --- сет ждёт конца заказа, один трек, тишина ------------------------------------------------------------------------


@pytest.mark.parametrize("words", ["Робот, следующий трек", "Робот, вернись к сету"])
def test_the_next_track_calls_the_waiting_set_back(tmp_path, words):
    """Посреди сета звучит заказанная песня: следующий за ней — трек сета."""
    rig = _show(tmp_path)
    set_id = _snap(rig, "set_id")
    song, _said = _order(rig)
    rig.clock.run_until(song["start_beat"] + 8)
    assert _ask(rig, words) == (True, "back", NOW_TEXT)
    assert _snap(rig, "set_id") == set_id and _snap(rig, "track_no", "tracks") == (3, 4)
    assert not _events(rig, "finished")  # песню не дослушали


def test_the_host_knows_that_a_set_waits_for_the_song(tmp_path):
    """Живой прогон 26.12: сет ждал конца «Калинки», на «следующий трек» модель заказала её ещё раз — с платной
    генерацией. На деке в это время песня, и о сете процесс диалога узнаёт из снимка плеера."""
    rig = _show(tmp_path)
    host = SingRouteHost(DeterministicChooser(NoModel()), lambda: [], lambda _line: None,
                         waits=lambda: set_waits(parse_music_state(rig.states[-1])))
    words = "Робот, следующий трек"
    assert host(words, (), True) == ""  # играет сет: о нём хосту говорит ход (``in_set``)
    _order(rig)
    assert host(words, (), True) == host.for_log("чат")(words, (), True) == NEXT_ROUTE
    assert host("Робот, вернись к сету", (), True) == NEXT_ROUTE  # модель: «он вернётся сам»
    assert host("Робот, дальше вживую", (), True) == "render:live"
    assert _ask(rig) == (True, "back", NOW_TEXT)
    _next(rig)  # трек сета вступил — сет больше не ждёт
    assert not set_waits(parse_music_state(rig.states[-1]))
    _order(rig)
    assert set_waits(parse_music_state(rig.states[-1]))
    rig.dj.execute(action="stop")
    assert not set_waits(parse_music_state(rig.states[-1])) and not set_waits(None)


def test_without_a_set_there_is_nothing_to_switch(tmp_path):
    rig = _studio(tmp_path)
    assert _ask(rig) == (False, "silence", SAID["silence"])
    words = "включи клубняк на синтезаторе"
    order = rig.req.execute(intent="track", text=words, heard_text=words)
    assert order.success, order
    playing = rig.owner.now_playing()["track_id"]
    assert _ask(rig) == (False, "single", SAID["single"])
    assert rig.owner.now_playing()["track_id"] == playing


# --- от слов до дела -------------------------------------------------------------------------------------------------


def test_the_model_can_ask_for_it_when_the_words_are_not_direct(tmp_path):
    """«Этот что-то затянулся, давай уже дальше по списку» — таблица слов такого не читает, модель зовёт слот."""
    rig = _studio(tmp_path)
    _into(rig, _start(rig, RECORDS))
    assert kn.NEXT_TRACK in next(p for p in rig.edit.parameters if p.name == "change").enum
    assert _ask(rig, "этот что-то затянулся, давай уже дальше по списку", change=kn.NEXT_TRACK)[1] == "now"
    _next(rig)
    assert _snap(rig, "track_no") == (2,)


@pytest.mark.parametrize("in_set,route", [(True, NEXT_ROUTE), (False, "")])
def test_the_host_reads_it_before_the_model_only_under_a_set(in_set, route):
    lines = []
    host = SingRouteHost(DeterministicChooser(NoModel()), lambda: [], lines.append)
    assert host("Робот, следующий трек", (), True, in_set=in_set) == route
    assert bool(lines) == in_set and (not in_set or f"[next] путь хода {NEXT_ROUTE}" in lines[0])


def test_the_heads_of_the_route_are_the_same_in_dialog_and_music():
    assert NEXT_ROUTE.split(":")[0] == dkn.NEXT_ROUTE and dkn.sing_family(NEXT_ROUTE) == "next"


def test_the_whole_turn_without_the_model(tmp_path):
    """Реплика → путь хода → ``edit_music`` → следующий трек, а вслух — фраза исхода, одна."""
    words = "Робот, давай следующий трек"
    rig = _studio(tmp_path)
    _into(rig, _start(rig, RECORDS))
    ports, session = SetPorts(rig, words), Session("personality")
    session.set_music(MusicStateRef("playing", title="сет", dj=True))
    host = SingRouteHost(DeterministicChooser(NoModel()), lambda: [], lambda _line: None)
    done = asyncio.run(TurnEngine(session, ports, system_prompt="Ты робот.", sing=host).run(Addressed(words, VOICE)))
    assert ports.asked == [] and done.llm_calls == 0
    assert ports.executed == [("edit_music", {})] and ports.said == [SAID["now"]]
    _next(rig)
    assert _snap(rig, "track_no") == (2,)


# --- арифметика входа ------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("now,at", [(100.0, 116.0), (112.9, 116.0), (113.0, 116.0), (113.1, 132.0), (131.0, 148.0)])
def test_the_phrase_the_cue_still_makes(now, at):
    assert phrase_beat((now, 100.0, 384.0)) == at


def test_the_leaving_record_waits_for_the_late_start_of_the_next_one():
    """Звук входящего файла внутри такта сдвинут (``Seams.lead``): играющий гаснет на столько же дольше, дыры нет."""
    xfade = xfade_beats(120)
    assert cut_in_leave((50.0, 0.0, 300.0), 56.0, True, 120, late=2.5) == (56.0 + xfade + 2.5, xfade + 2.5)
    assert cut_in_leave((50.0, 0.0, 300.0), 64.0, False, 120, late=1.5) == (64.0 + xfade + 1.5, 0.0)
    assert cut_in_leave((50.0, 0.0, 58.0), 56.0, True, 120, late=2.5) == (58.0, xfade + 2.5)  # проход кончается раньше


def test_the_sides_of_a_mixed_set_are_known():
    assert {LIVE, READY, MIX} == set(kn.RENDER_SIDES)
