"""Отдельный заказ посреди сета: сыграть и вернуться (rob_box_project#6949).

«Сыграй Калинку» посреди сета раньше его кончало. Теперь сет уступает деку и после заказа продолжает со следующего
трека: свои номера, источник и способ играть. Настоящие ``DjSetTool``, ``RequestMusicTool``, ``SetSession``,
``PlayerOwner``, ``RenardoAdapter`` и ``compose``/``render`` на симуляторе клока; кэш записей настоящий, Suno
поддельный.
"""

import time
from types import SimpleNamespace

import pytest

from rob_box_dialog_host.music_player_state import MusicEvent
from rob_box_mcp_tools.engine import live_set, set_break
from rob_box_mcp_tools.engine.engine_tools import EditMusicTool, RequestMusicTool
from rob_box_mcp_tools.engine.gen import gen_session as gs
from rob_box_mcp_tools.engine.gen import library_play
from rob_box_mcp_tools.engine.score_library import ScoreLibrary
from rob_box_mcp_tools.engine.search import ThemeHits
from rob_box_mcp_tools.engine.session import SetSession, _start_thread
from rob_box_mcp_tools.engine.set_break import BACK_TEXT, NOW_TEXT
from rob_box_music import knowledge as kn

from ._ros_stubs import RosStubs
from .test_adr0158_file_bridge_cut_in import _wait
from .test_adr0158_pr8_gen_set import _fake_audio_track
from .test_backing_deck import _confirm
from .test_edit_music_4029 import _events
from .test_engine_classic import _picker
from .test_engine_session import _started
from .test_render_mode_6949 import LIVE, READY, _build_in_place, _clean, _hear, _next, _side, _snap, _start, _studio

with RosStubs():
    from rob_box_mcp_tools.tools.music import GetMusicStateTool

pytestmark = pytest.mark.unit

__all__ = ["_build_in_place"]  # фикстура сборки на месте — и для этих тестов


@pytest.fixture(autouse=True)
def _files_sound(monkeypatch):
    monkeypatch.setattr(library_play, "audio_track", _fake_audio_track)


RECORDS, LIVE_SET = "поставь сет на четыре трека", "поставь сет вживую на четыре трека"


def _show(tmp_path, order=RECORDS, at=2, **studio):
    """Сет ``order`` играет трек ``at``; отдельные заказы умеют «калинку» (пьеса на один проход)."""
    rig = _studio(tmp_path, **studio)
    rig.node, rig.confirm = SimpleNamespace(get_logger=lambda: rig.log), _confirm(rig)
    rig.dj._scores = ScoreLibrary()  # пьесу ищет и заказ; архива партитур в тестах нет
    rig.req = RequestMusicTool(rig.node, rig.owner, rig.dj, melodies=lambda ids: {}, seed=lambda: 777,
                               confirm=lambda track_id: rig.confirm(track_id), records=lambda ids: {},
                               words=lambda word: ThemeHits(), classic=_picker([]), gen_library=lambda: rig.lib)
    rig.edit = EditMusicTool(rig.node, rig.req)
    rig.dj.breaks._submit = lambda fn: fn()
    _start(rig, order)
    for _ in range(at - 1):
        _next(rig)
    return rig


def _order(rig, text="сыграй калинку", **args):
    """Отдельный заказ зазвучал: ``(started, фраза запуска)``."""
    out = rig.req.execute(**{"intent": "melody", "text": text, "heard_text": text, **args})
    assert out.success, out
    return _started(rig)[-1], out.data["source_message"]


def _record_id(rig, title):
    return rig.lib.search_tracks(title)["tracks"][0]["id"]


def _record(rig, title):
    """Запись из библиотеки зазвучала (тул ``music_library`` и путь кэша): её ``started``."""
    node = SimpleNamespace(_player_owner=rig.owner, _dj_set_tool=rig.dj, _music_confirm=rig.confirm)
    assert library_play.play_library_track(node, rig.lib, _record_id(rig, title)).success
    return _started(rig)[-1]


def _end(rig, guest):
    """Клок — до конца заказа и до трека за ним; пауза между ними, секунд: дека стартует прыжком клока к такту."""
    over = len(_events(rig, "finished"))
    back = _next(rig)
    assert _events(rig, "finished")[over]["track_id"] == guest["track_id"]  # доиграл сам, его не оборвали
    jump = [beat for kind, beat in rig.clock.calls if kind == "set_time"][-1]
    return back, (back["start_beat"] - jump) * 60 / back["bpm"]


# --- сыграть и вернуться ---------------------------------------------------------------------------------------------


@pytest.mark.parametrize("order,side", [(RECORDS, READY), (LIVE_SET, LIVE)])
def test_the_set_goes_on_after_a_song_ordered_in_the_middle(tmp_path, order, side):
    """Прерванный трек считается сыгранным: после песни — следующий, номера и сет те же. Темп живого сета — его, а не
    песни. Паузы на сборку нет: трек собран, пока она звучала."""
    rig = _show(tmp_path, order)
    set_id, tempo = _snap(rig, "set_id", "bpm")

    song, said = _order(rig)

    assert "Калинка" in said and said.endswith(BACK_TEXT)
    assert _snap(rig, "enabled", "name") == (False, "Калинка") and not rig.dj.running
    assert rig.dj.breaks._program is not None  # следующий трек сета уже собран
    back, pause = _end(rig, song)
    assert _side(rig) == side and _snap(rig, "set_id", "track_no", "tracks", "bpm") == (set_id, 3, 4, tempo)
    assert back["phase_in_form"] == 0 and 0 < pause < 3
    last = _next(rig)
    assert _snap(rig, "set_id", "track_no") == (set_id, 4)
    rig.clock.run_until(last["start_beat"] + last["form_beats"] + 1)
    assert rig.dj.status()["ended"] and _clean(rig)


def test_no_record_is_lost_to_the_order(tmp_path):
    """Запись следующего трека уже ждала в очереди, когда заказ занял деку: она и прозвучит после него."""
    rig = _show(tmp_path, at=1, cached=4)
    names = [_snap(rig, "name")[0]]
    song, _said = _order(rig)
    _end(rig, song)
    names.append(_snap(rig, "name")[0])
    for _ in range(2):
        _next(rig)
        names.append(_snap(rig, "name")[0])
    assert sorted(names) == [f"Запись {n}" for n in range(4)] and not rig.kie.jobs and _clean(rig)


def test_a_ready_track_from_the_library_is_an_order_too(tmp_path):
    """Трек кэша сам занимает деку; под ним клок идёт в 60, а живой сет возвращается в своём темпе."""
    rig = _show(tmp_path, LIVE_SET)
    tempo = _snap(rig, "bpm")[0]

    song = _record(rig, "Запись 3")

    assert song["bpm"] == kn.AUDIO_DEFAULT_BPM != tempo
    back, _pause = _end(rig, song)
    assert (_side(rig), back["bpm"], _snap(rig, "track_no")[0]) == (LIVE, tempo, 3) and _clean(rig)


def test_an_own_track_ends_too(tmp_path):
    """Свой синт-трек идёт по кругу, пока не остановят; посреди сета он звучит, сколько трек сета."""
    rig = _show(tmp_path)
    beat, said = _order(rig, "сыграй клубный трек на синтезаторе", intent="track")
    assert said.endswith(BACK_TEXT) and rig.owner.now_playing()["source"] == "synth"
    back = _next(rig)
    seconds = (back["start_beat"] - beat["start_beat"]) * 60 / beat["bpm"]
    assert abs(seconds - live_set.LIVE_THEME_S) < 40 and _snap(rig, "track_no", "tracks") == (3, 4)


def test_a_song_that_is_still_being_written(tmp_path):
    """Песню пишет генерация: сначала мост ожидания, потом она — и только потом сет."""
    rig = _show(tmp_path, LIVE_SET)
    assert rig.req.order("track", "клубный трек на синтезаторе", gen_failed="pending").success
    bridge, hold = _started(rig)[-1], rig.req.hold
    rig.clock.run_until(bridge["start_beat"] + 2 * bridge["form_beats"] + 9)  # мост не кончается, пока ждём
    assert _started(rig)[-1] is bridge and rig.dj.breaks.session is not None

    assert hold.deliver(_record_id(rig, "Запись 3"), "Песня про кота")

    _wait(lambda: rig.owner.now_playing()["pending"] == hold.live_id != "")
    song = _next(rig)
    assert song["track_id"] == hold.live_id and _snap(rig, "title") == ("Песня про кота",)
    _end(rig, song)
    assert _side(rig) == LIVE and _snap(rig, "track_no", "tracks") == (3, 4)


def test_the_set_gets_its_conductor_back(tmp_path):
    """Свой живой трек заказа привёл своего дирижёра вариаций; после него правку снова слышит трек сета."""
    rig = _show(tmp_path, LIVE_SET)
    ours = rig.dj.editor.live
    _order(rig, "сыграй клубный трек на синтезаторе", intent="track")
    assert rig.dj.editor.live is not ours
    _next(rig)
    assert rig.dj.editor.live is ours


def test_two_orders_in_a_row(tmp_path):
    rig = _show(tmp_path)
    first, _said = _order(rig)
    rig.clock.run_until(first["start_beat"] + 16)
    _end(rig, _record(rig, "Запись 3"))  # первая песня не доиграла: сет дождался второй
    assert _snap(rig, "track_no", "tracks") == (3, 4)


# --- не вернуться ----------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("stop", [
    lambda rig: (rig.dj.close_set("user_stop"), rig.owner.stop("user_stop")),  # тул stop_music (``_stop_deck``)
    lambda rig: rig.dj.execute(action="stop"),
])
def test_stop_means_the_set_too(tmp_path, stop):
    rig = _show(tmp_path)
    _order(rig)
    stop(rig)
    count = len(_started(rig))
    rig.clock.run_until(rig.clock.beat + 600)
    assert len(_started(rig)) == count and not rig.owner.is_playing() and not rig.dj.running
    assert rig.dj.status()["message"] == "Диджей-сет остановлен."


def test_a_track_built_for_a_stopped_set_is_thrown_away(tmp_path):
    """Сборка следующего трека пережила «стоп»: другой сет, который ждёт сейчас, её не получит."""
    rig, late = _show(tmp_path, LIVE_SET), []
    rig.dj._session._next._submit = late.append
    _order(rig)
    rig.dj.close_set("user_stop")
    rig.owner.stop("user_stop")
    _start(rig, LIVE_SET)
    _order(rig)
    waiting = rig.dj.breaks._program
    for build in late:
        build()
    assert waiting is not None and rig.dj.breaks._program is waiting


def test_a_new_set_replaces_the_waiting_one(tmp_path):
    rig = _show(tmp_path)
    waiting = _snap(rig, "set_id")
    _order(rig)
    _start(rig, "поставь другой сет вживую на два трека")
    assert _snap(rig, "set_id") != waiting and _snap(rig, "track_no", "tracks") == (1, 2)
    last = _next(rig)
    count = len(_started(rig))
    rig.clock.run_until(last["start_beat"] + last["form_beats"] + 200)
    assert len(_started(rig)) == count and not rig.owner.is_playing()


def test_the_last_track_of_a_set_is_its_end(tmp_path):
    """Играл последний трек: возвращаться не к чему, и робот этого не обещает."""
    rig = _show(tmp_path, at=4)
    out = rig.req.execute(intent="melody", text="сыграй калинку")
    assert out.success and BACK_TEXT not in str(out.data) and rig.dj.breaks.session is None
    song = _started(rig)[-1]
    rig.clock.run_until(song["start_beat"] + song["form_beats"] + 200)
    assert _started(rig)[-1] is song and not rig.owner.is_playing()


# --- заказ не вышел, способ сменили, сет позвали обратно -------------------------------------------------------------


def test_an_order_that_did_not_start_gives_the_deck_back_at_once(tmp_path):
    rig = _show(tmp_path)

    def broken(track_id):
        rig.owner.stop("server_fail")
        return MusicEvent("rejected", track_id, fields={"reason": "server_fail"})

    rig.confirm = broken
    out = rig.req.execute(intent="melody", text="сыграй калинку")
    assert not out.success and out.data["reason"] == "server_fail"
    _next(rig)
    assert rig.dj.running and _snap(rig, "track_no", "tracks") == (3, 4)


def test_the_way_to_play_changes_while_the_set_waits(tmp_path):
    """«Дальше вживую» под песней — о сете: способ на вечер тут ни при чём."""
    rig = _show(tmp_path)
    song, _said = _order(rig)
    assert _hear(rig, "дальше вживую") == kn.RENDER_PHRASES["set"][LIVE] and rig.dj.render.evening.mode == ""
    back, _pause = _end(rig, song)
    own = rig.dj.editor.recipes.get(back["track_id"]).plan
    assert _side(rig) == LIVE and back["bpm"] == own.bpm > kn.AUDIO_DEFAULT_BPM
    assert _snap(rig, "track_no", "tracks", "source") == (3, 4, "synth") and _clean(rig)


@pytest.mark.parametrize("order", [_order, lambda rig: (_record(rig, "Запись 5"), "")])
def test_a_live_set_waits_and_comes_back_with_records(tmp_path, order):
    """«Верни готовые» под песней и под записью (темпа у неё на клоке нет): дальше — запись."""
    rig = _show(tmp_path, LIVE_SET)
    song, _said = order(rig)
    assert _hear(rig, "верни готовые") == kn.RENDER_PHRASES["set"][READY]
    _end(rig, song)
    assert _side(rig) == READY and _snap(rig, "track_no", "tracks", "source") == (3, 4, "generated")
    assert not rig.said and _clean(rig)


def test_a_track_of_the_old_way_is_not_played(tmp_path, monkeypatch):
    """Способ сменили и тут же позвали сет: живой трек уже собран, запись ещё нет — ждём её (стенд 25.12: играл
    живой)."""
    rig = _show(tmp_path, LIVE_SET)
    _order(rig)
    monkeypatch.setattr(set_break, "BUILD_WAIT_S", 0.01)
    rig.dj.breaks.session._next._submit = lambda fn: None  # сборка не успевает
    _hear(rig, "верни готовые")
    assert rig.dj.execute(action="start", heard_text="вернись к сету").success
    assert _side(rig) == READY and _snap(rig, "track_no", "tracks") == (3, 4)


@pytest.mark.parametrize("words", ["вернись к сету", "хватит песни, верни сет", "продолжай сет"])
def test_the_set_is_called_back_before_the_song_ends(tmp_path, words):
    rig = _show(tmp_path)
    set_id = _snap(rig, "set_id")
    song, _said = _order(rig)
    rig.clock.run_until(song["start_beat"] + 8)

    out = rig.dj.execute(action="start", heard_text=words)

    assert out.success and out.data["source_note"] == NOW_TEXT
    assert _snap(rig, "set_id") == set_id and _snap(rig, "track_no", "tracks") == (3, 4)
    assert not _events(rig, "finished")  # песню оборвали


def test_another_style_is_another_set(tmp_path):
    """«Продолжай сет, но на синтвейв» — не возвращение: тема та же, стиль новый."""
    rig = _show(tmp_path)
    set_id = _snap(rig, "set_id")
    _order(rig)
    out = rig.dj.execute(action="start", heard_text="переключи сет на синтвейв, тема та же", style="synthwave")
    assert out.success and _snap(rig, "set_id") != set_id and rig.dj.breaks.session is None


# --- что видит человек -----------------------------------------------------------------------------------------------


def test_what_is_playing_names_the_song_and_the_waiting_set(tmp_path):
    rig = _show(tmp_path)
    _order(rig)
    node = SimpleNamespace(_player_owner=rig.owner, _dj_set_tool=rig.dj, get_logger=lambda: rig.log)
    out = GetMusicStateTool(node, SimpleNamespace(available=True)).execute()
    assert "Калинка" in out.message and "ждёт, сыграно 2 из 4" in out.message
    assert out.data["playing"] and not out.data["dj_set"]["active"] and out.data["dj_set"]["waiting"]


def test_hand_edits_of_the_set_outlive_the_song(tmp_path):
    """«Ускорь» в сете — и после песни темп тот же; правки снова встают в трек сета."""
    rig = _show(tmp_path, LIVE_SET)
    faster = rig.edit.execute(heard_text="ускорь").data["bpm"]
    song, _said = _order(rig)
    back, _pause = _end(rig, song)
    assert back["bpm"] == faster == rig.dj._session.bpm
    edited = rig.edit.execute(heard_text="ускорь")
    assert edited.success and edited.data["bpm"] > faster and _snap(rig, "track_no") == (3,)


@pytest.mark.parametrize("order,cached,words,side", [
    (RECORDS, 1, "", READY),
    (LIVE_SET, 0, "чередуй живые и готовые", LIVE),
])
def test_a_record_still_being_written_does_not_leave_silence(tmp_path, monkeypatch, order, cached, words, side):
    """Песня кончилась, а запись следующего трека ещё пишут: сет её не ждёт. Он из одних записей — повторит
    сыгранную, есть живая сторона — сыграет вживую."""
    monkeypatch.setitem(gs.GenSet.__init__.__kwdefaults__, "spawn", lambda fn: None)  # пишется и не кончается
    monkeypatch.setitem(SetSession.__init__.__kwdefaults__, "submit", _start_thread)  # сборка ждёт по-настоящему
    rig = _show(tmp_path, order, at=1, cached=cached)
    if words:
        _wait(lambda: rig.owner._queued is not None)
        _hear(rig, words)
    song, _said = _order(rig)
    assert rig.dj.breaks._program is None  # записи всё нет

    rig.clock.run_until(song["start_beat"] + song["form_beats"] + 1)

    # Возвращает сет другой поток, а часы теста на двоих не рассчитаны: крутим их, когда он закончил.
    _wait(lambda: any("возвращается после заказа" in line for _level, line in rig.log.lines))
    _next(rig)
    assert _side(rig) == side and _snap(rig, "track_no", "tracks") == (2, 4)


def test_the_return_does_not_hold_the_clock(tmp_path):
    """О свободной деке говорит поток клока, а возвращает сет — другой."""
    rig = _show(tmp_path)
    threads = []
    rig.dj.breaks._submit = threads.append
    song, _said = _order(rig)
    rig.clock.run_until(song["start_beat"] + song["form_beats"] + 1)
    assert len(threads) == 1 and not rig.owner.is_playing()
    started = time.monotonic()
    threads.pop()()
    assert time.monotonic() - started < 5 and rig.dj.running
    _next(rig)
    assert _snap(rig, "track_no", "tracks") == (3, 4)
