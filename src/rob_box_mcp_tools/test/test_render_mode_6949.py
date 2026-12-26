"""Чем играть сет, человек решает словами (rob_box_project#6949): «дальше вживую», «верни готовые», «чередуй».

Шифу 24.12: «в начале говорим, что сейчас всё делаем вживую, но надо прикинуть кейсы, когда мы захотим миксовать одно с
другим». Способ меняет идущий сет со следующего трека: тема, номер и остаток сета те же. Живая сторона — треки кодом
(``live_set``), готовая — записи кэша и генерации (``gen.gen_session.GenSet``).

Настоящие ``DjSetTool``, ``EditMusicTool``, ``SetSession``, ``PlayerOwner``, ``RenardoAdapter`` и
``compose``/``render`` на симуляторе клока; Suno поддельный, кэш настоящий.
"""

import asyncio
import itertools
import threading
import time
from functools import partial
from types import SimpleNamespace

import pytest

from rob_box_dialog import knowledge as dkn
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import MusicStateRef, Session
from rob_box_dialog.turn import TurnEngine
from rob_box_dialog_host.music_player_state import parse_music_state
from rob_box_mcp_tools.engine import live_set
from rob_box_mcp_tools.engine.dj_lines import TransitionLines
from rob_box_mcp_tools.engine.engine_tools import DjSetTool, EditMusicTool, GenerateMusicTool, RequestMusicTool
from rob_box_mcp_tools.engine.evening import live_evening
from rob_box_mcp_tools.engine.gen import gen_session as gs
from rob_box_mcp_tools.engine.gen.library import GeneratedMusicLibrary
from rob_box_mcp_tools.engine.search import ThemeHits
from rob_box_mcp_tools.engine.session import NEARLY_LEAD_BEATS, SetSession
from rob_box_mcp_tools.engine.set_break import snapshot_facts
from rob_box_mcp_tools.engine.sing_route import SingRouteHost
from rob_box_music import knowledge as kn
from rob_box_music.choice import DeterministicChooser
from rob_box_music.model import AudioTrack

from .test_adr0158_pr8_gen_set import Kie, _fake_audio_track
from .test_backing_deck import _confirm
from .test_edit_music_4029 import _clock_wait, _events, _live_rig
from .test_engine_session import BLEND, _started
from .test_sing_route_host_4079 import Model, NoModel, Ports

pytestmark = pytest.mark.unit

LIVE, READY, MIX = kn.RENDER_LIVE, kn.RENDER_READY, kn.RENDER_MIX
SCORES = SimpleNamespace(warm=lambda: None, titles=lambda ids: {}, state="test", search=lambda q: ())


@pytest.fixture(autouse=True)
def _build_in_place(monkeypatch):
    """Следующий трек, вариация, реплика и заказ генерации готовы сразу: клок симулятора фоновых потоков не ждёт.
    Тема живёт минуту, а не пять: вариаций меньше, а смена сторон та же."""
    now = {"submit": SetSession, "spawn": gs.GenSet}
    for name, owner in now.items():
        monkeypatch.setitem(owner.__init__.__kwdefaults__, name, lambda fn: fn())
    monkeypatch.setitem(TransitionLines.__init__.__kwdefaults__, "spawn", lambda fn: fn())
    monkeypatch.setattr(live_set, "_start_thread", lambda fn: fn())
    monkeypatch.setattr(live_set, "LIVE_THEME_S", 60.0)
    monkeypatch.setattr(gs, "audio_track", _fake_audio_track)


def _studio(tmp_path, cached=6, money=True, style="club", theme=""):
    """Робот с кэшем из ``cached`` записей (у каждой своя задача: соседями могут быть любые) и поддельным Suno."""
    rig = _live_rig()
    rig.said, rig.kie = [], Kie()
    rig.kie.configured = money
    rig.lib = GeneratedMusicLibrary(str(tmp_path / "lib"))
    for n in range(cached):
        rig.lib.save_track(b"MP3:150.0", prompt=style, title=f"Запись {n}", is_instrumental=True, kind="instrumental",
                           style_key=style, genre=style, task_id=f"OLD{n}", variant=0, duration_ms=150000, theme=theme)
    node, seeds, confirm = SimpleNamespace(get_logger=lambda: rig.log), itertools.count(4242), _confirm(rig)
    rig.dj = DjSetTool(node, rig.owner, melodies=lambda ids: {}, finder=lambda theme: ThemeHits(),
                       seed=lambda: next(seeds), confirm=confirm, speak=rig.said.append, lines=False, scores=SCORES)
    rig.dj.gen_sets = gs.GenSetMaker(rig.kie, lambda: rig.lib, DeterministicChooser(), log=node.get_logger)
    rig.req = RequestMusicTool(node, rig.owner, rig.dj, melodies=lambda ids: {}, seed=lambda: 777, confirm=confirm,
                               records=lambda ids: {}, words=lambda word: ThemeHits(), gen_library=lambda: rig.lib)
    rig.dj.adapter = rig.dj.editor.adapter = rig.adapter
    rig.dj.editor._wait = _clock_wait(rig)
    rig.owner.extra = partial(snapshot_facts, rig.dj)
    rig.edit = EditMusicTool(node, rig.req)
    return rig


def _start(rig, heard="поставь сет на четыре трека", **order):
    """Сет заиграл: ``started`` его первого трека."""
    out = rig.dj.execute(action="start", heard_text=heard, **order)
    assert out.success, out
    return _started(rig)[-1]


def _hear(rig, words):
    """Реплика о том, как играть, исполнена кодом (путь хода ``render`` зовёт ``edit_music``): фраза робота."""
    result = rig.edit.execute(heard_text=words)
    assert result.success and result.data["heard"] is False, result
    return result.data["message"]


def _next(rig, limit=3000):
    """Клок — до следующего трека сета; его ``started``."""
    before = len(_started(rig))
    for _ in range(limit):
        rig.clock.run_until(rig.clock.beat + 1)
        if len(_started(rig)) > before:
            return _started(rig)[-1]
    raise AssertionError("следующий трек не встал")


def _side(rig):
    """Чем на самом деле играет дека: по модели трека, а не по снимку."""
    model = rig.dj._session._models[_started(rig)[-1]["track_id"]]
    return READY if isinstance(model, AudioTrack) else LIVE


def _sides(rig, count):
    """Стороны играющего трека и ``count - 1`` следующих."""
    out = [_side(rig)]
    for _ in range(count - 1):
        _next(rig)
        out.append(_side(rig))
    return out


def _snap(rig, *keys):
    now = rig.owner.now_playing()
    return tuple(now.get(key) for key in keys)


def _tempos(rig):
    return [bpm for kind, bpm in rig.clock.calls if kind == "tempo"]


def _clean(rig):
    """Ни отвергнутых треков, ни продлений, ни сбоев дирижёра."""
    marks = ("rejected", "не готов", "[live]", "[edit]", "блэнда нет")
    return not _events(rig, "rejected") and not [w for w in rig.log.warnings() if any(m in w for m in marks)]


# --- идёт сет: со следующего трека другой способ ---------------------------------------------------------------------


def test_a_set_of_records_goes_on_live_from_the_next_track(tmp_path):
    """Трек доигрывает, со следующего — живой код: тема, номер, остаток и сам сет прежние. У записи темпа на клоке нет
    (доля — секунда), поэтому живой трек встаёт на конец её прохода в своём темпе, и дальше он темп сета."""
    rig = _studio(tmp_path)
    first = _start(rig)
    set_id, theme = _snap(rig, "set_id", "theme")
    assert _side(rig) == READY and first["bpm"] == kn.AUDIO_DEFAULT_BPM

    assert _hear(rig, "Робот, дальше вживую") == kn.RENDER_PHRASES["set"][LIVE]

    assert rig.owner.now_playing()["track_id"] == first["track_id"] and len(_started(rig)) == 1  # играет, как играл
    second = _next(rig)
    assert second["start_beat"] == first["start_beat"] + first["form_beats"] and second["phase_in_form"] == 0
    own = rig.dj.editor.recipes.get(second["track_id"]).plan
    assert _side(rig) == LIVE and second["bpm"] == own.bpm == own.song_bpm > kn.AUDIO_DEFAULT_BPM
    assert _snap(rig, "set_id", "theme", "track_no", "tracks", "source", "style", "bpm") == (
        set_id, theme, 2, 4, "synth", "club", second["bpm"])
    third = _next(rig)
    assert third["start_beat"] == second["start_beat"] + second["form_beats"] - BLEND  # живые сводятся, как в сете
    assert (_side(rig), third["bpm"]) == (LIVE, second["bpm"])
    fourth = _next(rig)
    assert _snap(rig, "track_no", "tracks") == (4, 4)
    rig.clock.run_until(fourth["start_beat"] + fourth["form_beats"] + 1)
    assert rig.dj.status()["ended"] and _tempos(rig) == [kn.AUDIO_DEFAULT_BPM, second["bpm"]] and _clean(rig)


def test_a_live_set_goes_on_with_records(tmp_path):
    """Запись раскладывается на темп играющего сета: клок не дёргается."""
    rig = _studio(tmp_path)
    first = _start(rig, "поставь сет вживую на четыре трека")
    set_id = _snap(rig, "set_id")
    assert _side(rig) == LIVE

    assert _hear(rig, "верни готовые") == kn.RENDER_PHRASES["set"][READY]

    second = _next(rig)
    assert _side(rig) == READY and second["bpm"] == first["bpm"]
    name, *facts = _snap(rig, "name", "source", "track_no", "tracks")
    assert name.startswith("Запись ") and facts == ["generated", 2, 4] and _snap(rig, "set_id") == set_id
    assert abs(second["form_beats"] * 60 / second["bpm"] - 150) < 6  # проход файла — его длина, а не чужой темп
    assert _sides(rig, 3) == [READY] * 3 and _tempos(rig) == [first["bpm"]]
    assert not rig.kie.jobs and _clean(rig)  # кэша хватило: платить не за что


@pytest.mark.parametrize("order,sides", [
    ("поставь сет на пять треков", [READY, LIVE, READY, LIVE, READY]),
    ("поставь сет вживую на пять треков", [LIVE, READY, LIVE, READY, LIVE]),
])
def test_taking_turns_starts_from_what_is_playing(tmp_path, order, sides):
    rig = _studio(tmp_path)
    _start(rig, order)
    assert _hear(rig, "чередуй живые и готовые") == kn.RENDER_PHRASES["set"][MIX]
    assert _sides(rig, 5) == sides and len(set(_tempos(rig)) - {kn.AUDIO_DEFAULT_BPM}) == 1 and _clean(rig)


def test_a_mixed_set_ordered_over_other_music_takes_turns_from_its_first_track(tmp_path):
    """Живой прогон 26.12, 06:26Z: «чередуй живые и готовые» заказали, пока играл другой трек, — первые два трека сета
    были готовыми. Трек, который ещё ждёт своей доли, — сам первый, а не следующий за ним."""
    rig = _studio(tmp_path)
    assert rig.req.execute(intent="track", text="включи клубняк", heard_text="включи клубняк вживую").success
    _started(rig)
    assert rig.owner.is_playing()
    _start(rig, "поставь сет на пять треков, чередуй живые и готовые")
    assert _sides(rig, 5) == [READY, LIVE, READY, LIVE, READY]


def test_the_way_can_change_back_and_forth(tmp_path):
    """Вживую и обратно: сторона собрана один раз, темп сета после первого живого трека один."""
    rig = _studio(tmp_path)
    _start(rig, "поставь сет на шесть треков")
    _hear(rig, "дальше вживую")
    live = _next(rig)
    _hear(rig, "дальше готовые")
    assert (_next(rig)["bpm"], _side(rig)) == (live["bpm"], READY)
    _hear(rig, "дальше вживую")
    assert (_next(rig)["bpm"], _side(rig)) == (live["bpm"], LIVE)
    assert _snap(rig, "track_no", "tracks") == (4, 6)
    assert _tempos(rig) == [kn.AUDIO_DEFAULT_BPM, live["bpm"]] and _clean(rig)


def test_the_same_way_again_changes_nothing(tmp_path):
    rig = _studio(tmp_path)
    _start(rig)
    queued = len(_events(rig, "queued"))
    assert _hear(rig, "верни готовые") == kn.RENDER_PHRASES["same"][READY]
    _hear(rig, "чередуй")
    assert _hear(rig, "чередуй живые и готовые") == kn.RENDER_PHRASES["same"][MIX]
    assert len(_events(rig, "queued")) == queued + 1  # собран заново один раз — под чередование


# --- трек уже на очереди, последний трек -----------------------------------------------------------------------------


def test_a_track_already_on_its_beat_plays_as_it_was_built(tmp_path):
    rig = _studio(tmp_path)
    first = _start(rig)
    rig.clock.run_until(first["start_beat"] + first["form_beats"] - NEARLY_LEAD_BEATS + 0.5)
    assert rig.owner.now_playing()["pending"]
    assert _hear(rig, "дальше вживую") == kn.RENDER_PHRASES["queued"][LIVE]
    assert _sides(rig, 4) == [READY, READY, LIVE, LIVE] and _clean(rig)


def test_taking_turns_counts_the_track_already_on_its_beat(tmp_path):
    rig = _studio(tmp_path)
    first = _start(rig, "поставь сет на пять треков")
    rig.clock.run_until(first["start_beat"] + first["form_beats"] - NEARLY_LEAD_BEATS + 0.5)
    assert _hear(rig, "чередуй") == kn.RENDER_PHRASES["queued"][MIX]
    assert _sides(rig, 5) == [READY, READY, LIVE, READY, LIVE]


def test_on_the_last_track_the_words_are_about_the_music_to_come(tmp_path):
    """Следующего трека в сете нет: «со следующего трека» было бы неправдой. Способ — у новых заказов."""
    rig = _studio(tmp_path)
    _start(rig, "поставь сет на два трека")
    _next(rig)
    assert _hear(rig, "дальше вживую") == kn.RENDER_PHRASES["all"][LIVE]
    _start(rig, "поставь сет на два трека")
    assert _side(rig) == LIVE and not rig.kie.jobs


# --- на весь вечер ---------------------------------------------------------------------------------------------------


def test_the_whole_evening_live_until_told_otherwise(tmp_path):
    """«Сегодня всё играем вживую», сета нет: и сеты, и отдельные заказы — живым кодом, хотя готовые есть."""
    rig = _studio(tmp_path)
    assert _hear(rig, "Робот, сегодня всё играем вживую") == kn.RENDER_PHRASES["all"][LIVE]
    _start(rig)
    assert _side(rig) == LIVE
    order = rig.req.execute(intent="track", text="включи клубняк", heard_text="включи клубняк")
    assert order.success and order.data["source"] == "synth", order

    # сет ждёт конца заказа (``set_break``): слова — и о нём
    assert _hear(rig, "верни готовые") == kn.RENDER_PHRASES["both"][READY]
    _start(rig)
    assert _side(rig) == READY


@pytest.mark.parametrize("heard, live", [
    ("поставь трек про море", True),  # «сгенерируй» позвала модель, 26.12, 06:37Z: ушли кредиты
    ("сгенерируй трек про море", False),  # путь назвал человек
    ("спой песню про море", False),
])
def test_in_a_live_evening_the_tool_of_the_model_does_not_choose_the_way(tmp_path, heard, live):
    rig = _studio(tmp_path)
    _hear(rig, "сегодня всё играем вживую")
    order = GenerateMusicTool(rig.dj.node, rig.req).execute(kind="robot_song", theme="море", heard_text=heard)
    assert (order.data.get("source") == "synth") is live, order


def test_words_of_the_order_are_stronger_than_the_evening(tmp_path):
    rig = _studio(tmp_path)
    _hear(rig, "сегодня всё вживую")
    _start(rig, "поставь сет из готовых треков")
    assert _side(rig) == READY


def test_the_evening_ends_by_itself(tmp_path):
    rig, now = _studio(tmp_path), [1000.0]
    rig.dj.render.evening._clock = lambda: now[0]
    _hear(rig, "сегодня всё вживую")
    now[0] += kn.RENDER_LASTS_S + 1
    _start(rig)
    assert _side(rig) == READY


def test_the_evening_named_during_a_set_is_for_the_set_too(tmp_path):
    rig = _studio(tmp_path)
    _start(rig)
    assert _hear(rig, "сегодня всё вживую") == kn.RENDER_PHRASES["both"][LIVE]
    _next(rig)
    assert _side(rig) == LIVE
    # «дальше готовые» сказано позже: вечер вживую кончился, иначе следующий заказ играл бы не то, что просили
    assert _hear(rig, "дальше готовые") == kn.RENDER_PHRASES["both"][READY]
    _start(rig)
    assert _side(rig) == READY


def test_words_that_are_not_about_the_way_edit_the_track_as_before(tmp_path):
    rig = _studio(tmp_path)
    _start(rig, "поставь сет вживую")
    result = rig.edit.execute(heard_text="Робот, добавь баса")
    assert result.success and result.data["changes"] == ["more_bass"], result


# --- заказ и способ в одной реплике ----------------------------------------------------------------------------------


def test_play_it_live_during_a_set_turns_the_set_and_does_not_end_it_with_one_track(tmp_path):
    """«Сыграй вживую» под сетом: заказ отдельного трека снял бы сет — а человек просил, чем играть."""
    rig = _studio(tmp_path)
    first = _start(rig)
    out = rig.req.execute(intent="track", text="сыграй вживую", heard_text="Робот, сыграй вживую", engine="synth")
    assert out.success and out.data["source_message"] == kn.RENDER_PHRASES["set"][LIVE], out
    assert rig.dj.running and rig.owner.now_playing()["track_id"] == first["track_id"]
    _next(rig)
    assert _side(rig) == LIVE and _snap(rig, "track_no", "tracks") == (2, 4)


def test_an_edit_and_a_way_in_one_phrase_are_both_done(tmp_path):
    rig = _studio(tmp_path)
    _start(rig, "поставь сет вживую на четыре трека")
    result = rig.edit.execute(heard_text="Робот, добавь баса и дальше готовые")
    assert result.success and result.data["changes"] == ["more_bass"], result
    assert result.data["message"].endswith(kn.RENDER_PHRASES["set"][READY]) and result.data["heard"] is False
    _next(rig)
    assert _side(rig) == READY


def test_a_set_ordered_to_take_turns_begins_with_a_record(tmp_path):
    """Способ — не тема: «космос, чередуй живые и готовые» искало бы треки про живых. Заказано ровно столько записей,
    сколько сыграют."""
    rig = _studio(tmp_path, cached=2, theme="космос")
    out = rig.dj.execute(action="start", theme="космос", tracks=4,
                         heard_text="поставь сет про космос на четыре трека, чередуй живые и готовые")
    assert out.success and out.data["theme"] == "космос", out
    assert kn.RENDER_PHRASES["start"][MIX] in out.data["source_note"]
    assert _sides(rig, 4) == [READY, LIVE, READY, LIVE] and not rig.kie.jobs and _clean(rig)


@pytest.mark.parametrize("words", ["Робот, продолжай сет", "переходим на рок, тема та же"])
@pytest.mark.parametrize("order,told", [
    ("поставь сет про космос на синтезаторе", ()),
    ("поставь сет про космос", ("дальше вживую",)),
])
def test_the_set_that_goes_on_after_a_stop_is_played_the_same_way(tmp_path, order, told, words):
    """Живой прогон 26.12: сет начали «на синтезаторе», после стопа сказали «продолжай сет» — и он заказал платную
    генерацию. Тема, темп и образ у продолжения прежние, значит, и способ играть — тот, что просили."""
    rig = _studio(tmp_path, cached=0)
    _start(rig, order)
    for said in told:
        _hear(rig, said)
    rig.dj.execute(action="stop")
    paid = len(rig.kie.jobs)

    _start(rig, words)

    assert _sides(rig, 3) == [LIVE] * 3 and len(rig.kie.jobs) == paid and _clean(rig)


def test_a_set_about_something_else_is_played_as_usual(tmp_path):
    """Новая тема — новый сет: «на синтезаторе» прошлого сета к нему не относится. Названное сейчас — важнее."""
    rig = _studio(tmp_path, style="club")
    _start(rig, "поставь клубный сет на синтезаторе")
    _start(rig, "поставь клубный сет на четыре трека")
    assert _side(rig) == READY
    _start(rig, "поставь клубный сет на синтезаторе")
    _start(rig, "продолжай сет из готовых треков")
    assert _side(rig) == READY


# --- записей нет или их ещё пишут ------------------------------------------------------------------------------------


def test_no_records_for_this_set_is_said_and_the_set_stays_live(tmp_path):
    rig = _studio(tmp_path, cached=0, money=False)
    _start(rig, "поставь сет вживую на четыре трека")
    queued = len(_events(rig, "queued"))
    assert _hear(rig, "дальше готовые") == kn.RENDER_PHRASES["no_ready"][READY]
    assert len(_events(rig, "queued")) == queued
    assert _sides(rig, 2) == [LIVE, LIVE] and _clean(rig)


def test_when_the_records_run_out_the_set_plays_on_live_and_says_so_once(tmp_path):
    """Записей две, готовых мест четыре: повторять сыгранное незачем, когда есть чем играть самому."""
    rig = _studio(tmp_path, cached=2, money=False)
    _start(rig, "поставь сет вживую на шесть треков")
    _hear(rig, "дальше готовые")
    assert _sides(rig, 6) == [LIVE, READY, READY, LIVE, LIVE, LIVE]
    assert rig.said == [kn.RENDER_PHRASES["no_ready"][READY]] and _clean(rig)


def test_missing_records_are_ordered_only_for_the_tracks_that_need_them(tmp_path):
    """Кэш пуст, деньги есть: при чередовании из шести треков записями будут три — это две задачи по два варианта."""
    rig = _studio(tmp_path, cached=0)
    _start(rig, "поставь сет вживую на шесть треков")
    _hear(rig, "чередуй")
    assert _sides(rig, 6) == [LIVE, READY, LIVE, READY, LIVE, READY]
    assert len(rig.kie.jobs) == 2 and _clean(rig)


def test_a_record_still_being_written_does_not_hold_the_set(tmp_path, monkeypatch):
    """Запись пишется дольше, чем звучит трек: её место занимает живой, а она встаёт следующей. Раньше играющий трек
    пошёл бы по второму кругу."""
    jobs = []
    monkeypatch.setitem(gs.GenSet.__init__.__kwdefaults__, "spawn", jobs.append)
    rig = _studio(tmp_path, cached=0)
    first = _start(rig, "поставь сет вживую на пять треков")
    rig.clock.run_until(first["start_beat"] + first["form_beats"] - NEARLY_LEAD_BEATS - 4)
    _hear(rig, "дальше готовые")
    assert len(jobs) == 1
    second = _next(rig)
    assert _side(rig) == LIVE and second["start_beat"] == first["start_beat"] + first["form_beats"] - BLEND
    assert not rig.said  # записи будут: «готовых нет» — неправда
    jobs.pop()()
    monkeypatch.setitem(gs.GenSet.__init__.__kwdefaults__, "spawn", lambda fn: fn())
    _next(rig)
    _next(rig)
    assert _side(rig) == READY


def test_going_live_does_not_wait_for_a_record_being_written(tmp_path, monkeypatch):
    """Сборка следующего трека ждёт генерацию до двух минут; «дальше вживую» её отпускает сразу."""
    jobs, threads = [], []

    def submit(fn):
        threads.append(threading.Thread(target=fn, daemon=True))
        threads[-1].start()

    monkeypatch.setitem(gs.GenSet.__init__.__kwdefaults__, "spawn", jobs.append)
    monkeypatch.setitem(SetSession.__init__.__kwdefaults__, "submit", submit)
    rig = _studio(tmp_path, cached=1)
    _start(rig, "поставь сет на три трека")
    assert _side(rig) == READY and len(jobs) == 1 and threads[0].is_alive()  # второй трек ждёт запись
    _hear(rig, "дальше вживую")
    threads[0].join(5)
    assert not threads[0].is_alive()
    for thread in threads:  # следом — сборка живого трека
        thread.join(30)
    _next(rig)
    assert _side(rig) == LIVE and _clean(rig)


def test_a_record_taken_for_the_next_track_and_not_played_is_not_lost(tmp_path):
    """В кэше одна запись. Передумал, передумал снова — она всё ещё есть."""
    rig = _studio(tmp_path, cached=1, money=False)
    _start(rig, "поставь сет вживую на четыре трека")
    assert _hear(rig, "дальше готовые") == kn.RENDER_PHRASES["set"][READY]
    assert _hear(rig, "дальше вживую") == kn.RENDER_PHRASES["set"][LIVE]
    _next(rig)
    assert _side(rig) == LIVE
    assert _hear(rig, "дальше готовые") == kn.RENDER_PHRASES["set"][READY] and not rig.said
    _next(rig)
    assert _side(rig) == READY


# --- номера, громкость, правки ---------------------------------------------------------------------------------------


def test_the_bridge_does_not_count(tmp_path):
    """Сет из генерации с пустым кэшем открывает мост — живой код, пока пишется первая запись. В счёт он не идёт ни у
    записей, ни у живых треков: иначе вышло бы «трек 4 из 3»."""
    rig = _studio(tmp_path, cached=0)
    _start(rig, "поставь сет на три трека")
    assert _side(rig) == LIVE
    _next(rig)
    assert _side(rig) == READY and _snap(rig, "track_no", "tracks") == (1, 3)
    _hear(rig, "дальше вживую")
    second = _next(rig)
    assert _side(rig) == LIVE and _snap(rig, "track_no", "tracks") == (2, 3)
    assert rig.owner.now_playing()["title"].endswith("трек 2 из 3") and rig.dj.status()["track_no"] == 2
    third = _next(rig)
    assert _snap(rig, "track_no", "tracks") == (3, 3) and third["bpm"] == second["bpm"]
    rig.clock.run_until(third["start_beat"] + third["form_beats"] + 1)
    assert rig.dj.status()["ended"] and _clean(rig)


def test_live_tracks_beside_records_keep_the_loudness_of_records(tmp_path):
    """Волна энергии опускала бы живой трек на девять децибел, а у записи её нет: рядом они звучали бы вразнобой."""
    rig, master = _studio(tmp_path), []
    send = rig.adapter._send_osc
    rig.adapter._send_osc = lambda *a: (master.append((rig.clock.beat, a)) if a[1] == 999 else None, send(*a))
    _start(rig)
    _hear(rig, "дальше вживую")
    second = _next(rig)
    controls = next(dict(zip(a[2::2], a[3::2])) for beat, a in master if beat == second["start_beat"])
    assert controls["trim"] == kn.MASTER_DEFAULTS["trim"] + kn.SECTION_TRIM_DB["intro"][0]


def test_a_live_track_of_a_set_of_records_is_edited_like_any_live_track(tmp_path):
    rig = _studio(tmp_path)
    _start(rig)
    _hear(rig, "дальше вживую")
    second = _next(rig)
    faster = rig.edit.execute(heard_text="Робот, ускорь темп")
    assert faster.success and faster.data["changes"] == ["faster"], faster
    assert _next(rig)["bpm"] == faster.data["bpm"] > second["bpm"]
    assert _clean(rig)


def test_a_new_tempo_lays_out_the_same_record_again(tmp_path):
    """Правка темпа собирает следующий трек заново: запись та же, вторую на то же место брать незачем."""
    rig = _studio(tmp_path, cached=2, money=False)
    _start(rig, "поставь сет вживую на шесть треков")
    _hear(rig, "чередуй")
    faster = rig.edit.execute(heard_text="Робот, ускорь темп").data["bpm"]
    assert (_next(rig)["bpm"], _side(rig)) == (faster, READY)
    assert _sides(rig, 3) == [READY, LIVE, READY] and not rig.said and _clean(rig)


@pytest.mark.parametrize("words,sides", [("дальше вживую", [LIVE, LIVE, LIVE]), ("чередуй", [READY, LIVE, READY])])
def test_a_new_mood_keeps_the_way(tmp_path, words, sides):
    """«Помягче» под сетом — новый стиль (#4173), а чем играть, человек уже сказал."""
    rig = _studio(tmp_path, style="lofi")
    _start(rig, "поставь клубный сет вживую на шесть треков")
    _hear(rig, "верни готовые")
    _hear(rig, words)
    softer = rig.edit.execute(heard_text="Робот, сделай музыку помягче")
    assert softer.success and softer.data["set_style"] == "lofi", softer
    assert _sides(rig, 3) == sides and _clean(rig)


# --- от слов до ответа: ход без модели -------------------------------------------------------------------------------


@pytest.mark.parametrize("text,in_set,route", [
    ("Робот, дальше вживую", True, "render:live"), ("Робот, верни готовые", True, "render:ready"),
    ("чередуй", True, "render:mix"), ("играй вживую", True, "render:live"),
    ("сегодня всё играем вживую", False, "render:live"),
    ("дальше готовые", False, "render:ready"),  # было: заказ пьесы «готовые»
    ("играй вживую", False, ""),  # сета нет — это просьба заиграть, её читает модель
    ("сыграй вживую", True, ""),  # заказ: сет переключит сам тул (test_play_it_live_during_a_set…)
    ("Робот, спой вживую", True, "live:song"), ("Робот, добавь баса", True, "edit:more_bass"),
])
def test_the_host_reads_the_way_before_the_model_and_the_library_of_pieces(text, in_set, route):
    lines, asked = [], []
    host = SingRouteHost(DeterministicChooser(NoModel()), lambda: [], lines.append,
                         known=lambda words: asked.append(words) or True)
    assert host(text, (), in_set, in_set=in_set) == route and not asked
    assert not route.startswith("render:") or f"[render] путь хода {route}" in lines[0]


class SetPorts(Ports):
    """Порты хода у робота ``rig``: ``edit_music`` исполняет настоящий тул, слова хода ему подставляет хост."""

    def __init__(self, rig, words):
        super().__init__(None)
        self.rig, self.words, self.executed, self.said = rig, words, [], []

    async def execute(self, actions, snapshot, turn_id):
        out = []
        for at, call in enumerate(actions):
            self.executed.append((call.tool, dict(call.args)))
            result = self.rig.edit.execute(**dict(call.args), heard_text=self.words)
            out.append(ActionResult(f"{turn_id}/{at}", snapshot.epoch, snapshot.agent, call.tool,
                                    dkn.TOOL_CLASSES[call.tool], "done" if result.success else "rejected", None,
                                    result.data))
        return out

    def say(self, turn_id, epoch, text, *args, **kwargs):
        self.said.append(text)
        return "sp"


# --- песня в вечер вживую: её путь выбирает процесс диалога, до модели -----------------------------------------------


def _singer(rig):
    """Хост пути пения в процессе диалога: о музыке он знает только снимок ``/voice/music/state``. Выбиратель каждый раз
    зовёт генерацию — если его спросят."""
    lines, model = [], Model("generate:song:V6")
    snapshot = lambda: parse_music_state(rig.states[-1]) if rig.states else None  # noqa: E731
    host = SingRouteHost(DeterministicChooser(model), lambda: [], lines.append, live=lambda: live_evening(snapshot()))
    return host, lines, model


@pytest.mark.parametrize("words,route", [
    ("Робот, спой про енота", "live:song"), ("Робот, спой рэп про енота", "live:rap"),
    ("Робот, спой своим голосом про енота", "live:song"), ("Робот, сочини песню про енота", "live:song"),
    ("Робот, сгенерируй песню про енота", "generate:song:V6"),  # путь назван словами
    ("Робот, запиши песню про енота", "generate:song:V6"),
])
def test_in_a_live_evening_the_robot_sings_itself(tmp_path, words, route):
    rig = _studio(tmp_path)
    host, lines, model = _singer(rig)
    _hear(rig, "сегодня всё играем вживую")
    assert host(words, ("сохрани для Бориса",), True) == route
    assert not model.questions and lines[-1].endswith(" вечер вживую")
    chat = host.for_log("💬 [tg-agent]")  # из чата Telegram — так же
    assert chat(words, ("сохрани для Бориса",), True) == route


def test_after_the_live_evening_the_song_is_chosen_as_before(tmp_path):
    """Выбирает чойсер — до «сегодня всё вживую», после «верни готовые» и когда вечер кончился сам."""
    rig = _studio(tmp_path)
    host, lines, model = _singer(rig)
    asked = lambda: host("Робот, спой про енота", ("сохрани для Бориса",), True)  # noqa: E731
    assert asked() == "generate:song:V6"
    _hear(rig, "сегодня всё играем вживую")
    assert asked() == "live:song"
    _hear(rig, "верни готовые")
    assert asked() == "generate:song:V6" and len(model.questions) == 2 and "вечер" not in lines[-1]
    _hear(rig, "сегодня чередуй живые и готовые")  # вперемешку — не «всё вживую»
    assert rig.dj.render.evening.mode == MIX and asked() == "generate:song:V6"


def test_the_live_evening_stays_in_the_snapshot_while_the_music_changes(tmp_path):
    """Снимок один на всех: вечер в нём и пока играет сет, и после стопа; его срок считает читатель."""
    rig = _studio(tmp_path)
    _hear(rig, "сегодня всё играем вживую")
    until = parse_music_state(rig.states[-1]).dj_info["live_until"]
    assert until == pytest.approx(time.time() + kn.RENDER_LASTS_S, abs=5)
    _start(rig)
    _next(rig)
    rig.dj.execute(action="stop")
    assert len(rig.states) > 3 and all(live_evening(parse_music_state(state)) for state in rig.states)
    old = SimpleNamespace(dj_info={"live_until": time.time() - 1})
    assert not live_evening(old) and not live_evening(None) and not live_evening(SimpleNamespace(dj_info=None))


# --- ход целиком -----------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("words,mode", [("Робот, дальше вживую", LIVE), ("чередуй живые и готовые", MIX)])
def test_the_turn_turns_the_set_without_the_model(tmp_path, words, mode):
    """Реплика → путь хода → ``edit_music`` → сет играет дальше иначе, а вслух — фраза исхода, одна."""
    rig = _studio(tmp_path)
    _start(rig)
    ports, session = SetPorts(rig, words), Session("personality")
    session.set_music(MusicStateRef("playing", title="сет", dj=True))
    host = SingRouteHost(DeterministicChooser(NoModel()), lambda: [], lambda _line: None)
    done = asyncio.run(TurnEngine(session, ports, system_prompt="Ты робот.", sing=host).run(Addressed(words, VOICE)))
    assert ports.asked == [] and done.llm_calls == 0
    assert ports.executed == [("edit_music", {})] and ports.said == [kn.RENDER_PHRASES["set"][mode]]
    _next(rig)
    assert _side(rig) == LIVE
