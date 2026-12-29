"""Владелец плеера v2 и адаптер Renardo на фейках (ADR-0149 PR-4, эпик #3312).

Детерминированно, без Renardo и ROS: события ``started``/``rejected``, фаза старта,
привязка ``/fail`` к ``track_id``, единственный писатель снимка.
"""

import json
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from rob_box_mcp_tools.engine.player_owner import PIECE_SOURCES, PlayerOwner
from rob_box_mcp_tools.engine.record_eq import FLAT
from rob_box_mcp_tools.engine.renardo_adapter import (ALIGN_LEAD_BEATS, MASTER_NODE, START_LEAD_S, RenardoAdapter,
                                                      osc_fail_detail)
from rob_box_mcp_tools.engine.renardo_runtime import RenardoRuntime
from rob_box_music import knowledge as kn
from rob_box_dialog_host.music_player_state import parse_music_state

pytestmark = pytest.mark.unit

SLOTS = {"kick": "d1", "bass": "p1"}


def _program(track_id="v2:1:A:aaaa", synths=("bass",), samples=("X",), form_beats=128.0, files=()):
    code = 'd1 >> play("X...")\np1 >> bass([40, None])\n'
    return SimpleNamespace(code=code, track_id=track_id, deck="A", bpm=132, form_beats=form_beats,
                           slots=dict(SLOTS), synths=frozenset(synths), samples=frozenset(samples),
                           sample_files=frozenset(files))


class FakeAdapter:
    def __init__(self, problem=None, error=None):
        self.problem, self.error = problem, error
        self.started, self.stopped = [], 0

    def check(self, program):
        return self.problem

    def start(self, program, on_started):
        if self.error:
            raise self.error
        self.started.append((program, on_started))

    def stop(self):
        self.stopped += 1

    def at(self, beat, fn):
        pass

    def fire(self, i=-1, phase=0.0, aligned=True):
        program, on_started = self.started[i]
        on_started({"track_id": program.track_id, "deck": "A", "form_beats": program.form_beats,
                    "start_beat": 256.0, "start_at": 999.9955, "clock_beat": 256.01, "late_beats": 0.01, "bpm": 132.0,
                    "phase_in_form": phase, "players_aligned": aligned, "latency_s": 0.5})


def _owner(adapter):
    states, events = [], []
    now = [1000.0]
    owner = PlayerOwner(adapter, states.append, lambda e: events.append(json.loads(e)),
                        clock=lambda: now[0])
    return owner, states, events, now


def test_started_event_and_playing_state_come_only_from_the_clock_callback():
    adapter = FakeAdapter()
    owner, states, events, _ = _owner(adapter)
    assert owner.play(_program(), dj={"enabled": True, "set_id": "s1"}) == {"ok": True, "track_id": "v2:1:A:aaaa"}
    assert states == [] and events == []  # exec прошёл, но звука ещё нет
    adapter.fire()
    assert [e["event"] for e in events] == ["started"]
    assert events[0]["track_id"] == "v2:1:A:aaaa" and events[0]["phase_in_form"] == 0.0
    assert events[0]["bpm"] == 132.0 and events[0]["deck"] == "A"
    snap = parse_music_state(states[-1])
    assert snap.state == "playing" and snap.track_id == "v2:1:A:aaaa" and snap.dj is True
    # факты сета и время звучания трека (#3613: «что играет» отвечает код по снимку)
    dj = json.loads(states[-1])["dj"]
    assert dj.pop("beat_at") == pytest.approx(1000.472, abs=1e-3)  # доля слышна позже, чем трек встал на клок (#3780)
    assert dj == {"enabled": True, "set_id": "s1", "started_at": 1000.0, "bpm": 132.0}


@pytest.mark.parametrize("dj,content", [
    ({"enabled": False, "source": "piece"}, "piece"),  # партитура
    ({"enabled": False, "source": "melody"}, "piece"),  # мелодия из базы, дорожка
    ({"enabled": False, "source": "generated", "content": "song"}, "song"),  # песня и хор: факт трека кэша
    ({"enabled": False, "source": "generated", "content": "piece"}, "piece"),  # кавер названной пьесы
    ({"enabled": False, "source": "generated"}, None),  # инструментал, мост ожидания из кэша
    ({"source": "synth", "style": "club"}, None),  # бит, трек под настроение
    ({"source": "piece", "backing": True}, None),  # подложка самого выступления
    ({"enabled": True, "source": "generated", "content": "song"}, None),  # сет из записей
    (None, None),
])
def test_started_tells_a_song_and_a_piece_from_the_background(dj, content):
    """ADR-0150 §5.6.4 (24.12): чтение вслух уступает песне и пьесе, заказанным посреди него. Что встало, говорит
    плеер полем ``content`` события ``started``; у фона поля нет - ему чтение не уступает."""
    adapter = FakeAdapter()
    owner, _, events, _ = _owner(adapter)
    owner.play(_program(), dj=dj)
    adapter.fire()
    assert events[0]["event"] == "started" and events[0].get("content", "нет") == (content or "нет")


def test_every_named_piece_source_of_the_orders_is_a_piece_for_the_reading():
    from rob_box_mcp_tools.engine.engine_tools import _PIECE_SOURCES

    assert set(PIECE_SOURCES) == set(_PIECE_SOURCES.values())


def test_form_ends_at_counts_passes_of_the_looping_form():
    adapter = FakeAdapter()
    owner, states, _, now = _owner(adapter)
    owner.play(_program())
    adapter.fire()
    pass_s = 128 * 60.0 / 132
    assert parse_music_state(states[-1]).form_ends_at == pytest.approx(1000.0 + pass_s)
    now[0] += pass_s * 1.5
    owner.publish_state()
    assert parse_music_state(states[-1]).form_ends_at == pytest.approx(1000.0 + 2 * pass_s)


@pytest.mark.parametrize("problem", [("unknown_synth", "синтов нет на сервере: nosuchsynth"),
                                     ("missing_sample", "нет сэмплов для символов: Q")])
def test_failed_resource_check_is_rejected_loudly_before_exec(problem):
    adapter = FakeAdapter(problem=problem)
    owner, states, events, _ = _owner(adapter)
    result = owner.play(_program())
    assert result["ok"] is False and result["reason"] == problem[0]
    assert adapter.started == []  # до exec не дошло
    assert events == [{"event": "rejected", "track_id": "v2:1:A:aaaa", "ts": 1000.0,
                       "reason": problem[0], "detail": problem[1]}]
    assert states == []  # снимок не врёт «играет»


def test_exec_error_is_rejected():
    owner, _, events, _ = _owner(FakeAdapter(error=NameError("name 'nosuchsynth' is not defined")))
    result = owner.play(_program())
    assert result["reason"] == "exec_error" and "nosuchsynth" in result["detail"]
    assert [e["event"] for e in events] == ["rejected"]


class RclpyLikeLogger:
    """Как rcutils_logger: severity кэшируется по месту вызова, смена -> ValueError."""

    def __init__(self):
        self.sites, self.lines = {}, []

    def _log(self, level, msg):
        import sys
        f = sys._getframe(2)
        site = (f.f_code.co_filename, f.f_lineno)
        if self.sites.setdefault(site, level) != level:
            raise ValueError("Logger severity cannot be changed between calls.")
        self.lines.append((level, msg))

    def info(self, msg):
        self._log("info", msg)

    def warning(self, msg):
        self._log("warning", msg)


class BrokenLogger:
    """Падает только на строке про started (остальной жизненный цикл логируется нормально)."""

    def info(self, msg):
        if "started track_id" in msg:
            raise ValueError("Logger severity cannot be changed between calls.")

    warning = info


@pytest.mark.parametrize("sequence", [[True, False], [False, True, False, True]])
def test_started_logging_never_changes_severity_of_one_call_site(sequence):
    logger = RclpyLikeLogger()
    for aligned in sequence:
        adapter = FakeAdapter()
        owner = PlayerOwner(adapter, lambda s: None, lambda e: None, logger=logger, clock=lambda: 1.0)
        owner.play(_program(), dj={"enabled": True, "set_id": "s1"})
        adapter.fire(aligned=aligned)
    started = [lv for lv, m in logger.lines if "started track_id" in m]
    assert started == ["info" if a else "warning" for a in sequence]


def test_started_event_survives_logger_failure_when_players_not_aligned():
    adapter = FakeAdapter()
    states, events, got = [], [], []
    owner = PlayerOwner(adapter, states.append, lambda e: events.append(json.loads(e)),
                        logger=BrokenLogger(), clock=lambda: 1.0)
    owner.on_started = got.append
    owner.play(_program(), dj={"enabled": True, "set_id": "s1"})
    adapter.fire(aligned=False)
    assert [e["event"] for e in events] == ["started"]
    assert states and len(got) == 1


def test_started_of_a_replaced_track_is_ignored():
    adapter = FakeAdapter()
    owner, states, events, _ = _owner(adapter)
    owner.play(_program("t1"))
    owner.play(_program("t2"))
    adapter.fire(0)  # колбэк t1 пришёл после того, как его заменили
    assert events == [] and states == []
    adapter.fire(1)
    assert [e["track_id"] for e in events] == ["t2"]
    assert parse_music_state(states[-1]).track_id == "t2"


def test_server_fail_is_bound_to_the_track_and_rejects_missing_synth_once():
    adapter = FakeAdapter()
    owner, _, events, _ = _owner(adapter)
    owner.play(_program("t1"))
    owner.on_server_fail("/n_set Node 1042 not found")  # служебный отказ — только лог
    assert events == []
    owner.on_server_fail("/s_new SynthDef not found")
    owner.on_server_fail("/s_new SynthDef not found")
    assert [(e["event"], e["track_id"], e["reason"]) for e in events] == [("rejected", "t1", "server_fail")]


def test_stop_publishes_idle_and_resets_dj():
    adapter = FakeAdapter()
    owner, states, _, _ = _owner(adapter)
    owner.play(_program(), dj={"enabled": True})
    adapter.fire()
    assert owner.stop() == {"ok": True, "track_id": "v2:1:A:aaaa"}
    snap = parse_music_state(states[-1])
    assert adapter.stopped == 1 and snap.state == "idle" and snap.dj is False


# --- RenardoAdapter на фейковом клоке --------------------------------------------------------

class FakeClock:
    meter = (4, 4)
    SET_AT = 1000.0  # часы машины, когда клок поставили на долю (``set_time``)

    def __init__(self, beat=37.3):
        self.beat, self.bpm, self.latency, self.now_flag = beat, 120.0, 0.25, True
        self.calls, self.scheduled = [], []

    def now(self):
        return self.beat

    def next_bar(self):
        return self.beat + (4 - self.beat % 4)

    def update_tempo_now(self, bpm):
        self.calls.append(("tempo", bpm, self.latency))
        self.bpm = float(bpm)

    def set_time(self, beat):
        self.calls.append(("set_time", beat))
        self.beat = self.set_beat = beat

    def get_time_at_beat(self, beat):
        return self.SET_AT + (beat - self.set_beat) * 60.0 / self.bpm

    def schedule(self, fn, beat):
        self.scheduled.append((fn, beat))

    def get_bpm(self):
        return self.bpm


class FakePlayer:
    def __init__(self, clock):
        self.clock, self.event_index, self.stops, self.current_dur = clock, None, 0, None

    def __rshift__(self, _other):
        self.event_index = self.clock.next_bar()
        return self

    def stop(self):
        self.stops += 1


def test_stopped_slot_forgets_the_rhythm_of_its_last_program():
    """Renardo ``Player.count`` выравнивает первое событие по сумме ``dur``, кэшированной в ``current_dur``, —
    снятый плеер её не обновляет: следующая программа слота встала бы на долю, кратную ``dur`` прошлой (13.10)."""
    adapter, ns, clock, _ = _adapter()
    adapter.start(_program(), lambda s: None)
    ns["d1"].current_dur = [177.648]
    adapter.start(_program("t2"), lambda s: None)
    assert ns["d1"].current_dur is None


class FakeSamples:
    def getBufferFromSymbol(self, symbol, spack, index=0):
        return SimpleNamespace(bufnum=0 if symbol == "Q" else 7)


def _adapter(known=frozenset({"bass", "pluck"})):
    clock = FakeClock()
    ns = {"Clock": clock, "Samples": FakeSamples(), "play": lambda *a: None, "bass": lambda *a: None,
          "d1": FakePlayer(clock), "p1": FakePlayer(clock)}
    sent = []
    adapter = RenardoAdapter(lambda: ns, lambda: known, lambda *a: sent.append(a))
    return adapter, ns, clock, sent


@pytest.mark.parametrize("program,known,reason", [
    (_program(synths=("nosuchsynth",)), frozenset({"bass"}), "unknown_synth"),
    (_program(samples=("X", "Q", ".")), frozenset({"bass"}), "missing_sample"),
    (_program(), None, "synth_palette_unknown"),
])
def test_adapter_check_rejects_missing_resources(program, known, reason):
    adapter, *_ = _adapter(known)
    assert adapter.check(program)[0] == reason


def test_adapter_check_passes_when_synths_and_buffers_exist():
    adapter, *_ = _adapter()
    assert adapter.check(_program(samples=("X", "-", "."))) is None


def test_adapter_preloads_the_sample_index_the_track_plays():
    """PR-3c: бочка v2 — ``X:12``; грузится буфер файла 12, а не нулевой (иначе первый удар — без буфера)."""
    loaded = []

    class Recording:
        def getBufferFromSymbol(self, symbol, spack, index=0):
            loaded.append((symbol, spack, index))
            return SimpleNamespace(bufnum=0 if (symbol, index) == ("X", 99) else 7)

    adapter, ns, *_ = _adapter()
    ns["Samples"] = Recording()
    assert adapter.check(_program(samples=("X:12", "-"))) is None
    assert sorted(loaded) == [("-", 0, 0), ("X", 0, 12)]
    assert adapter.check(_program(samples=("X:99",))) == ("missing_sample", "нет сэмплов для символов: X:99")


def test_adapter_preloads_loop_files_of_the_program():
    """PR-3d: файлы ``loop()`` (каталог DJ_Dave) грузятся до exec тем же путём, что в программе; нет файла — отказ."""
    loaded = []

    class Recording(FakeSamples):
        def loadBuffer(self, filename, index=0, force=False):
            loaded.append(filename)
            return 0 if "nope" in filename else 12

    adapter, ns, *_ = _adapter()
    ns["Samples"] = Recording()
    assert adapter.check(_program(files=("dj_dave/dirt/psr/009_10.wav",))) is None
    assert loaded == ["../../dj_dave/dirt/psr/009_10.wav"]
    assert adapter.check(_program(files=("dj_dave/nope.wav",)))[0] == "missing_sample"


def test_adapter_starts_form_on_a_multiple_of_form_beats():
    adapter, ns, clock, _ = _adapter()
    got = []
    info = adapter.start(_program(), got.append)
    # latency 0.5 до темпа; запас старта 0,5 с = 1.1 доли при 132 bpm (#3609)
    assert clock.calls == [("tempo", 132, 0.5), ("set_time", pytest.approx(126.9))]
    assert clock.latency == 0.5 and clock.now_flag is False
    assert info["start_beat"] == 128.0 and info["phase_in_form"] == 0.0 and info["players_aligned"]
    fn, beat = clock.scheduled[-1]
    assert beat == 128.0
    clock.beat = 128.02
    fn()
    assert got[0]["phase_in_form"] == 0.0 and got[0]["late_beats"] == pytest.approx(0.02)
    assert got[0]["bpm"] == 132.0 and got[0]["latency_s"] == 0.5


@pytest.mark.parametrize("said", [128.02, 128.09])
def test_the_moment_of_the_first_beat_does_not_depend_on_what_the_clock_says(said):
    """Робот 29.12.2026: ``Clock.now()`` в колбэке — доля прошлого оборота цикла клока, и ``beat_at`` уходил на 1…26 мс,
    у каждого трека на свои. Момент доли — от ``set_time``: запас старта 0,5 с, и ничего больше."""
    adapter, _, clock, _ = _adapter()
    got, events = [], []
    owner = PlayerOwner(adapter, lambda _s: None, lambda e: events.append(json.loads(e)), clock=lambda: 1000.7)
    owner.on_started = got.append
    owner.play(_program())
    clock.beat = said
    clock.scheduled[-1][0]()
    assert got[0]["start_at"] == pytest.approx(clock.SET_AT + START_LEAD_S)
    assert events[0]["beat_at"] == pytest.approx(clock.SET_AT + START_LEAD_S + 0.5)


@pytest.mark.parametrize("bpm", [60, 90, 132, 176, 300])
def test_adapter_start_waits_half_a_second_not_two_beats_and_still_lands_on_the_form(bpm):
    """#3609: 2 доли запаса стоили до первой доли 2,0 с при 60 bpm и 0,9 с при 132; теперь 0,5 с (не больше 2 долей —
    быстрый темп), а плееры всё так же встают на границу формы с фазы 0."""
    adapter, ns, clock, _ = _adapter()
    program = SimpleNamespace(**{**vars(_program()), "bpm": bpm})
    info = adapter.start(program, lambda s: None)
    set_to = clock.calls[-1][1]
    wait_s = (info["start_beat"] - set_to) * 60.0 / bpm
    assert wait_s == pytest.approx(min(START_LEAD_S, ALIGN_LEAD_BEATS * 60.0 / bpm))
    assert info["start_beat"] == 128.0 and info["phase_in_form"] == 0.0 and info["players_aligned"]


def test_adapter_restarts_players_of_the_new_program_and_stop_ramps_group():
    adapter, ns, clock, sent = _adapter()
    adapter.start(_program(), lambda s: None)  # слоты могли играть и до v2 — снимаются всегда
    assert ns["d1"].stops == 1 and ns["p1"].stops == 1
    adapter.start(_program("t2"), lambda s: None)
    assert ns["d1"].stops == 2 and ns["p1"].stops == 2  # по разу на слот, без дублей
    with patch("rob_box_mcp_tools.engine.renardo_adapter.time.sleep"):
        adapter.stop()
    assert ns["d1"].stops == 3
    group = [a[:2] for a in sent if a[1] != MASTER_NODE]
    assert group == [("/n_set", 1), ("/g_freeAll", 1)]
    master = [dict(zip(a[2::2], a[3::2])) for a in sent if a[:2] == ("/n_set", MASTER_NODE)]
    assert master[0] == master[-1] == {"trimLag": kn.TRIM_LAG_S, **FLAT, **kn.MASTER_DEFAULTS}, "старт процесса и стоп"
    assert sent.index(next(a for a in sent if a[0] == "/g_freeAll")) < len(sent) - 1, "trim 0 — после спуска"


def test_track_start_sets_its_master_controls_and_a_plain_track_resets_them():
    """PR-7: ручки мастер-шины — на доле старта трека; трек без ``master`` (вне сета) — дефолты, trim 0."""
    adapter, ns, clock, sent = _adapter()
    set_track = _program()
    set_track.master = {"trim": -6.0, "lvlRatio": 1.5, "lvlUp": 8.0}
    for program in (set_track, _program("plain")):
        sent.clear()
        adapter.start(program, lambda s: None)
        assert not [a for a in sent if a[1] == MASTER_NODE], "до доли старта мастер не трогаем"
        clock.scheduled[-1][0]()
        (msg,) = [dict(zip(a[2::2], a[3::2])) for a in sent if a[:2] == ("/n_set", MASTER_NODE)]
        assert msg == {"trimLag": kn.TRIM_LAG_S, **FLAT, **kn.MASTER_DEFAULTS, **getattr(program, "master", {})}


def _osc(address, *strings):
    def pad(b):
        return b + b"\x00" * (4 - len(b) % 4)
    return pad(address.encode()) + pad(("," + "s" * len(strings)).encode()) + b"".join(
        pad(s.encode()) for s in strings)


def test_osc_fail_reaches_the_listener_through_the_runtime():
    assert osc_fail_detail(_osc("/done", "/b_allocRead")) is None
    assert osc_fail_detail(_osc("/fail", "/s_new", "SynthDef not found")) == "/s_new SynthDef not found"
    runtime = RenardoRuntime(boot=False)
    runtime.attach_logger(SimpleNamespace(warning=lambda m: None))
    got = []
    runtime.osc_fail_listener = got.append
    runtime._on_reply(_osc("/fail", "/s_new", "SynthDef not found"))
    assert got == ["/s_new SynthDef not found"]


def test_now_playing_is_the_owners_fact_not_a_guess():
    """#3613: что звучит, сколько играет и сколько осталось — у владельца плеера, по ``started`` и форме."""
    now = [1000.0]
    owner = PlayerOwner(FakeAdapter(), lambda s: None, lambda e: None, clock=lambda: now[0])
    assert owner.now_playing() == {"enabled": False, "playing": False, "pending": None, "track_id": None}
    owner.play(_program("classic:x"), dj={"enabled": False, "name": "Toccata", "source": "piece"}, once=True)
    assert owner.now_playing()["pending"] == "classic:x" and owner.now_playing()["playing"] is False
    owner.track_started({"track_id": "classic:x", "start_beat": 0.0, "start_at": 1000.0, "form_beats": 128.0,
                         "bpm": 132.0, "phase_in_form": 0, "players_aligned": True})
    now[0] += 20.0
    facts = owner.now_playing()
    assert facts["playing"] is True and facts["track_id"] == "classic:x" and facts["source"] == "piece"
    assert facts["elapsed_s"] == pytest.approx(20.0)
    assert facts["length_s"] == pytest.approx(128 * 60 / 132, abs=0.1)
    assert facts["remaining_s"] == pytest.approx(128 * 60 / 132 - 20, abs=0.1)
    owner.stop()
    assert owner.now_playing()["playing"] is False
