"""DJ-сет v2 на симуляторе клока Renardo (ADR-0149 PR-5, эпик #3312).

Настоящие ``SetSession`` + ``PlayerOwner`` + ``RenardoAdapter`` + ``compose``/``render``; вместо
Renardo — клок, который исполняет запланированное по долям (как ``TempoClock``: ``set_time``
чистит очередь), и плееры, встающие на ``next_bar``. Без ROS и без звука.
"""

import heapq
from dataclasses import replace
import itertools
import json
import os
import pathlib
import threading
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from rob_box_mcp_tools.engine.player_owner import PlayerOwner
from rob_box_mcp_tools.engine.record_eq import FLAT
from rob_box_mcp_tools.engine.renardo_adapter import HANDOFF_STOP_BEATS, RenardoAdapter
from rob_box_mcp_tools.engine.search import ThemeHits
from rob_box_mcp_tools.engine.session import NEARLY_LEAD_BEATS, SetSession, compose_source
from rob_box_mcp_tools.engine.engine_tools import DjSetTool, library_melodies
from rob_box_music import knowledge as kn
from rob_box_music.set_plan import DEFAULT_TRACKS, MAX_TRACKS, seeded_plan
from rob_box_music.theme import ThemeProfile
from rob_box_dialog_host.music_player_state import parse_music_state

pytestmark = pytest.mark.unit

BPM = 132
PROFILE = ThemeProfile("тест", "club", BPM, 9, "minor", (), None)


def _forms(plan, *templates):
    """План с формами ``templates`` у треков 2.. (ADR-0152 PR-7: форму выбирает план; трек 1 — ``opening_form``).

    Темп плана — ``BPM``, тот же, что у ``SetSession`` в ``_rig``: с ядра 0.7.205 ``seeded_plan`` берёт темп сета от
    сида (вокруг темпа темы, rob_box_project#6884 Т1), а эти тесты проверяют механику одного темпа, не его выбор.
    """
    tracks = tuple(replace(t, template=templates[(t.no - 2) % len(templates)]) if t.no > 1 else t
                   for t in plan.tracks)
    return replace(plan, tracks=tracks, bpm=BPM)


# Один план на сет — один темп. Формы треков 2.. — club48: длины форм в тестах ниже одинаковы (48 тактов);
# разные длины — ``test_tracks_of_different_forms_start_one_blend_before_the_previous_form_ends``.
PLAN = _forms(seeded_plan(PROFILE, 7, set_id="s7"), "club48")


class SimClock:
    """Очередь по долям; ``run_until`` исполняет запланированное по порядку."""

    meter = (4, 4)

    def __init__(self, beat=37.3):
        self.beat, self.bpm, self.latency, self.now_flag = beat, 120.0, 0.25, False
        self.calls, self._queue, self._seq = [], [], itertools.count()

    def now(self):
        return self.beat

    def next_bar(self):
        return self.beat + (4 - self.beat % 4)

    def update_tempo_now(self, bpm):
        self.calls.append(("tempo", bpm))
        self.bpm = float(bpm)

    def set_time(self, beat):
        self.calls.append(("set_time", beat))
        self._queue.clear()  # как TempoClock.set_time
        self.beat = beat

    def get_bpm(self):
        return self.bpm

    def get_time_at_beat(self, beat):
        return 1000.0 + (beat - self.beat) * 60.0 / self.bpm  # часы владельца в тестах стоят на 1000

    def schedule(self, fn, beat):
        heapq.heappush(self._queue, (float(beat), next(self._seq), fn))

    def run_until(self, target):
        while self._queue and self._queue[0][0] <= target:
            beat, _, fn = heapq.heappop(self._queue)
            self.beat = beat
            fn()
        self.beat = target


class Player:
    def __init__(self, clock, name):
        self.clock, self.name, self.event_index, self.playing, self.stops = clock, name, None, False, 0
        self.stopped_at = []

    def __rshift__(self, _other):
        self.event_index, self.playing = self.clock.next_bar(), True
        return self

    def stop(self):
        self.playing, self.stops = False, self.stops + 1
        self.stopped_at.append(self.clock.beat)


#: Все синты тембров v2 всех стилей (``Style.timbres``) и песни, и лиды инструментов заказа (``INSTRUMENTS``,
#: ADR-0157 §2.4): сервер-заглушка знает их все, как scsynth робота - все SynthDef. Лиды - отдельно: с ядра 0.7.191
#: лид песни - только ``pluck``, и ``karp`` арфы ни в одном тембре больше не встречается.
V2_SYNTHS = frozenset(
    {x for fam in (*(f for st in kn.STYLES.values() for f in st.timbres.values()), kn.SONG_TIMBRES)
     for synths in fam.values() for x in synths}
    | {instrument.synth for instrument in kn.INSTRUMENTS.values() if instrument.synth}
)


class Log:
    def __init__(self):
        self.lines = []

    def info(self, msg):
        self.lines.append(("info", msg))

    def warning(self, msg):
        self.lines.append(("warning", msg))

    def warnings(self):
        return [m for level, m in self.lines if level == "warning"]


def _rig(source=None, submit=None, *, exec_fails=False, tracks=10):
    clock = SimClock()
    slots = [s for deck in kn.DECK_SLOTS.values() for s in deck]
    samples = SimpleNamespace(getBufferFromSymbol=lambda *a: SimpleNamespace(bufnum=7), loadBuffer=lambda *a: 7)
    ns = {"Clock": clock, "Samples": samples,
          "play": lambda *a, **k: None, "var": lambda *a, **k: None, "Scale": SimpleNamespace(chromatic=None),
          "loop": lambda *a, **k: None}  # слои сэмплов DJ_Dave (PR-3d)
    ns.update({synth: (lambda *a, **k: None) for synth in V2_SYNTHS})  # тембры темы (PR-3c) — вся таблица
    ns.update({s: Player(clock, s) for s in slots})
    sent = []
    adapter = RenardoAdapter(lambda: ns, lambda: V2_SYNTHS, lambda *a: sent.append(a))
    states, events, log = [], [], Log()
    owner = PlayerOwner(adapter, states.append, lambda e: events.append(json.loads(e)), logger=log,
                        clock=lambda: 1000.0)
    source = source or compose_source(PLAN)
    session = SetSession(owner, source, set_id="s7", bpm=BPM, dj={"theme": "тест"},
                         submit=submit or (lambda fn: fn()), logger=log, tracks=tracks)
    rig = SimpleNamespace(clock=clock, ns=ns, sent=sent, owner=owner, states=states, events=events, log=log,
                          session=session, adapter=adapter)
    return rig


def _started(rig):
    return [e for e in rig.events if e["event"] == "started"]


def _form(rig):
    return _started(rig)[0]["form_beats"]


#: Блэнд соседних треков сета (PR-8): 8 тактов, своп баса на 4-м (``compose.transition``).
BLEND = 8 * 4


def test_tracks_of_different_forms_start_one_blend_before_the_previous_form_ends():
    """Формы 32/64/48 тактов (PR-7): каждый следующий трек встаёт за BLEND до конца формы предыдущего."""
    plan = _forms(seeded_plan(PROFILE, 7, set_id="s7"), "short32", "long64", "short32")
    rig = _rig(compose_source(plan))
    assert rig.session.start()["ok"] is True
    rig.clock.run_until(rig.clock.beat + 2)
    s0 = _started(rig)[0]["start_beat"]
    rig.clock.run_until(s0 + 48 * 4 + 32 * 4 + 64 * 4 - 3 * BLEND - 3)
    started = _started(rig)
    assert [e["form_beats"] for e in started[:3]] == [48 * 4, 32 * 4, 64 * 4]
    starts = [e["start_beat"] for e in started[:3]]
    assert starts == [s0, s0 + 48 * 4 - BLEND, s0 + 48 * 4 - BLEND + 32 * 4 - BLEND]
    assert all(e["phase_in_form"] == 0.0 and e["players_aligned"] for e in started[:3])


def test_three_tracks_blend_on_two_decks_with_phase_zero_and_the_leaving_deck_is_freed():
    rig = _rig()
    assert rig.session.start()["ok"] is True
    rig.clock.run_until(rig.clock.beat + 2)  # трек 1 встал
    first = _started(rig)[0]
    form, s0 = first["form_beats"], first["start_beat"]
    rig.clock.run_until(s0 + form - BLEND / 2)  # середина блэнда 1→2
    assert rig.ns["d1"].playing and rig.ns["a1"].playing, "оба трека звучат в блэнде"
    rig.clock.run_until(s0 + 3 * form - 3 * BLEND - 3)  # до исполнения трека 4
    started = _started(rig)
    # N+1 встаёт за 8 тактов до границы формы N, с фазой 0 на такте
    assert [e["start_beat"] for e in started] == [s0, s0 + form - BLEND, s0 + 2 * form - 2 * BLEND]
    assert [e["deck"] for e in started] == ["A", "B", "A"]  # блэнд на другой деке
    assert all(e["phase_in_form"] == 0.0 and e["players_aligned"] and e["late_beats"] == 0.0 for e in started)
    assert [e["track_id"].split(":")[1] for e in started] == ["01", "02", "03"]
    kinds = [e["event"] for e in rig.events]
    # N+1 в очереди сразу после started(N), nearly_finished — до входа (A3: переход без LLM, по событию)
    assert kinds[:4] == ["started", "queued", "nearly_finished", "started"]
    nearly = [e for e in rig.events if e["event"] == "nearly_finished"]
    assert nearly[0]["form_end_beat"] == s0 + form and nearly[0]["lead_beats"] == NEARLY_LEAD_BEATS
    queued = [e for e in rig.events if e["event"] == "queued"]
    assert queued[0]["expected_previous"] == started[0]["track_id"]
    # уходящая дека снята за 1/32 до границы СВОЕЙ формы (не до входа N+1) и освобождена
    assert s0 + form - HANDOFF_STOP_BEATS in rig.ns["d1"].stopped_at
    assert rig.ns["a1"].stopped_at[-1] == started[1]["start_beat"] + form - HANDOFF_STOP_BEATS
    assert rig.ns["d1"].playing and not rig.ns["a1"].playing
    infos = [m for level, m in rig.log.lines if level == "info"]
    assert sum("deck A free" in m for m in infos) == 1 and sum("deck B free" in m for m in infos) == 1
    assert sum("блэнд трек" in m for m in infos) == 3  # 1→2, 2→3 и уже поставленный 3→4
    snap = json.loads(rig.states[-1])
    assert snap["state"] == "playing" and snap["dj"]["track_no"] == 3 and snap["dj"]["set_id"] == "s7"
    assert not rig.log.warnings()


def _master(rig):
    """``/n_set 999`` движка: [(доля клока, {ручка: значение})]."""
    return [(beat, dict(zip(a[2::2], a[3::2]))) for beat, a in rig.master]


def test_track_energy_moves_the_master_trim_over_the_blend_and_stop_resets_it():
    """PR-7, ADR-0149 §3.10/§4.6: энергия трека плана → ``trim`` после динамики на доле его старта; в блэнде
    громкость переезжает за длину блэнда; профиль выравнивателя сета; стоп — дефолты (правило сброса)."""
    rig = _rig()
    rig.master = []
    send = rig.adapter._send_osc
    rig.adapter._send_osc = lambda *a: (rig.master.append((rig.clock.beat, a)) if a[1] == 999 else None, send(*a))
    rig.session.start()
    first = rig.clock.beat + 2
    rig.clock.run_until(first)
    s0, form = _started(rig)[0]["start_beat"], _form(rig)
    rig.clock.run_until(s0 + 2 * form - BLEND + 1)  # трек 3 встал
    starts = [e["start_beat"] for e in _started(rig)]
    sets = [(b, m) for b, m in _master(rig) if b in starts]  # между стартами — дуга секций (тест ниже)
    assert [b for b, _m in sets] == starts, "мастер трека — на доле его старта"
    energies = [PLAN.track(no).energy for no in (1, 2, 3)]
    intro = kn.SECTION_TRIM_DB["intro"][0]
    assert [m["trim"] for _b, m in sets] == [kn.ENERGY_TRIM_DB[e] + intro for e in energies]
    assert all({k: m[k] for k in kn.SET_LEVELER} == kn.SET_LEVELER for _b, m in sets)
    assert sets[0][1]["trimLag"] == kn.TRIM_LAG_S
    assert all(m["trimLag"] == pytest.approx(BLEND * 60.0 / BPM) for _b, m in sets[1:]), "переезд за блэнд"
    with patch("rob_box_mcp_tools.engine.renardo_adapter.time.sleep"):
        rig.session.stop()
    assert _master(rig)[-1][1] == {"trimLag": kn.TRIM_LAG_S, **FLAT, **kn.MASTER_DEFAULTS}


def _tap_master(rig):
    rig.master = []
    send = rig.adapter._send_osc
    rig.adapter._send_osc = lambda *a: (rig.master.append((rig.clock.beat, a)) if a[1] == 999 else None, send(*a))


def test_section_arc_moves_the_trim_inside_the_track_and_the_newest_track_owns_it():
    """Дуга громкости (отзыв эксперта 05.10, A6/A9): build поднимается к дропу всю секцию, брейк проваливается,
    второй дроп — пик трека; после старта следующего трека дугу ведёт он — хвост уходящего мастер не трогает."""
    from rob_box_music.arrange.compose import form_spec

    SECTIONS = form_spec(kn.STYLES["club"], kn.STYLES["club"].opening_form)  # дуга трека 1 — его форма (#3427: дроп после интро)

    rig = _rig()
    _tap_master(rig)
    rig.session.start()
    rig.clock.run_until(rig.clock.beat + 2)
    s0, form = _started(rig)[0]["start_beat"], _form(rig)
    rig.clock.run_until(s0 + form - BLEND + 1)  # трек 2 встал
    start2 = _started(rig)[1]["start_beat"]
    base = kn.ENERGY_TRIM_DB[PLAN.track(1).energy]
    expected, beat = [], 0.0
    for name, bars, _energy, _roles in SECTIONS:
        offset, rise = kn.SECTION_TRIM_DB[name]
        lag = bars * 4 * 60.0 / BPM if rise else kn.TRIM_LAG_S
        if 0 < beat and s0 + beat < start2:
            expected.append((s0 + beat, base + offset, pytest.approx(lag, abs=1e-3)))
        beat += bars * 4
    inside = [(b, m["trim"], m["trimLag"]) for b, m in _master(rig) if s0 < b < start2]
    assert inside == expected and len(expected) >= 4
    trims = {name: base + kn.SECTION_TRIM_DB[name][0] for name in kn.SECTION_TRIM_DB}
    assert trims["build"] < trims["drop"] < trims["drop2"] == base, "восхождение к пику"
    assert trims["break"] <= trims["drop"] - 4, "брейк проваливается"
    assert all(m["trim"] <= kn.ENERGY_TRIM_DB[5] for _b, m in _master(rig)), "громче trim трека не бывает"
    # хвост трека 1 (outro, outro_tail) приходится на блэнд: мастер уже ведёт трек 2
    rig.clock.run_until(start2 + 4)
    tail = [m["trim"] for b, m in _master(rig) if b > start2]
    assert tail == []


def test_stop_ends_the_arc():
    rig = _rig()
    _tap_master(rig)
    rig.session.start()
    rig.clock.run_until(rig.clock.beat + 2)
    s0 = _started(rig)[0]["start_beat"]
    with patch("rob_box_mcp_tools.engine.renardo_adapter.time.sleep"):
        rig.session.stop()
    seen = len(_master(rig))
    assert _master(rig)[-1][1] == {"trimLag": kn.TRIM_LAG_S, **FLAT, **kn.MASTER_DEFAULTS}
    rig.clock.run_until(s0 + _form(rig))
    assert len(_master(rig)) == seen, "после стопа дуга молчит: trim 0 остаётся"


def test_master_defaults_are_the_synthdef_defaults_and_trim_sits_after_the_dynamics():
    """Дефолты ручек движка = дефолты ``masterfilter.scd`` (v1 без движка звучит как раньше: trim 0)."""
    root = next(p for p in pathlib.Path(__file__).resolve().parents if (p / "docker").is_dir())
    scd = (root / "docker/sound/voice_assistant/custom_synthdefs/masterfilter.scd").read_text(encoding="utf-8")
    code = "\n".join(line.split("//", 1)[0] for line in scd.splitlines())
    head = code.index("|", code.index("SynthDef.new(\\masterfilter"))
    args = dict(item.split("=") for item in "".join(code[head + 1:code.index("|", head + 1)].split()).split(","))
    knobs = {**FLAT, **kn.MASTER_DEFAULTS}
    assert {k: float(args[k]) for k in knobs} == knobs
    assert float(args["trim"]) == 0.0 and "trimLag" in args
    assert code.index("out = out * Lag.kr(gain, lag);") < code.index("Lag.kr(trimDb.dbamp, trimLag)") < code.index(
        "ReplaceOut.ar(")
    assert ".clip(-40, 0)" in code, "trim только вниз: пик не выше потолка лимитера (A7)"


def test_stop_during_a_blend_silences_both_decks():
    rig = _rig()
    rig.session.start()
    rig.clock.run_until(rig.clock.beat + 2)
    s0, form = _started(rig)[0]["start_beat"], _form(rig)
    rig.clock.run_until(s0 + form - BLEND / 2)
    with patch("rob_box_mcp_tools.engine.renardo_adapter.time.sleep"):
        rig.session.stop()
    rig.clock.run_until(s0 + 3 * form)
    assert not any(p.playing for p in rig.ns.values() if isinstance(p, Player))
    assert len(_started(rig)) == 2 and not any("free" in m for _level, m in rig.log.lines)


def test_forms_that_do_not_mix_fall_back_to_a_splice_on_the_form_boundary():
    """``blend_bars == 0`` (другая длина блэнда) — стык встык на границе формы (PR-5), громко в логе."""
    good = compose_source(PLAN)

    def source(no, deck):
        track = good(no, deck)
        return replace(track, transition_in=replace(track.transition_in, phrase_bars=16)) if no == 2 else track

    rig = _rig(source=source)
    rig.session.start()
    rig.clock.run_until(rig.clock.beat + 2)
    s0, form = _started(rig)[0]["start_beat"], _form(rig)
    rig.clock.run_until(s0 + form + 1)
    started = _started(rig)
    assert [e["start_beat"] for e in started] == [s0, s0 + form] and started[1]["phase_in_form"] == 0.0
    assert any("блэнда нет" in w for w in rig.log.warnings())
    assert rig.ns["d1"].stopped_at[-1] == s0 + form - HANDOFF_STOP_BEATS


def test_one_tempo_per_set_is_set_once_and_never_by_set_time_on_transitions():
    rig = _rig()
    rig.session.start()
    rig.clock.run_until(rig.clock.beat + 2)
    s0, form = _started(rig)[0]["start_beat"], _form(rig)
    rig.clock.run_until(s0 + 3 * form - 1)
    assert [c for c in rig.clock.calls if c[0] == "tempo"] == [("tempo", BPM)]
    assert len([c for c in rig.clock.calls if c[0] == "set_time"]) == 1  # только старт сета
    assert {e["bpm"] for e in _started(rig)} == {float(BPM)}


def test_next_not_ready_extends_the_playing_track_instead_of_silence():
    deferred = []
    rig = _rig(submit=deferred.append)
    rig.session.start()
    rig.clock.run_until(rig.clock.beat + 2)
    s0, form = _started(rig)[0]["start_beat"], _form(rig)
    rig.clock.run_until(s0 + form + 8)  # граница формы прошла, N+1 так и не скомпонован
    assert len(_started(rig)) == 1 and rig.ns["d1"].playing  # трек 1 играет второй проход
    assert any("продлеваю" in w for w in rig.log.warnings())
    assert len(deferred) == 1  # повторная компоновка не плодится, пока первая в работе
    deferred.pop()()  # N+1 готов к середине второго прохода
    rig.clock.run_until(s0 + 2 * form + 1)
    started = _started(rig)  # блэнд в конец второго прохода
    assert [e["start_beat"] for e in started] == [s0, s0 + 2 * form - BLEND] and started[1]["phase_in_form"] == 0.0
    nearly = [e["form_end_beat"] for e in rig.events if e["event"] == "nearly_finished"]
    assert nearly == [s0 + form, s0 + 2 * form]


def _source_with(bad_no, make_bad):
    good = compose_source(PLAN)

    def source(no, deck):
        return make_bad(no, deck) if no == bad_no else good(no, deck)

    return source


def _other_tempo(no, deck):
    from rob_box_music.arrange.compose import compose

    return compose(replace(PLAN, bpm=BPM + 4), no, deck=deck)  # чужой темп


def _broken(no, deck):
    raise ValueError("пэд не лёг")


@pytest.mark.parametrize("make_bad,reason", [(_other_tempo, "tempo_mismatch"), (_broken, "compose_error")])
def test_rejected_next_track_is_loud_and_the_set_does_not_go_silent(make_bad, reason):
    rig = _rig(source=_source_with(2, make_bad))
    rig.session.start()
    rig.clock.run_until(rig.clock.beat + 2)
    s0, form = _started(rig)[0]["start_beat"], _form(rig)
    rig.clock.run_until(s0 + 2 * form - 1)
    rejected = [e for e in rig.events if e["event"] == "rejected"]
    assert len(rejected) >= 1 and {e["reason"] for e in rejected} == {reason}
    assert len(_started(rig)) == 1 and rig.ns["d1"].playing  # трек 1 продлён, тишины нет
    assert [c for c in rig.clock.calls if c[0] == "tempo"] == [("tempo", BPM)]  # чужой темп не применён


def test_stop_closes_the_set_and_nothing_scheduled_revives_it():
    rig = _rig()
    rig.session.start()
    rig.clock.run_until(rig.clock.beat + 2)
    s0, form = _started(rig)[0]["start_beat"], _form(rig)
    rig.clock.run_until(s0 + form - NEARLY_LEAD_BEATS + 1)  # N+1 в очереди, стык запланирован
    with patch("rob_box_mcp_tools.engine.renardo_adapter.time.sleep"):
        result = rig.session.stop()
    assert result["ok"] is True and result["set_id"] == "s7"
    rig.clock.run_until(s0 + 4 * form)
    assert len(_started(rig)) == 1
    assert not any(p.playing for name, p in rig.ns.items() if isinstance(p, Player))
    assert [a[:2] for a in rig.sent if a[1] != 999] == [("/n_set", 1), ("/g_freeAll", 1)]
    assert dict(zip(rig.sent[-1][2::2], rig.sent[-1][3::2]))["trim"] == 0.0, "после стопа trim 0 (PR-7)"
    snap = parse_music_state(rig.states[-1])
    assert snap.state == "idle" and json.loads(rig.states[-1])["dj"] == {"enabled": False}
    assert rig.session.active is False and rig.owner.on_started is None


def _next_in_queue(rig):
    """За каким треком сет ставил следующий: по событиям ``queued``."""
    return [e["expected_previous"] for e in rig.events if e["event"] == "queued" and e["expected_previous"]]


def test_a_track_built_for_a_set_that_was_stopped_meanwhile_is_not_queued():
    good, builds = compose_source(PLAN), []

    def source(no, deck):
        if no == 2:
            rig.session.stop()  # человек остановил сет, пока собирался следующий трек
        return good(no, deck)

    rig = _rig(source=source, submit=builds.append)
    rig.session.start()
    rig.clock.run_until(rig.clock.beat + 2)
    builds.pop()()
    assert not builds and _next_in_queue(rig) == [] and not rig.owner.is_playing()


def test_a_replacement_that_missed_the_seam_is_not_queued_and_the_set_goes_on():
    """План сменился под самый конец трека: замена собиралась, а следующий уже встал — сет собирает третий."""
    good, builds, late = compose_source(PLAN), [], []

    def source(no, deck):
        while late:
            rig.clock.run_until(late.pop())
        return good(no, deck)

    rig = _rig(source=source, submit=builds.append)
    rig.session.start()
    rig.clock.run_until(rig.clock.beat + 2)
    first = _started(rig)[0]
    builds.pop()()  # второй трек готов
    rig.session.replan()
    late.append(first["start_beat"] + first["form_beats"] + 1)
    builds.pop()()
    second = _started(rig)[1]
    assert _next_in_queue(rig) == [first["track_id"]] and len(builds) == 1
    builds.pop()()
    assert _next_in_queue(rig) == [first["track_id"], second["track_id"]] and not builds


def test_exec_failure_at_handoff_is_rejected_and_the_old_track_keeps_playing():
    rig = _rig()
    rig.session.start()
    rig.clock.run_until(rig.clock.beat + 2)
    s0, form = _started(rig)[0]["start_beat"], _form(rig)
    for synth in kn.SYNTH_PALETTE["pad"]:  # синт пэда исчез из контекста между проверкой и стыком (пэд — по сиду)
        rig.ns.pop(synth, None)
    with patch.object(rig.adapter, "check", return_value=None):
        rig.clock.run_until(s0 + form + 4)
    rejected = [e for e in rig.events if e["event"] == "rejected"]
    assert [e["reason"] for e in rejected] == ["exec_error"]
    assert len(_started(rig)) == 1 and rig.ns["d1"].playing


def test_queued_artifact_for_another_track_is_dropped_as_stale():
    rig = _rig(submit=lambda fn: None)
    rig.session.start()
    rig.clock.run_until(rig.clock.beat + 2)
    program = SimpleNamespace(track_id="s7:02:B:x", deck="B", bpm=BPM, form_beats=192.0, slots={}, synths=frozenset(),
                              samples=frozenset(), code="")
    rig.owner.enqueue(program, "s7:01:A:чужой")
    assert rig.owner.advance(9999.0) is False
    assert any("artifact_stale" in w for w in rig.log.warnings())
    assert rig.owner.advance(9999.0) is False  # очередь пуста


def _counting(source):
    """Источник, который помнит номера скомпонованных треков."""
    composed = []

    def counted(no, deck):
        composed.append(no)
        return source(no, deck)

    return counted, composed


def _play_to_the_end(rig, passes=6):
    rig.clock.run_until(rig.clock.beat + 2)
    rig.clock.run_until(_started(rig)[0]["start_beat"] + passes * _form(rig))


def test_set_of_three_tracks_plays_the_last_form_once_and_ends_idle_without_a_fourth():
    """06.10: сет set80093 дошёл до 53-го трека. Сет на 3 трека: три ``started``, последний трек — один проход формы,
    ``finished``, снимок ``idle`` с ``finished_track_id``; 4-й трек не компонуется и не ставится, сет закрыт."""
    source, composed = _counting(compose_source(PLAN))
    rig = _rig(source, tracks=3)
    assert rig.session.start()["ok"] is True
    _play_to_the_end(rig)
    started = _started(rig)
    assert [e["track_id"].split(":")[1] for e in started] == ["01", "02", "03"]
    assert composed == [1, 2, 3]
    kinds = [e["event"] for e in rig.events]
    assert kinds.count("queued") == 2 and kinds[-1] == "finished"
    finished = [e for e in rig.events if e["event"] == "finished"]
    assert [e["track_id"] for e in finished] == [started[2]["track_id"]]
    # последний трек звучит ровно форму: дека снята на её конце
    last = started[2]
    assert not any(p.playing for p in rig.ns.values() if isinstance(p, Player))
    assert not [e for e in rig.events if e["event"] == "nearly_finished" and e["track_id"] == last["track_id"]]
    snap = json.loads(rig.states[-1])
    assert snap["state"] == "idle" and snap["finished_track_id"] == last["track_id"] and snap["dj"] == {"enabled": False}
    infos = [m for level, m in rig.log.lines if level == "info"]
    assert "🎧 [set] s7 сет окончен: 3 трека" in infos
    assert sum("трек 3 последний" in m for m in infos) == 1
    assert rig.session.active is False and rig.session.ended is True
    assert rig.owner.on_started is None and rig.owner.on_finished is None
    assert not rig.log.warnings()


def test_set_of_one_track_is_a_finite_track():
    source, composed = _counting(compose_source(PLAN))
    rig = _rig(source, tracks=1)
    rig.session.start()
    _play_to_the_end(rig, passes=3)
    assert composed == [1] and len(_started(rig)) == 1
    assert [e["event"] for e in rig.events][-1] == "finished" and rig.session.ended is True
    assert json.loads(rig.states[-1])["state"] == "idle"


def test_replan_does_not_reset_the_set_length_and_composes_nothing_after_the_last_track():
    """Поправка плана LLM (``replan``) перекомпонует ещё не сыгранный N+1, но длину сета не трогает: на последнем
    треке перекомпоновывать нечего, сет на 3 трека кончается на 3-м."""
    source, composed = _counting(compose_source(PLAN))
    rig = _rig(source, tracks=3)
    rig.session.start()
    rig.clock.run_until(rig.clock.beat + 2)
    s0, form = _started(rig)[0]["start_beat"], _form(rig)
    rig.session.replan()  # LLM ответила на 1-м треке: N+1 = 2 заново
    rig.clock.run_until(s0 + 2 * form - 2 * BLEND + 1)  # встал 3-й, последний
    assert len(_started(rig)) == 3
    rig.session.replan()  # поздний ответ LLM на последнем треке
    rig.clock.run_until(s0 + 6 * form)
    assert composed == [1, 2, 2, 3] and len(_started(rig)) == 3
    assert rig.session.ended is True and json.loads(rig.states[-1])["state"] == "idle"


def test_dj_set_length_is_decided_by_code_named_default_or_what_was_left():
    """``tracks`` — число человека (1..MAX_TRACKS); без числа — 10; смена темы посреди сета без нового числа —
    остаток сета (длина считается от начала сета); число вне границ — отказ с понятной ошибкой."""
    rig = _rig()
    seeds = iter(range(100, 200))
    tool = DjSetTool(None, rig.owner, melodies=lambda ids: {}, finder=lambda theme: ThemeHits(),
                     seed=lambda: next(seeds))
    first = tool.execute(action="start", theme="космос")
    assert first.data["tracks"] == DEFAULT_TRACKS and tool.set_length(None) == (DEFAULT_TRACKS - 1, "остаток set00100")
    assert tool.execute(action="start", theme="котики", tracks=20).data["tracks"] == 20
    rig.clock.run_until(rig.clock.beat + 2)  # трек 1 сета на 20 играет
    switched = tool.execute(action="start", theme="терминатор")  # смена темы: числа нет — остаток
    assert switched.data["tracks"] == 19
    assert tool.status()["active"] is True and tool.status()["tracks"] == 19
    for bad in (0, MAX_TRACKS + 1, "много"):
        result = tool.execute(action="start", theme="космос", tracks=bad)
        assert result.success is False and "tracks=" in result.error
    with patch("rob_box_mcp_tools.engine.renardo_adapter.time.sleep"):
        tool.execute(action="stop")
    assert tool.set_length(None) == (DEFAULT_TRACKS, "по умолчанию")
    assert next(p for p in tool.parameters if p.name == "tracks").to_json_schema() == {
        "type": "integer", "minimum": 1, "maximum": MAX_TRACKS,
        "description": "Сколько треков в сете — только если человек назвал число"}


#: 06.10: эту фразу закрыла LLM, ``dj_set`` без ``tracks`` → «длина сета: 10 (по умолчанию)». 30 мин / 75 с = 24.
HALF_AN_HOUR = ("Ты диджей 8битный и нас сегодня вечеринка любителей денди и классической музыки, "
                "замути сэт на 30 минут")


@pytest.mark.parametrize("phrase, llm_tracks, tracks, why", [
    (HALF_AN_HOUR, None, 24, "названо"),
    (HALF_AN_HOUR, 30, 24, "названо"),  # 06.10 на 8539a8367: LLM передала минуты как треки
    ("Поставь сет про денди на 3 трека", None, 3, "названо"),
    ("Поставь сет про денди на три трека", 12, 3, "названо"),
    ("Поставь сет про денди", 5, 5, "названо"),  # в реплике числа нет — решает ``tracks`` от LLM
    ("Поставь сет про денди", None, DEFAULT_TRACKS, "по умолчанию"),
])
def test_dj_set_length_from_the_persons_words_on_the_llm_path(caplog, phrase, llm_tracks, tracks, why):
    """Длину, названную человеком, читает из реплики хода код (``brief_args``, ADR-0148), а не LLM: ход везёт тулу
    только ``heard_text`` (``llm_adapter.TURN_CONTEXT_ARGS``)."""
    tool = DjSetTool(None, _rig().owner, melodies=lambda ids: {}, finder=lambda theme: ThemeHits(), seed=lambda: 7)
    with caplog.at_level("INFO"):
        result = tool.execute(action="start", theme="денди", tracks=llm_tracks, heard_text=phrase)
    assert result.data["tracks"] == tracks
    assert f"длина сета: {tracks} ({why})" in caplog.text


def test_dj_set_status_tells_the_set_ended_and_stop_after_the_end_is_idle():
    rig = _rig()
    tool = DjSetTool(None, rig.owner, melodies=lambda ids: {}, finder=lambda theme: ThemeHits(), seed=lambda: 4242)
    assert tool.status() == {"active": False, "message": "Диджей-сета не было."}
    assert tool.execute(action="start", theme="Марио, Тетрис, Зельда", tracks=2).data["tracks"] == 2
    assert tool.status()["message"] == "Идёт диджей-сет: трек 1 из 2."
    end = rig.clock.beat + 2 + 6 * 64 * 4
    while rig.clock.beat < end:  # тул компонует N+1 в фоновом потоке: шаг клока — после его конца
        rig.clock.run_until(rig.clock.beat + 4)
        for thread in threading.enumerate():
            if thread.name == "rbx-set-next":
                thread.join(30)
    status = tool.status()
    assert status["ended"] is True and status["active"] is False and status["tracks"] == 2
    assert status["message"] == "Диджей-сет закончился сам: сыграны все 2 из 2."
    stopped = tool.execute(action="stop")
    assert stopped.success and stopped.data["was_playing"] is False


def test_dj_set_tool_starts_and_stops_a_set():
    rig = _rig()
    tool = DjSetTool(None, rig.owner, melodies=lambda ids: {}, finder=lambda theme: ThemeHits(), seed=lambda: 123456)
    started = tool.execute(action="start", theme="космос")
    assert started.success and started.data["set_id"] == "set23456" and started.data["ok"] is True
    assert started.data["theme_source"] in ("theme", "pool")
    rig.clock.run_until(rig.clock.beat + 2)
    assert len(_started(rig)) == 1
    with patch("rob_box_mcp_tools.engine.renardo_adapter.time.sleep"):
        stopped = tool.execute(action="stop")
        again = tool.execute(action="stop")
    assert stopped.success and stopped.data["was_playing"] is True
    assert again.success and again.data["was_playing"] is False
    assert tool.execute(action="hotter").success is False
    assert tool.slice == "personality"


@pytest.mark.parametrize("theme,style,want", [
    ("космос", None, "club"), ("космос", "auto", "club"), ("космос", "rave", "rave"),
    ("рейв про космос", None, "rave"), ("эйсид вечеринка", "auto", "rave")])
def test_dj_set_style_is_decided_by_code_and_the_set_plays_in_its_window(theme, style, want):
    """ADR-0153 S1: ``style`` — ключ ``STYLES`` из перечня тула или ``auto``: тогда стиль по словам темы, без них —
    клуб. Сет играет в окне стиля, результат называет стиль и окно."""
    rig = _rig()
    tool = DjSetTool(None, rig.owner, melodies=lambda ids: {}, finder=lambda theme: ThemeHits(), seed=lambda: 77)
    assert [p.enum for p in tool.parameters if p.name == "style"] == [["auto", *kn.STYLES]]
    started = tool.execute(action="start", theme=theme, style=style)
    assert started.success and started.data["ok"] is True and started.data["style"] == want
    window = kn.STYLES[want].genre_windows[started.data["genre"]]
    assert window.bpm[0] <= rig.clock.bpm <= window.bpm[1]
    with patch("rob_box_mcp_tools.engine.renardo_adapter.time.sleep"):
        tool.execute(action="stop")


def test_dj_set_rejects_a_style_outside_the_table():
    tool = DjSetTool(None, _rig().owner, melodies=lambda ids: {}, finder=lambda theme: ThemeHits(), seed=lambda: 7)
    result = tool.execute(action="start", theme="космос", style="polka")
    assert result.success is False and "style" in result.error


def test_library_melodies_take_only_exact_names():
    class Lib:
        def get(self, name):
            records = {"tetris": {"name": "tetris", "rtttl": "t:d=4:c"},
                       "robot": {"name": "robocop", "rtttl": "r:d=4:c"}}  # «лучший по словам» — чужая мелодия
            return records.get(name)

    opened = []
    lookup = library_melodies(lambda: opened.append(1) or Lib())
    assert lookup(["tetris", "robot", "nope"]) == {"tetris": "t:d=4:c"}
    lookup(["tetris"])
    assert opened == [1]  # библиотека открыта один раз


def test_replan_recomposes_next_track_with_the_same_set_history():
    """PR-3d × PR-10: история сета — треки с меньшим номером; повторная компоновка N+1 (``replan``) не видит
    саму себя, а следующий трек видит уже новую версию N+1."""
    from rob_box_mcp_tools.engine.session import plan_source

    seen = []

    def spy(recipe):
        seen.append((recipe.track_no, [row["kit"] for row in recipe.history]))
        return recipe.model()

    plans = [PLAN]
    source = plan_source(lambda: (plans[0], None), build=spy)
    t1 = source(1, "A")
    t2 = source(2, "B")
    plans[0] = replace(PLAN, seed=PLAN.seed + 1)  # новый план (LLM) — N+1 компонуется заново
    t2b = source(2, "B")
    source(3, "A")
    k1, k2b = t1.history_key.kit, t2b.history_key.kit
    assert seen[:3] == [(1, []), (2, [k1]), (2, [k1])]
    assert seen[3] == (3, [k2b, k1])
    assert t2.history_key.kit != k1 and k2b != k1


def test_a_background_build_runs_alone_and_once_more_when_its_plan_changed():
    """Сборка N+1 — одна за раз: просьба, пока она не началась, — та же сборка; «заново» посреди неё — ещё одна
    следом, а не вторая рядом; упавшая не мешает следующей."""
    from rob_box_mcp_tools.engine.session import BackgroundBuild

    jobs, meanwhile, built = [], [], []

    def build():
        built.append(len(jobs))
        while meanwhile:
            meanwhile.pop()()

    one = BackgroundBuild(build, jobs.append)
    one.ensure()
    one.anew()
    assert len(jobs) == 1
    meanwhile.append(one.ensure)
    jobs.pop()()
    assert (len(built), jobs) == (1, [])

    one.ensure()
    meanwhile.append(one.anew)
    jobs.pop()()
    assert (len(built), len(jobs)) == (2, 1)
    meanwhile.append(lambda: 1 / 0)
    with pytest.raises(ZeroDivisionError):
        jobs.pop()()
    one.ensure()
    assert (len(built), len(jobs)) == (3, 1)


def test_progression_cap_holds_across_sets_with_set_memory():
    """A13 (приёмка 02.10): 5 сетов × 6 треков подряд — в любом окне из 10 треков одна прогрессия не чаще 3 раз.

    Без памяти между сетами история обнулялась на каждом сете, и на стыке выходило 5 из 10.
    """
    from rob_box_music.arrange.harmony import PROGRESSION_CAP, PROGRESSION_WINDOW
    from rob_box_mcp_tools.engine.session import SetMemory, plan_source

    themes = ("космос", "ночной город", "лес", "океан", "завод")
    for run in range(3):  # разные сиды — не один удачный расклад
        memory, played = SetMemory(), []
        for i, theme in enumerate(themes):
            seed = 1000 * run + 17 * i + 3
            plan = seeded_plan(ThemeProfile(theme, "club", BPM, (i * 5) % 12, "minor", (), None), seed,
                               set_id=f"set{seed}")
            source = plan_source(lambda plan=plan: (plan, None), memory)
            played += [source(no, "AB"[no % 2]).history_key.progression for no in range(1, 7)]
        assert len(played) == 30
        for start in range(len(played) - PROGRESSION_WINDOW + 1):
            window = played[start:start + PROGRESSION_WINDOW]
            worst = max(window.count(name) for name in set(window))
            assert worst <= PROGRESSION_CAP, (run, start, window)


def test_set_memory_keeps_past_sets_newest_first_and_bounded():
    from rob_box_mcp_tools.engine.session import SetMemory

    memory = SetMemory(depth=3)
    assert memory.begin() == ()
    memory.remember(1, {"n": "a1"})
    memory.remember(2, {"n": "a2"})
    memory.remember(2, {"n": "a2b"})  # повторная компоновка заменяет строку
    assert [r["n"] for r in memory.begin()] == ["a2b", "a1"]
    memory.remember(1, {"n": "b1"})
    memory.remember(2, {"n": "b2"})
    assert [r["n"] for r in memory.begin()] == ["b2", "b1", "a2b"]


def test_set_memory_peek_shows_what_begin_returns_without_moving_anything():
    """ADR-0152 PR-8: план нового сета (жанровое окно) штрафует за прошлые сеты ДО ``begin`` — ``peek`` не мутирует."""
    from rob_box_mcp_tools.engine.session import SetMemory

    memory = SetMemory(depth=3)
    memory.remember(1, {"n": "a1"})
    memory.remember(2, {"n": "a2"})
    assert [r["n"] for r in memory.peek()] == ["a2", "a1"] == [r["n"] for r in memory.peek()]
    assert [r["n"] for r in memory.begin()] == ["a2", "a1"]
    assert [r["n"] for r in memory.peek()] == ["a2", "a1"]


def test_set_memory_with_store_survives_restart():
    """I17 (#3399): треки сета уходят в ``music_history`` на старте следующего; новый процесс видит их."""
    from rob_box_mcp_tools.engine.session import SetMemory
    from rob_box_music.diversity import MusicHistory

    store = MusicHistory(":memory:")
    memory = SetMemory(depth=3, store=store)
    memory.begin()
    memory.remember(1, {"melody_name": "terminat", "kit": "k1", "n": "не поле истории"})
    memory.remember(2, {"melody_name": "theme_177", "kit": "k2"})
    memory.begin()
    assert [r["melody_name"] for r in SetMemory(depth=3, store=store).begin()] == ["theme_177", "terminat"]


def _composition_of(line):
    return json.loads(line.split("composition=", 1)[1])


def test_started_line_carries_one_line_composition_json_of_every_axis(tmp_path):
    rig = _rig()
    rig.session._tracks_dir = str(tmp_path)
    assert rig.session.start()["ok"] is True
    rig.clock.run_until(rig.clock.beat + 2)
    lines = [m for _l, m in rig.log.lines if "[set]" in m and " started track_id=" in m]
    assert len(lines) == 1 and "\n" not in lines[0]
    comp = _composition_of(lines[0])
    for axis in ("pad", "lead", "bass", "kick", "kit", "form", "bpm", "mode", "root", "hook", "prog", "sample",
                 "perc", "fx", "energy"):
        assert comp[axis] not in (None, ""), (axis, comp)
    assert comp["bpm"] == BPM and comp["kick"] in kn.KICK_SOUNDS
    track_id = lines[0].split("track_id=")[1].split()[0]
    model = json.loads((tmp_path / (track_id.replace(":", "_") + ".json")).read_text(encoding="utf-8"))
    assert model["track_id"] == track_id and model["parts"]["kick"]["sample"] == kn.KICK_SOUNDS[comp["kick"]].sample


def test_track_files_rotate_and_no_dir_means_no_files(tmp_path):
    from rob_box_mcp_tools.engine.session import write_track_file

    track = compose_source(PLAN)(1, "A")
    for n in range(5):
        write_track_file(str(tmp_path), replace(track, track_id=f"s:{n}"), keep=3)
        os.utime(tmp_path / f"s_{n}.json", (n, n))
    assert len(list(tmp_path.glob("*.json"))) == 3
    rig = _rig()  # tracks_dir не задан: строка с composition есть, файлов нет
    rig.session.start()
    rig.clock.run_until(rig.clock.beat + 2)
    assert any("composition={" in m for _l, m in rig.log.lines)
