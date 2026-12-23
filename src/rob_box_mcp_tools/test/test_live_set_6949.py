"""Живой сет (rob_box_project#6949 Ж3): трек сета меняет вариацию на каждой фразе — правкой на ходу, без перезапуска.

Настоящие ``SetSession`` + ``PlayerOwner`` + ``RenardoAdapter`` + ``compose``/``render`` на симуляторе клока
(``test_engine_session``); вариации — ``compose(..., variation=k)`` ядра по рецепту редактора. Дирижёр подключён так
же, как в ``DjSetTool``: обёртки источника и пометки ``on_track_started``, адаптер — напрямую.
"""

from dataclasses import replace

import pytest

from rob_box_mcp_tools.engine.live_set import (LIVE_THEME_S, LiveConductor, changed_players, live_theme_s,
                                               phrase_starts)
from rob_box_mcp_tools.engine.renardo_adapter import compiled
from rob_box_mcp_tools.engine.session import SetSession, compose_source, deck_program, plan_source
from rob_box_mcp_tools.engine.track_edit import TrackEditor
from .test_engine_session import BPM, PLAN, _rig

pytestmark = pytest.mark.unit


def test_phrase_starts_every_16_bars_and_none_in_the_tail():
    assert phrase_starts(100.0, 192.0) == [164.0, 228.0]  # 48 тактов: смены на 16-м и 32-м, хвост 16 — без смен
    assert phrase_starts(0.0, 256.0) == [64.0, 128.0, 192.0]
    assert phrase_starts(0.0, 96.0) == []  # 24 такта: до хвоста нет целой фразы
    assert phrase_starts(0.0, 256.0, phrase_bars=0) == []


def _program(track, deck):
    return deck_program(track, deck, False)


def _live_rig(variant=None, phrase_bars=16, adapter=True, program_of=_program, publish=None,
              current=lambda: (PLAN, None), live_s=0.0):
    rig = _rig()
    rig.editor = TrackEditor(rig.owner, rig.adapter, log=lambda: rig.log)
    rig.source = plan_source(current, live_s=live_s, build=rig.editor.recipes.build)
    live = LiveConductor(rig.owner, rig.adapter if adapter else None, variant or rig.editor.recipes.variant, program_of,
                         phrase_bars=phrase_bars, submit=lambda fn: fn(), logger=rig.log, publish=publish,
                         set_id="s7")
    rig.session = SetSession(rig.owner, live.source(rig.source), set_id="s7", bpm=BPM, dj={"theme": "тест"},
                             submit=lambda fn: fn(), logger=rig.log, tracks=3,
                             on_track_started=live.started(lambda _track_id: "source=synth"))
    rig.live = live
    return rig


def _start(rig):
    assert rig.session.start()["ok"]
    rig.clock.run_until(rig.clock.beat + 8)
    started = [e for e in rig.events if e["event"] == "started"]
    assert started
    return started[0]


def _until_blend(rig, first):
    rig.clock.run_until(float(first["start_beat"]) + float(first["form_beats"]) - 8 * 4)


def test_variations_land_on_phrase_boundaries_without_restarting_the_track():
    rig = _live_rig()
    first = _start(rig)
    _until_blend(rig, first)
    expected = phrase_starts(float(first["start_beat"]), float(first["form_beats"]))
    assert expected, "форма короче двух фраз — проверять нечего"
    got = [(a["variation"], a["at_beat"]) for a in rig.live.applied]
    assert got == [(k, b) for k, b in enumerate(expected, start=1)]
    # правка на ходу — не новый трек: ``started`` трека 1 один (на границе блэнда встаёт трек 2 — это другое событие)
    assert len([e for e in rig.events if e["event"] == "started" and e["track_id"] == first["track_id"]]) == 1
    assert not [w for w in rig.log.warnings() if "[live]" in w]
    assert any("source=synth" in m for _, m in rig.log.lines)  # пометка сета дошла через обёртку
    infos = [m for level, m in rig.log.lines if level == "info" and "[live]" in m]
    assert any(" код: Clock.bpm = " in m for m in infos)  # Ж4: карточка кода до первой смены
    landed = [m for m in infos if "встала на долю" in m]
    assert len(landed) == len(expected) and all(">>" in m or "код тот же" in m for m in landed)


def test_variation_with_other_deck_slots_is_skipped_loudly():
    variants = set()

    def variant(track_id, k):
        track = rig.editor.recipes.variant(track_id, k)
        variants.add(id(track))
        return track

    def program_of(track, deck):  # у вариации — лишний слот деки
        program = _program(track, deck)
        return replace(program, slots={**program.slots, "extra": "z9"}) if id(track) in variants else program

    rig = _live_rig(variant=variant, program_of=program_of)
    first = _start(rig)
    _until_blend(rig, first)
    assert list(rig.live.applied) == []
    assert any("слоты деки другие" in w for w in rig.log.warnings())


def test_variations_keep_the_plan_their_track_was_made_of():
    """Поправка LLM к плану сета приходит через ~5 с после старта трека 1 — до его первой вариации (Loki 21.12,
    set91126: ответ за 5,7 с сменил хуки): играющий трек доживает в своём ладу, новый план — со следующего трека."""
    plans, rendered = [PLAN], []

    def program_of(track, deck):
        rendered.append(track)
        return _program(track, deck)

    rig = _live_rig(current=lambda: (plans[-1], None), program_of=program_of)
    first = _start(rig)
    other = "minor" if PLAN.profile.mode == "major" else "major"
    plans.append(replace(PLAN, profile=replace(PLAN.profile, mode=other)))
    rig.session.replan()
    _until_blend(rig, first)
    modes = [track.key.mode for track in rendered if track.track_id.startswith("s7:01:")]
    assert rig.live.applied and len(modes) == 1 + len(rig.live.applied)
    assert set(modes) == {PLAN.profile.mode}
    assert rig.source(2, "B").key.mode == other


def test_failing_variant_keeps_the_phrase():
    def broken(track_id, k):
        raise RuntimeError("нет вариации")

    rig = _live_rig(variant=broken)
    first = _start(rig)
    _until_blend(rig, first)
    assert list(rig.live.applied) == []
    assert any("не собрана" in w for w in rig.log.warnings())


def test_conductor_failure_on_the_clock_keeps_the_music():
    rig = _live_rig()
    first = _start(rig)

    def boom(*_a, **_k):
        raise RuntimeError("сбой правки")

    rig.adapter.retune = boom  # исключение в очереди клока — не дальше дирижёра
    boundary = phrase_starts(float(first["start_beat"]), float(first["form_beats"]))[0]
    rig.clock.run_until(boundary + 4)
    assert any("сбой дирижёра" in w for w in rig.log.warnings())
    assert rig.owner.position(first["track_id"]) is not None  # трек играет дальше
    rig.clock.run_until(float(first["start_beat"]) + float(first["form_beats"]) + 8)
    assert list(rig.live.applied) == []
    assert len([e for e in rig.events if e["event"] == "started"]) == 2  # и сет идёт: трек 2 встал на блэнде


def test_stopped_set_applies_nothing():
    rig = _live_rig()
    first = _start(rig)
    rig.session.stop("user_stop")
    rig.clock.run_until(float(first["start_beat"]) + float(first["form_beats"]))
    assert list(rig.live.applied) == []


def test_disabled_conductor_passes_the_wiring_through():
    source = compose_source(PLAN)

    def note(_track_id):
        return ""

    def variant(_track_id, _k):
        return source(1, "A")

    for live in (LiveConductor(object(), None, variant, _program),
                 LiveConductor(object(), object(), None, _program),
                 LiveConductor(object(), object(), variant, _program, phrase_bars=0)):
        assert not live.enabled
        assert live.source(source) is source
        assert live.started(note) is note
    rig = _live_rig(adapter=False)
    first = _start(rig)
    _until_blend(rig, first)
    assert list(rig.live.applied) == []


def test_live_theme_lives_about_five_minutes_with_a_change_every_phrase():
    """Ж2 (ядро 0.7.229): с дирижёром трек сета — живая форма ~5 мин, смены вариаций — на всех фразах формы."""
    assert live_theme_s(object()) == LIVE_THEME_S and live_theme_s(None) == 0.0
    assert live_theme_s(object(), phrase_bars=0) == 0.0
    rig = _live_rig(live_s=LIVE_THEME_S)
    first = _start(rig)
    start, form = float(first["start_beat"]), float(first["form_beats"])
    seconds = form * 60.0 / BPM
    assert abs(seconds - LIVE_THEME_S) < 60.0, seconds
    _until_blend(rig, first)
    expected = phrase_starts(start, form)
    assert len(expected) >= 6
    assert [(a["variation"], a["at_beat"]) for a in rig.live.applied] == list(enumerate(expected, start=1))
    assert not [w for w in rig.log.warnings() if "[live]" in w]


def test_programs_are_compiled_off_the_clock():
    """Ревью Баюна 22.12: ``compile`` программы (~0,1 с у живой формы) — в фоне сборки, в клоке — только ``exec``
    готового кода: старт трека и каждая смена вариации берут код из кэша ``renardo_adapter.compiled``."""
    rig = _live_rig()
    before = compiled.cache_info()
    first = _start(rig)
    _until_blend(rig, first)
    after = compiled.cache_info()
    assert rig.live.applied
    assert after.hits - before.hits >= len(rig.live.applied) + 1


def test_retune_executes_only_the_changed_players():
    """Правка исполняет в клоке только изменённые строки (живая форма — списки нот на 160+ тактов): лид и бочка
    вариации те же — их строк в правке нет; проверка ресурсов и компиляция — в фоне сборки."""
    rig = _live_rig()
    sent = []
    retune = rig.adapter.retune
    rig.adapter.retune = lambda program, *a: (sent.append(program), retune(program, *a))[1]
    first = _start(rig)
    _until_blend(rig, first)
    assert sent and len(sent) == len(rig.live.applied)
    lead = deck_program(compose_source(PLAN)(1, "A"), "A", False).slots["lead"]
    for program in sent:
        names = [line.split(" ", 1)[0] for line in program.code.splitlines()]
        assert names and f"{lead}" not in names  # лид вариации тот же — не исполняется


def test_changed_players_keeps_order_and_pulls_the_player_of_a_changed_attribute():
    from dataclasses import replace
    base = deck_program(compose_source(PLAN)(1, "A"), "A", False)
    lines = tuple(base.code.splitlines())
    assert changed_players(lines, base).code == ""  # та же программа — править нечего
    player = next(line for line in lines if line.startswith(base.slots["bass"]))
    edited = replace(base, code=base.code.replace(player, player.replace(">>", ">> ", 1)) + "c9.buf = [1]\n")
    edit = changed_players(lines, edited).code.splitlines()
    assert edit[0].startswith(base.slots["bass"]) and edit[-1] == "c9.buf = [1]"
    attr = replace(base, code=base.code + f"{base.slots['bass']}.buf = [2]\n")
    names = [line.split(" ", 1)[0] for line in changed_players(lines, attr).code.splitlines()]
    assert names == [base.slots["bass"], f"{base.slots['bass']}.buf"]  # новый атрибут — и строка плеера


def test_code_card_and_every_change_go_to_the_bridge_topic():
    """Ж4: ``/voice/music/code`` — карточка трека на старте (без правленых строк, секция интро) и каждая смена с
    номерами переписанных строк; тело — по контракту ядра (``parse_music_code``)."""
    from rob_box_dialog_host.music_player_state import parse_music_code

    sent = []
    rig = _live_rig(publish=sent.append)
    first = _start(rig)
    _until_blend(rig, first)
    bodies = [parse_music_code(raw) for raw in sent if parse_music_code(raw)["track"] == first["track_id"]]
    assert len(bodies) == 1 + len(rig.live.applied)
    card = bodies[0]
    assert card["set"] == "s7" and card["changed"] == [] and card["lines"][0].startswith("Clock.bpm")
    assert card["section"] == first_section(rig)
    for body in bodies[1:]:
        assert body["changed"] and all(">>" in body["lines"][i] for i in body["changed"])
        assert body["section"]


def first_section(rig):
    return compose_source(PLAN)(1, "A").form.sections[0].name
