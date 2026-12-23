"""Карточка кода живого сета (rob_box_project#6949 Ж4): строка на плеер деки, на смене — только переписанное."""

import re

import pytest

from rob_box_mcp_tools.engine.live_code import ROLE_ORDER, bar_at, changed_lines, code_lines, drum_bar
from rob_box_mcp_tools.engine.recipe import LiveRecipe
from rob_box_mcp_tools.engine.session import deck_program
from rob_box_music.arrange.mix import level_amp
from rob_box_music.layers import LayerCut, with_layers
from .test_engine_session import PLAN

pytestmark = pytest.mark.unit


def _track(variation=0):
    return LiveRecipe(PLAN, 1, None, None, None, "A").model(variation)


def test_card_has_a_line_per_sounding_role_with_deck_players():
    track = _track()
    program = deck_program(track, "A", False)
    lines = code_lines(track, program.slots)
    assert lines[0] == f"Clock.bpm = {track.bpm}"
    roles = [r for r in ROLE_ORDER if r in track.parts]
    assert len(lines) == 1 + len(roles)
    for line, role in zip(lines[1:], roles):
        assert line.startswith(f"{program.slots[role]} >> ")
    bass = next(line for line in lines if line.startswith(program.slots["bass"]))
    amp = level_amp("bass", track.parts["bass"])  # громкость баса видна: «добавь баса» — правка строки кода
    assert bass.endswith(f"{track.parts['bass'].synth_or_sample}({track.history_key.bass_figure}, amp={amp:.2f})")


def test_drum_line_is_one_bar_of_sixteenths():
    track = _track()
    pattern = drum_bar(track.parts["kick"], 8)
    assert re.fullmatch(r"[xX.]{16}", pattern)
    assert "x" in pattern.lower()


def test_variation_rewrites_only_what_changed():
    base, other = code_lines(_track(0)), code_lines(_track(1))
    edits = changed_lines(base, other)
    assert edits and all(line in other and line not in base for line in edits)
    assert "Clock.bpm" not in " ".join(edits)  # темп вариации тот же
    assert changed_lines(base, base) == ()


def test_a_layer_the_human_took_out_is_a_commented_line_in_its_place():
    """«Убери бас»: строка баса закомментирована, на том же месте; мостик покажет ровно её как переписанную."""
    track = _track()
    whole, cut = code_lines(track), code_lines(with_layers(track, LayerCut().without({"bass"})))
    row = next(i for i, line in enumerate(whole) if line.startswith("bass >> "))
    assert cut[row] == f"# {whole[row]}" and cut[:row] + cut[row + 1:] == whole[:row] + whole[row + 1:]
    assert changed_lines(whole, cut) == (cut[row],)


def test_bar_at_follows_the_form_round_and_round():
    track = _track()
    bars = track.form.bars_total
    assert [bar_at(track, 100.0 + beat, 100.0) for beat in (0.0, 3.9, 4.0, 4.0 * bars, 4.0 * bars + 9.0)] == [
        0, 0, 1, 0, 2]
