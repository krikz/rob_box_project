"""Сторож продвижения к цели (#6753): чистое решение на записанных рядах сима 21.12.2026 и на простых случаях."""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from rob_box_teleop import goal_progress as gp

SERIES = json.loads((Path(__file__).parent / "data" / "goal_progress_series_6753.json").read_text(encoding="utf-8"))
CONFIG = gp.ProgressConfig()


def _run(series, config: gp.ProgressConfig = CONFIG, goal_id: str = "g"):
    """Секунда срабатывания на ряде ``[[t, остаток], …]`` или ``None``; заодно — сколько раз сработало."""
    state = gp.ProgressState()
    fired = []
    for t, remaining in series:
        decision = gp.update(state, goal_id, t, remaining, config)
        state = decision.state
        if decision.stalled:
            fired.append(t)
    return (fired[0] if fired else None), len(fired)


def test_steady_progress_never_stalls():
    series = [[t * 0.2, 8.0 - 0.15 * t * 0.2] for t in range(250)]
    assert _run(series) == (None, 0)


def test_no_progress_stalls_once_after_patience():
    series = [[t * 0.2, 5.0] for t in range(400)]
    hit, count = _run(series)
    assert hit == pytest.approx(CONFIG.patience_s)
    assert count == 1


def test_small_wobble_is_not_progress():
    series = [[t * 0.2, 5.0 - 0.4 * math.sin(t)] for t in range(400)]
    hit, _ = _run(series)
    assert hit is not None


def test_new_goal_starts_over():
    config = CONFIG
    state = gp.ProgressState()
    for t in range(0, 29):
        state = gp.update(state, "a", float(t), 5.0, config).state
    decision = gp.update(state, "b", 29.0, 5.0, config)
    assert decision.state.goal_id == "b" and decision.state.best_at == 29.0  # счёт — от первого отсчёта новой цели
    for t in range(30, 58):
        decision = gp.update(decision.state, "b", float(t), 5.0, config)
        assert not decision.stalled


def test_missing_remaining_is_skipped():
    state = gp.update(gp.ProgressState(), "g", 0.0, None, CONFIG).state
    assert state.best_m is None


@pytest.mark.parametrize("name", sorted(SERIES["honest"]))
def test_recorded_honest_goals_are_not_cancelled(name):
    """Этаж building: обычные цели и честный объезд ``wc`` (план 5,4 → 12,0 м двумя скачками за 3 с)."""
    assert _run(SERIES["honest"][name]) == (None, 0)


def test_detour_needs_two_forgiven_jumps():
    """``wc`` без прощения скачков и с одним прощённым снялся бы — это и есть ложное срабатывание, от которого окно."""
    series = SERIES["honest"]["wc"]
    assert _run(series, gp.ProgressConfig(max_forgiven_jumps=0))[0] is not None
    assert _run(series, gp.ProgressConfig(max_forgiven_jumps=1))[0] is not None


@pytest.mark.parametrize("name, latest", [("m1_wall_1", 120.0), ("r3_static_1", 160.0)])
def test_recorded_wall_goals_are_cancelled_well_before_timeout(name, latest):
    """Цель за стеной: блуждание до срока 200 с — снимается раньше (сим: 112 и 55 с соответственно)."""
    hit, count = _run(SERIES["wall"][name])
    assert hit is not None and hit < latest
    assert count == 1


def test_remaining_along_path_from_pose():
    path = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (2.0, 1.0)]
    assert gp.remaining_along_path(path, (1.0, 0.3)) == pytest.approx(0.3 + 2.0)
    assert gp.remaining_along_path(path, (2.0, 1.0)) == pytest.approx(0.0)
    assert gp.remaining_along_path([], (0.0, 0.0)) is None


@pytest.mark.parametrize(
    "field, value",
    [("patience_s", 0.0), ("margin_m", -1.0), ("jump_m", 0.0), ("jump_window_s", 0.0), ("max_forgiven_jumps", -1)],
)
def test_config_rejects_nonsense(field, value):
    with pytest.raises(ValueError):
        gp.ProgressConfig(**{field: value})
