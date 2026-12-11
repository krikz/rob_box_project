"""Равные оценки DWB у двери решаются в пользу хода вперёд: критик PreferForward (#4475).

DWB берёт образец с наименьшим итогом оценки, а при равенстве — первый по порядку (dwb_local_planner.cpp,
строгое «меньше»). Образцы перебираются от наименьшей vx, то есть от хода назад. У дверного проёма оценки
сеточных критиков на длине траектории 0.16–0.22 м совпадают до десятой (§15.3 исследования), и ничья достаётся
ходу назад. Один такт с vx < 0 — и критик Oscillation запирает ход вперёд (test_oscillation_reset_time.py).

Запись — fixtures/dwb_prefer_forward_door_ticks.json: десять тактов срыва боевой настройки (HIL 10.12.2026,
сеанс d3). В каждом был законный образец «вперёд» не медленнее 0.10 м/с, а выбран ход назад; в двух итоги
«назад» и «вперёд» равны до тысячной, ещё в трёх «вперёд» хуже не больше чем на 0.5.

PreferForward (nav2_dwb_controller/dwb_critics/src/prefer_forward.cpp пина Nav2 a0970867, sha256
7348db2b848937cd221cf5fdf4a67edde6482b6ae7705ac038c8a78056a16579) прибавляет к итогу scale × штраф: penalty —
ходу назад и ходу медленнее strafe_x при |wz| < strafe_theta, иначе |wz| × theta_scale. Здесь копия этого правила
и правила выбора DWB; исходника Nav2 в репозитории нет. Запись сокращена до лучшего образца на каждую пару
(vx, |wz| < 0.2 или нет) — при theta_scale 0 и strafe_theta 0.2 штраф зависит только от этой пары, поэтому
выбор по сокращённой записи тот же, что по всем 860 образцам (первый тест сверяет это с записанным выбором).

Это ответ про один такт в записанном состоянии. Что робот делает с настройкой дальше — HIL, числа в комментарии
nav2_params.yaml.
"""

from __future__ import annotations

import json
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
FIXTURE = Path(__file__).resolve().parent / "fixtures" / "dwb_prefer_forward_door_ticks.json"
NAV2_PARAMS = ROOT / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"

RECORD = json.loads(FIXTURE.read_text(encoding="utf-8"))
TICKS = RECORD["ticks"]
FORWARD_MPS = 0.10


def _follow_path() -> dict:
    return yaml.safe_load(NAV2_PARAMS.read_text(encoding="utf-8"))["controller_server"]["ros__parameters"]["FollowPath"]


def _configured() -> dict:
    follow_path = _follow_path()
    return {
        name: follow_path[f"PreferForward.{name}"]
        for name in ("scale", "penalty", "strafe_x", "strafe_theta", "theta_scale")
    }


def prefer_forward(vx: float, wz: float, config: dict) -> float:
    """Копия PreferForwardCritic::scoreTrajectory."""
    if vx < 0.0:
        return config["penalty"]
    if vx < config["strafe_x"] and abs(wz) < config["strafe_theta"]:
        return config["penalty"]
    return abs(wz) * config["theta_scale"]


def choose(tick: dict, config: dict | None) -> tuple[float, float]:
    """Выбор DWB: наименьший итог, при равенстве — первый по порядку образцов."""
    best_total = None
    best = (0.0, 0.0)
    for _index, vx, wz, total in sorted(tick["candidates"]):
        value = total if config is None else total + config["scale"] * prefer_forward(vx, wz, config)
        if best_total is None or value < best_total:
            best_total = value
            best = (vx, wz)
    return best


def _best_forward_total(tick: dict) -> float:
    return min(total for _index, vx, _wz, total in tick["candidates"] if vx >= FORWARD_MPS)


def test_record_is_ten_ticks_where_forward_was_legal_and_backward_was_chosen():
    assert len(TICKS) == 10
    for tick in TICKS:
        assert tick["legal_forward"] > 0, tick["source"]
        assert tick["chosen"][0] < 0.0, tick["source"]


def test_copy_of_the_selection_rule_reproduces_the_recorded_choice():
    """Без критика копия правила выбирает тот же образец, что DWB на стенде, — по сокращённой записи."""
    for tick in TICKS:
        vx, wz = choose(tick, None)
        assert (vx, wz) == pytest.approx(tuple(tick["chosen"][:2]), abs=1e-4), tick["source"]


def test_backward_wins_exact_ties_by_sample_order():
    """В двух тактах лучший «вперёд» и выбранный «назад» равны до тысячной: ничью решил порядок перебора."""
    margins = [_best_forward_total(tick) - tick["chosen"][2] for tick in TICKS]

    assert sum(1 for margin in margins if abs(margin) < 1e-3) == 2
    assert sum(1 for margin in margins if 1e-3 <= margin <= 0.5 + 1e-6) == 3
    assert all(margin >= -1e-3 for margin in margins), "«вперёд» нигде не был строго лучше выбранного"


def test_configured_critic_never_picks_backward_on_the_recorded_ticks():
    config = _configured()
    choices = [choose(tick, config) for tick in TICKS]

    assert all(vx >= 0.0 for vx, _wz in choices), choices
    # В шести тактах из десяти выбор — ход вперёд не медленнее 0.10 м/с, в остальных — стоять или поворот на месте.
    assert sum(1 for vx, _wz in choices if vx >= FORWARD_MPS) == 6
    # Оба такта с точной ничьей достаются ходу вперёд.
    tied = [index for index, tick in enumerate(TICKS) if abs(_best_forward_total(tick) - tick["chosen"][2]) < 1e-3]
    assert all(choices[index][0] >= FORWARD_MPS for index in tied)


def test_half_a_point_of_scale_is_not_enough():
    """Слабый штраф ничьи решает, а близкие проигрыши — нет: при scale 0.5 ход назад остаётся в четырёх тактах."""
    weak = {**_configured(), "scale": 0.5}

    assert sum(1 for tick in TICKS if choose(tick, weak)[0] < 0.0) == 4


def test_penalising_only_backward_leaves_the_robot_creeping():
    """strafe_x 0 (штраф только ходу назад) убирает ход назад, но «вперёд» берёт в одном такте из десяти — робот ползёт.

    В HIL такая настройка дала ноль восстановлений, но этап в сторону room_202 шёл дольше боевой: медиана 69.8 с
    против 63.1.
    """
    back_only = {**_configured(), "strafe_x": 0.0}
    choices = [choose(tick, back_only) for tick in TICKS]

    assert all(vx >= 0.0 for vx, _wz in choices)
    assert sum(1 for vx, _wz in choices if vx >= FORWARD_MPS) == 1


def test_params_file_lists_the_critic_and_matches_the_record_reduction():
    follow_path = _follow_path()
    config = _configured()

    assert (
        follow_path["critics"][-1] == "PreferForward"
    ), "критик стоит последним: отказы ObstacleFootprint и Oscillation идут раньше"
    assert "Oscillation" in follow_path["critics"] and "ObstacleFootprint" in follow_path["critics"]
    assert config["scale"] == pytest.approx(3.0)
    assert config["penalty"] == pytest.approx(1.0)
    assert config["strafe_x"] == pytest.approx(FORWARD_MPS)
    # Запись сокращена под эти два значения: при других штраф зависит не только от пары (vx, |wz| < 0.2).
    assert config["strafe_theta"] == pytest.approx(RECORD["strafe_theta_of_reduction"])
    assert config["theta_scale"] == pytest.approx(0.0)
    # Ход назад остаётся в наборе образцов: критик делает его дорогим, а не запрещает.
    assert follow_path["min_vel_x"] < 0.0
