"""Точка выравнивания PathAlign у контроллера хода назад стоит позади базы (#6302, опыт Э3, 20.12.2026).

Критик DWB ``PathAlign`` оценивает не базу, а точку на оси корпуса в ``forward_point_distance`` от неё —
nav2_dwb_controller/dwb_critics/src/alignment_util.cpp тега Nav2 1.5.4 (sha256
61f45c2f9e61c3a728b14cb5a414c0954ddd0b217cc347dfbbe2b9fa79707ecc), функция ``getForwardPose``::

    forward_pose.position.x = pose.position.x + distance * cos(theta);
    forward_pose.position.y = pose.position.y + distance * sin(theta);

и берёт её расстояние до пути в последней позе траектории: ``path_align.cpp`` (sha256
127abe21eae64b5a7bdccf60b4fa723e414a5dc05758808bf53db105748d1227), ``scorePose`` зовёт ``PathDistCritic::scorePose``
от этой точки; свёртка ``Last`` — ``map_grid.cpp`` (sha256
c3b2d715df9329d78a8cac757a82eacfe49ea270489780a96dbf184ff0961896). В Nav2 1.1.20 правило то же.

Что из этого следует. Чтобы прижать к пути точку ВПЕРЕДИ базы, корпус поворачивает нос к оси пути. На ходу вперёд
это и нужно: корпус едет носом к оси и отступ тает. На ходу назад корпус едет туда, куда смотрит хвост, — от оси:
отступ растёт, критик доворачивает нос ещё сильнее. Обратная связь положительная. Точка ПОЗАДИ базы меняет знак:
к оси идёт хвост, и ход назад отступ гасит.

Сим 20.12.2026 (песочница, истинная поза Gazebo; запись — fixtures/dwb_reverse_alignment_sim_20261220.json):

* ход назад по прямой в коридоре 1.10 м, точка впереди (+0.20, как было): в 14 ходках из 17 корпус уводило от оси
  на 0.13–0.18 м — до стены; на отметке 1 м курс и отступ разного знака (нос к оси) во всех ходках, где отступ уже
  заметен. Одна из семнадцати — Humble (Nav2 1.1.20): 0.17 м;
* точка позади (−0.20): семь ходок, на отметках 0.5 / 1.0 / 1.5 м отступ не больше 0.04 м.

Поэтому у ``FollowPathBackUp`` — контроллера, которому дерево отдаёт путь, уходящий назад (#5444), — точка стоит
позади базы; у боевого ``FollowPath`` — впереди, как была.

Здесь не исходник Nav2 и не DWB целиком: копия одного правила (где стоит точка) и кинематика дифференциального
шасси. Первый тест сверяет вывод о знаке с записью сима, остальные держат сам знак и настройку.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
FIXTURE = Path(__file__).resolve().parent / "fixtures" / "dwb_reverse_alignment_sim_20261220.json"
NAV2_PARAMS = ROOT / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"
ALIGN_POINT = "PathAlign.forward_point_distance"

RECORD = json.loads(FIXTURE.read_text(encoding="utf-8"))
#: Отступ, с которого знак курса уже не шум оценки: клетка карты затрат.
NOTICEABLE_LATERAL_M = 0.05
#: Увод «до стены»: в коридоре 1.10 м корпусу шириной 0.605 м с запасом 0.03 м остаётся по 0.22 м с каждой стороны,
#: карта затрат отвергает траектории раньше.
DRIFT_M = 0.13


def alignment_point_lateral(lateral_m: float, heading_rad: float, distance_m: float) -> float:
    """Боковая координата точки выравнивания для пути вдоль оси x — копия ``getForwardPose``."""
    return lateral_m + distance_m * math.sin(heading_rad)


def heading_that_puts_the_point_on_the_path(lateral_m: float, distance_m: float) -> float:
    """Курс из [−π/2, π/2], при котором точка выравнивания ложится на путь (или ближе всего к нему)."""
    return math.asin(max(-1.0, min(1.0, -lateral_m / distance_m)))


def lateral_rate(speed_mps: float, heading_rad: float) -> float:
    """Скорость роста бокового отступа: корпус едет вдоль своей оси, назад — при отрицательной скорости."""
    return speed_mps * math.sin(heading_rad)


def _controller() -> dict:
    return yaml.safe_load(NAV2_PARAMS.read_text(encoding="utf-8"))["controller_server"]["ros__parameters"]


def _runs(config: str) -> list:
    return [run for run in RECORD["runs"] if run["config"] == config]


# ── Запись сима ──────────────────────────────────────────────────────────────


def test_recorded_reverse_with_the_point_ahead_turns_the_nose_to_the_path_and_drifts_away():
    """Точка впереди: где отступ заметен, нос повёрнут к оси (курс и отступ разного знака) — и корпус уводит."""
    runs = _runs("ahead")
    assert len(runs) == 17
    noticeable = [
        (run["run"], lateral, heading)
        for run in runs
        for lateral, heading in [run["marks"].get("1.0", (0.0, 0.0))]
        if abs(lateral) >= NOTICEABLE_LATERAL_M
    ]
    assert len(noticeable) >= 10
    for name, lateral, heading in noticeable:
        assert lateral * heading < 0.0, f"{name}: отступ {lateral} м и курс {heading} рад одного знака"
        # Тот же знак даёт правило точки: курс, прижимающий её к пути, противоположен отступу.
        assert heading * heading_that_puts_the_point_on_the_path(lateral, 0.20) > 0.0, name
    drifted = [run["run"] for run in runs if run["max_abs_lateral_m"] >= DRIFT_M]
    assert len(drifted) == 14, drifted
    # Не свойство Nav2 1.5: ходка Humble в записи уведена так же.
    assert any(run["nav2"] == "1.1.20" and run["max_abs_lateral_m"] >= DRIFT_M for run in runs)


def test_recorded_reverse_with_the_point_behind_stays_on_the_path():
    runs = _runs("behind")
    assert len(runs) == 7
    for run in runs:
        for mark, (lateral, _heading) in run["marks"].items():
            assert abs(lateral) <= 0.04, f"{run['run']}: на отметке {mark} м отступ {lateral} м"
        assert run["max_abs_lateral_m"] < DRIFT_M / 1.5, run["run"]


def test_the_drift_grows_along_the_way_only_with_the_point_ahead():
    """Отступ растёт от отметки к отметке (0.5 → 1.0 м) там, где корпус увело; с точкой позади — не растёт."""
    grew = [
        run["run"]
        for run in _runs("ahead")
        if run["max_abs_lateral_m"] >= DRIFT_M
        and {"0.5", "1.0"} <= set(run["marks"])
        and abs(run["marks"]["1.0"][0]) > abs(run["marks"]["0.5"][0])
    ]
    assert len(grew) >= 12, grew
    for run in _runs("behind"):
        if {"0.5", "1.0"} <= set(run["marks"]):
            assert abs(run["marks"]["1.0"][0]) - abs(run["marks"]["0.5"][0]) <= 0.02, run["run"]


# ── Знак обратной связи ──────────────────────────────────────────────────────


@pytest.mark.parametrize("lateral_m", [-0.15, -0.05, 0.05, 0.15])
def test_point_ahead_pushes_a_reversing_body_away_from_the_path(lateral_m):
    heading = heading_that_puts_the_point_on_the_path(lateral_m, 0.20)
    assert alignment_point_lateral(lateral_m, heading, 0.20) == pytest.approx(0.0, abs=1e-9)
    # Ход назад: отступ растёт по модулю.
    assert lateral_rate(-0.1, heading) * lateral_m > 0.0
    # Ход вперёд с той же точкой: отступ тает — ради этого точка и стоит впереди у боевого контроллера.
    assert lateral_rate(0.15, heading) * lateral_m < 0.0


@pytest.mark.parametrize("lateral_m", [-0.15, -0.05, 0.05, 0.15])
def test_point_behind_pulls_a_reversing_body_back_to_the_path(lateral_m):
    heading = heading_that_puts_the_point_on_the_path(lateral_m, -0.20)
    assert alignment_point_lateral(lateral_m, heading, -0.20) == pytest.approx(0.0, abs=1e-9)
    assert lateral_rate(-0.1, heading) * lateral_m < 0.0
    # Цена знака: вперёд с точкой позади корпус уводило бы так же, как назад с точкой впереди.
    assert lateral_rate(0.15, heading) * lateral_m > 0.0


def _reverse_for(distance_m: float, seconds: float = 20.0, speed_mps: float = -0.1) -> float:
    """Отступ после ``seconds`` хода назад, если корпус держит курс, который кладёт точку на путь.

    Доворот ограничен ``max_vel_theta`` боевой настройки; старт — отступ в одну клетку карты затрат.
    """
    period_s = 0.05
    max_turn = float(_controller()["FollowPathBackUp"]["max_vel_theta"])
    lateral, heading = 0.05, 0.0
    for _ in range(int(seconds / period_s)):
        wanted = heading_that_puts_the_point_on_the_path(lateral, distance_m)
        step = max(-max_turn * period_s, min(max_turn * period_s, wanted - heading))
        heading += step
        lateral += lateral_rate(speed_mps, heading) * period_s
    return lateral


def test_twenty_seconds_of_reverse_diverge_with_the_point_ahead_and_converge_with_it_behind():
    """Два метра задом (20 с на 0.1 м/с): с точкой впереди отступ в клетку вырастает в разы, с точкой позади — тает."""
    assert abs(_reverse_for(0.20)) > 0.5
    assert abs(_reverse_for(-0.20)) < 0.005


# ── Настройка ────────────────────────────────────────────────────────────────


def test_forward_controller_keeps_the_point_ahead_and_the_back_up_controller_behind():
    controller = _controller()
    ahead = controller["FollowPath"][ALIGN_POINT]
    behind = controller["FollowPathBackUp"][ALIGN_POINT]
    assert ahead > 0.0 > behind
    assert behind == -ahead
    # Точка работает, только пока критик в списке и с весом: у обоих контроллеров он есть.
    for name in ("FollowPath", "FollowPathBackUp"):
        assert "PathAlign" in controller[name]["critics"]
        assert controller[name]["PathAlign.scale"] > 0.0


def test_the_sign_is_judged_by_the_recorded_values():
    """Запись снята ровно на этих двух значениях: правка расстояния требует новой записи, а не правки теста."""
    controller = _controller()
    assert controller["FollowPath"][ALIGN_POINT] == 0.20
    assert controller["FollowPathBackUp"][ALIGN_POINT] == -0.20
