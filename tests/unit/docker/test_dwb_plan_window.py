"""Отрезок пути DWB не обрывается на первой точке позади робота (#5276, #4377).

Механизм — nav2_dwb_controller/dwb_core/src/dwb_local_planner.cpp, тег 1.1.20, transformGlobalPlan
(строки 491–510). Критикам DWB отдаётся не весь путь, а отрезок:

- начало — первая точка пути ближе transform_start_threshold = min(половина local costmap, prune_distance);
- конец — первая точка ОТ НАЧАЛА дальше transform_end_threshold = min(половина local costmap, forward_prune_distance).

Обе величины по умолчанию 2.0 м. Начало тогда лежит ровно на пороге, и стоит следующей точке пути оказаться на
миллиметр дальше — конец находится сразу же. Критики получают отрезок из одной точки в 2 м позади робота, DWB
выбирает ход назад с разворотом, а критик Oscillation после смены знака v запрещает ход вперёд.

Так было в HIL turn90 08.12.2026 (серия turns_1208_wire): через 2 м после поворота «хвост» пути лежит на ветке до
поворота, почти поперёк направления на робота, и зубцы пути в 1–2 см дают точку дальше порога. 7 из 15 прогонов с
командой «назад» в пути, 2 провала. До #4682 (17.11) путь пересчитывался раз в секунду, и хвоста не было.

Здесь не исходник Nav2, а копия его правил (как в test_oscillation_yaw_reverse.py): исходника в репо нет, пакетный
.so патчем не проверяется. Тест фиксирует правило, которое обрывает отрезок, и запас между порогами в боевом конфиге.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
PARAMS = REPO / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"
FIXTURE = Path(__file__).parent / "fixtures" / "dwb_plan_window_turn90.json"

#: Умолчания dwb_core 1.1.20 (dwb_local_planner.cpp, configure).
DEFAULT_PRUNE_DISTANCE = 2.0
DEFAULT_FORWARD_PRUNE_DISTANCE = 2.0
#: Запас между порогами, м: с ним зубец пути не дотягивается от начала отрезка до его конца.
MIN_MARGIN = 0.5


def _distance(point, robot):
    return math.hypot(point[0] - robot[0], point[1] - robot[1])


def _first_after_integrated_distance(path, limit):
    """nav2_util::geometry_utils::first_after_integrated_distance."""
    total = 0.0
    for index in range(len(path) - 1):
        total += _distance(path[index], path[index + 1])
        if total > limit:
            return index + 1
    return len(path)


def window(path, robot, prune_distance, forward_prune_distance, costmap_half):
    """Копия выбора отрезка в transformGlobalPlan при prune_plan и shorten_transformed_plan (оба true)."""
    start_threshold = min(costmap_half, prune_distance)
    end_threshold = min(costmap_half, forward_prune_distance)
    prune_point = _first_after_integrated_distance(path, prune_distance)
    begin = next((i for i in range(prune_point) if _distance(path[i], robot) < start_threshold), prune_point)
    end = next((i for i in range(begin, len(path)) if _distance(path[i], robot) > end_threshold), len(path))
    return begin, end


def _robot_settings():
    doc = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))
    follow = doc["controller_server"]["ros__parameters"]["FollowPath"]
    local = doc["local_costmap"]["local_costmap"]["ros__parameters"]
    return {
        "prune_distance": follow.get("prune_distance", DEFAULT_PRUNE_DISTANCE),
        "forward_prune_distance": follow.get("forward_prune_distance", DEFAULT_FORWARD_PRUNE_DISTANCE),
        "costmap_half": max(local["width"], local["height"]) / 2.0,
        "prune_plan": follow.get("prune_plan", True),
        "shorten_transformed_plan": follow.get("shorten_transformed_plan", True),
    }


def _recorded():
    data = json.loads(FIXTURE.read_text(encoding="utf-8"))
    return [tuple(point) for point in data["points"]], tuple(data["robot"][:2])


def test_recorded_plan_collapses_to_one_point_with_default_thresholds():
    # Запись такта перед обрывом: точка 0 в 1.9988 м от робота, точка 1 — в 2.0011 м.
    path, robot = _recorded()
    assert _distance(path[0], robot) < 2.0 < _distance(path[1], robot)
    begin, end = window(path, robot, DEFAULT_PRUNE_DISTANCE, DEFAULT_FORWARD_PRUNE_DISTANCE, costmap_half=2.5)
    assert (begin, end) == (0, 1)
    # Единственная точка отрезка — позади робота, а не впереди по пути.
    assert _distance(path[begin], robot) > 1.9


def test_recorded_plan_survives_with_robot_settings():
    path, robot = _recorded()
    settings = _robot_settings()
    begin, end = window(
        path, robot, settings["prune_distance"], settings["forward_prune_distance"], settings["costmap_half"]
    )
    assert end - begin >= 100
    assert end == len(path), "отрезок должен дойти до конца записанного пути (1.97 м впереди робота)"


def test_robot_settings_keep_a_margin_between_start_and_end():
    settings = _robot_settings()
    # Копия правил ниже верна только для этих двух режимов; другой режим — другой разбор.
    assert settings["prune_plan"] is True and settings["shorten_transformed_plan"] is True
    start = min(settings["costmap_half"], settings["prune_distance"])
    end = min(settings["costmap_half"], settings["forward_prune_distance"])
    assert end - start >= MIN_MARGIN, (
        f"начало отрезка ({start} м) слишком близко к его концу ({end} м): "
        "зубец пути у начала снова оборвёт отрезок до одной точки"
    )


def _corner_path(step=0.025, tooth=0.01):
    """Г-поворот как в сцене turn90: ветка A по +x до (3.6, 0), ветка B по +y до (3.6, 4.0), зубцы поперёк пути."""
    points = [(index * step, tooth if index % 2 else -tooth) for index in range(int(round(3.6 / step)) + 1)]
    points += [(3.6 + (tooth if index % 2 else -tooth), index * step) for index in range(1, int(round(4.0 / step)) + 1)]
    return points


def _shortest_window_after_the_corner(prune_distance, forward_prune_distance, costmap_half=2.5):
    """Робот едет по пути, план подрезается как в DWB (erase до начала отрезка). Кратчайший отрезок на ветке B."""
    plan = _corner_path()
    shortest = None
    for tick in range(330):
        robot = (tick * 0.024, 0.0) if tick < 150 else (3.63, (tick - 150) * 0.015)
        begin, end = window(plan, robot, prune_distance, forward_prune_distance, costmap_half)
        if tick >= 150 and (shortest is None or end - begin < shortest):
            shortest = end - begin
        plan = plan[begin:]
    return shortest


def test_sawtooth_path_after_a_corner_collapses_only_with_equal_thresholds():
    assert _shortest_window_after_the_corner(DEFAULT_PRUNE_DISTANCE, DEFAULT_FORWARD_PRUNE_DISTANCE) == 1
    settings = _robot_settings()
    shortest = _shortest_window_after_the_corner(
        settings["prune_distance"], settings["forward_prune_distance"], settings["costmap_half"]
    )
    # Короче всего отрезок у самой цели: позади prune_distance, впереди — остаток пути.
    assert shortest >= 40
