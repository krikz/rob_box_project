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

Конец отрезка — ещё и точка, до которой критики GoalDist и GoalAlign считают расстояние (#4468). Считают по клеткам
local costmap: |Δx| + |Δy| от клетки конца отрезка, стены не в счёт (dwb_critics/src/map_grid.cpp, 1.1.20:
validCellToQueue всегда true, строки 53–56; propogateManhattanDistances, 108–115). Сетка лежит в кадре odom, к стенам
она повёрнута как попало. Траектория DWB при 0.15 м/с и sim_time 1.5 с — три-четыре клетки. Конец отрезка в 2 м у
двери лежит уже за углом в коридоре, и ход в дверь такое расстояние не уменьшает: HIL 08.12.2026, этаж, выезд из
библиотеки — «стоять» 43.2, «вперёд» 43.4, «назад» 43.7; DWB стоит и пятится, Oscillation запирает ход вперёд,
три отказа цели из трёх. Запись того такта — fixtures/dwb_goal_dist_room_exit.json.

Здесь не исходник Nav2, а копия его правил (как в test_oscillation_yaw_reverse.py): исходника в репо нет, пакетный
.so патчем не проверяется. Тест фиксирует правило, которое обрывает отрезок, запас между порогами в боевом конфиге
и то, что конец отрезка у двери награждает ход в дверь.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
PARAMS = REPO / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"
FIXTURE = Path(__file__).parent / "fixtures" / "dwb_plan_window_turn90.json"
ROOM_EXIT = Path(__file__).parent / "fixtures" / "dwb_goal_dist_room_exit.json"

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
    server = doc["controller_server"]["ros__parameters"]
    return {
        "prune_distance": follow.get("prune_distance", DEFAULT_PRUNE_DISTANCE),
        "forward_prune_distance": follow.get("forward_prune_distance", DEFAULT_FORWARD_PRUNE_DISTANCE),
        "costmap_half": max(local["width"], local["height"]) / 2.0,
        "prune_plan": follow.get("prune_plan", True),
        "shorten_transformed_plan": follow.get("shorten_transformed_plan", True),
        "tick_s": 1.0 / server["controller_frequency"],
        "failure_tolerance": server["failure_tolerance"],
        "resolution": local["resolution"],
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


def _catch_up(path, robot, settings, ticks=200):
    """Сколько тактов подряд отрезок пуст и каким он становится, когда хранимый план догоняет робота.

    Каждый такт DWB стирает точки до начала отрезка (dwb_local_planner.cpp:536–539) — и при пустом отрезке тоже:
    erase стоит раньше, чем throw «Resulting plan has 0 poses in it» (541–543). Пустой отрезок дольше
    failure_tolerance — FollowPath падает с «Controller patience exceeded».
    """
    plan = list(path)
    for empty_ticks in range(ticks):
        begin, end = window(
            plan, robot, settings["prune_distance"], settings["forward_prune_distance"], settings["costmap_half"]
        )
        if end > begin:
            return empty_ticks, plan[begin:end]
        plan = plan[begin:]
    raise AssertionError("хранимый план не догнал робота")


def test_recorded_plan_is_caught_up_within_failure_tolerance():
    # План записан при порогах 2.0 / 2.0: его начало в 2 м позади робота. С боевыми порогами такого хвоста в
    # езде нет (он стирается до prune_distance), но с ним FollowPath стартует всякий раз, когда путь на доске
    # посчитан раньше, чем робот уехал: отрезок должен найтись раньше, чем кончится терпение контроллера.
    path, robot = _recorded()
    settings = _robot_settings()
    empty_ticks, segment = _catch_up(path, robot, settings)
    assert empty_ticks * settings["tick_s"] < settings["failure_tolerance"]
    assert len(segment) >= 40
    # Отрезок идёт от хвоста позади до порога впереди, а не обрывается на первой точке.
    ahead = _distance(segment[-1], robot)
    assert ahead > settings["forward_prune_distance"] - 0.05 or segment[-1] == path[-1]


def test_old_path_is_caught_up_only_a_few_metres():
    """Сколько старого пути DWB «проматывает» сам: за failure_tolerance — около шести prune_distance.

    Дальше — «Controller patience exceeded», и выручает только пересчёт пути в дереве (#5292,
    test_nav2_replan_if_invalid.py). Порог начала отрезка поэтому нельзя уменьшать без того пересчёта.
    """
    settings = _robot_settings()
    path = [(index * 0.05, 0.0) for index in range(26 * 20 + 1)]  # 26 м по прямой, шаг 5 см
    patience_ticks = settings["failure_tolerance"] / settings["tick_s"]
    near, _ = _catch_up(path, (2.0, 0.1), settings)
    far, _ = _catch_up(path, (25.0, 0.4), settings)
    assert near < patience_ticks < far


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


def _room_exit():
    data = json.loads(ROOM_EXIT.read_text(encoding="utf-8"))
    fields = data["sample_fields"]
    samples = [dict(zip(fields, row)) for row in data["samples"]]
    return data, samples


def goal_dist_cells(point, goal, origin, resolution):
    """GoalDist в клетках: |Δx| + |Δy| между клеткой точки и клеткой конца отрезка (map_grid.cpp:108–115)."""

    def cell(xy):
        return (math.floor((xy[0] - origin[0]) / resolution), math.floor((xy[1] - origin[1]) / resolution))

    (px, py), (gx, gy) = cell(point), cell(goal)
    return abs(px - gx) + abs(py - gy)


def _end_of_window(plan, robot, forward_prune_distance, costmap_half):
    """Конец отрезка: последняя точка плана не дальше порога от робота (dwb_local_planner.cpp:506–510)."""
    threshold = min(costmap_half, forward_prune_distance)
    end = next((i for i, point in enumerate(plan) if _distance(point, robot) > threshold), len(plan))
    return plan[end - 1]


def _named_samples(samples):
    """Образцы без поворота: «стоять» (самая малая |v|), полный ход вперёд и полный назад."""
    straight = [sample for sample in samples if abs(sample["w"]) < 0.02]
    stand = min(straight, key=lambda sample: abs(sample["v"]))
    forward = max(straight, key=lambda sample: sample["v"])
    backward = min(straight, key=lambda sample: sample["v"])
    return stand, forward, backward


def test_goal_dist_is_manhattan_cells_to_the_end_of_the_window():
    # Копия правила против записи: 23 образца одного такта, между роботом и концом отрезка — стена с дверью.
    data, samples = _room_exit()
    goal = data["plan"][-1]
    assert 1.95 < _distance(goal, data["robot"]) < 2.05  # запись сделана при forward_prune_distance 2.0
    for sample in samples:
        model = goal_dist_cells((sample["end_x"], sample["end_y"]), goal, data["costmap_origin"], data["resolution"])
        assert abs(model - sample["GoalDist"]) <= 2, sample


def test_end_of_window_around_the_corner_does_not_reward_driving_into_the_door():
    # Запись: нос к двери, путь — в дверь и налево по коридору. Конец отрезка в 2 м — уже в коридоре за углом.
    data, samples = _room_exit()
    stand, forward, backward = _named_samples(samples)
    assert forward["v"] == 0.15 and backward["v"] == -0.1
    # Ход вперёд расстояние до конца отрезка не уменьшает, ход назад — не увеличивает.
    assert forward["GoalDist"] >= stand["GoalDist"] >= backward["GoalDist"]
    # И в сумме всех критиков «стоять» дешевле хода вперёд: DWB выбрал v = 0.005 м/с.
    assert data["best"][0] < 0.01
    assert stand["total"] < forward["total"]


def test_robot_settings_reward_driving_into_the_door():
    data, samples = _room_exit()
    settings = _robot_settings()
    assert data["resolution"] == settings["resolution"]
    goal = _end_of_window(data["plan"], data["robot"], settings["forward_prune_distance"], settings["costmap_half"])
    stand, forward, backward = _named_samples(samples)

    def dist(sample):
        return goal_dist_cells((sample["end_x"], sample["end_y"]), goal, data["costmap_origin"], data["resolution"])

    # Траектория вперёд — 0.16 м, три клетки по курсу. Награда не меньше трёх клеток: конец отрезка — в двери,
    # а не за углом. Назад — штраф.
    assert dist(stand) - dist(forward) >= 3, (dist(stand), dist(forward))
    assert dist(backward) > dist(stand)
    # В оценке DWB это весомее шума квантования остальных критиков (PathDist и PathAlign — по клетке).
    scales = data["scales"]
    reward = (dist(stand) - dist(forward)) * scales["GoalDist"]
    assert reward > scales["PathAlign"]
