"""Отрезок пути, который контроллер отдаёт DWB на такт, не обрывается и не уходит за угол (#5276, #4377, #6302).

Nav2 1.5 (Lyrical): отрезок режет не DWB, а сам ``controller_server`` — плагин обработки пути
``nav2_controller::FeasiblePathHandler`` (nav2_controller/plugins/feasible_path_handler.cpp, тег 1.5.4,
``findPlanSegment`` и ``transformLocalPlan``):

- начало — БЛИЖАЙШАЯ к роботу точка среди первых ``max_robot_pose_search_dist`` метров хранимого пути
  (по умолчанию половина local costmap); всё до неё стирается каждый такт;
- конец — ``prune_distance`` метров ПО ПУТИ от начала (умолчание 2.0), но не дальше окна local costmap;
- пустой отрезок — ``InvalidPath``: FollowPath отказывает сразу, терпения ``failure_tolerance`` на это нет.

В Nav2 1.1 (Humble) то же делал DWB (``transformGlobalPlan``) ключами ``prune_distance`` / ``forward_prune_distance``.
Там начало искалось порогом по прямой, и при умолчаниях 2.0 / 2.0 зубец пути в 1–2 см обрывал отрезок до одной
точки в 2 м позади робота: DWB выбирал ход назад (HIL turn90 08.12.2026, серия turns_1208_wire — 7 из 15 прогонов
с командой «назад», 2 провала). Запись того такта — fixtures/dwb_plan_window_turn90.json: на правиле 1.5 отрезок
начинается у робота. У DWB 1.5 этих ключей нет вовсе, и в yaml они ничего не делают — их отсутствие держит тест ниже.

Конец отрезка — ещё и точка, до которой критики GoalDist и GoalAlign считают расстояние (#4468). Считают по клеткам
local costmap: |Δx| + |Δy| от клетки конца отрезка, стены не в счёт (dwb_critics/src/map_grid.cpp, 1.5.4:
``validCellToQueue`` всегда true, ``propagateManhattanDistances``). Сетка лежит в кадре odom, к стенам она повёрнута
как попало. Траектория DWB при 0.15 м/с и sim_time 1.5 с — три-четыре клетки. Конец отрезка в 2 м по прямой у двери
лежит уже за углом в коридоре, и ход в дверь такое расстояние не уменьшает: HIL 08.12.2026 (Nav2 1.1), этаж, выезд
из библиотеки — «стоять» 43.2, «вперёд» 43.4, «назад» 43.7; DWB стоит и пятится, три отказа цели из трёх.
Запись того такта — fixtures/dwb_goal_dist_room_exit.json.

Здесь не исходник Nav2, а копия его правил (как в test_oscillation_yaw_reverse.py): исходника в репо нет, пакетный
.so этим не проверяется. Обе записи сделаны на Nav2 1.1.20; на 1.5 в езде отрезок ещё не записывался.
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

#: Умолчание FeasiblePathHandler 1.5.4 (feasible_path_handler.cpp, initialize).
DEFAULT_PRUNE_DISTANCE = 2.0
#: Ключи, которые у DWB были в Nav2 1.1 и убраны в 1.5 (руководство Kilted → Lyrical, «DWB: Removed parameters»).
DWB_KEYS_GONE_IN_1_5 = (
    "prune_plan",
    "shorten_transformed_plan",
    "prune_distance",
    "forward_prune_distance",
    "transform_tolerance",
    "publish_global_plan",
    "publish_transformed_plan",
)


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


def window(path, robot, prune_distance, search_distance, costmap_half):
    """Копия выбора отрезка в FeasiblePathHandler 1.5.4: findPlanSegment и обрезка окном в transformLocalPlan.

    Возвращает (начало, конец) — полуинтервал индексов пути. Окно local costmap — квадрат вокруг робота со
    стороной 2 × costmap_half по осям кадра карты (rolling_window): первая точка вне него обрывает отрезок.
    """
    upper = _first_after_integrated_distance(path, search_distance)
    begin = min(range(upper), key=lambda index: _distance(path[index], robot))
    # «Do not prune the global plan below 2 points»: по последней точке не восстановить направление конца пути.
    if len(path) > 1 and begin == len(path) - 1:
        begin -= 1
    end = begin + _first_after_integrated_distance(path[begin:], prune_distance)
    inside = begin
    for index in range(begin, end):
        if abs(path[index][0] - robot[0]) > costmap_half or abs(path[index][1] - robot[1]) > costmap_half:
            break
        inside = index + 1
    return begin, inside


def _robot_settings():
    doc = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))
    server = doc["controller_server"]["ros__parameters"]
    handler = server["PathHandler"]
    local = doc["local_costmap"]["local_costmap"]["ros__parameters"]
    costmap_half = max(local["width"], local["height"]) / 2.0
    return {
        "prune_distance": handler.get("prune_distance", DEFAULT_PRUNE_DISTANCE),
        # Умолчание — getCostmapMaxExtent(): половина большей стороны local costmap.
        "search_distance": handler.get("max_robot_pose_search_dist", costmap_half),
        "costmap_half": costmap_half,
        "resolution": local["resolution"],
    }


def _window_for_robot(path, robot, settings):
    return window(path, robot, settings["prune_distance"], settings["search_distance"], settings["costmap_half"])


def _recorded():
    data = json.loads(FIXTURE.read_text(encoding="utf-8"))
    return [tuple(point) for point in data["points"]], tuple(data["robot"][:2])


def test_controller_server_cuts_the_path_and_dwb_carries_no_dead_keys():
    doc = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))
    server = doc["controller_server"]["ros__parameters"]
    assert server["path_handler_plugins"] == ["PathHandler"]
    assert server["PathHandler"]["plugin"] == "nav2_controller::FeasiblePathHandler"
    # Nav2 1.5 читает список; одиночное имя Humble сервер не объявляет, и оно молча теряется.
    assert server["progress_checker_plugins"] == ["progress_checker"]
    assert "progress_checker_plugin" not in server
    for controller in server["controller_plugins"]:
        stale = sorted(key for key in DWB_KEYS_GONE_IN_1_5 if key in server[controller])
        assert not stale, f"{controller}: ключи {stale} DWB 1.5 не читает — отрезок пути задаёт PathHandler"


def test_robot_settings_keep_the_end_of_the_window_inside_the_costmap():
    settings = _robot_settings()
    # Конец отрезка задаёт prune_distance, а не край окна: иначе он гуляет вместе с положением робота в клетке.
    assert 0.5 <= settings["prune_distance"] < settings["costmap_half"]
    # Начало ищется не дальше окна: точку вне local costmap контроллеру всё равно не отдать.
    assert settings["search_distance"] <= settings["costmap_half"]


def test_recorded_plan_starts_at_the_robot_not_two_metres_behind():
    # Запись такта, на котором правило 1.1 при порогах 2.0 / 2.0 оставляло одну точку в 2 м позади робота:
    # точка 0 в 1.9988 м от робота, точка 1 — в 2.0011 м, «хвост» лежит на ветке до поворота.
    path, robot = _recorded()
    assert _distance(path[0], robot) < 2.0 < _distance(path[1], robot)
    settings = _robot_settings()
    begin, end = _window_for_robot(path, robot, settings)
    segment = path[begin:end]
    assert _distance(segment[0], robot) < 0.05, "отрезок должен начинаться у робота, а не с хвоста позади"
    assert len(segment) >= 40
    ahead = _distance(segment[-1], robot)
    assert settings["prune_distance"] - 0.1 < ahead <= settings["prune_distance"]


def test_tail_longer_than_the_search_distance_costs_one_tick_behind_the_robot():
    """Хвост длиннее поиска: первый такт отдаёт отрезок позади робота, второй — уже от робота.

    Начало ищется только в первых ``search_distance`` метрах пути. Робот уехал от начала пути дальше — ближайшей
    считается точка на границе поиска, отрезок от неё вперёд может целиком лежать позади робота. Этим же тактом
    путь стирается до неё, и на следующем такте (50 мс) начало находится у робота. На записи turn90 до робота
    2.45 м пути при поиске 2.5 м — запас 5 см: с поиском короче робот получил бы такт с путём позади.
    """
    path, robot = _recorded()
    settings = _robot_settings()
    closest = min(range(len(path)), key=lambda index: _distance(path[index], robot))
    along = sum(_distance(path[index], path[index + 1]) for index in range(closest))
    assert along < settings["search_distance"], "на записи ближайшая точка должна попадать в поиск"

    straight = [(index * 0.05, 0.0) for index in range(26 * 20 + 1)]  # 26 м по прямой, шаг 5 см
    far_robot = (4.0, 0.1)  # дальше поиска (2.5 м), но ближе поиска плюс полуокно (5 м)
    begin, end = _window_for_robot(straight, far_robot, settings)
    assert end > begin
    assert straight[end - 1][0] < far_robot[0], "первый такт: отрезок кончается позади робота"
    pruned = straight[begin:]
    begin, end = _window_for_robot(pruned, far_robot, settings)
    assert _distance(pruned[begin], far_robot) < 0.15
    assert pruned[end - 1][0] > far_robot[0] + 1.0


def test_old_path_far_behind_gives_an_empty_window_at_once():
    """Старый путь годен, пока робот не дальше поиска плюс полуокно от его начала; дальше — отказ сразу.

    Nav2 1.1 «проматывал» старый путь по ``prune_distance`` за такт до исчерпания ``failure_tolerance``. В 1.5
    пустой отрезок — ``InvalidPath`` («Resulting plan has 0 poses in it»), FollowPath отказывает на первом же
    такте с INVALID_PATH. Выручает пересчёт пути в дереве (#5292, test_nav2_replan_if_invalid.py).
    """
    settings = _robot_settings()
    path = [(index * 0.05, 0.0) for index in range(26 * 20 + 1)]
    reach = settings["search_distance"] + settings["costmap_half"]
    begin, end = _window_for_robot(path, (reach - 0.2, 0.1), settings)
    assert end > begin
    begin, end = _window_for_robot(path, (reach + 0.2, 0.1), settings)
    assert begin == end
    begin, end = _window_for_robot(path, (25.0, 0.4), settings)  # HIL 08.12, цель stairs: робот на 25-м метре
    assert begin == end


def _corner_path(step=0.025, tooth=0.01):
    """Г-поворот как в сцене turn90: ветка A по +x до (3.6, 0), ветка B по +y до (3.6, 4.0), зубцы поперёк пути."""
    points = [(index * step, tooth if index % 2 else -tooth) for index in range(int(round(3.6 / step)) + 1)]
    points += [(3.6 + (tooth if index % 2 else -tooth), index * step) for index in range(1, int(round(4.0 / step)) + 1)]
    return points


def _shortest_reach_after_the_corner(settings):
    """Робот едет по пути, путь подрезается как в обработчике (erase до начала отрезка).

    Возвращает наименьшее на ветке B расстояние по прямой от робота до конца отрезка, м.
    """
    plan = _corner_path()
    shortest = None
    for tick in range(330):
        robot = (tick * 0.024, 0.0) if tick < 150 else (3.63, (tick - 150) * 0.015)
        begin, end = _window_for_robot(plan, robot, settings)
        assert end > begin, tick
        reach = _distance(plan[end - 1], robot)
        if tick >= 150 and (shortest is None or reach < shortest):
            shortest = reach
        plan = plan[begin:]
    return shortest


def test_sawtooth_path_after_a_corner_never_collapses():
    """Зубцы пути отрезок не обрывают, но укорачивают: длина считается по пути, вместе с зубцами.

    Правило 1.1 при равных порогах обрывало отрезок до одной точки на зубце в 1 см. Правило 1.5 берёт ближайшую
    точку и идёт от неё по пути: на зубчатом пути (шаг 2.5 см, зубец ±1 см) отрезок в 1.25 м пути кончается в
    0.97 м по прямой. Дальше трёх четвертей prune_distance конец отрезка обязан быть всегда.
    """
    settings = _robot_settings()
    # До конца пути на всех тактах прогона дальше prune_distance: короче отрезок делают только зубцы.
    assert _shortest_reach_after_the_corner(settings) >= 0.75 * settings["prune_distance"]


def _room_exit():
    data = json.loads(ROOM_EXIT.read_text(encoding="utf-8"))
    fields = data["sample_fields"]
    samples = [dict(zip(fields, row)) for row in data["samples"]]
    return data, samples


def goal_dist_cells(point, goal, origin, resolution):
    """GoalDist в клетках: |Δx| + |Δy| между клеткой точки и клеткой конца отрезка (map_grid.cpp)."""

    def cell(xy):
        return (math.floor((xy[0] - origin[0]) / resolution), math.floor((xy[1] - origin[1]) / resolution))

    (px, py), (gx, gy) = cell(point), cell(goal)
    return abs(px - gx) + abs(py - gy)


def _end_of_window(plan, robot, settings):
    """Конец отрезка по правилу 1.5: последняя точка в prune_distance метрах пути от ближайшей к роботу."""
    path = [tuple(point) for point in plan]
    begin, end = _window_for_robot(path, tuple(robot[:2]), settings)
    assert end > begin
    return path[end - 1]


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
    assert 1.95 < _distance(goal, data["robot"]) < 2.05  # запись Nav2 1.1 при forward_prune_distance 2.0 по прямой
    for sample in samples:
        model = goal_dist_cells((sample["end_x"], sample["end_y"]), goal, data["costmap_origin"], data["resolution"])
        assert abs(model - sample["GoalDist"]) <= 2, sample


def test_end_of_window_around_the_corner_does_not_reward_driving_into_the_door():
    # Запись: нос к двери, путь — в дверь и налево по коридору. Конец отрезка в 2 м по прямой — уже в коридоре за углом.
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
    goal = _end_of_window(data["plan"], data["robot"], settings)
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
    # Конец отрезка ближе к роботу, чем на записи 1.1 (2.0 м по прямой): он не уходит за угол коридора.
    assert _distance(goal, data["robot"]) < 1.5
