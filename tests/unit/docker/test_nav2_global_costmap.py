"""Глобальная карта стоимости читает карту rtabmap, и её окна хватает на этаж (#4468).

До 09.12.2026 в ``global_costmap`` были только скан (до 2.5 м) и окно 50 x 50 м. За стеной, которую лидар сейчас
не видит, для планировщика было пусто. HIL 08.12 на заранее снятой карте этажа 58 x 15 м: 0 целей из 4 — путь шёл
сквозь стены в соседнюю аудиторию, а цель в 26 м отвергалась как «off the global costmap».

Числа ниже берутся из двух мест, которые обязаны сходиться: боевой ``nav2_params.yaml`` и план этажа стенда
(``rob_box_sim.building_floor``) — на нём конфиг и мерили.
"""

from __future__ import annotations

import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
PARAMS = REPO / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"
TREES = PARAMS.parent / "behavior_trees"
sys.path.insert(0, str(REPO / "src" / "rob_box_sim"))

from rob_box_sim import building_floor as floor  # noqa: E402

#: Стоимость клетки вплотную к вписанному радиусу (nav2_costmap_2d: INSCRIBED_INFLATED_OBSTACLE - 1).
INSCRIBED_MINUS_ONE = 252


def _costmap(name):
    doc = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))
    return doc[name][name]["ros__parameters"]


def _inflation_cost(distance_m, costmap):
    """Стоимость на расстоянии от препятствия: InflationLayer::computeCost, cost_values.hpp."""
    layer = costmap["inflation_layer"]
    half_width = max(abs(y) for _, y in yaml.safe_load(costmap["footprint"]))
    inscribed = half_width + costmap["footprint_padding"]
    if distance_m <= inscribed:
        return 253
    if distance_m > layer["inflation_radius"]:
        return 0
    return int(INSCRIBED_MINUS_ONE * math.exp(-layer["cost_scaling_factor"] * (distance_m - inscribed)))


def test_planner_reads_the_saved_map_under_the_live_scan():
    gc = _costmap("global_costmap")
    # Карта — нижний слой: скан помечает поверх неё, инфляция — поверх обоих.
    assert gc["plugins"] == ["static_layer", "obstacle_layer", "inflation_layer"]
    static = gc["static_layer"]
    assert static["plugin"] == "nav2_costmap_2d::StaticLayer" and static["enabled"] is True
    assert static["map_topic"] == "/rtabmap/map"
    # rtabmap публикует карту с памятью (latched): Nav2, поднявшийся позже, получает её сразу.
    assert static["map_subscribe_transient_local"] is True
    assert gc["global_frame"] == "map"


def test_window_follows_the_robot_and_covers_the_floor():
    gc = _costmap("global_costmap")
    # Окно едет за роботом: при съёмке карта растёт по ходу, а с размером окна по карте цель за её краем
    # планировщик отверг бы (решение Шифу 03.11, src/rob_box_sim/config/nav2/global_static.yaml).
    assert gc["rolling_window"] is True
    points = [(point.x, point.y) for point in floor.named_points()]
    farthest = max(math.dist(a, b) for a in points for b in points)
    assert farthest > 25.0, "этаж стенда должен быть длиннее половины прежнего окна — иначе тест ничего не ловит"
    half_window = min(gc["width"], gc["height"]) / 2.0
    # Цель дальше половины окна — «off the global costmap» (HIL 08.12: 26 м при окне 50 м — отказ за 34 с).
    assert half_window > farthest, (half_window, farthest)


def test_global_inflation_slopes_to_the_corridor_axis_and_local_does_not_change():
    gc, lc = _costmap("global_costmap"), _costmap("local_costmap")
    corridor_half = floor.CORRIDOR_AXIS
    # На оси коридора стоимость выше нуля и ниже, чем у стены: путь NavFn тянет к оси, а не к краю плато.
    on_axis = _inflation_cost(corridor_half, gc)
    near_wall = _inflation_cost(0.6, gc)
    assert 0 < on_axis < near_wall < 253, (on_axis, near_wall)
    # В самом узком проёме этажа ось проходима: стоимость ниже вписанной.
    assert _inflation_cost(floor.MIN_DOOR / 2.0, gc) < 253
    # Локальная карта — про корпус в проёме, а не про путь: её радиус прежний и меньше глобального.
    assert lc["inflation_layer"]["inflation_radius"] == 0.57
    assert _inflation_cost(corridor_half, lc) == 0


def test_global_costmap_is_not_published_and_local_still_is():
    """Окно 120 x 120 м — мегабайты в секунду надёжным потоком; читать их в работе некому (#5298).

    HIL Depot 09.12: получатель не успел, planner_server встал в publish(), пульс bond не ушёл 4 с —
    lifecycle_manager сбросил Nav2 посреди цели. Локальная карта (5 x 5 м) нужна behavior_server.
    """
    gc, lc = _costmap("global_costmap"), _costmap("local_costmap")
    cells = (gc["width"] / gc["resolution"]) * (gc["height"] / gc["resolution"])
    assert cells > 5_000_000, "окно стало маленьким — пересмотреть, нужна ли тишина"
    assert gc["publish_frequency"] == 0.0
    assert lc["publish_frequency"] > 0.0
    # Сим карту публикует: снимок берёт nav_bench.
    for name in ("global_static.yaml", "global_none.yaml"):
        overlay = yaml.safe_load((REPO / "src" / "rob_box_sim" / "config" / "nav2" / name).read_text(encoding="utf-8"))
        assert overlay["global_costmap"]["global_costmap"]["ros__parameters"]["publish_frequency"] == 1.0


def test_navfn_runs_dijkstra_and_outwaits_a_cleared_costmap():
    """A* в NavFn отказывает там, где путь есть, а очищенную карту планировщик ждёт дольше её периода.

    HIL 23.12, карта этажа, 537 пар «старт — цель»: A* не собрал путь на 55 («Path extraction exhausted», код
    208), Дейкстра — ни разу, за то же время. Робот говорил «к ней не пробраться» посреди пустого коридора и
    бросал маршрут. После полной очистки карта готова через 0,6–1,6 с, а ждали её 1 с: 5 отказов из 16.
    """
    planner = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))["planner_server"]["ros__parameters"]
    grid = planner["GridBased"]
    assert grid["plugin"] == "nav2_navfn_planner::NavfnPlanner"
    # Строкой, хотя у плагина это умолчание: без неё следующий не узнает, почему не A*.
    assert grid["use_astar"] is False
    update_period_s = 1.0 / _costmap("global_costmap")["update_frequency"]
    assert planner["costmap_update_timeout"] >= 2.0 * update_period_s
    # Оверлей сима плагин только называет: алгоритм берётся из боевого файла.
    overlay = REPO / "src" / "rob_box_sim" / "config" / "nav2" / "planner_navfn.yaml"
    sim_grid = yaml.safe_load(overlay.read_text(encoding="utf-8"))["planner_server"]["ros__parameters"]["GridBased"]
    assert "use_astar" not in sim_grid


def test_planner_warns_about_a_late_plan_and_not_about_every_plan():
    """``expected_planner_frequency`` — порог предупреждения в журнале, и он обязан что-то отличать.

    С 20 Гц порогом были 50 мс, а план по этажу считается 100: за ночь езды 23.12 — 2156 предупреждений
    «Planner loop missed its desired rate», среди них 31 о плане дольше 200 мс.
    """
    planner = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))["planner_server"]["ros__parameters"]
    late_after_s = 1.0 / planner["expected_planner_frequency"]
    # HIL 23.12, карта этажа, 537 пар «старт — цель»: 90 % планов Дейкстры уложились в 0,14 с.
    assert late_after_s > 0.14
    # Опоздавший к следующему запросу дерева слышен заранее — уже с половины самого частого периода.
    asked_hz = [
        float(node.attrib["hz"]) for tree in TREES.glob("*.xml") for node in ET.parse(tree).iter("RateController")
    ]
    assert asked_hz, "в деревьях нет RateController — частоту запросов брать неоткуда"
    assert late_after_s <= 0.5 / max(asked_hz), asked_hz


def test_scan_ray_without_return_clears_old_marks_in_both_costmaps():
    """Луч дальше 10 м лидар отдаёт как ``inf``, и без ``inf_is_valid`` слой его выбрасывает (#7047).

    Сим, холл перед коридором 48 м, человек 1 м/с: метки ушедшего держались в карте до 8,8 с, путь огибал пустое
    место на 1,0–1,3 м. Нужны обе карты: путь прямой, а метка осталась в локальной — DWB встанет перед ней.
    """
    for name, layer in (("global_costmap", "obstacle_layer"), ("local_costmap", "voxel_layer")):
        config = _costmap(name)[layer]
        sources = {source: config[source] for source in config["observation_sources"].split()}
        lasers = {source: item for source, item in sources.items() if item["data_type"] == "LaserScan"}
        assert lasers, f"{name}: в карте нет лидара"
        for source, item in lasers.items():
            assert item["clearing"] is True, (name, source)
            assert item.get("inf_is_valid") is True, (name, source)
