"""#5551: проверка образа nav2 против синтетического мира — сцены, тело и вердикт.

Прогон (scripts/nav2/controller_image_check/run.sh) поднимает настоящий controller_server из образа и в CI не
идёт: ему нужен образ arm64. Здесь то, что не требует ни образа, ни ROS:

  1. мир меряет то же, что контроллер: габарит, полоса у корпуса, текст срыва, кадры и темы из боевого yaml;
  2. тело слушается команд так, как цепочка за контроллером (мёртвая зона сглаживателя);
  3. сцены обещают то, что в них стоит: у запертых разворотов клетки стены лежат в полосе, у свободных — нет;
  4. вердикт на записях прогона 12.12.2026: образ до правки красный на запертых разворотах, с правкой — зелёный.
"""

from __future__ import annotations

import importlib.util
import json
import math
import re
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
CHECK = REPO / "scripts/nav2/controller_image_check"
NAV2_PARAMS = REPO / "docker/main/config/nav2/nav2_params.yaml"
PATCH = REPO / "docker/main/nav2/controller_stuck_against.patch"
START_SCRIPT = REPO / "docker/main/scripts/nav2/start_nav2_direct.sh"
COMPOSE = REPO / "docker/main/docker-compose.yaml"


def _load():
    spec = importlib.util.spec_from_file_location("controller_image_check_scenarios", CHECK / "scenarios.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


scenarios = _load()


def _params():
    return yaml.safe_load(NAV2_PARAMS.read_text(encoding="utf-8"))


def _patch_constant(name):
    match = re.search(rf"static constexpr (?:double|int) {name} = ([^;]+);", PATCH.read_text(encoding="utf-8"))
    assert match, f"{name} не найден в патче"
    return match.group(1).strip()


def test_body_deadband_and_goal_come_from_the_robot_parameters():
    config = _params()
    footprint = json.loads(config["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"])
    xs = [point[0] for point in footprint]
    ys = [point[1] for point in footprint]
    assert (scenarios.X_MAX, scenarios.X_MIN) == (max(xs), min(xs))
    assert (scenarios.Y_MAX, scenarios.Y_MIN) == (max(ys), min(ys))
    assert config["local_costmap"]["local_costmap"]["ros__parameters"]["resolution"] == scenarios.CELL_M

    deadband = config["velocity_smoother"]["ros__parameters"]["deadband_velocity"]
    assert [scenarios.DEADBAND_V, scenarios.DEADBAND_W] == [deadband[0], deadband[2]]

    # Цель разворота лежит в окне допуска по месту и вне допуска по курсу: DWB там не едет, а крутится.
    controller = config["controller_server"]["ros__parameters"]
    goal_x, goal_y, goal_yaw = scenarios.TURN_GOAL
    assert math.hypot(goal_x, goal_y) < controller["FollowPath"]["xy_goal_tolerance"]
    assert math.hypot(goal_x, goal_y) < controller["general_goal_checker"]["xy_goal_tolerance"]
    assert abs(goal_yaw) > controller["general_goal_checker"]["yaw_goal_tolerance"]


def test_band_text_and_windows_come_from_the_patch():
    assert float(_patch_constant("kBlockGapM")) == scenarios.NEAR_GAP_M
    assert f'"{scenarios.TURN_IN_PLACE_TEXT}"' in PATCH.read_text(encoding="utf-8")

    spin_window = float(_patch_constant("kSpinWindowS"))
    assert scenarios.STALL["min_s"] < spin_window < scenarios.STALL["max_s"]
    allowance = _params()["controller_server"]["ros__parameters"]["progress_checker"]["movement_time_allowance"]
    assert scenarios.ALLOWANCE["min_s"] < allowance < scenarios.ALLOWANCE["max_s"]
    # Между окнами нет пересечения: по времени срыва видно, какая проверка сработала.
    assert scenarios.STALL["max_s"] < scenarios.ALLOWANCE["min_s"]

    # «Ползущий» корпус по построению не в покое: за окно проверки он поворачивается больше её порога.
    assert _patch_constant("kRestYawRad") == "kProgressYawRad / 2"
    rest_yaw = float(_patch_constant("kProgressYawRad")) / 2
    assert 2 * scenarios.CREEP_AMPLITUDE > rest_yaw
    assert scenarios.CREEP_RATE * spin_window > rest_yaw


def test_world_speaks_the_frames_and_topics_of_the_robot():
    config = _params()
    costmap = config["local_costmap"]["local_costmap"]["ros__parameters"]
    world = (CHECK / "world.py").read_text(encoding="utf-8")
    assert f'frame_id = "{config["controller_server"]["ros__parameters"]["stuck_progress_frame"]}"' in world
    assert f'transform.header.frame_id = "{costmap["global_frame"]}"' in world
    assert f'child_frame_id = "{costmap["robot_base_frame"]}"' in world
    assert f'LaserScan, "{costmap["voxel_layer"]["scan"]["topic"]}"' in world
    assert 'goal.controller_id = "FollowPath"' in world
    assert "FollowPath" in config["controller_server"]["ros__parameters"]["controller_plugins"]


def test_controller_is_started_as_on_the_robot():
    inside = (CHECK / "inside.sh").read_text(encoding="utf-8")
    start = START_SCRIPT.read_text(encoding="utf-8")
    block = start[start.index("ros2 run nav2_controller controller_server") :]
    block = block[: block.index("ros2 run nav2_planner")]
    # Сглаживатель в цепочке — умолчание compose (#5455): контроллер пишет в cmd_vel_nav.
    assert "NAV2_SMOOTH_CMD_VEL=${NAV2_SMOOTH_CMD_VEL:-true}" in COMPOSE.read_text(encoding="utf-8")
    assert "CONTROLLER_REMAP=(-r cmd_vel:=cmd_vel_nav)" in start
    assert '"${CONTROLLER_REMAP[@]}"' in block
    assert "-r cmd_vel:=cmd_vel_nav" in inside
    for remap in ("-r /tf:=tf", "-r /tf_static:=tf_static"):
        assert remap in block
        assert remap in inside
    assert 'PARAMS="/config/nav2/nav2_params.yaml"' in start
    assert "--params-file /config/nav2/nav2_params.yaml" in inside

    run = (CHECK / "run.sh").read_text(encoding="utf-8")
    assert '-v "$repository/docker/main/config:/config:ro"' in run
    # Проверка не выходит в сеть: рядом может стоять живой робот.
    assert "--network none" in run


def test_walls_stand_where_the_scenes_say():
    ahead, left = 180, 270
    assert scenarios.RAY_ANGLES[ahead] == pytest.approx(0.0, abs=1e-12)
    assert scenarios.RAY_ANGLES[left] == pytest.approx(math.pi / 2)

    front = scenarios.cast_rays(scenarios.SCENARIOS["wall_stall"]["walls"], 0.0, 0.0, 0.0)
    assert front[ahead] == pytest.approx(scenarios.X_MAX + 0.10)
    assert front[left] == pytest.approx(2.2)

    side = scenarios.cast_rays(scenarios.SCENARIOS["side_wall_stall"]["walls"], 0.0, 0.0, 0.0)
    assert side[left] == pytest.approx(scenarios.Y_MAX + 0.10)
    assert side[ahead] == pytest.approx(3.2)

    far = scenarios.cast_rays(scenarios.SCENARIOS["wall_far"]["walls"], 0.0, 0.0, 0.0)
    assert far[ahead] == pytest.approx(scenarios.X_MAX + 0.22)
    assert scenarios.cast_rays(scenarios.SCENARIOS["no_wall"]["walls"], 0.0, 0.0, 0.0)[ahead] == pytest.approx(3.2)

    # Лучи идут за корпусом: шаг вперёд укорачивает луч, поворот влево уводит стену на правый борт.
    moved = scenarios.cast_rays(scenarios.SCENARIOS["wall_stall"]["walls"], 0.05, 0.0, 0.0)
    assert moved[ahead] == pytest.approx(scenarios.X_MAX + 0.05)
    turned = scenarios.cast_rays(scenarios.SCENARIOS["wall_stall"]["walls"], 0.0, 0.0, math.pi / 2)
    assert turned[90] == pytest.approx(scenarios.X_MAX + 0.10)
    assert turned[ahead] == pytest.approx(2.2)


def test_cells_next_to_the_body_are_counted_as_the_controller_counts_them():
    def count(points, yaw=0.0):
        return scenarios.near_body_count([p[0] for p in points], [p[1] for p in points], 0.0, 0.0, yaw)

    assert count([(0.425, 0.0)]) == 1  # клетка стены в ладони перед носом
    assert count([(0.525, 0.0)]) == 0  # следующая клетка уже за полосой 0.20 м
    assert count([(0.2, 0.1)]) == 0  # внутри корпуса
    assert count([(-0.425, 0.0)]) == 1  # сзади — та же полоса
    assert count([(0.425, 0.425)]) == 1  # за углом, 0.17 м до него
    assert count([(0.475, 0.475)]) == 0  # за углом, 0.24 м
    assert count([(0.425, 0.0), (0.525, 0.0), (0.2, 0.1), (-0.425, 0.0), (0.425, 0.425), (0.475, 0.475)]) == 3
    # Полоса повёрнута вместе с корпусом: клетка в 0.55 м по оси мира — у угла корпуса, вставшего наискось.
    assert count([(0.55, 0.0)]) == 0
    assert count([(0.55, 0.0)], yaw=math.pi / 4) == 1


def test_scenes_hold_what_they_promise():
    min_cells = int(_patch_constant("kSpinMinCells"))
    counts = {}
    for name, scene in scenarios.SCENARIOS.items():
        centres_x, centres_y = scenarios.scan_cells(scene["walls"], 0.0, 0.0, 0.0)
        counts[name] = scenarios.near_body_count(centres_x, centres_y, 0.0, 0.0, 0.0)
        assert set(scene["expect"]) == {"status", "min_s", "max_s", "failure"}
        assert scene["observe_s"] > scene["expect"]["max_s"]

    # Запертый разворот: клетки стены в полосе, и их не одна. 18 — столько же насчитал мир в costmap образа.
    for name in ("wall_stall", "side_wall_stall", "held_wall"):
        assert scenarios.SCENARIOS[name]["expect"]["failure"] == "turn_in_place"
        assert counts[name] == 18 >= min_cells
    # Стена есть, а срыва по развороту быть не должно: корпус не в покое или едет.
    for name in ("creep", "along_wall"):
        assert scenarios.SCENARIOS[name]["expect"]["failure"] != "turn_in_place"
        assert counts[name] == 18
    # Стены в полосе нет.
    for name in ("no_wall", "held_no_wall", "wall_far"):
        assert scenarios.SCENARIOS[name]["expect"]["failure"] != "turn_in_place"
        assert counts[name] == 0


def test_body_obeys_like_the_chain_behind_the_controller():
    body = scenarios.Body("deadband")
    body.step(0.1, (0.0, 0.0462), 0.0, True)  # под мёртвой зоной: шаг сетки DWB, который колёса не получают
    body.step(0.1, (0.015, 0.0), 0.0, True)
    assert (body.x, body.y, body.yaw) == (0.0, 0.0, 0.0)
    body.step(0.1, (0.0, -0.0769), 0.0, True)
    assert body.yaw == pytest.approx(-0.00769)
    body.step(0.1, (0.15, 0.0), 0.0, True)
    assert math.hypot(body.x, body.y) == pytest.approx(0.015)
    before = (body.x, body.y, body.yaw)
    body.step(0.1, (0.15, 0.6), scenarios.COMMAND_TIMEOUT_S + 0.1, True)  # команда протухла
    body.step(0.1, (0.15, 0.6), None, True)  # команды не было
    assert (body.x, body.y, body.yaw) == before

    held = scenarios.Body("held")
    held.step(1.0, (0.15, 0.6), 0.0, True)
    assert (held.x, held.y, held.yaw) == (0.0, 0.0, 0.0)


def test_creeping_body_is_never_at_rest_for_the_check():
    spin_window = float(_patch_constant("kSpinWindowS"))
    rest_yaw = float(_patch_constant("kProgressYawRad")) / 2
    body = scenarios.Body("creep")
    body.step(0.05, (0.0, 0.6), 0.0, False)  # до цели корпус стоит
    assert body.yaw == 0.0
    yaws = []
    for _ in range(int(40.0 / 0.05)):
        body.step(0.05, (0.0, 0.6), 0.0, True)  # команда контроллера на него не действует
        yaws.append(body.yaw)
    assert (body.x, body.y) == (0.0, 0.0)
    assert max(abs(yaw) for yaw in yaws) < scenarios.CREEP_AMPLITUDE + 0.01  # в стену углом он не входит
    window = int(spin_window / 0.05)
    spans = [max(yaws[start : start + window]) - min(yaws[start : start + window]) for start in range(len(yaws) - window)]
    assert min(spans) > rest_yaw


TURN_LINE = "[ERROR] [1797090529.708214159] [controller_server]: " + scenarios.TURN_IN_PLACE_TEXT
STOCK_LINE = "[ERROR] [1797090673.484047466] [controller_server]: Failed to make progress"
REACHED_LINE = "[INFO] [1797090629.674823266] [controller_server]: Reached the goal!"

# Прогон 12.12.2026 на katana под qemu (образ arm64): статус цели, секунды до него, строка журнала
# controller_server. До правки — nav2-humble-dev-4e57ca7, с правкой — nav2-humble-local-383a1b1.
WITH_FIX = {
    "wall_stall": ("ABORTED", 5.13, TURN_LINE),
    "side_wall_stall": ("ABORTED", 5.14, TURN_LINE),
    "held_wall": ("ABORTED", 5.16, TURN_LINE),
    "held_no_wall": ("ABORTED", 30.06, STOCK_LINE),
    "creep": ("ABORTED", 30.06, STOCK_LINE),
    "no_wall": ("SUCCEEDED", 2.57, REACHED_LINE),
    "wall_far": ("SUCCEEDED", 2.59, REACHED_LINE),
    "along_wall": ("SUCCEEDED", 7.08, REACHED_LINE),
}
BEFORE_FIX = {
    "wall_stall": ("ABORTED", 30.05, STOCK_LINE),
    "side_wall_stall": ("ABORTED", 30.09, STOCK_LINE),
    "held_wall": ("ABORTED", 30.10, STOCK_LINE),
    "held_no_wall": ("ABORTED", 30.06, STOCK_LINE),
    "creep": ("ABORTED", 30.03, STOCK_LINE),
    "no_wall": ("SUCCEEDED", 2.57, REACHED_LINE),
    "wall_far": ("SUCCEEDED", 2.60, REACHED_LINE),
    "along_wall": ("SUCCEEDED", 6.82, REACHED_LINE),
}
LOCKED_TURNS = ("wall_stall", "side_wall_stall", "held_wall")


def test_verdict_is_green_on_the_image_with_the_fix():
    assert set(WITH_FIX) == set(scenarios.SCENARIOS)
    for name, (status, seconds, line) in WITH_FIX.items():
        assert scenarios.verdict(name, status, seconds, line) == [], name


def test_verdict_is_red_on_the_image_before_the_fix_only_where_the_turn_is_locked():
    assert set(BEFORE_FIX) == set(scenarios.SCENARIOS)
    for name, record in BEFORE_FIX.items():
        reasons = scenarios.verdict(name, *record)
        if name not in LOCKED_TURNS:
            assert reasons == [], name
            continue
        assert len(reasons) == 2, reasons
        assert "expected 4.5..9 s" in reasons[0]
        assert reasons[1] == "the log has no turn-in-place failure"


def test_verdict_names_every_way_a_run_can_miss():
    # Срыв по развороту там, где корпус не в покое или стены нет, — ложное срабатывание.
    for name in ("creep", "held_no_wall"):
        reasons = scenarios.verdict(name, "ABORTED", 5.2, TURN_LINE)
        assert any("turn-in-place" in reason for reason in reasons), reasons
    reasons = scenarios.verdict("along_wall", "ABORTED", 5.2, TURN_LINE)
    assert reasons == ["status ABORTED, expected SUCCEEDED", "the log has a progress failure"]
    # Цель не кончилась за время наблюдения.
    reasons = scenarios.verdict("wall_stall", "STILL_RUNNING", None, "")
    assert "no result in the observation time" in reasons
    # Срыв без строки в журнале — не тот срыв, что ожидался.
    assert scenarios.verdict("wall_stall", "ABORTED", 5.2, "") == ["the log has no turn-in-place failure"]
    assert scenarios.verdict("held_no_wall", "ABORTED", 30.0, "") != []
    # Успех с опозданием — тоже промах.
    assert scenarios.verdict("no_wall", "SUCCEEDED", 12.0, REACHED_LINE) == ["result after 12.00 s, expected 0..10 s"]
