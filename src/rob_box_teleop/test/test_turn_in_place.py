"""Разворот до свободного курса перед FollowPath (#4475). Поведение кода, не текст.

Факты HIL — docs/research/2026-11-05-nav2-hil-tuning.md §8 и §10, не новый замер:
робот лицом в перегородку, путь есть, прогресс 0; в тупике 1.1 м Spin на 180° падает
«Collision Ahead», потому что оборот вокруг задней оси не влезает. Зазор курса — 0.10 м
(`clearance_m` узла BT `WouldSpinOnStall`): не меньше порога защиты на любом развороте Nav2.
"""

import math

import pytest
import yaml

from rob_box_teleop import proximity as px
from rob_box_teleop.turn_in_place import (
    BACK_UP_BEARING_RAD,
    BACK_UP_MAX_M,
    REAR_AXLE_X_M,
    _swept_pose,
    body_gap,
    facing_wall,
    free_spin,
    path_behind,
    path_length,
    turn_before_follow,
    turn_to_path_behind,
)
from rob_box_teleop.turn_then_follow import FOLLOW, SPIN, next_bt_node

BODY = px.Body(-0.3036, 0.3064, -0.3025, 0.3025)
CLEARANCE_M = 0.10  # прежний spin_stop_m защиты, решение Шифу 05.11; с #6783 порог защиты — spin_stop(w)
# Ближе порога — «нос в стене». Дальше — курс уже свободный, Spin не нужен.
WALL_AHEAD_M = 0.05
OPEN_AHEAD_M = 0.40
# §10: боковые стены тупика 1.1 м на ±0.55. Угол корпуса ~0.43 м, оборот задевает стену.
DEAD_END_HALF_M = 0.55


def _ahead(gap_m, samples=4):
    """Перегородка в коридоре хода: уже корпуса, чтобы разворот уводил нос мимо неё.

    Стена на всю ширину корпуса пересекается углом на любом повороте — это не проём,
    а торец без щели. Проём 0.90 м оставляет щель сбоку; здесь щель — сама геометрия
    узкой перегородки перед носом.
    """
    span = 0.05
    return tuple((BODY.x_max + gap_m, -span + 2.0 * span * i / (samples - 1)) for i in range(samples))


def _sides(half_m=DEAD_END_HALF_M):
    xs = (-0.3, -0.1, 0.1, 0.3)
    return tuple((x, y) for x in xs for y in (half_m, -half_m))


def test_facing_partition_with_path_spins_before_follow():
    """Путь есть, прогресс 0, нос в перегородке, вбок свободно — сначала Spin на курс пути."""
    pose = (0.0, 0.0, 0.0)
    scan = _ahead(WALL_AHEAD_M)
    path = [(0.0, 0.0), (0.2, 0.6), (1.2, 0.6)]
    assert facing_wall(BODY, pose, scan, CLEARANCE_M)
    node, spin = next_bt_node(BODY, pose, scan, path, CLEARANCE_M, progress_m=0.0, wall_turn=True)
    assert node == SPIN
    assert spin == free_spin(BODY, pose, scan, path, CLEARANCE_M)
    assert spin is not None and 0.0 < abs(spin) < math.pi
    assert not facing_wall(BODY, _swept_pose(pose, spin, REAR_AXLE_X_M), scan, CLEARANCE_M)


def test_already_clear_heading_does_not_spin():
    """Нос не в стене (подъезд по оси, §8) — сразу FollowPath, даже если путь ещё впереди."""
    pose = (0.0, 0.0, 0.0)
    scan = _ahead(OPEN_AHEAD_M)
    path = [(0.5, 0.0), (1.5, 0.0)]
    assert not facing_wall(BODY, pose, scan, CLEARANCE_M)
    assert next_bt_node(BODY, pose, scan, path, CLEARANCE_M, progress_m=0.0) == (FOLLOW, None)


def test_moving_robot_is_not_preempted_by_spin():
    """Прогресс есть или корпус уже едет — разворот поверх FollowPath не вставляется."""
    pose = (0.0, 0.0, 0.0)
    scan = _ahead(WALL_AHEAD_M)
    path = [(0.2, 0.6), (1.2, 0.6)]
    assert next_bt_node(BODY, pose, scan, path, CLEARANCE_M, progress_m=0.08, wall_turn=True) == (FOLLOW, None)
    assert next_bt_node(BODY, pose, scan, path, CLEARANCE_M, progress_m=0.0, vx=0.05, wall_turn=True) == (FOLLOW, None)
    assert next_bt_node(BODY, pose, scan, path, CLEARANCE_M, progress_m=0.0, wz=0.2, wall_turn=True) == (FOLLOW, None)
    # Стоит и не продвинулся — та же поза даёт разворот: отказы выше вызваны движением, а не позой.
    assert next_bt_node(BODY, pose, scan, path, CLEARANCE_M, progress_m=0.0, wall_turn=True)[0] == SPIN


def test_no_path_does_not_insert_spin():
    """Пути нет — отказ планировщика, не повод крутиться у стены."""
    pose = (0.0, 0.0, 0.0)
    node, spin = next_bt_node(BODY, pose, _ahead(WALL_AHEAD_M), path=[], clearance_m=CLEARANCE_M, progress_m=0.0)
    assert (node, spin) == (FOLLOW, None)


def test_dead_end_turn_that_hits_wall_is_not_commanded():
    """§10: дуга до курса пути задевает боковую стену тупика — Spin не шлётся.

    Фиксированные 1.57 рад recovery как раз так и падали «Collision Ahead»: угол корпуса
    от базы ~0.43 м, стена на 0.55 м, оборот её пересекает. Код возвращает None, а не
    этот угол. Точек на стене много: редкая выборка оставляла щель, которой в тупике нет.
    """
    pose = (0.0, 0.0, 0.0)
    # Торец на всю ширину тупика и боковые стены: щели, в которую можно докрутить, нет.
    front = tuple((BODY.x_max + WALL_AHEAD_M, -DEAD_END_HALF_M + 1.1 * i / 40) for i in range(41))
    xs = [i * 0.05 for i in range(-20, 8)]
    sides = tuple((x, y) for x in xs for y in (DEAD_END_HALF_M, -DEAD_END_HALF_M))
    scan = front + sides
    path = [(0.15, 0.7)]  # щель планировщика сбоку, по корпусу её нет
    assert facing_wall(BODY, pose, scan, CLEARANCE_M)
    assert free_spin(BODY, pose, scan, path, CLEARANCE_M, pivot_x=REAR_AXLE_X_M) is None
    assert next_bt_node(BODY, pose, scan, path, CLEARANCE_M, progress_m=0.0) == (FOLLOW, None)


def test_short_turn_out_of_dead_end_when_arc_stays_clear():
    """Выезд: путь уходит в свободный бок, контур стену не пересекает — короткий Spin, не 180°."""
    pose = (0.0, 0.0, 0.0)
    scan = _ahead(WALL_AHEAD_M) + _sides(half_m=1.5)  # стены далеко, короткая дуга свободна
    path = [(0.0, 0.0), (0.15, 0.8), (1.0, 0.8)]
    node, spin = next_bt_node(BODY, pose, scan, path, CLEARANCE_M, progress_m=0.0, wall_turn=True)
    assert node == SPIN
    assert spin is not None and 0.0 < abs(spin) < math.pi / 2


def test_section8_opening_facing_partition_spins_toward_the_gap():
    """§8: робот в 0.76 м от проёма 0.90 лицом в перегородку, путь уходит в щель.

    Числа — из отчёта, не новый замер: проём 0.90 м (косяки на ±0.45), зазор носа
    до перегородки меньше spin_stop_m. Код заказывает короткий Spin в сторону пути
    и не заказывает фиксированные 1.57 рад.
    """
    pose = (0.0, 0.0, 0.0)
    # Перегородка ближе порога и только в коридоре хода: щель проёма — сбоку от носа.
    partition = tuple((BODY.x_max + 0.05, -0.08 + 0.16 * i / 5) for i in range(6))
    pose_path = [(0.2, 0.55), (1.1, 0.0)]
    assert facing_wall(BODY, pose, partition, CLEARANCE_M)
    spin = free_spin(BODY, pose, partition, pose_path, CLEARANCE_M, pivot_x=REAR_AXLE_X_M)
    assert spin is not None and 0.0 < spin < math.pi / 2
    assert abs(spin - 1.57) > 0.2
    node, commanded = next_bt_node(BODY, pose, partition, pose_path, CLEARANCE_M, progress_m=0.0, wall_turn=True)
    assert (node, commanded) == (SPIN, spin)


def test_one_ghost_return_does_not_count_as_a_wall():
    """Один луч-призрак в коридоре хода — не стена (тот же приём, что min_points защиты)."""
    pose = (0.0, 0.0, 0.0)
    ghost = ((BODY.x_max + WALL_AHEAD_M, 0.0),)
    assert not facing_wall(BODY, pose, ghost, CLEARANCE_M)
    assert free_spin(BODY, pose, ghost, [(0.2, 0.6)], CLEARANCE_M) is None


def test_base_frame_scan_uses_zero_yaw_not_map_heading():
    """Скан в base_footprint — поза (0,0,0). Map yaw π прячет стену за спину."""
    scan = _ahead(WALL_AHEAD_M)
    path = [(0.2, 0.6), (1.2, 0.6)]
    assert facing_wall(BODY, (0.0, 0.0, 0.0), scan, CLEARANCE_M)
    assert not facing_wall(BODY, (0.0, 0.0, math.pi), scan, CLEARANCE_M)
    assert free_spin(BODY, (0.0, 0.0, 0.0), scan, path, CLEARANCE_M) is not None
    assert free_spin(BODY, (0.0, 0.0, math.pi), scan, path, CLEARANCE_M) is None


def test_clearance_is_the_guard_spin_stop_not_a_new_threshold():
    """Зазор не меньше порога защиты на развороте с любым пределом Nav2 (#6783: порог растёт со скоростью).
    Боевой yaml не ослабляет габарит и не трогает PathAlign."""
    from pathlib import Path

    repo = Path(__file__).resolve().parents[3]
    doc = yaml.safe_load((repo / "docker/main/config/nav2/nav2_params.yaml").read_text(encoding="utf-8"))
    local = doc["local_costmap"]["local_costmap"]["ros__parameters"]
    assert local["footprint_padding"] == 0.03
    controller = doc["controller_server"]["ros__parameters"]
    follow = controller["FollowPath"]
    assert follow["PathAlign.forward_point_distance"] == 0.20
    planner = doc["planner_server"]["ros__parameters"]["GridBased"]
    assert planner["allow_unknown"] is True
    spin_limits = [controller[name]["max_vel_theta"] for name in ("FollowPath", "FollowPathBackUp")]
    spin_limits.append(doc["behavior_server"]["ros__parameters"]["max_rotational_vel"])
    guard = px.Thresholds()
    assert all(px.spin_stop(limit, guard) <= CLEARANCE_M for limit in spin_limits), spin_limits


# --- путь уходит назад (#4475, HIL 08.12: цель позади — DWB едет к ней задом) ---------------


def _straight_back(length_m, step_m=0.125):
    """Путь прямо назад от базы, как его даёт NavFn: точки через ``step_m``."""
    count = int(round(length_m / step_m))
    return [(-step_m * i, 0.0) for i in range(count + 1)]


def _wall_y(y, x_from, x_to, step_m=0.02):
    count = int(round((x_to - x_from) / step_m))
    return tuple((x_from + step_m * i, y) for i in range(count + 1))


def _wall_x(x, y_from, y_to, step_m=0.02):
    count = int(round((y_to - y_from) / step_m))
    return tuple((x, y_from + step_m * i) for i in range(count + 1))


def _door_turn_scan():
    """Старт сцены door_turn стенда в base_footprint: перегородка в 0.76 м позади, проём 0.90 м.

    Мир: робот (1.24, 0) лицом на запад, перегородка x = 2, проём |y| < 0.45, цель (3, 0).
    """
    return _wall_x(-0.76, 0.45, 2.0) + _wall_x(-0.76, -2.0, -0.45)


def _dead_end_scan():
    """Тупик 1.1 × 4.5 м стенда: торец в 0.25 м перед носом, боковые стены на ±0.55."""
    front = _wall_x(BODY.x_max + 0.25, -DEAD_END_HALF_M, DEAD_END_HALF_M)
    return front + _wall_y(DEAD_END_HALF_M, -3.0, 0.55) + _wall_y(-DEAD_END_HALF_M, -3.0, 0.55)


def _arc_min_gap(pose, scan, spin, steps=200, pivot_x=REAR_AXLE_X_M):
    return min(body_gap(BODY, _swept_pose(pose, spin * i / steps, pivot_x), scan) for i in range(1, steps + 1))


def test_path_behind_in_open_room_turns_to_face_it():
    """Путь уходит прямо назад, вокруг свободно — разворот лицом к пути, а не ход задом."""
    pose = (0.0, 0.0, 0.0)
    spin = turn_to_path_behind(BODY, pose, (), _straight_back(1.76), CLEARANCE_M)
    assert spin is not None
    assert math.isclose(abs(spin), math.pi, abs_tol=1e-9)


def test_door_turn_start_turns_before_the_doorway():
    """Старт door_turn: проём за спиной, дуга разворота проходит мимо косяков с запасом защиты."""
    pose = (0.0, 0.0, 0.0)
    scan = _door_turn_scan()
    path = _straight_back(1.76)
    assert not facing_wall(BODY, pose, scan, CLEARANCE_M)
    spin = turn_to_path_behind(BODY, pose, scan, path, CLEARANCE_M)
    assert spin is not None and math.isclose(abs(spin), math.pi, abs_tol=1e-9)
    assert _arc_min_gap(pose, scan, spin) >= CLEARANCE_M
    # После разворота первая точка пути за корпусом — прямо по курсу.
    turned = _swept_pose(pose, spin, REAR_AXLE_X_M)
    ahead = math.atan2(path[-1][1] - turned[1], path[-1][0] - turned[0]) - turned[2]
    assert abs(math.atan2(math.sin(ahead), math.cos(ahead))) < 0.05


def test_dead_end_path_behind_is_left_to_reverse():
    """Тупик 1.1 м: полный оборот вокруг задней оси не влезает (§10.3) — разворот не шлётся."""
    pose = (0.0, 0.0, 0.0)
    scan = _dead_end_scan()
    path = _straight_back(2.5)
    assert turn_to_path_behind(BODY, pose, scan, path, CLEARANCE_M) is None
    assert turn_before_follow(BODY, pose, scan, path, CLEARANCE_M, math.pi) is None
    assert next_bt_node(BODY, pose, scan, path, CLEARANCE_M, progress_m=0.0, goal_yaw=math.pi) == (FOLLOW, None)


def test_goal_facing_the_same_way_keeps_reverse():
    """«Сдай назад»: цель позади, но смотрит туда же, куда нос, — разворота нет, DWB пятится."""
    pose = (0.0, 0.0, 0.0)
    path = _straight_back(1.0)
    assert turn_before_follow(BODY, pose, (), path, CLEARANCE_M, 0.0) is None
    assert turn_before_follow(BODY, pose, (), path, CLEARANCE_M, math.radians(80)) is None
    turned = turn_before_follow(BODY, pose, (), path, CLEARANCE_M, math.pi)
    assert turned is not None and math.isclose(abs(turned), math.pi, abs_tol=1e-9)
    assert turn_before_follow(BODY, pose, (), path, CLEARANCE_M, math.radians(100)) == turned
    # Курс цели отсчитывается от курса корпуса, а не от нуля системы.
    ahead_of_reversed = [(0.125 * i, 0.0) for i in range(9)]
    assert turn_before_follow(BODY, (0.0, 0.0, math.pi), (), ahead_of_reversed, CLEARANCE_M, math.pi) is None


def test_long_path_behind_turns_even_when_goal_faces_the_same_way():
    """Из комнаты в комнату по ту же сторону коридора: курс цели тот же, но путь — дорога, а не «сдай назад»."""
    pose = (0.0, 0.0, 0.0)
    short, long_way = _straight_back(BACK_UP_MAX_M - 0.1), _straight_back(BACK_UP_MAX_M + 0.1)
    assert turn_before_follow(BODY, pose, (), short, CLEARANCE_M, 0.0) is None
    spin = turn_before_follow(BODY, pose, (), long_way, CLEARANCE_M, 0.0)
    assert spin is not None and math.isclose(abs(spin), math.pi, abs_tol=1e-9)
    # курс цели неизвестен — длинный путь назад всё равно дорога
    assert turn_before_follow(BODY, pose, (), long_way, CLEARANCE_M, None) == spin
    assert next_bt_node(BODY, pose, (), long_way, CLEARANCE_M, progress_m=0.0, goal_yaw=0.0)[0] == SPIN


def test_room_exit_to_a_room_on_the_same_side_turns_first():
    """HIL 08.12, этаж: лестница → кафедра. Нос в комнату, путь — 1.4 м назад в дверь и 7 м вдоль коридора,
    цель смотрит туда же, куда нос. Прямой путь назад короче порога, но дорога в целом — нет."""
    pose = (0.0, 0.0, 0.0)
    back = [(-0.05 * i, 0.0) for i in range(49)]  # 2.4 м назад: из комнаты на ось коридора
    along = [(-2.4, 0.05 * i) for i in range(1, 141)]  # 7 м вдоль коридора
    path = back + along
    assert path_length(back) < BACK_UP_MAX_M < path_length(path)
    spin = turn_before_follow(BODY, pose, (), path, CLEARANCE_M, 0.0)
    assert spin is not None and math.isclose(abs(spin), math.pi, abs_tol=1e-9)
    # путь вперёд той же длины разворота не просит
    ahead = [(-x, y) for x, y in path]
    assert turn_before_follow(BODY, pose, (), ahead, CLEARANCE_M, 0.0) is None


def test_long_path_behind_in_a_dead_end_is_still_left_to_reverse():
    """Длинный путь не отменяет проверку дуги: в тупике 1.1 м разворот не влезает — не шлётся."""
    pose = (0.0, 0.0, 0.0)
    assert turn_before_follow(BODY, pose, _dead_end_scan(), _straight_back(5.0), CLEARANCE_M, 0.0) is None


def test_unknown_goal_yaw_gives_no_turn():
    """Планировщик не дал курса цели — разворота нет: без него «сдай назад» не отличить."""
    pose = (0.0, 0.0, 0.0)
    path = _straight_back(1.76)
    assert turn_before_follow(BODY, pose, (), path, CLEARANCE_M, None) is None
    assert next_bt_node(BODY, pose, (), path, CLEARANCE_M, progress_m=0.0) == (FOLLOW, None)
    node, spin = next_bt_node(BODY, pose, (), path, CLEARANCE_M, progress_m=0.0, goal_yaw=math.pi)
    assert node == SPIN and math.isclose(abs(spin), math.pi, abs_tol=1e-9)


def test_wall_turn_branch_is_off_on_the_robot():
    """«Нос в стене»: угол `free_spin` считает, но узел дерева его не шлёт — ветка ждёт прогона в HIL."""
    pose = (0.0, 0.0, 0.0)
    scan = _ahead(WALL_AHEAD_M)
    path = [(0.0, 0.0), (0.2, 0.6), (1.2, 0.6)]
    assert free_spin(BODY, pose, scan, path, CLEARANCE_M) is not None
    assert turn_before_follow(BODY, pose, scan, path, CLEARANCE_M, 0.0) is None
    assert turn_before_follow(BODY, pose, scan, path, CLEARANCE_M, math.pi) is None
    assert next_bt_node(BODY, pose, scan, path, CLEARANCE_M, progress_m=0.0, goal_yaw=0.0) == (FOLLOW, None)


def test_blocked_short_side_turns_the_other_way():
    """Стена слева в 0.56 м: короткая дуга влево её задевает, длинная вправо держит запас защиты."""
    pose = (0.0, 0.0, 0.0)
    scan = _wall_y(0.56, -1.2, 1.0)
    path = [(0.0, 0.0), (-0.4, 0.07), (-1.5, 0.26)]  # азимут +170°: короткая сторона — влево
    short = math.atan2(0.26, -1.5)
    assert short > 0.0 and _arc_min_gap(pose, scan, short) < CLEARANCE_M
    spin = turn_to_path_behind(BODY, pose, scan, path, CLEARANCE_M)
    assert spin is not None and math.isclose(spin, short - 2.0 * math.pi, abs_tol=1e-9)
    for pivot in (REAR_AXLE_X_M, 0.0):
        assert _arc_min_gap(pose, scan, spin, pivot_x=pivot) >= CLEARANCE_M


def test_walls_on_both_sides_give_no_turn():
    """Коридор 1.0 м: обе дуги задевают стену — None, фиксированный угол не подставляется."""
    pose = (0.0, 0.0, 0.0)
    scan = _wall_y(0.50, -1.0, 1.0) + _wall_y(-0.50, -1.0, 1.0)
    assert turn_to_path_behind(BODY, pose, scan, _straight_back(1.76), CLEARANCE_M) is None


def test_path_to_the_side_or_under_the_body_is_not_a_path_behind():
    """Путь вбок (азимут до ±90°) ведёт контроллер; путь короче корпуса — цель под корпусом."""
    pose = (0.0, 0.0, 0.0)
    side = [(0.0, 0.0), (0.05, 0.4), (0.1, 1.2)]
    assert turn_to_path_behind(BODY, pose, (), side, CLEARANCE_M) is None
    assert turn_to_path_behind(BODY, pose, (), _straight_back(0.25), CLEARANCE_M) is None
    assert turn_to_path_behind(BODY, pose, (), _straight_back(0.5), CLEARANCE_M) is None
    assert turn_to_path_behind(BODY, pose, (), _straight_back(0.75), CLEARANCE_M) is not None
    assert turn_to_path_behind(BODY, pose, (), [], CLEARANCE_M) is None


def test_path_wiggle_near_the_start_does_not_skew_the_turn():
    """Путь у старта гуляет на клетку costmap вбок: азимут берётся с длины корпуса, не с её половины.

    HIL 08.12: путь (−0.15, −0.01), (−0.30, −0.05) давал разворот на 170° вместо 177° — нос у проёма
    смотрел мимо оси, защита стопила по косяку.
    """
    pose = (0.0, 0.0, 0.0)
    path = [(0.0, 0.0), (-0.15, -0.01), (-0.30, -0.05), (-0.45, -0.05), (-0.60, -0.05), (-0.75, -0.04), (-1.76, 0.0)]
    spin = turn_to_path_behind(BODY, pose, (), path, CLEARANCE_M)
    assert spin is not None
    assert math.pi - abs(spin) < math.radians(4.0)
    half_body = math.atan2(-0.05, -0.45)  # первая точка за полдлины корпуса — так было бы 6°
    assert math.pi - abs(half_body) > math.radians(6.0)


def test_turn_keeps_the_guard_clearance_on_the_whole_arc():
    """Препятствие в 0.60 м сбоку от задней оси: угол корпуса проходит в 0.06 м — меньше запаса защиты."""
    pose = (0.0, 0.0, 0.0)
    post = tuple((REAR_AXLE_X_M + 0.01 * i, 0.60) for i in range(-2, 3))
    mirrored = tuple((x, -y) for x, y in post)
    path = _straight_back(1.76)
    assert turn_to_path_behind(BODY, pose, post + mirrored, path, CLEARANCE_M) is None
    # Тот же столб только слева: вправо дуга свободна.
    spin = turn_to_path_behind(BODY, pose, post, [(0.0, 0.0), (-0.4, -0.01), (-1.76, -0.04)], CLEARANCE_M)
    assert spin is not None and spin < 0.0


def test_arc_is_checked_around_the_base_too():
    """Центр вращения живого робота не мерен (§10.4): дуга должна держать запас и вокруг базы.

    Вокруг задней оси передние углы выходят вперёд до 0.399 м от базы, вокруг базы — до 0.431 м.
    Столб в 0.51 м прямо по курсу: в первом случае до него 0.11 м, во втором 0.08 м — меньше
    запаса защиты 0.10 м. Разворот не шлётся, пока свободна только одна из двух дуг.
    """
    pose = (0.0, 0.0, 0.0)
    post = tuple((0.51, -0.02 + 0.01 * i) for i in range(5))
    path = _straight_back(1.76)
    for spin in (math.pi, -math.pi):
        assert _arc_min_gap(pose, post, spin, pivot_x=REAR_AXLE_X_M) >= CLEARANCE_M
        assert _arc_min_gap(pose, post, spin, pivot_x=0.0) < CLEARANCE_M
    assert turn_to_path_behind(BODY, pose, post, path, CLEARANCE_M) is None
    farther = tuple((0.56, y) for _x, y in post)
    spin = turn_to_path_behind(BODY, pose, farther, path, CLEARANCE_M)
    assert spin is not None and math.isclose(abs(spin), math.pi, abs_tol=1e-9)


def test_points_inside_the_body_do_not_block_the_turn():
    """Колёса, сам корпус и отражения внутри контура — не препятствие, как у защиты."""
    pose = (0.0, 0.0, 0.0)
    own = ((0.0, 0.0), (-0.17, 0.0), (0.25, -0.2), (-0.30, 0.30), (BODY.x_max, 0.0))
    spin = turn_to_path_behind(BODY, pose, own, _straight_back(1.76), CLEARANCE_M)
    assert spin is not None and math.isclose(abs(spin), math.pi, abs_tol=1e-9)


def test_one_ghost_return_does_not_block_the_turn():
    """Один луч-призрак на дуге разворот не запрещает; две точки — уже препятствие (min_points защиты)."""
    pose = (0.0, 0.0, 0.0)
    path = _straight_back(1.76)
    ghost = ((REAR_AXLE_X_M, 0.60), (REAR_AXLE_X_M, -0.60))  # по одному лучу с каждой стороны
    assert turn_to_path_behind(BODY, pose, ghost, path, CLEARANCE_M) is not None
    pair = ghost + ((REAR_AXLE_X_M + 0.01, 0.60), (REAR_AXLE_X_M + 0.01, -0.60))
    assert turn_to_path_behind(BODY, pose, pair, path, CLEARANCE_M) is None


# --- кто ведёт ход назад (#5444): путь позади без разворота — контроллеру без PreferForward ---------------


def _backs_up(pose, scan, path, goal_yaw):
    """Что узел дерева считает ходом назад: разворота нет, а путь позади (мост turn_in_place_py.hpp)."""
    return turn_before_follow(BODY, pose, scan, path, CLEARANCE_M, goal_yaw) is None and path_behind(BODY, pose, path)


def test_back_up_scene_of_the_turn_bench_is_a_path_behind_without_a_turn():
    """Сцена back_up стенда разворотов: цель в 0.8 м позади, курс тот же — разворота нет, ход назад.

    Стенд HIL 11.12.2026: с критиком PreferForward (вес 2) такой ход шёл 8.6–15.5 с и 7–17 смен знака скорости,
    без критика — 6.5–7.0 с и ни одной. Это тот случай, который дерево отдаёт второму контроллеру.
    """
    pose = (0.0, 0.0, 0.0)
    path = _straight_back(0.8)
    assert turn_before_follow(BODY, pose, (), path, CLEARANCE_M, 0.0) is None
    assert path_behind(BODY, pose, path)
    assert _backs_up(pose, (), path, 0.0)


def test_path_ahead_or_to_the_side_is_not_behind():
    """Путь вперёд и вбок ведёт прежний контроллер: штраф за ход назад там и нужен."""
    pose = (0.0, 0.0, 0.0)
    ahead = [(0.125 * i, 0.0) for i in range(9)]
    side = [(0.0, 0.0), (0.05, 0.4), (0.1, 1.2)]
    assert not path_behind(BODY, pose, ahead)
    assert not path_behind(BODY, pose, side)
    assert not _backs_up(pose, (), ahead, 0.0)
    # Тот же путь «вперёд» для корпуса, который смотрит в другую сторону, — позади.
    assert path_behind(BODY, (0.0, 0.0, math.pi), ahead)
    assert not path_behind(BODY, (0.0, 0.0, math.pi), _straight_back(0.8))


def _toward(bearing_deg, length_m, step_m=0.05):
    """Прямой путь длиной ``length_m`` под азимутом ``bearing_deg`` к курсу корпуса."""
    bearing = math.radians(bearing_deg)
    steps = [step_m * i for i in range(int(round(length_m / step_m)) + 1)]
    return [(s * math.cos(bearing), s * math.sin(bearing)) for s in steps]


@pytest.mark.parametrize("side", (1.0, -1.0))
@pytest.mark.parametrize("length_m", (0.45, 1.0, 2.2))
def test_path_aside_is_left_to_the_forward_controller(length_m, side):
    """Путь сбоку (90–120°) — не ход назад, путь со 135° — ход назад: длины и углы замера в симе.

    Чистый сим 22.12.2026 (docs/research/2026-12-22-path-aside-back-up.md): контроллер хода назад на путях сбоку
    топчется — 15–34 с на метр против 14–22 с у обычного, 2.2 м не проехал ни разу из шести.
    """
    pose = (0.0, 0.0, 0.0)
    for bearing_deg in (90.0, 105.0, 120.0):
        assert not path_behind(BODY, pose, _toward(side * bearing_deg, length_m)), bearing_deg
    for bearing_deg in (135.0, 150.0, 180.0):
        assert _backs_up(pose, (), _toward(side * bearing_deg, length_m), 0.0), bearing_deg


def test_lane_changes_of_the_depot_coverage_are_not_back_ups():
    """Переезды на соседнюю полосу в обходе Depot: (метры до цели, азимут, поворот к курсу цели), градусы.

    Чистый сим 22.12.2026, два обхода: 24 раза дерево отдало путь под 84–109° контроллеру хода назад, 17 из них
    сорвались «stuck against obstacle» через 2–16 с, три цели отменены. Путь под −155° он прошёл оба раза.
    """
    pose = (0.0, 0.0, 0.0)
    aside = [(0.47, -108.9, 169.7), (0.46, 96.6, -169.1), (0.45, -91.7, 169.3), (2.15, -96.4, -10.8)]
    for length_m, bearing_deg, turn_deg in aside:
        assert not _backs_up(pose, (), _toward(bearing_deg, length_m), math.radians(turn_deg)), bearing_deg
    assert _backs_up(pose, (), _toward(-155.4, 0.45), math.radians(-169.9))


def test_a_side_path_with_a_far_goal_still_gets_its_turn():
    """Граница хода назад предповорот не трогает: длинный путь под 105° по-прежнему начинается с разворота."""
    pose = (0.0, 0.0, 0.0)
    bearing = math.radians(105.0)
    assert math.pi / 2 < bearing < BACK_UP_BEARING_RAD
    spin = turn_before_follow(BODY, pose, (), _toward(105.0, BACK_UP_MAX_M + 0.2), CLEARANCE_M, 0.0)
    assert spin is not None and math.isclose(spin, bearing, abs_tol=1e-6)


def test_path_behind_that_gets_a_turn_is_not_a_back_up():
    """Цель позади смотрит назад или путь длиннее «сдай назад» — разворот; после него путь впереди, штраф остаётся."""
    pose = (0.0, 0.0, 0.0)
    facing_back = _straight_back(1.0)
    assert path_behind(BODY, pose, facing_back)
    assert turn_before_follow(BODY, pose, (), facing_back, CLEARANCE_M, math.pi) is not None
    assert not _backs_up(pose, (), facing_back, math.pi)
    long_way = _straight_back(BACK_UP_MAX_M + 0.1)
    assert not _backs_up(pose, (), long_way, 0.0)
    assert _backs_up(pose, (), _straight_back(BACK_UP_MAX_M - 0.1), 0.0)


def test_dead_end_where_the_turn_does_not_fit_backs_up():
    """Тупик 1.1 м: разворот не влезает, DWB пятится по пути позади — тоже без штрафа, каким бы длинным путь ни был."""
    pose = (0.0, 0.0, 0.0)
    scan = _dead_end_scan()
    assert _backs_up(pose, scan, _straight_back(2.5), math.pi)
    assert _backs_up(pose, scan, _straight_back(5.0), 0.0)


def test_path_shorter_than_the_body_is_judged_by_its_end():
    """Цель в полуметре позади: точки дальше длины корпуса (0.61 м) в пути нет — судим по его концу."""
    pose = (0.0, 0.0, 0.0)
    assert BODY.x_max - BODY.x_min > 0.5
    assert turn_to_path_behind(BODY, pose, (), _straight_back(0.5), CLEARANCE_M) is None
    assert path_behind(BODY, pose, _straight_back(0.5))
    assert path_behind(BODY, pose, _straight_back(0.25))
    assert not path_behind(BODY, pose, [(0.125 * i, 0.0) for i in range(5)])
    # Конец пути под самой базой (ближе шага пути) или пути нет — судить не по чему: не «позади».
    assert not path_behind(BODY, pose, [(0.0, 0.0), (-0.03, 0.0)])
    assert not path_behind(BODY, pose, [(0.0, 0.0)])
    assert not path_behind(BODY, pose, [])


def test_path_that_starts_back_and_bends_forward_is_judged_by_the_body_length():
    """Мера — как у разворота: первая точка дальше длины корпуса. Зубец пути у старта назад её не сбивает."""
    pose = (0.0, 0.0, 0.0)
    wiggle = [(0.0, 0.0), (-0.05, 0.0), (0.2, 0.05), (0.7, 0.1), (1.5, 0.1)]
    assert not path_behind(BODY, pose, wiggle)
    hook = [(-0.125 * i, 0.0) for i in range(7)] + [(-0.75, 0.125 * i) for i in range(1, 9)]
    assert path_behind(BODY, pose, hook)
