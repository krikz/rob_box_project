"""Критерий отказа «упёрся в препятствие» (#5003).

Старое поведение SimpleProgressChecker (только радиус 0.08 м за 30 с) на этих
входах отказ не ставит: центр за окно сместился на 0.02 м, а вдоль стены —
на 0.9 м. Новый критерий обязан отказать только в первом случае.
"""

import math

import pytest

from rob_box_teleop.proximity import Body
from rob_box_teleop.stuck_against import (
    BLOCK_GAP_M,
    CMD_EPS,
    CMD_HOLD_S,
    INSCRIBED_COST,
    LETHAL_COST,
    PROGRESS_RADIUS_M,
    PROGRESS_YAW_RAD,
    STUCK_WINDOW_S,
    StuckAgainst,
    command_is_motion,
    course_blocked,
)

# Габарит РОББОКСа (замер 04.11, nav2_params.yaml local_costmap.footprint).
BODY = Body(-0.3036, 0.3064, -0.3025, 0.3025)
# Локальная карта: 6 м, клетка 0.05 м, робот в центре. Как local_costmap.
RES = 0.05
SIZE = 120
ORIGIN = -3.0

# Измерено Gate 2 21.11: вдоль стены Δy ≈ +0.85 / +0.95 м за окно чистки.
WALL_SLIDE_M = 0.90


def _grid(cells: dict[tuple[int, int], int] | None = None) -> list[int]:
    costs = [0] * (SIZE * SIZE)
    for (mx, my), cost in (cells or {}).items():
        costs[my * SIZE + mx] = cost
    return costs


def _cell(x: float, y: float) -> tuple[int, int]:
    return math.floor((x - ORIGIN) / RES), math.floor((y - ORIGIN) / RES)


def _tick(
    checker: StuckAgainst,
    seconds: float,
    pose: tuple[float, float, float],
    commanded: bool,
) -> bool:
    """Тики по 0.05 с (20 Гц контроллера) до ``seconds`` включительно."""
    refused = False
    steps = int(round(seconds / 0.05))
    for i in range(steps + 1):
        refused = checker.update(i * 0.05, pose, commanded)
    return refused


def test_old_radius_alone_does_not_refuse_a_two_centimetre_creep():
    """Без нового признака 0.02 м < 0.08 м за 2 с — это ещё не отказ радиуса.

    Отказ радиуса Humble копится 30 с. Здесь окно 2 с, так что один радиус
    отказ не ставит: нужен признак «упёрся».
    """
    assert PROGRESS_RADIUS_M == pytest.approx(0.08)
    assert math.hypot(0.02, 0.0) < PROGRESS_RADIUS_M
    assert STUCK_WINDOW_S < 30.0


def test_command_without_motion_against_wall_is_a_progress_failure():
    """Команда есть, смещения нет, впереди стена → отказ прогресса сразу."""
    checker = StuckAgainst()
    assert _tick(checker, STUCK_WINDOW_S, (0.0, 0.0, 0.0), commanded=True)

    nose = BODY.x_max + BLOCK_GAP_M / 2
    wall = _cell(nose, 0.0)
    assert course_blocked(BODY, ORIGIN, ORIGIN, RES, SIZE, SIZE, _grid({wall: LETHAL_COST}), vx=0.1)
    assert checker.note_blocked(True)


def test_slide_along_wall_is_progress_not_a_failure():
    """Команда есть, Δy = 0.90 м за окно, стена сбоку → прогресс, не отказ.

    0.90 м — измеренный порядок Gate 2 21.11 (Δy ≈ +0.85 / +0.95 м).
    """
    checker = StuckAgainst()
    steps = int(round(STUCK_WINDOW_S / 0.05))
    refused = False
    for i in range(steps + 1):
        y = WALL_SLIDE_M * i / steps
        refused = checker.update(i * 0.05, (0.0, y, 0.0), commanded=True)
    assert not refused
    assert WALL_SLIDE_M > PROGRESS_RADIUS_M

    side = _cell(0.0, -(BODY.y_min - BLOCK_GAP_M / 2))
    # Стена слева по борту, не по курсу: курс вперёд пуст.
    assert not course_blocked(BODY, ORIGIN, ORIGIN, RES, SIZE, SIZE, _grid({side: LETHAL_COST}), vx=0.1)


def test_irregular_ticks_refuse_as_soon_as_the_full_window_is_observed():
    checker = StuckAgainst()
    elapsed_ms = 0
    for tick in range(80):
        refused = checker.update((145013 + elapsed_ms) / 1000, (0.0, 0.0, 0.0), commanded=True)
        assert refused == (elapsed_ms >= 2000), elapsed_ms
        elapsed_ms += (47, 61)[tick % 2]


def test_gap_in_observations_starts_a_new_window():
    checker = StuckAgainst()
    pose = (0.0, 0.0, 0.0)
    _tick(checker, 1.0, pose, commanded=True)
    for tick in range(41):
        assert checker.update(2.0 + tick / 20, pose, commanded=True) == (tick == 40)


def test_paused_clock_does_not_accumulate_samples():
    state = StuckAgainst()
    pose = (0.0, 0.0, 0.0)
    state.update(10.0, pose, commanded=False)
    for _ in range(100):
        state.update(10.0, pose, commanded=True)
    assert len(state._samples) == 1


def test_paused_clock_ignores_new_course_and_resumes_on_the_next_tick():
    from rob_box_teleop.stuck_against import controller_stuck

    state = StuckAgainst()
    wall = _cell(BODY.x_max + BLOCK_GAP_M / 2, 0.0)
    grid = _grid({wall: LETHAL_COST})

    def tick(now, vx):
        return controller_stuck(now, 0.0, 0.0, vx, 0.3, ORIGIN, ORIGIN, RES, SIZE, SIZE, grid, state=state)

    for i in range(41):
        assert not tick(i / 20, 0.0)
    assert not tick(2.0, 0.1)
    assert not tick(2.05, 0.0)  # The ignored command did not leave a course.
    assert tick(2.10, 0.1)


def test_held_command_just_before_cutoff_is_only_a_pose_anchor():
    checker = StuckAgainst()
    pose = (0.0, 0.0, 0.0)
    for tick in range(49):
        checker.update(tick / 20, pose, commanded=tick <= 8)
    assert checker.note_blocked(True)  # Last held command at 0.4, cutoff still 0.4.
    assert not checker.update(2.41, pose, commanded=False)


def test_no_command_against_wall_is_not_a_failure():
    """Стена впереди, но команды не было — это стоянка, не упор."""
    checker = StuckAgainst()
    assert not _tick(checker, STUCK_WINDOW_S, (0.0, 0.0, 0.0), commanded=False)
    assert not checker.note_blocked(True)


def test_command_without_obstacle_is_not_a_failure():
    """Команда есть, смещения нет, но по курсу пусто — отказ не ставим.

    Иначе нулевой ход на ровном месте (колёса ещё не стронулись) дал бы
    ложный BackUp.
    """
    checker = StuckAgainst()
    assert _tick(checker, STUCK_WINDOW_S, (0.0, 0.0, 0.0), commanded=True)
    assert not course_blocked(BODY, ORIGIN, ORIGIN, RES, SIZE, SIZE, _grid(), vx=0.1)
    assert not checker.note_blocked(False)


def test_creep_above_radius_is_progress_even_against_a_wall():
    """Сдвиг больше радиуса за окно — прогресс, стена впереди не отказывает."""
    checker = StuckAgainst()
    steps = int(round(STUCK_WINDOW_S / 0.05))
    refused = False
    for i in range(steps + 1):
        x = (PROGRESS_RADIUS_M + 0.01) * i / steps
        refused = checker.update(i * 0.05, (x, 0.0, 0.0), commanded=True)
    assert not refused


def test_short_command_blip_does_not_count_as_command():
    """Команда короче cmd_hold — не «команда была»: одиночный тик не упор."""
    checker = StuckAgainst()
    refused = False
    steps = int(round(STUCK_WINDOW_S / 0.05))
    blip = int(round((CMD_HOLD_S / 2) / 0.05))
    for i in range(steps + 1):
        refused = checker.update(i * 0.05, (0.0, 0.0, 0.0), commanded=i < blip)
    assert not refused


def test_window_shorter_than_allowance_does_not_refuse():
    checker = StuckAgainst()
    assert not _tick(checker, STUCK_WINDOW_S / 2, (0.0, 0.0, 0.0), commanded=True)


def test_course_blocked_sees_wall_ahead_and_behind():
    ahead = _cell(BODY.x_max + 0.04, 0.0)
    assert course_blocked(BODY, ORIGIN, ORIGIN, RES, SIZE, SIZE, _grid({ahead: INSCRIBED_COST}), vx=0.1)
    behind = _cell(BODY.x_min - 0.04, 0.0)
    assert course_blocked(BODY, ORIGIN, ORIGIN, RES, SIZE, SIZE, _grid({behind: LETHAL_COST}), vx=-0.1)
    # Вперёд стена сзади не мешает, и наоборот.
    assert not course_blocked(BODY, ORIGIN, ORIGIN, RES, SIZE, SIZE, _grid({behind: LETHAL_COST}), vx=0.1)


def test_inflation_beyond_gap_is_not_a_block():
    """Клетка дальше порога касания — не упор, даже если lethal."""
    far = _cell(BODY.x_max + BLOCK_GAP_M + RES, 0.0)
    assert not course_blocked(BODY, ORIGIN, ORIGIN, RES, SIZE, SIZE, _grid({far: LETHAL_COST}), vx=0.1)


def test_free_cell_and_zero_command_are_not_a_block():
    cell = _cell(BODY.x_max + 0.04, 0.0)
    assert not course_blocked(BODY, ORIGIN, ORIGIN, RES, SIZE, SIZE, _grid({cell: 200}), vx=0.1)
    assert not course_blocked(BODY, ORIGIN, ORIGIN, RES, SIZE, SIZE, _grid({cell: LETHAL_COST}), vx=0.0)


def test_command_is_motion_uses_guard_epsilon():
    assert CMD_EPS == pytest.approx(0.03)
    assert not command_is_motion(0.0, 0.0)
    assert not command_is_motion(CMD_EPS, 0.0)
    assert command_is_motion(CMD_EPS + 0.001, 0.0)
    assert command_is_motion(0.0, CMD_EPS + 0.001)


def test_reset_drops_the_window():
    checker = StuckAgainst()
    _tick(checker, STUCK_WINDOW_S, (0.0, 0.0, 0.0), commanded=True)
    assert checker.refused()
    checker.reset()
    assert not checker.refused()


def test_dwb_stops_commanding_at_a_head_on_wall_and_still_refuses():
    """Лобовой упор: DWB перестал командовать, смещения нет, стена по курсу.

    По коду Humble (nav2_dwb_controller dwb_local_planner.cpp, coreScoringAlgorithm):
    если все траектории illegal, DWB бросает NoLegalTrajectoriesException и
    twist не публикует. controller_server в catch пишет нулевой twist, пока
    не вышел failure_tolerance (0.3 с), и только потом абортит сам. Если
    требовать команду на этом тике, отказ не засчитается в целевом случае.
    Здесь команда > 0.03 была, затем ноль, центр стоит, впереди lethal.
    """
    from rob_box_teleop.stuck_against import controller_stuck, reset_controller_state

    reset_controller_state()
    wall = _cell(BODY.x_max + BLOCK_GAP_M / 2, 0.0)
    grid = _grid({wall: LETHAL_COST})
    steps = int(round(STUCK_WINDOW_S / 0.05))
    # Команда держится дольше cmd_hold, потом DWB замолкает: дальше ноль.
    commanded_until = int(round(CMD_HOLD_S / 0.05)) + 2
    refused = []
    for i in range(steps + 1):
        vx = 0.1 if i <= commanded_until else 0.0
        refused.append(controller_stuck(i * 0.05, 0.0, 0.0, vx, 0.0, ORIGIN, ORIGIN, RES, SIZE, SIZE, grid))
    assert refused[-1] is True
    assert not any(refused[: commanded_until + 1])


def test_zero_command_with_no_recent_motion_is_not_a_failure():
    """Ноль всё окно и стена впереди — стоянка, не упор."""
    from rob_box_teleop.stuck_against import controller_stuck, reset_controller_state

    reset_controller_state()
    wall = _cell(BODY.x_max + BLOCK_GAP_M / 2, 0.0)
    grid = _grid({wall: LETHAL_COST})
    steps = int(round(STUCK_WINDOW_S / 0.05))
    refused = [
        controller_stuck(i * 0.05, 0.0, 0.0, 0.0, 0.0, ORIGIN, ORIGIN, RES, SIZE, SIZE, grid) for i in range(steps + 1)
    ]
    assert not any(refused)


def test_turning_in_place_drops_the_old_linear_course():
    from rob_box_teleop.stuck_against import controller_stuck

    state = StuckAgainst()
    wall = _cell(BODY.x_max + BLOCK_GAP_M / 2, 0.0)
    grid = _grid({wall: LETHAL_COST})
    for tick in range(81):
        # Only the first tick commanded translation. The angular command persists.
        vx = 0.1 if tick == 0 else 0.0
        refused = controller_stuck(tick / 20, 0.0, 0.0, vx, 0.3, ORIGIN, ORIGIN, RES, SIZE, SIZE, grid, state=state)
        assert refused == (tick == 40), tick  # Course is exactly at the cutoff on tick 40.


def test_controller_tick_refuses_when_stuck_and_not_when_sliding():
    """Связка, которую зовёт controller_server: окно копится между тиками.

    Упор: команда 0.1 м/с, поза стоит, впереди lethal → отказ ровно на границе
    окна. Вдоль стены: та же команда и та же стена сбоку, центр ушёл на 0.90 м
    → отказа нет.
    """
    from rob_box_teleop.stuck_against import controller_stuck, reset_controller_state

    reset_controller_state()
    wall = _cell(BODY.x_max + BLOCK_GAP_M / 2, 0.0)
    grid = _grid({wall: LETHAL_COST})
    steps = int(round(STUCK_WINDOW_S / 0.05))
    refused = [
        controller_stuck(i * 0.05, 0.0, 0.0, 0.1, 0.0, ORIGIN, ORIGIN, RES, SIZE, SIZE, grid) for i in range(steps + 1)
    ]
    assert refused[-1] is True
    assert not any(refused[:-1])

    reset_controller_state()
    side = _cell(0.0, BODY.y_min - BLOCK_GAP_M / 2)
    slide = _grid({side: LETHAL_COST})
    refused = [
        controller_stuck(
            i * 0.05,
            0.0,
            WALL_SLIDE_M * i / steps,
            0.1,
            0.0,
            ORIGIN,
            ORIGIN,
            RES,
            SIZE,
            SIZE,
            slide,
        )
        for i in range(steps + 1)
    ]
    assert not any(refused)


def _yaw(deg: float) -> float:
    return math.radians(deg)


def test_wall_ahead_in_odom_frame_is_a_block_world_lookup_is_not():
    """Стена впереди корпуса в кадре odom — блок. Поиск у начала карты — нет.

    Gate 2 21.11: local_costmap.global_frame = odom, корпус на метрах.
    Старый поиск брал мировые координаты корпуса как координаты клетки и
    полосу 0.08 м искал у начала карты. Стена впереди корпуса туда не
    попадала, отказ не ставился, BackUp не тикался.
    """
    from rob_box_teleop.stuck_against import cells_ahead_in_map

    robot = (1.20, -0.80, _yaw(90.0))
    # Вперёд по курсу 90° — это +y мира. Стена на 0.04 м за носом.
    ahead_x = robot[0]
    ahead_y = robot[1] + BODY.x_max + 0.04
    wall = _cell(ahead_x, ahead_y)
    grid = _grid({wall: LETHAL_COST})
    assert course_blocked(
        BODY,
        ORIGIN,
        ORIGIN,
        RES,
        SIZE,
        SIZE,
        grid,
        vx=0.1,
        robot_x=robot[0],
        robot_y=robot[1],
        robot_yaw=robot[2],
    )
    # Тот же вызов без позы (старый смысл) стену на метрах не видит.
    assert not course_blocked(BODY, ORIGIN, ORIGIN, RES, SIZE, SIZE, grid, vx=0.1)
    cells = list(cells_ahead_in_map(BODY, ORIGIN, ORIGIN, RES, SIZE, SIZE, 0.1, BLOCK_GAP_M, *robot))
    assert wall in cells


def test_controller_refuses_when_odom_wall_is_ahead_of_the_body():
    """Команда есть, смещения нет, стена впереди корпуса в odom → отказ."""
    from rob_box_teleop.stuck_against import controller_stuck, reset_controller_state

    reset_controller_state()
    robot = (1.20, -0.80, _yaw(90.0))
    wall = _cell(robot[0], robot[1] + BODY.x_max + 0.04)
    grid = _grid({wall: LETHAL_COST})
    steps = int(round(STUCK_WINDOW_S / 0.05))
    refused = [
        controller_stuck(
            i * 0.05,
            robot[0],
            robot[1],
            0.1,
            0.0,
            ORIGIN,
            ORIGIN,
            RES,
            SIZE,
            SIZE,
            grid,
            yaw=robot[2],
        )
        for i in range(steps + 1)
    ]
    assert refused[-1] is True
    assert not any(refused[:-1])


def test_slide_along_wall_in_odom_is_not_a_failure():
    """Команда есть, центр ушёл на 0.90 м вдоль стены в odom → прогресс есть.

    Стена стоит сбоку от курса, не по нему. Ложного отказа быть не должно:
    иначе ровный проезд вдоль перегородки тикал бы BackUp.
    """
    from rob_box_teleop.stuck_against import controller_stuck, reset_controller_state

    reset_controller_state()
    yaw = _yaw(90.0)
    # Курс +y. Стена слева по борту: в мире это -x от корпуса.
    base = (1.20, -0.80)
    side = _cell(base[0] + BODY.y_min - BLOCK_GAP_M / 2, base[1])
    grid = _grid({side: LETHAL_COST})
    steps = int(round(STUCK_WINDOW_S / 0.05))
    refused = [
        controller_stuck(
            i * 0.05,
            base[0],
            base[1] + WALL_SLIDE_M * i / steps,
            0.1,
            0.0,
            ORIGIN,
            ORIGIN,
            RES,
            SIZE,
            SIZE,
            grid,
            yaw=yaw,
        )
        for i in range(steps + 1)
    ]
    assert not any(refused)
    assert WALL_SLIDE_M > PROGRESS_RADIUS_M


def test_guard_corridor_wall_is_a_failure_side_touch_strip_is_not():
    """Команда есть, смещения нет, стена в коридоре защиты, но дальше 0.08 м.

    Защита держит стоп, пока команда толкает в препятствие ближе stop_m
    (0.20 м, proximity.py). Полоса касания борта (side_stop_m, 0.08 м) перед
    носом при этом пуста: на develop course_blocked молчит, и отказ не
    ставится. Стена на 0.12 м — внутри коридора и дальше касания.
    """
    from rob_box_teleop.proximity import Thresholds
    from rob_box_teleop.stuck_against import controller_stuck, reset_controller_state

    stop_m = Thresholds().stop_m
    assert BLOCK_GAP_M == pytest.approx(stop_m)
    assert stop_m > Thresholds().side_stop_m

    dist = (Thresholds().side_stop_m + stop_m) / 2  # 0.14 м: дальше 0.08, ближе 0.20
    wall = _cell(BODY.x_max + dist, 0.0)
    grid = _grid({wall: LETHAL_COST})
    assert course_blocked(BODY, ORIGIN, ORIGIN, RES, SIZE, SIZE, grid, vx=0.1)
    # Дальше коридора — не упор: серая инфляция на ровном месте не стена.
    beyond = _cell(BODY.x_max + stop_m + RES, 0.0)
    assert not course_blocked(BODY, ORIGIN, ORIGIN, RES, SIZE, SIZE, _grid({beyond: LETHAL_COST}), vx=0.1)

    reset_controller_state()
    steps = int(round(STUCK_WINDOW_S / 0.05))
    commanded_until = int(round(CMD_HOLD_S / 0.05)) + 2
    refused = []
    for i in range(steps + 1):
        vx = 0.1 if i <= commanded_until else 0.0
        refused.append(controller_stuck(i * 0.05, 0.0, 0.0, vx, 0.0, ORIGIN, ORIGIN, RES, SIZE, SIZE, grid))
    assert refused[-1] is True
    assert not any(refused[: commanded_until + 1])


# --- поворот на месте — тоже прогресс (#5512) ----------------------------------------------------------------


def _turn_in_place(checker: StuckAgainst, rate_rad_s: float, seconds: float = STUCK_WINDOW_S, swing_rad: float = 0.0):
    """Корпус на месте 2 с под командой: крутится со скоростью ``rate_rad_s`` или качается на ``±swing_rad``."""
    refused = []
    steps = int(round(seconds / 0.05))
    for i in range(steps + 1):
        t = i * 0.05
        yaw = rate_rad_s * t if swing_rad == 0.0 else swing_rad * math.sin(2.0 * math.pi * t)
        refused.append(checker.update(t, (0.0, 0.0, yaw), commanded=True, vx=0.1 if i == 0 else 0.0))
    return refused


def test_turn_in_place_is_progress_not_a_failure():
    """Стенд HIL 12.12.2026 (#5512): подъезд доворачивает корпус на месте у стены, центр стоит, команда держится.

    До правки признак сходился на первом же полном окне, и FollowPath срывался. Разворот 0.6 рад/с — скорость
    доворота подъезда и предел DWB (`max_vel_theta`).
    """
    assert not any(_turn_in_place(StuckAgainst(), rate_rad_s=0.6))
    assert not any(_turn_in_place(StuckAgainst(), rate_rad_s=-0.6))
    # Конец доворота подъезда: скорость падает до допуска курса 0.17 рад/с — всё ещё поворот.
    assert not any(_turn_in_place(StuckAgainst(), rate_rad_s=0.17))


def test_body_that_does_not_turn_is_still_refused():
    """Корпус стоит и не крутится — признак сходится, как раньше; через π курс не «разворачивается» сам."""
    assert _turn_in_place(StuckAgainst(), rate_rad_s=0.0)[-1]
    checker = StuckAgainst()
    refused = False
    for i in range(int(round(STUCK_WINDOW_S / 0.05)) + 1):
        # Один и тот же курс, записанный то как +π, то как −π: это не поворот.
        refused = checker.update(i * 0.05, (0.0, 0.0, math.pi if i % 2 else -math.pi), commanded=True)
    assert refused


def test_wiggle_below_the_turn_threshold_is_not_progress():
    """Упёртый корпус качается на ±0.08 рад (колёса буксуют, DWB перебирает повороты) — размах 0.16, не поворот."""
    assert 2 * 0.08 < PROGRESS_YAW_RAD
    assert _turn_in_place(StuckAgainst(), rate_rad_s=0.0, swing_rad=0.08)[-1]
    # Размах больше порога — уже поворот.
    assert not _turn_in_place(StuckAgainst(), rate_rad_s=0.0, swing_rad=PROGRESS_YAW_RAD / 2 + 0.05)[-1]


def test_turn_threshold_is_the_angle_dwb_calls_a_move():
    """Порог поворота — `oscillation_reset_angle` DWB (умолчание 0.2 рад): после него корпус «сдвинулся».

    В nav2_params.yaml ключ не задан ни у одного из контроллеров; появится — число должно совпасть.
    """
    from pathlib import Path

    import yaml

    repo = Path(__file__).resolve().parents[3]
    doc = yaml.safe_load((repo / "docker/main/config/nav2/nav2_params.yaml").read_text(encoding="utf-8"))
    server = doc["controller_server"]["ros__parameters"]
    assert PROGRESS_YAW_RAD == pytest.approx(0.2)
    for name in server["controller_plugins"]:
        assert server[name].get("Oscillation.oscillation_reset_angle", 0.2) == pytest.approx(PROGRESS_YAW_RAD)


def test_stuck_turn_is_progress_only_while_the_turn_is_inside_the_window():
    """Довернул и встал: через окно без поворота и без хода признак снова сходится."""
    checker = StuckAgainst()
    refused = False
    for i in range(121):
        t = i * 0.05
        yaw = min(0.6 * t, 0.9)  # 1.5 с поворота, дальше корпус стоит
        refused = checker.update(t, (0.0, 0.0, yaw), commanded=True)
        if t <= 1.5 + STUCK_WINDOW_S - 0.4:
            assert not refused, t
    assert refused


#: Стенд HIL 12.12.2026, случай 1 (#5512): курс корпуса по истине Gazebo за 2 с до срыва FollowPath, рад от начала
#: окна, шаг 0.05 с. Контроллер 0.6 с вёл нос в плюс, подъезд развернул его в минус; центр сместился на 0.033 м.
REVERSAL_ON_THE_STAND = (
    0.000, 0.000, 0.003, 0.008, 0.016, 0.026, 0.039, 0.054, 0.071, 0.091, 0.114, 0.138, 0.158, 0.176,
    0.191, 0.204, 0.214, 0.222, 0.227, 0.230, 0.230, 0.227, 0.223, 0.215, 0.206, 0.193, 0.179, 0.161,
    0.142, 0.119, 0.095, 0.067, 0.038, 0.008, -0.022, -0.052, -0.082, -0.112, -0.142, -0.172, -0.202,
)  # fmt: skip


def test_reversal_recorded_on_the_stand_is_a_turn_not_a_stuck_body():
    """Корпус повернул в одну сторону и пошёл обратно: курс почти прежний, а движение было.

    К срыву корпус шёл на 0.6 рад/с. От начала окна курс отличался самое большее на 0.23 рад — на 0.03 выше
    порога, случайно; размах за окно — 0.43 рад. Поэтому мера — размах, а не отклонение от начала окна.
    """
    assert max(abs(turn) for turn in REVERSAL_ON_THE_STAND) < PROGRESS_YAW_RAD + 0.05
    assert max(REVERSAL_ON_THE_STAND) - min(REVERSAL_ON_THE_STAND) > 2 * PROGRESS_YAW_RAD
    checker = StuckAgainst()
    for i, turn in enumerate(REVERSAL_ON_THE_STAND):
        assert not checker.update(i * 0.05, (0.0, 0.0, 1.117 + turn), commanded=True), i


def test_turn_there_and_back_is_judged_by_its_span():
    """Туда 0.15 рад и обратно на столько же: от начала окна не дальше 0.15, размах 0.30 — это поворот."""
    checker = StuckAgainst()
    refused = False
    for i in range(41):
        t = i * 0.05
        yaw = 0.15 * math.sin(math.pi * t)  # +0.15 к 0.5 с, −0.15 к 1.5 с
        refused = checker.update(t, (0.0, 0.0, yaw), commanded=True)
    assert not refused
    assert 0.15 < PROGRESS_YAW_RAD < 0.30


# --- запертый разворот на месте (#5551) --------------------------------------------------------------------

#: Наименьший образец поворота DWB: 22 образца от −0.3 до +0.3 рад/с (nav2_params.yaml, #5971, #6783), ближайшие к нулю
#: ±0.3 / 21 — ниже порога команды CMD_EPS (0.03), следующие ±0.3·3/21 ≈ 0.043 — выше.
DWB_SMALLEST_TURN = 0.3 / 21


def _wall(points: list[tuple[float, float]], pose: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> list[int]:
    """Клетки препятствия в точках ``points`` кадра корпуса, корпус в позе ``pose`` кадра карты."""
    x, y, yaw = pose
    cells = {}
    for bx, by in points:
        wx = x + bx * math.cos(yaw) - by * math.sin(yaw)
        wy = y + bx * math.sin(yaw) + by * math.cos(yaw)
        cells[_cell(wx, wy)] = LETHAL_COST
    return _grid(cells)


#: Стена перед носом в 0.10 м: три клетки подряд.
WALL_AHEAD = [(BODY.x_max + 0.10, -0.10), (BODY.x_max + 0.10, 0.0), (BODY.x_max + 0.10, 0.10)]


def _stand(
    grid: list[int],
    seconds: float,
    *,
    wz: float = DWB_SMALLEST_TURN,
    turn_rad_s: float = 0.0,
    drive_m_s: float = 0.0,
    drive_command_at: int | None = None,
    pose: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> list[bool]:
    """Такты контроллера по 0.05 с: хода не командуют, корпус стоит или ползёт. Ответ признака на каждом такте."""
    from rob_box_teleop.stuck_against import controller_stuck

    state = StuckAgainst()
    x, y, yaw = pose
    answers = []
    for tick in range(int(round(seconds / 0.05)) + 1):
        t = tick * 0.05
        vx = 0.1 if tick == drive_command_at else 0.0
        at_x, at_yaw = x + drive_m_s * t, yaw + turn_rad_s * t
        answers.append(
            controller_stuck(t, at_x, y, vx, wz, ORIGIN, ORIGIN, RES, SIZE, SIZE, grid, state=state, yaw=at_yaw)
        )
    return answers


def test_smallest_dwb_turn_sample_is_under_the_command_epsilon():
    """Чем DWB «командует», когда разворот заперт: наименьший образец ниже порога команды, упор по курсу слеп."""
    from pathlib import Path

    import yaml

    repo = Path(__file__).resolve().parents[3]
    doc = yaml.safe_load((repo / "docker/main/config/nav2/nav2_params.yaml").read_text(encoding="utf-8"))
    server = doc["controller_server"]["ros__parameters"]
    for name in server["controller_plugins"]:
        dwb = server[name]
        step = 2.0 * dwb["max_vel_theta"] / (dwb["vtheta_samples"] - 1)
        assert step / 2.0 == pytest.approx(DWB_SMALLEST_TURN)
        assert step / 2.0 < CMD_EPS < 1.5 * step
    assert not command_is_motion(0.0, DWB_SMALLEST_TURN)


def test_locked_turn_in_place_is_refused_when_the_long_window_is_full():
    """Хода не командуют, корпус стоит, перед носом стена: отказ ровно через длинное окно, не раньше."""
    from rob_box_teleop.stuck_against import SPIN_WINDOW_S

    answers = _stand(_wall(WALL_AHEAD), SPIN_WINDOW_S + 1.0)
    full = int(round(SPIN_WINDOW_S / 0.05))
    assert not any(answers[:full])
    assert all(answers[full:])
    # Команды нет вовсе (такты «No valid trajectories»: controller_server пишет ноль) — тот же отказ.
    assert _stand(_wall(WALL_AHEAD), SPIN_WINDOW_S, wz=0.0)[-1]


def test_standing_without_obstacle_cells_next_to_the_body_is_not_a_locked_turn():
    """Корпус стоит, а препятствия у корпуса нет — это чужой замок руля или пауза, а не упор."""
    from rob_box_teleop.stuck_against import SPIN_MIN_CELLS, SPIN_WINDOW_S

    seconds = SPIN_WINDOW_S + 2.0
    assert not any(_stand(_grid(), seconds))
    # Стена дальше стопа защиты.
    far = [(BODY.x_max + BLOCK_GAP_M + RES, y) for y in (-0.10, 0.0, 0.10)]
    assert not any(_stand(_wall(far), seconds))
    # Одна клетка — не стена: призрак лидара разворот не запирает.
    assert SPIN_MIN_CELLS == 2
    assert not any(_stand(_wall(WALL_AHEAD[:1]), seconds))
    assert _stand(_wall(WALL_AHEAD[:2]), seconds)[-1]
    # Вписанная инфляция у корпуса — не препятствие: у стены коридора она есть всегда.
    inflated = _grid({_cell(BODY.x_max + 0.10, y): INSCRIBED_COST for y in (-0.10, 0.0, 0.10)})
    assert not any(_stand(inflated, seconds))
    # Клетки внутри корпуса не в счёт, как точки скана у защиты.
    assert not any(_stand(_wall([(0.10, 0.0), (0.0, 0.10), (-0.10, -0.10)]), seconds))


def test_wall_on_any_side_locks_the_turn_in_the_odom_frame():
    """У разворота нет курса: мешает стена с любого борта. Карта живёт в odom, корпус в ней стоит под углом."""
    from rob_box_teleop.stuck_against import SPIN_WINDOW_S, spin_blocked

    pose = (1.20, -0.80, _yaw(62.0))
    sides = {
        "слева": [(x, BODY.y_max + 0.12) for x in (-0.10, 0.0, 0.10)],
        "справа": [(x, BODY.y_min - 0.12) for x in (-0.10, 0.0, 0.10)],
        "сзади": [(BODY.x_min - 0.12, y) for y in (-0.10, 0.0, 0.10)],
        "у переднего левого угла": [(BODY.x_max + 0.08, BODY.y_max + 0.08), (BODY.x_max + 0.13, BODY.y_max + 0.03)],
    }
    for name, points in sides.items():
        grid = _wall(points, pose)
        assert spin_blocked(
            BODY, ORIGIN, ORIGIN, RES, SIZE, SIZE, grid, robot_x=pose[0], robot_y=pose[1], robot_yaw=pose[2]
        ), name
        assert _stand(grid, SPIN_WINDOW_S, pose=pose)[-1], name
        # Та же карта, прочитанная без позы корпуса, стену у корпуса не находит.
        assert not spin_blocked(BODY, ORIGIN, ORIGIN, RES, SIZE, SIZE, grid), name


def test_near_body_is_the_guard_corridor_stop_around_the_outline():
    from rob_box_teleop.stuck_against import near_body

    assert near_body(BODY, BODY.x_max + 0.10, 0.0)
    assert near_body(BODY, 0.0, BODY.y_min - 0.19)
    assert near_body(BODY, BODY.x_max + 0.14, BODY.y_max + 0.14)  # по диагонали от угла 0.198 м
    assert not near_body(BODY, BODY.x_max + 0.15, BODY.y_max + 0.15)  # 0.212 м
    assert not near_body(BODY, BODY.x_max + BLOCK_GAP_M + 0.01, 0.0)
    assert not near_body(BODY, 0.1, 0.1)  # внутри корпуса
    assert not near_body(BODY, BODY.x_max, 0.0)  # на контуре


def test_rest_is_half_of_the_progress_thresholds():
    from rob_box_teleop.stuck_against import REST_RADIUS_M, REST_YAW_RAD

    assert REST_RADIUS_M == pytest.approx(PROGRESS_RADIUS_M / 2)
    assert REST_YAW_RAD == pytest.approx(PROGRESS_YAW_RAD / 2)


def test_body_that_creeps_is_not_a_locked_turn():
    """Корпус ползёт: импульсы под порогом «в движении» защиты доворачивают его на 0.03 рад/с — это движение.

    Стенд HIL 12.12.2026 (#5536, цель у стены): после ухода подъезда DWB довёл курс на 27° за 16 с такими
    импульсами. Срыв FollowPath там только отнял бы время: recovery отъезжает от точки, а цель на краю допуска.
    """
    from rob_box_teleop.stuck_against import REST_RADIUS_M, REST_YAW_RAD, SPIN_WINDOW_S

    seconds = SPIN_WINDOW_S + 3.0
    grid = _wall(WALL_AHEAD)
    assert 0.03 * SPIN_WINDOW_S > REST_YAW_RAD
    assert not any(_stand(grid, seconds, turn_rad_s=0.03))
    assert not any(_stand(grid, seconds, turn_rad_s=-0.03))
    # Дрейф одометрии стоящего корпуса — покой: 0.01 рад/с даёт 0.05 рад за окно.
    assert 0.01 * SPIN_WINDOW_S < REST_YAW_RAD
    assert _stand(grid, seconds, turn_rad_s=0.01)[-1]
    # Ход назад recovery BackUp (0.025 м/с) — тоже движение, хотя и ниже порога команды.
    side = _wall([(x, BODY.y_max + 0.12) for x in (-0.30, -0.20, -0.10, 0.0, 0.10, 0.20, 0.30)])
    assert 0.025 * SPIN_WINDOW_S > REST_RADIUS_M
    assert not any(_stand(side, seconds, drive_m_s=-0.025))


def test_drive_command_inside_the_long_window_belongs_to_the_course_check():
    """Команда хода в длинном окне — случай первого признака: запертый разворот ждёт, пока она из окна выйдет."""
    from rob_box_teleop.stuck_against import SPIN_WINDOW_S

    drive_at = 40
    answers = _stand(_wall(WALL_AHEAD), SPIN_WINDOW_S + 3.0, drive_command_at=drive_at)
    first = answers.index(True)
    assert first == drive_at + int(round(SPIN_WINDOW_S / 0.05)) + 1
    assert all(answers[first:])


def test_gap_in_observations_starts_the_long_window_again():
    from rob_box_teleop.stuck_against import SPIN_WINDOW_S, controller_stuck

    state = StuckAgainst()
    grid = _wall(WALL_AHEAD)

    def tick(now):
        turn = DWB_SMALLEST_TURN
        return controller_stuck(now, 0.0, 0.0, 0.0, turn, ORIGIN, ORIGIN, RES, SIZE, SIZE, grid, state=state)

    for i in range(81):
        assert not tick(i * 0.05)  # 4 с: окно ещё не полно
    restart = 4.0 + CMD_HOLD_S + 0.2  # пауза дольше удержания команды — наблюдение прервано
    full = int(round(SPIN_WINDOW_S / 0.05))
    for i in range(full + 1):
        assert tick(restart + i * 0.05) == (i == full), i


def test_course_check_still_reads_only_its_own_short_window():
    """Замеры хранятся на длинное окно, а упор по курсу судит по своим 2 с: что было раньше, ему не движение."""
    from rob_box_teleop.stuck_against import controller_stuck

    state = StuckAgainst()
    stop_x = 0.30
    nose = [(stop_x + BODY.x_max + 0.10, y) for y in (-0.10, 0.0, 0.10)]
    grid = _wall(nose)
    answers = []
    for tick in range(121):
        t = tick * 0.05
        x = min(0.10 * t, stop_x)  # 3 с хода, дальше корпус стоит под той же командой
        answers.append(controller_stuck(t, x, 0.0, 0.1, 0.0, ORIGIN, ORIGIN, RES, SIZE, SIZE, grid, state=state))
    stopped = int(round(stop_x / 0.10 / 0.05))
    window = int(round(STUCK_WINDOW_S / 0.05))
    radius = int(round(PROGRESS_RADIUS_M / 0.10 / 0.05))  # столько тактов корпус шёл внутри радиуса от места остановки
    # Отказ — как только начало короткого окна попало в радиус от места остановки. От начала длинного окна
    # корпус в этот момент в 0.30 м: суди признак по нему, отказа не было бы ещё три секунды.
    assert abs(answers.index(True) - (stopped + window - radius)) <= 1


#: Стенд HIL 12.12.2026, проба g7 (#5551): команда курса DWB с такта, на котором корпус встал у стены, 6.8 с подряд,
#: как (рад/с, число тактов). Хода DWB не командовал ни разу. Курс корпуса по колёсной одометрии: 101 такт без
#: изменений, затем −0.006 рад.
LOCK_ON_THE_STAND = (
    (0.0462, 2), (0.0154, 10), (-0.6, 2), (0.0462, 2), (0.0154, 10), (-0.6, 4), (-0.0154, 1), (-0.0769, 2),
    (-0.2, 1), (0.0462, 2), (0.0154, 7), (0.0462, 1), (0.0154, 2), (0.0769, 3), (-0.6, 2), (-0.0769, 1),
    (-0.0154, 2), (-0.0462, 2), (-0.5385, 2), (-0.1077, 2), (-0.0154, 2), (-0.6, 2), (-0.0462, 2), (-0.5385, 3),
    (-0.0462, 1), (0.0462, 4), (0.1077, 2), (0.0154, 4), (0.0, 2), (-0.0462, 2), (-0.6, 2), (0.0154, 12),
    (-0.6, 4), (0.0154, 10), (0.0, 2), (-0.6, 2), (0.0, 2), (-0.2308, 2), (-0.0769, 2), (-0.5385, 2),
    (-0.0462, 2), (-0.0769, 3), (0.0154, 7),
)  # fmt: skip


def test_lock_recorded_on_the_stand_is_refused_by_the_long_window_only():
    """Запись стенда: корпус у стены, DWB перебирает образцы поворота. Первый признак молчит, второй срабатывает.

    Удержанная команда в записи есть (такты по 0.6 рад/с), корпус стоит — но курса хода нет, и упор по курсу
    не засчитывается, сколько ни жди: на стенде FollowPath простоял так 30.1 с до штатной проверки, а повтор —
    ещё 27.6 с.
    """
    from rob_box_teleop.stuck_against import SPIN_WINDOW_S, controller_stuck

    commands = [wz for wz, ticks in LOCK_ON_THE_STAND for _ in range(ticks)]
    assert len(commands) == 136
    state = StuckAgainst()
    grid = _wall(WALL_AHEAD)
    course_refused = []
    answers = []
    for tick, wz in enumerate(commands):
        yaw = 0.0 if tick < 101 else -0.006
        now = tick * 0.05
        answers.append(
            controller_stuck(now, 0.0, 0.0, 0.0, wz, ORIGIN, ORIGIN, RES, SIZE, SIZE, grid, state=state, yaw=yaw)
        )
        course_refused.append(state.note_blocked(True) and state.course(tick * 0.05) != 0.0)
    assert not any(course_refused)
    full = int(round(SPIN_WINDOW_S / 0.05))
    assert answers.index(True) == full
    assert all(answers[full:])


def test_spin_window_outlasts_the_final_approach_verdict():
    """Длинное окно дольше, чем подъезду нужно на вердикт «упор»: подъезд успевает записать, куда упёрся.

    Подъезд толкает корпус под полом контроллера. Вердикт — ``STALL_AFTER_S`` подряд с командой и стоящими
    колёсами, после тактов захвата пола; срыв FollowPath обнуляет его счёт. Окно короче — контроллер срывал бы
    FollowPath раньше вердикта, подъезд после recovery начинал бы тот же ход в стену, и так до отказа цели.
    """
    from rob_box_teleop import yaw_at_goal as yag
    from rob_box_teleop.stuck_against import SPIN_WINDOW_S

    watchdog_rate_hz = 10.0  # check_rate_hz сторожа, умолчание followpath_watchdog_node
    engage_s = yag.ENGAGE_AFTER_TICKS / watchdog_rate_hz
    assert SPIN_WINDOW_S >= yag.STALL_AFTER_S + engage_s + 1.0
    # И не дольше двух вердиктов: упёртый корпус не должен ждать срыва дольше, чем его толкал подъезд.
    assert SPIN_WINDOW_S <= 2 * yag.STALL_AFTER_S
