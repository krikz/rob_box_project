#!/usr/bin/env python3
"""drive_calibration — как привод исполняет команду скорости на полу: ход и разворот (#6302).

Зачем. На полу 21.12.2026 команда 0,10 м/с дала 0,136–0,139 м/с по ICP и рулетке, разворот 0,3 рад/с —
0,38 рад/с. Команда идёт в VESC долей напряжения без обратной связи: ``duty = min_duty + |duty|·(1 − min_duty)``
(``vesc_nexus``, ``min_duty`` 0,05), и добавка ``min_duty`` прибавляет скорость к любой команде (разбор Кузнеца,
доска KEK 11:24Z 21.12). А одометрия ``odom → base_footprint`` при ``open_loop: true`` — интеграл той же команды,
поэтому Nav2 видит заказанное, а не сделанное. По одной точке не решить, множитель это или добавка, годится ли
одометрия по eRPM колёс (``open_loop: false``) и какая база колёс ей нужна. Скрипт снимает эти числа за 2–3 минуты
в малом месте.

Что делает. Через вход twist_mux ``/cmd_vel_web`` (приоритет 50: пульт, сторож и замки главнее; убит — twist_mux
отдаёт вход через 1,0 с, diff_drive тормозит по сроку команды) по шагам:

* ход — на каждой скорости ``--speeds`` вперёд, пока ICP не покажет ``--distance`` вдоль курса старта, стоп, назад
  столько же: робот возвращается к старту (по умолчанию 0,025 — скорость отъезда дерева Nav2 — и
  0,05/0,10/0,15/0,20 м/с);
* разворот — на каждой скорости ``--rates`` на ``--angle`` против часовой по ICP, стоп, обратно.

Шаг кончается по ICP, а если ICP молчит или врёт — по колёсам: путь по eRPM дальше ``ERPM_STOP_FACTOR`` цели
(для разворота — по разнице бортов с заниженной базой ``ERPM_STOP_BASE_M``, курс выходит завышенным), и по сроку.
Перед кручением — проверка места по одному скану: полоса корпуса вперёд и назад и круг углов вокруг оси разворота
(``rotation_center_x`` из ``nav2_params.yaml``). Тесно — шаг этого рода не делается (или весь прогон, если не
осталось ничего), робот не трогается.

Что считает (``analyze``, тот же разбор для сохранённой записи). На каждом шаге — окно без разгона
(``SKIP_START_S``) и хвоста (``SKIP_END_S``):

* команда (что заказано), ICP (что вышло: ход вдоль курса, курс), колёса по eRPM (``/joint_states``, средняя
  по борту × радиус колеса);
* ``ratio`` — ICP / команда; ``erpm_over_icp`` на ходу — годится ли одометрия по eRPM (около 1 — да);
  ``wheel_base`` на развороте — база колёс по eRPM: (правый борт − левый) / курс ICP;
* подгонка «настоящая = a + b·команда» по модулю отдельно для хода и разворота: ``a`` около нуля и ``b`` не 1 —
  множитель; ``a`` заметно больше нуля — добавка (``min_duty``).

Использование (робот на полу; по полосе корпуса в сторону первого хода ≥ 0,55 м, в обратную ≥ 0,30 м — туда робот
только возвращается; вокруг — круг углов + 0,20 м; в тесноте — ``--backward-first`` и ``--no-angular``; крутить —
только со словом Штурмана и при владельце)::

    docker exec rtabmap /ros_scripts/ros_tool.sh -t 240 python3 /scripts/drive_calibration.py measure \\
        --save /tmp/drive_calibration.json
    docker exec rtabmap /ros_scripts/ros_tool.sh -t 120 python3 /scripts/drive_calibration.py measure \\
        --no-linear --rates 0.2,0.4 --save /tmp/drive_calibration_spin.json      # только разворот
    python3 drive_calibration.py analyze /tmp/drive_calibration.json             # пересчёт записанного без ROS
    python3 drive_calibration.py selftest                                        # код 0, если ROS-часть запустится

Код 0 — все шаги разобраны, 1 — часть шагов не разобрана (короткое окно, нет данных), 2 — данных нет или прогон
не начат (тесно, робот едет, нет поз).
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
import signal
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

PROCESS_NAME = "drive_calibration"
FORMAT = "drive_calibration/1"

DEFAULT_ODOM_TOPIC = "/odom"
DEFAULT_JOINTS_TOPIC = "/joint_states"
DEFAULT_WHEEL_ODOM_TOPIC = "/diff_drive_controller/odom"
DEFAULT_SCAN_TOPIC = "/scan"
#: Вход twist_mux «Web UI» (приоритет 50, срок 1,0 с): пульт (100) и сторож (255) главнее.
DEFAULT_CMD_TOPIC = "/cmd_vel_web"
DEFAULT_CONFIG_DIR = "/config"
BASE_FRAME = "base_footprint"

#: 0,025 — скорость отъезда дерева Nav2 (BackUp/DriveOnHeading в navigate_to_pose_w_replanning.xml): там добавка
#: min_duty заметнее всего, а под нагрузкой робот может и не стронуться — это тоже результат (Кузнец, KEK 12:24Z).
DEFAULT_SPEEDS = (0.025, 0.05, 0.10, 0.15, 0.20)  # м/с
DEFAULT_RATES = (0.2, 0.3, 0.4)  # рад/с
DEFAULT_DISTANCE = 0.25  # м
DEFAULT_ANGLE_DEG = 90.0
DEFAULT_SETTLE_S = 1.5
MAX_SPEED = 0.30  # м/с
#: Выше 0,6 по команде не крутим: при ×1,28 (пол 21.12) это за пределом сторожа 0,575 рад/с.
MAX_RATE = 0.6  # рад/с
MAX_DISTANCE = 0.6  # м
MAX_ANGLE_DEG = 180.0

#: Срок шага: заказанное время × запас + разгон, с.
STEP_TIMEOUT_FACTOR = 2.0
STEP_TIMEOUT_EXTRA_S = 2.0
#: Страховка, если ICP молчит: путь по eRPM дальше цели во столько раз — стоп.
ERPM_STOP_FACTOR = 1.3
#: …а для разворота курс по eRPM считается с этой базой (меньше настоящей 0,67 — курс завышен, стоп раньше).
ERPM_STOP_BASE_M = 0.55
#: Поза ICP старше этого — «ICP молчит» для страховки по колёсам, с.
ICP_STALE_S = 0.5

#: Разбор шага: отбросить разгон в начале и хвост в конце, с; окно короче — шаг не разобран.
SKIP_START_S = 0.6
SKIP_END_S = 0.1
MIN_WINDOW_S = 0.5

DRIVE_RATE_HZ = 20.0
DATA_WAIT_S = 5.0
STILL_SPEED = 0.02  # м/с
STILL_RATE = 0.05  # рад/с
#: Ковариация, которой ``OdometryROS`` помечает пустую позу потерявшейся одометрии.
LOST_COVARIANCE = 9999.0

#: Сторож (``proximity.Thresholds``): стоп в полосе хода и на развороте, запас полосы, м.
STOP_M = 0.20
SPIN_STOP_M = 0.10
CORRIDOR_MARGIN_M = 0.05
#: Сверх порогов сторожа и пути торможения — ещё столько, м.
CLEARANCE_MARGIN_M = 0.05
#: Путь торможения и проскок за такт команды на ходу, м (0,2 м/с: 0,02 торможения + 0,03 запаздывания).
BRAKE_ALLOWANCE_M = 0.05

FALLBACK_FOOTPRINT: Tuple[Tuple[float, float], ...] = (
    (0.3064, 0.3025),
    (0.3064, -0.3025),
    (-0.3036, -0.3025),
    (-0.3036, 0.3025),
)
FALLBACK_WHEEL_RADIUS = 0.1143
FALLBACK_WHEEL_SEPARATION = 1.11
NAV2_FOOTPRINT_PATH = ("local_costmap", "local_costmap", "ros__parameters", "footprint")
ROTATION_CENTER_KEY = "rotation_center_x"


def say(message: str) -> None:
    print(f"[{PROCESS_NAME}] {message}", file=sys.stderr, flush=True)


# ── Данные ───────────────────────────────────────────────────────────────────


@dataclass(frozen=True)
class PoseSample:
    """Поза базы по ICP: штамп, с; положение, м; курс без скачков, рад."""

    t: float
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class WheelSample:
    """Колёса по eRPM: штамп, с; средняя скорость и положение по борту, рад/с и рад (левый, правый)."""

    t: float
    left_rate: float
    right_rate: float
    left_angle: float
    right_angle: float


@dataclass(frozen=True)
class Step:
    """Шаг плана: ``kind`` — ``linear`` (м/с, цель — м вдоль курса старта) или ``angular`` (рад/с, цель — рад)."""

    kind: str
    command: float
    target: float
    timeout_s: float


@dataclass
class StepRun:
    """Как прошёл шаг: окно по часам записи (``time.time``) и чем кончился."""

    step: Step
    t_start: float
    t_end: float = 0.0
    reason: str = ""
    progress: float = 0.0


@dataclass(frozen=True)
class Robot:
    """Из конфига: контур корпуса, радиус колеса и база diff_drive, ось разворота (``None`` — ключа нет)."""

    footprint: Tuple[Tuple[float, float], ...]
    wheel_radius: float
    wheel_separation: float
    rotation_center_x: Optional[float]
    source: str
    notes: Tuple[str, ...] = ()


def yaw_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def side_means(names: Sequence[str], positions: Sequence[float],
               velocities: Sequence[float]) -> Optional[Tuple[float, float, float, float]]:
    """Средние по бортам из ``JointState``: (скорость левого, правого, угол левого, правого). Колесо — по слову
    ``left``/``right`` в имени. Нет колёс на одном из бортов — ``None``."""
    left = [i for i, name in enumerate(names) if "left" in name and "wheel" in name]
    right = [i for i, name in enumerate(names) if "right" in name and "wheel" in name]
    if not left or not right or len(velocities) < len(names) or len(positions) < len(names):
        return None

    def mean(values: Sequence[float], indices: Sequence[int]) -> float:
        return sum(values[i] for i in indices) / len(indices)

    return mean(velocities, left), mean(velocities, right), mean(positions, left), mean(positions, right)


# ── План ─────────────────────────────────────────────────────────────────────


def build_steps(speeds: Sequence[float], rates: Sequence[float], distance: float, angle: float,
                backward_first: bool = False) -> List[Step]:
    """Ход туда-обратно на каждой скорости, потом разворот туда-обратно на каждой. Срок — заказанное время ×
    ``STEP_TIMEOUT_FACTOR`` + ``STEP_TIMEOUT_EXTRA_S``. ``backward_first`` — ход начинается назад (место
    сзади, а впереди тесно): робот и тогда возвращается к старту."""
    steps: List[Step] = []
    first = -1.0 if backward_first else 1.0
    for speed in speeds:
        timeout = distance / speed * STEP_TIMEOUT_FACTOR + STEP_TIMEOUT_EXTRA_S
        steps += [Step("linear", first * speed, distance, timeout),
                  Step("linear", -first * speed, distance, timeout)]
    for rate in rates:
        timeout = angle / rate * STEP_TIMEOUT_FACTOR + STEP_TIMEOUT_EXTRA_S
        steps += [Step("angular", rate, angle, timeout), Step("angular", -rate, angle, timeout)]
    return steps


class DrivePlan:
    """Расписание прогона: стоять ``settle_s``, шаг, стоять ``settle_s``, следующий шаг …

    ``command(now, wall, pose, wheels)`` — (v, ω) на этот такт, ``None`` — план кончился. ``now`` — монотонные часы
    (сроки), ``wall`` — часы записи (окна шагов), ``pose`` — последняя поза ICP или ``None`` (нет или старая),
    ``wheels`` — последний замер колёс или ``None``. Шаг кончается: прогресс по ICP ≥ цели (``target``),
    по колёсам ≥ ``ERPM_STOP_FACTOR`` цели (страховка), срок (``timeout``).
    """

    def __init__(self, steps: Sequence[Step], settle_s: float, start: float, wheel_radius: float) -> None:
        self.steps = list(steps)
        self.settle_s = settle_s
        self.wheel_radius = wheel_radius
        self.index = 0
        self.settling = True
        self.phase_start = start
        self.runs: List[StepRun] = []
        self._pose0: Optional[PoseSample] = None
        self._wheels0: Optional[WheelSample] = None

    def total_s(self) -> float:
        return self.settle_s * (len(self.steps) + 1) + sum(step.timeout_s for step in self.steps)

    def _icp_progress(self, step: Step, pose: Optional[PoseSample]) -> Optional[float]:
        if pose is None or self._pose0 is None:
            return None
        if step.kind == "linear":
            dx, dy = pose.x - self._pose0.x, pose.y - self._pose0.y
            along = dx * math.cos(self._pose0.yaw) + dy * math.sin(self._pose0.yaw)
            return along * (1.0 if step.command > 0 else -1.0)
        return (pose.yaw - self._pose0.yaw) * (1.0 if step.command > 0 else -1.0)

    def _wheel_progress(self, step: Step, wheels: Optional[WheelSample]) -> Optional[float]:
        if wheels is None or self._wheels0 is None:
            return None
        left = (wheels.left_angle - self._wheels0.left_angle) * self.wheel_radius
        right = (wheels.right_angle - self._wheels0.right_angle) * self.wheel_radius
        if step.kind == "linear":
            return (left + right) / 2.0 * (1.0 if step.command > 0 else -1.0)
        return (right - left) / ERPM_STOP_BASE_M * (1.0 if step.command > 0 else -1.0)

    def _finish(self, now: float, wall: float, reason: str, progress: float) -> None:
        run = self.runs[-1]
        run.t_end, run.reason, run.progress = wall, reason, progress
        self.index += 1
        self.settling = True
        self.phase_start = now

    def command(self, now: float, wall: float, pose: Optional[PoseSample],
                wheels: Optional[WheelSample]) -> Optional[Tuple[float, float]]:
        while True:
            if self.settling:
                if now - self.phase_start < self.settle_s:
                    return 0.0, 0.0
                if self.index >= len(self.steps):
                    return None
                self.settling = False
                self.phase_start = now
                self._pose0, self._wheels0 = pose, wheels
                self.runs.append(StepRun(self.steps[self.index], wall))
            step = self.steps[self.index]
            if self._pose0 is None and pose is not None:
                self._pose0 = pose
            if self._wheels0 is None and wheels is not None:
                self._wheels0 = wheels
            icp = self._icp_progress(step, pose)
            wheel = self._wheel_progress(step, wheels)
            if icp is not None and icp >= step.target:
                self._finish(now, wall, "цель по ICP", icp)
                continue
            if wheel is not None and wheel >= step.target * ERPM_STOP_FACTOR:
                self._finish(now, wall, "страховка по колёсам", icp if icp is not None else wheel)
                continue
            if now - self.phase_start >= step.timeout_s:
                self._finish(now, wall, "срок", icp if icp is not None else 0.0)
                continue
            if step.kind == "linear":
                return step.command, 0.0
            return 0.0, step.command


# ── Место ────────────────────────────────────────────────────────────────────


@dataclass(frozen=True)
class Clearance:
    """Место по скану: свободно вперёд и назад по полосе корпуса (м от борта) и запас круга углов (м)."""

    front: float
    rear: float
    spin: float
    spin_radius: float
    points: int


def clearance(points: Sequence[Tuple[float, float]], footprint: Sequence[Tuple[float, float]],
              axis_x: float) -> Clearance:
    """Точки скана в ``base_footprint`` → свободно вперёд/назад по полосе корпуса ± ``CORRIDOR_MARGIN_M`` и запас
    круга, который заметают углы корпуса при развороте вокруг ``(axis_x, 0)``. Нет точек — бесконечность."""
    xs = [point[0] for point in footprint]
    ys = [point[1] for point in footprint]
    x_min, x_max, y_min, y_max = min(xs), max(xs), min(ys), max(ys)
    radius = max(math.hypot(x - axis_x, y) for x, y in footprint)
    front = rear = spin = math.inf
    for x, y in points:
        if x_min <= x <= x_max and y_min <= y <= y_max:
            continue  # внутри корпуса — свой луч, не препятствие
        if y_min - CORRIDOR_MARGIN_M <= y <= y_max + CORRIDOR_MARGIN_M:
            if x > x_max:
                front = min(front, x - x_max)
            elif x < x_min:
                rear = min(rear, x_min - x)
        spin = min(spin, math.hypot(x - axis_x, y) - radius)
    return Clearance(front, rear, spin, radius, len(points))


def needed_linear(distance: float) -> float:
    """Сколько нужно свободно по полосе в сторону первого хода на ``distance``, м."""
    return distance + BRAKE_ALLOWANCE_M + STOP_M + CLEARANCE_MARGIN_M


def needed_return() -> float:
    """Сколько нужно свободно в обратную сторону, м: робот возвращается к старту и дальше не идёт —
    только проскок, стоп сторожа и запас."""
    return BRAKE_ALLOWANCE_M + STOP_M + CLEARANCE_MARGIN_M


def needed_spin() -> float:
    """Какой нужен запас круга углов для разворота, м: стоп сторожа + отпускание + запас."""
    return SPIN_STOP_M + 2.0 * CLEARANCE_MARGIN_M


def space_verdict(room: Clearance, distance: float, want_linear: bool, want_angular: bool,
                  backward_first: bool = False) -> Tuple[bool, bool, List[str]]:
    """Что можно делать в этом месте: (ход, разворот, пояснения). В сторону первого хода нужно
    ``needed_linear``, в обратную — ``needed_return`` (робот возвращается к старту)."""
    notes: List[str] = []
    linear_ok = want_linear
    first_gap, return_gap = (room.rear, room.front) if backward_first else (room.front, room.rear)
    if want_linear and (first_gap < needed_linear(distance) or return_gap < needed_return()):
        linear_ok = False
        first_name, return_name = ("назад", "вперёд") if backward_first else ("вперёд", "назад")
        notes.append(f"ход не делаю: свободно вперёд {room.front:.2f} м, назад {room.rear:.2f} м по полосе корпуса, "
                     f"нужно {first_name} {needed_linear(distance):.2f} (цель {distance:.2f} + торможение + стоп "
                     f"сторожа) и {return_name} {needed_return():.2f}")
    angular_ok = want_angular
    if want_angular and room.spin < needed_spin():
        angular_ok = False
        notes.append(f"разворот не делаю: запас круга углов {room.spin:+.2f} м (радиус {room.spin_radius:.2f}), "
                     f"нужно {needed_spin():.2f}")
    return linear_ok, angular_ok, notes


# ── Разбор ───────────────────────────────────────────────────────────────────


def _window(samples_t: Sequence[float], t0: float, t1: float) -> Tuple[int, int]:
    return bisect.bisect_left(samples_t, t0), bisect.bisect_right(samples_t, t1)


def analyze_step(run: StepRun, poses: Sequence[PoseSample], wheels: Sequence[WheelSample],
                 wheel_radius: float) -> dict:
    """Окно шага без разгона и хвоста: команда, ICP, колёса по eRPM и отношения. Нет окна — ``ok: false``."""
    step = run.step
    t0, t1 = run.t_start + SKIP_START_S, run.t_end - SKIP_END_S
    result: dict = {
        "kind": step.kind,
        "command": step.command,
        "target": round(step.target, 4),
        "progress": round(run.progress, 4),
        "end": run.reason,
        "window_s": round(max(0.0, t1 - t0), 2),
        "ok": False,
    }
    if t1 - t0 < MIN_WINDOW_S:
        result["why"] = f"окно {max(0.0, t1 - t0):.2f} с короче {MIN_WINDOW_S:g} (шаг кончился до разгона)"
        return result
    pose_t = [pose.t for pose in poses]
    a, b = _window(pose_t, t0, t1)
    if b - a < 2:
        result["why"] = "в окне меньше двух поз ICP"
        return result
    first, last = poses[a], poses[b - 1]
    dt = last.t - first.t
    if dt <= 0.0:
        result["why"] = "позы ICP с одним штампом"
        return result
    heading = (first.yaw + last.yaw) / 2.0
    dx, dy = last.x - first.x, last.y - first.y
    icp_v = (dx * math.cos(heading) + dy * math.sin(heading)) / dt
    icp_lateral = (-dx * math.sin(heading) + dy * math.cos(heading)) / dt
    icp_w = (last.yaw - first.yaw) / dt
    wheel_t = [wheel.t for wheel in wheels]
    c, d = _window(wheel_t, t0, t1)
    in_window = wheels[c:d]
    if not in_window:
        result["why"] = "в окне нет замеров колёс (/joint_states)"
        return result
    left = sum(wheel.left_rate for wheel in in_window) / len(in_window) * wheel_radius
    right = sum(wheel.right_rate for wheel in in_window) / len(in_window) * wheel_radius
    result.update({
        "ok": True,
        "icp_v": round(icp_v, 4),
        "icp_w": round(icp_w, 4),
        "icp_lateral_v": round(icp_lateral, 4),
        "wheel_left": round(left, 4),
        "wheel_right": round(right, 4),
        "poses": b - a,
        "wheel_samples": len(in_window),
    })
    if step.kind == "linear":
        real = icp_v
        wheels_v = (left + right) / 2.0
        result["ratio"] = round(real / step.command, 3)
        result["erpm_over_icp"] = round(wheels_v / real, 3) if abs(real) > 1e-3 else None
        # Курс смещения против направления хода: вперёд и назад одного знака (поворот лидара в URDF даёт
        # одинаковый угол в обе стороны, а не противоположный).
        direction = 1.0 if icp_v >= 0.0 else -1.0
        result["lateral_deg"] = (round(math.degrees(math.atan2(icp_lateral * direction, abs(icp_v))), 2)
                                 if abs(icp_v) > 1e-3 else None)
    else:
        real = icp_w
        result["ratio"] = round(real / step.command, 3)
        result["wheel_base"] = round((right - left) / real, 3) if abs(real) > 1e-3 else None
    return result


def fit_line(pairs: Sequence[Tuple[float, float]]) -> Optional[dict]:
    """МНК ``y = a + b·x`` по парам (команда, настоящая) по модулю. Меньше двух разных x — ``None``."""
    if len(pairs) < 2:
        return None
    xs = [abs(x) for x, _ in pairs]
    ys = [abs(y) for _, y in pairs]
    n = len(pairs)
    mean_x, mean_y = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mean_x) ** 2 for x in xs)
    if sxx < 1e-12:
        return None
    b = sum((x - mean_x) * (y - mean_y) for x, y in zip(xs, ys)) / sxx
    a = mean_y - b * mean_x
    rms = math.sqrt(sum((a + b * x - y) ** 2 for x, y in zip(xs, ys)) / n)
    return {"a": round(a, 4), "b": round(b, 4), "rms": round(rms, 4), "points": n}


def load_robot(config_dir: Optional[str]) -> Robot:
    """Контур корпуса и ось разворота из ``nav2/nav2_params.yaml``, радиус и база из
    ``controllers/controller_manager.yaml``. Не прочитано — запасные значения и пометка."""
    notes: List[str] = []
    footprint = FALLBACK_FOOTPRINT
    radius = FALLBACK_WHEEL_RADIUS
    separation = FALLBACK_WHEEL_SEPARATION
    rotation_center_x: Optional[float] = None
    if not config_dir:
        return Robot(footprint, radius, separation, None, "встроенные", ("конфиг не задан: значения встроенные",))
    root = Path(config_dir)
    try:
        import yaml
    except ImportError:
        return Robot(footprint, radius, separation, None, "встроенные", ("нет PyYAML: значения встроенные",))
    try:
        node = yaml.safe_load((root / "nav2" / "nav2_params.yaml").read_text(encoding="utf-8"))
        for key in NAV2_FOOTPRINT_PATH[:-1]:
            node = node[key]
        raw = node[NAV2_FOOTPRINT_PATH[-1]]
        raw = json.loads(raw) if isinstance(raw, str) else raw
        footprint = tuple((float(point[0]), float(point[1])) for point in raw)
        if node.get(ROTATION_CENTER_KEY) is not None:
            rotation_center_x = float(node[ROTATION_CENTER_KEY])
    except (OSError, KeyError, TypeError, ValueError, AttributeError) as error:
        notes.append(f"контур корпуса встроенный: nav2_params.yaml не прочитан ({error})")
    try:
        params = yaml.safe_load((root / "controllers" / "controller_manager.yaml").read_text(encoding="utf-8"))
        drive = params["diff_drive_controller"]["ros__parameters"]
        radius = float(drive["wheel_radius"])
        separation = float(drive["wheel_separation"]) * float(drive.get("wheel_separation_multiplier", 1.0))
    except (OSError, KeyError, TypeError, ValueError) as error:
        notes.append(f"радиус и база колёс встроенные: controller_manager.yaml не прочитан ({error})")
    return Robot(footprint, radius, separation, rotation_center_x, str(root), tuple(notes))


def analyze(runs: Sequence[StepRun], poses: Sequence[PoseSample], wheels: Sequence[WheelSample], robot: Robot,
            lost: int = 0) -> dict:
    """Разбор всех шагов, подгонки и сводка (JSON-совместимый словарь)."""
    ordered_poses = sorted(poses, key=lambda pose: pose.t)
    ordered_wheels = sorted(wheels, key=lambda wheel: wheel.t)
    steps = [analyze_step(run, ordered_poses, ordered_wheels, robot.wheel_radius) for run in runs]
    good = [step for step in steps if step["ok"]]
    linear = [step for step in good if step["kind"] == "linear"]
    angular = [step for step in good if step["kind"] == "angular"]
    fit_linear = fit_line([(step["command"], step["icp_v"]) for step in linear])
    fit_angular = fit_line([(step["command"], step["icp_w"]) for step in angular])
    erpm = [step["erpm_over_icp"] for step in linear if step.get("erpm_over_icp") is not None]
    bases = [step["wheel_base"] for step in angular if step.get("wheel_base") is not None]
    lateral = [step["lateral_deg"] for step in linear if step.get("lateral_deg") is not None]
    warnings: List[str] = list(robot.notes)
    if lost:
        warnings.append(f"ICP терял позу {lost} раз: шаги с потерей могли кончиться по колёсам или по сроку")
    for step in steps:
        if not step["ok"]:
            warnings.append(f"{step['kind']} {step['command']:+g}: не разобран — {step.get('why', '?')}")
        elif step["end"] != "цель по ICP":
            warnings.append(f"{step['kind']} {step['command']:+g}: кончился — {step['end']} "
                            f"(прогресс {step['progress']:.3f} из {step['target']:.3f})")
    result: dict = {
        "ok": bool(steps) and len(good) == len(steps),
        "steps": steps,
        "fit": {"linear": fit_linear, "angular": fit_angular},
        "erpm_over_icp": {
            "mean": round(sum(erpm) / len(erpm), 3) if erpm else None,
            "min": min(erpm) if erpm else None,
            "max": max(erpm) if erpm else None,
        },
        "wheel_base": {
            "mean": round(sum(bases) / len(bases), 3) if bases else None,
            "config": robot.wheel_separation,
        },
        "lateral_deg": round(sum(lateral) / len(lateral), 2) if lateral else None,
        "config": robot.source,
        "warnings": warnings,
    }
    result["summary"] = summary(result)
    return result


def summary(result: dict) -> str:
    """Одна строка: подгонки, eRPM/ICP, база колёс, уход вбок."""
    parts: List[str] = []
    fit = result["fit"]["linear"]
    if fit:
        parts.append(f"ход: настоящая = {fit['a']:+.3f} + {fit['b']:.3f}·команда м/с (по {fit['points']} шагам, "
                     f"невязка {fit['rms']:.3f})")
    fit = result["fit"]["angular"]
    if fit:
        parts.append(f"разворот: {fit['a']:+.3f} + {fit['b']:.3f}·команда рад/с ({fit['points']} шагов)")
    erpm = result["erpm_over_icp"]
    if erpm["mean"] is not None:
        parts.append(f"eRPM/ICP на ходу {erpm['mean']:.3f} ({erpm['min']:.3f}…{erpm['max']:.3f})")
    base = result["wheel_base"]
    if base["mean"] is not None:
        parts.append(f"база колёс по eRPM {base['mean']:.3f} м (в конфиге {base['config']:g})")
    if result["lateral_deg"] is not None:
        parts.append(f"уход вбок по ICP на ходу {result['lateral_deg']:+.1f}°")
    good = sum(1 for step in result["steps"] if step["ok"])
    parts.append(f"разобрано шагов {good} из {len(result['steps'])}")
    return "; ".join(parts)


# ── Запись и файлы ───────────────────────────────────────────────────────────


def save_recording(path: str, runs: Sequence[StepRun], poses: Sequence[PoseSample], wheels: Sequence[WheelSample],
                   lost: int, meta: Dict[str, object]) -> None:
    data = {
        "format": FORMAT,
        "meta": meta,
        "lost": lost,
        "steps": [[run.step.kind, run.step.command, run.step.target, run.step.timeout_s, run.t_start, run.t_end,
                   run.reason, run.progress] for run in runs],
        "poses": [[pose.t, pose.x, pose.y, pose.yaw] for pose in poses],
        "wheels": [[wheel.t, wheel.left_rate, wheel.right_rate, wheel.left_angle, wheel.right_angle]
                   for wheel in wheels],
    }
    Path(path).write_text(json.dumps(data), encoding="utf-8")


def load_recording(path: str) -> Tuple[List[StepRun], List[PoseSample], List[WheelSample], int, Dict[str, object]]:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if data.get("format") != FORMAT:
        raise ValueError(f"{path}: не запись drive_calibration (format={data.get('format')!r})")
    runs = []
    for kind, command, target, timeout_s, t_start, t_end, reason, progress in data["steps"]:
        runs.append(StepRun(Step(str(kind), float(command), float(target), float(timeout_s)), float(t_start),
                            float(t_end), str(reason), float(progress)))
    poses = [PoseSample(*map(float, row)) for row in data["poses"]]
    wheels = [WheelSample(*map(float, row)) for row in data["wheels"]]
    return runs, poses, wheels, int(data.get("lost", 0)), dict(data.get("meta", {}))


# ── ROS ──────────────────────────────────────────────────────────────────────


def run_measure(arguments: argparse.Namespace, ros_arguments: Sequence[str]) -> int:
    """Проверка места, прогон шагов, запись и разбор. Печатает JSON."""
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from sensor_msgs.msg import JointState, LaserScan
    import tf2_ros

    robot = load_robot(arguments.config_dir)
    stopping: List[int] = []
    rclpy.init(args=list(ros_arguments), signal_handler_options=SignalHandlerOptions.NO)
    for number in (signal.SIGTERM, signal.SIGINT):
        signal.signal(number, lambda signum, _frame: stopping.append(signum))
    node = Node(f"{PROCESS_NAME}_measure")
    tf_buffer = tf2_ros.Buffer()
    tf2_ros.TransformListener(tf_buffer, node)
    poses: List[PoseSample] = []
    wheels: List[WheelSample] = []
    still: List[Tuple[float, float]] = []
    scans: List[LaserScan] = []
    lost = [0]
    last_pose_wall = [0.0]

    def on_icp(message: Odometry) -> None:
        orientation = message.pose.pose.orientation
        norm = math.sqrt(orientation.x ** 2 + orientation.y ** 2 + orientation.z ** 2 + orientation.w ** 2)
        if message.pose.covariance[0] >= LOST_COVARIANCE or norm < 0.5:
            lost[0] += 1
            return
        yaw = yaw_from_quaternion(orientation.x, orientation.y, orientation.z, orientation.w)
        if poses:
            yaw = poses[-1].yaw + math.remainder(yaw - poses[-1].yaw, 2.0 * math.pi)
        position = message.pose.pose.position
        poses.append(PoseSample(Time.from_msg(message.header.stamp).nanoseconds / 1e9, position.x, position.y, yaw))
        last_pose_wall[0] = time.time()

    def on_joints(message: JointState) -> None:
        means = side_means(message.name, message.position, message.velocity)
        if means is not None:
            wheels.append(WheelSample(Time.from_msg(message.header.stamp).nanoseconds / 1e9, *means))

    def on_wheel_odom(message: Odometry) -> None:
        still.append((message.twist.twist.linear.x, message.twist.twist.angular.z))
        del still[:-5]

    node.create_subscription(Odometry, arguments.odom_topic, on_icp, 50)
    node.create_subscription(JointState, arguments.joints_topic, on_joints, 100)
    node.create_subscription(Odometry, arguments.wheel_odom_topic, on_wheel_odom, 20)
    node.create_subscription(LaserScan, arguments.scan_topic, scans.append, qos_profile_sensor_data)
    publisher = node.create_publisher(Twist, arguments.cmd_topic, 10)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def send(linear: float, angular: float) -> None:
        message = Twist()
        message.linear.x = float(linear)
        message.angular.z = float(angular)
        publisher.publish(message)

    plan: Optional[DrivePlan] = None
    refused = ""
    notes: List[str] = []
    meta: Dict[str, object] = {"odom_topic": arguments.odom_topic, "joints_topic": arguments.joints_topic,
                               "cmd_topic": arguments.cmd_topic, "distance": arguments.distance,
                               "angle_deg": arguments.angle, "backward_first": arguments.backward_first}
    try:
        wait_until = time.monotonic() + DATA_WAIT_S
        while not stopping and time.monotonic() < wait_until and not (poses and wheels and scans and still):
            executor.spin_once(timeout_sec=0.05)
        room: Optional[Clearance] = None
        if scans:
            scan = scans[-1]
            try:
                transform = tf_buffer.lookup_transform(BASE_FRAME, scan.header.frame_id, Time())
                tx = transform.transform.translation.x
                ty = transform.transform.translation.y
                rotation = transform.transform.rotation
                tyaw = yaw_from_quaternion(rotation.x, rotation.y, rotation.z, rotation.w)
                points = []
                for index, distance in enumerate(scan.ranges):
                    if not math.isfinite(distance) or not scan.range_min <= distance <= scan.range_max:
                        continue
                    angle = scan.angle_min + index * scan.angle_increment + tyaw
                    points.append((tx + distance * math.cos(angle), ty + distance * math.sin(angle)))
                room = clearance(points, robot.footprint, robot.rotation_center_x or 0.0)
            except Exception as error:  # noqa: BLE001 — любая беда TF: места не знаем, не едем
                notes.append(f"TF {BASE_FRAME} ← {scan.header.frame_id}: {error}")
        if not poses or not wheels:
            refused = (f"прогон не начат: за {DATA_WAIT_S:g} с нет "
                       f"{'поз ICP ' + arguments.odom_topic if not poses else 'колёс ' + arguments.joints_topic}")
        elif room is None:
            refused = f"прогон не начат: место не проверено (нет скана {arguments.scan_topic} или TF)"
        elif still and (abs(still[-1][0]) > STILL_SPEED or abs(still[-1][1]) > STILL_RATE):
            refused = (f"прогон не начат: робот едет (v {still[-1][0]:+.2f} м/с, ω {still[-1][1]:+.2f} рад/с) — "
                       "сначала остановить")
        else:
            meta["clearance"] = {"front": room.front, "rear": room.rear, "spin": room.spin,
                                 "spin_radius": room.spin_radius, "points": room.points}
            linear_ok, angular_ok, space_notes = space_verdict(room, arguments.distance, not arguments.no_linear,
                                                               not arguments.no_angular, arguments.backward_first)
            notes += space_notes
            steps = build_steps(arguments.speeds if linear_ok else (), arguments.rates if angular_ok else (),
                                arguments.distance, math.radians(arguments.angle), arguments.backward_first)
            if not steps:
                refused = "прогон не начат: делать нечего — " + ("; ".join(space_notes) or "ход и разворот выключены")
            else:
                plan = DrivePlan(steps, arguments.settle, time.monotonic(), robot.wheel_radius)
                meta["steps_planned"] = len(steps)
                say(f"еду по шагам: {len(steps)} шагов, до {plan.total_s():.0f} с, вход {arguments.cmd_topic}; "
                    f"место: вперёд {room.front:.2f} м, назад {room.rear:.2f} м, круг углов {room.spin:+.2f} м")
                for note in space_notes:
                    say(note)
                period = 1.0 / DRIVE_RATE_HZ
                next_tick = time.monotonic()
                while not stopping:
                    executor.spin_once(timeout_sec=0.01)
                    now = time.monotonic()
                    if now < next_tick:
                        continue
                    next_tick = max(next_tick + period, now)
                    fresh = poses[-1] if poses and time.time() - last_pose_wall[0] < ICP_STALE_S else None
                    command = plan.command(now, time.time(), fresh, wheels[-1] if wheels else None)
                    if command is None:
                        break
                    send(*command)
        if refused:
            say(refused)
    finally:
        if plan is not None:
            # Ноль несколько раз: twist_mux отдаёт вход по сроку 1,0 с, а стоять робот должен сразу.
            for _ in range(5):
                send(0.0, 0.0)
                time.sleep(0.05)
        try:
            node.destroy_node()
        finally:
            rclpy.try_shutdown()

    runs = plan.runs if plan is not None else []
    if plan is not None and runs and runs[-1].t_end == 0.0:
        runs[-1].t_end, runs[-1].reason = time.time(), "остановлено сигналом"
    if arguments.save:
        save_recording(arguments.save, runs, poses, wheels, lost[0], meta)
        say(f"запись: {arguments.save}")
    result = analyze(runs, poses, wheels, robot, lost=lost[0])
    result["warnings"] = notes + result["warnings"]
    if refused:
        result["warnings"].insert(0, refused)
        result["ok"] = False
    if "clearance" in meta:
        result["clearance"] = {key: (round(value, 3) if isinstance(value, float) and math.isfinite(value) else value)
                               for key, value in dict(meta["clearance"]).items()}
    if plan is not None and runs and all(abs(run.progress) < 0.01 for run in runs):
        result["warnings"].append("команда ушла, а робот стоял: вход глушат замки twist_mux (/joystick_lock — пульт "
                                  "вооружён, /teleop_lock), сторож (cmd_vel_emergency) или пульт; либо diff_drive не "
                                  "активен")
    if stopping:
        result["warnings"].append("остановлено сигналом до конца плана: разбор по записанному")
    print(json.dumps(result, ensure_ascii=False, indent=1), flush=True)
    if refused or not poses:
        return 2
    return 0 if result["ok"] else 1


def _values(text: str) -> Tuple[float, ...]:
    try:
        values = tuple(float(item) for item in text.split(",") if item.strip())
    except ValueError as error:
        raise argparse.ArgumentTypeError(f"список через запятую: {error}") from error
    if not values or any(value <= 0.0 for value in values):
        raise argparse.ArgumentTypeError("значения больше нуля")
    return values


def main(argv: Optional[Sequence[str]] = None) -> int:
    raw = list(sys.argv[1:] if argv is None else argv)
    ros_arguments: List[str] = []
    if "--ros-args" in raw:
        split = raw.index("--ros-args")
        raw, ros_arguments = raw[:split], raw[split:]
    parser = argparse.ArgumentParser(description="Как привод исполняет команду скорости: ход и разворот (#6302)")
    commands = parser.add_subparsers(dest="command", required=True)
    measure = commands.add_parser("measure", help="проверить место, проехать шаги, разобрать, JSON")
    measure.add_argument("--speeds", type=_values, default=DEFAULT_SPEEDS, help="скорости хода через запятую, м/с")
    measure.add_argument("--rates", type=_values, default=DEFAULT_RATES,
                         help="скорости разворота через запятую, рад/с")
    measure.add_argument("--distance", type=float, default=DEFAULT_DISTANCE, help="ход в каждую сторону по ICP, м")
    measure.add_argument("--angle", type=float, default=DEFAULT_ANGLE_DEG, help="разворот в каждую сторону, град")
    measure.add_argument("--settle", type=float, default=DEFAULT_SETTLE_S, help="стоять до, между и после, с")
    measure.add_argument("--backward-first", action="store_true",
                         help="ход начинать назад (сзади свободно, впереди тесно); к старту возвращается")
    measure.add_argument("--no-linear", action="store_true", help="без хода, только разворот")
    measure.add_argument("--no-angular", action="store_true", help="без разворота, только ход")
    measure.add_argument("--odom-topic", default=DEFAULT_ODOM_TOPIC, help="лидарная одометрия (nav_msgs/Odometry)")
    measure.add_argument("--joints-topic", default=DEFAULT_JOINTS_TOPIC, help="колёса (sensor_msgs/JointState)")
    measure.add_argument("--wheel-odom-topic", default=DEFAULT_WHEEL_ODOM_TOPIC,
                         help="одометрия diff_drive: робот стоит ли перед прогоном")
    measure.add_argument("--scan-topic", default=DEFAULT_SCAN_TOPIC, help="скан для проверки места")
    measure.add_argument("--cmd-topic", default=DEFAULT_CMD_TOPIC, help="вход twist_mux (geometry_msgs/Twist)")
    measure.add_argument("--config-dir", default=DEFAULT_CONFIG_DIR, help="каталог конфига Main")
    measure.add_argument("--save", default="", help="сохранить запись в JSON (для analyze)")
    analysis = commands.add_parser("analyze", help="разобрать сохранённую запись, JSON")
    analysis.add_argument("recording", help="файл из measure --save")
    analysis.add_argument("--config-dir", default=DEFAULT_CONFIG_DIR, help="каталог конфига Main")
    commands.add_parser("selftest", help="код 0, если ROS-часть запустится")
    arguments = parser.parse_args(raw)

    if arguments.command == "selftest":
        try:
            import rclpy  # noqa: F401
            import tf2_ros  # noqa: F401
            from geometry_msgs.msg import Twist as _twist  # noqa: F401
            from nav_msgs.msg import Odometry as _odometry  # noqa: F401
            from sensor_msgs.msg import JointState as _joints, LaserScan as _scan  # noqa: F401
        except ImportError as error:
            say(f"ROS-часть не запустится: {error}")
            return 1
        return 0
    if arguments.command == "analyze":
        runs, poses, wheels, lost, _meta = load_recording(arguments.recording)
        result = analyze(runs, poses, wheels, load_robot(arguments.config_dir), lost=lost)
        print(json.dumps(result, ensure_ascii=False, indent=1), flush=True)
        if not poses or not runs:
            return 2
        return 0 if result["ok"] else 1
    if any(speed > MAX_SPEED for speed in arguments.speeds):
        parser.error(f"--speeds: не больше {MAX_SPEED:g} м/с")
    if any(rate > MAX_RATE for rate in arguments.rates):
        parser.error(f"--rates: не больше {MAX_RATE:g} рад/с")
    if not 0.0 < arguments.distance <= MAX_DISTANCE:
        parser.error(f"--distance: от 0 до {MAX_DISTANCE:g} м")
    if not 0.0 < arguments.angle <= MAX_ANGLE_DEG:
        parser.error(f"--angle: от 0 до {MAX_ANGLE_DEG:g}°")
    if arguments.settle < 0.0:
        parser.error("--settle не меньше нуля")
    if arguments.no_linear and arguments.no_angular:
        parser.error("--no-linear и --no-angular вместе: делать нечего")
    return run_measure(arguments, ros_arguments)


if __name__ == "__main__":
    sys.exit(main())
