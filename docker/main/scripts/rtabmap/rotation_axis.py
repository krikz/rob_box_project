#!/usr/bin/env python3
"""rotation_axis — где у робота ось разворота на месте: замер по лидарной одометрии (#6629, #6302).

Сторож (``spin_stop_m`` 0,10 м, ``src/rob_box_teleop/rob_box_teleop/proximity.py``), DWB (ObstacleFootprint) и
``Spin`` Nav2 считают разворот вокруг ``base_footprint``. У скид-стира ось там, куда её ставит трение колёс: в Gazebo
она на 0,146 м позади базы (Кузнец, 27 отрезков из 12 прогонов ``dead_end``, доска KEK 19:11Z 20.12.2026). Тогда
передние углы корпуса ходят по радиусу 0,544 м, а не 0,431, и путь угла до стопа сторожа
``r·(ω·t + ω²/(2·α))`` при 0,6 рад/с — 0,124 м против ``spin_stop_m`` 0,10. На роботе ось не мерена, а от неё
зависит, оставлять ли ``max_vel_theta`` 0,6 (доска KEK, Штурман 19:19Z 20.12.2026). Скрипт мерит её на полу.

Как считается. Ось — точка корпуса ``a = (a_x, a_y)`` в ``base_footprint``, которая при развороте стоит на месте.
Поза базы по ICP (``/odom``, кадр ``icp_odom``) тогда ``p_i = C − R(θ_i)·a``, где ``C`` — эта точка на полу.
Неизвестные линейные. Центр ``C`` свой на каждом отрезке разворота (между отрезками робот может сдвинуться), ось
одна. ``C`` исключается средним по отрезку, и МНК даёт ось в закрытом виде (``fit_axis``), без numpy. Невязка
(RMS) — качество: ось гуляла по полу или поза ICP дрожит. σ оси — из невязки и разброса курса: при том же шуме
дуга 60° даёт σ втрое с лишним больше на позу, чем полный оборот, а короткую дугу сильнее сбивает дрейф оси.
Поэтому годный замер — не меньше 270° курса на разворотах (``OK_MIN_SPAN_DEG``).

Отрезки разворота выбираются по колёсной одометрии (``/diff_drive_controller/odom``): ``|ω| ≥ 0,15`` рад/с и
``|v| ≤ 0,02`` м/с, направление — знак ``ω``. У робота ``open_loop: true``: там команда после ограничителя
``diff_drive``, а не замер колёс, — для отбора это и нужно. Заодно — отношение курса ICP к колёсному на тех же
отрезках: при ``open_loop`` это «сколько робот повернул от заказанного», проверка ``wheel_separation`` (0,67
с 21.12.2026, #6733; до того 1,11): поправленное значение — ``wheel_separation / отношение`` (при ``open_loop: false`` —
та же формула).

Точность — не лучше положения лидара в URDF: ICP переводит движение лидара в ``base_footprint`` через это звено,
и ошибка звена входит в ось целиком.

Использование (робот на полу, вокруг корпуса свободно ≥ 0,5 м; крутить робота — только со словом Штурмана и при
владельце)::

    rotation_axis.py measure [--seconds 60] [--save /tmp/axis.json]    # слушает, крутит оператор с пульта
    rotation_axis.py measure --drive 0.3 [--turns 1.25] [--directions +-] [--cmd-topic /cmd_vel_web] \
                             [--save /tmp/axis.json]                     # крутит сам: оборот туда и обратно
    rotation_axis.py analyze /tmp/axis.json [--spin-stop 0.10 ...]       # пересчёт записанного без ROS
    rotation_axis.py selftest                                            # код 0, если ROS-часть запустится

С ``--drive`` скрипт сам шлёт ``Twist`` во вход twist_mux (``/cmd_vel_web``, приоритет 50): сначала стоит
``--settle`` с, потом по каждому направлению крутит ``--drive`` рад/с, пока курс по ICP не уйдёт на ``--turns``
оборотов (или не выйдет срок), и снова стоит. Сторож (``cmd_vel_emergency``, 255) и пульт (100) главнее; замки
twist_mux (``/joystick_lock`` — пульт вооружён, ``/teleop_lock``) этот вход глушат — тогда робот стоит, и скрипт
так и пишет. Скрипт убит — twist_mux перестаёт слушать вход через 1,0 с, ``diff_drive`` тормозит по своему
сроку команды.

На плате — через ``ros_tool.sh`` (``-t`` с запасом: 0,3 рад/с × 1,25 оборота в обе стороны — около минуты)::

    docker exec rtabmap /ros_scripts/ros_tool.sh -t 120 python3 /scripts/rotation_axis.py measure --drive 0.3 \
        --save /tmp/rotation_axis_03.json
    docker cp rtabmap:/tmp/rotation_axis_03.json .

Вывод — JSON: ось (``axis``: ``x_m`` вдоль корпуса, ``−`` — позади базы; ``y_m`` вбок), то же по направлениям,
отрезки, отношение курса, радиус угла корпуса вокруг оси и скорость разворота, до которой сторож успевает
(``spin_safety``), и строка ``summary``. ``rotation_center_x.measured`` — значение для ключа ``rotation_center_x``
в ``nav2_params.yaml`` рядом с ``footprint`` (#6629: оттуда ось берут сторож и ``turn_in_place``), ``config`` —
что там записано сейчас. Код 0 — замер годен (``ok``), 1 — нет, 2 — данных нет или кручение не начато.

Тот же замер в симе по правде Gazebo — ``rob_box_sim.turn_calibration.rotation_center`` (по парам поз, #4377):
ось −0,144 м, задняя ось (``docs/research/2026-11-05-nav2-hil-tuning.md``).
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

PROCESS_NAME = "rotation_axis"

DEFAULT_ODOM_TOPIC = "/odom"
DEFAULT_WHEEL_ODOM_TOPIC = "/diff_drive_controller/odom"
#: Вход twist_mux «Web UI» (приоритет 50, срок 1,0 с): пульт (100) и сторож (255) главнее.
DEFAULT_CMD_TOPIC = "/cmd_vel_web"
#: Конфиг в контейнере rtabmap: ``./config:/config:ro`` (docker/main/docker-compose.yaml).
DEFAULT_CONFIG_DIR = "/config"

#: Отбор отрезков разворота по колёсной одометрии.
MIN_SPIN_RATE = 0.15  # рад/с
MAX_SPIN_SPEED = 0.02  # м/с
#: Поза ICP и состояние колёс — одно мгновение, если штампы ближе этого, с (колёса 50 Гц).
WHEEL_MATCH_S = 0.10
#: Разрыв в позах ICP длиннее этого рвёт отрезок, с (ICP 10 Гц).
MAX_GAP_S = 0.5
MIN_SEGMENT_SAMPLES = 10
#: Свой разбор у отрезка — с дуги не меньше этой, град: на меньшей ось с центром почти не различимы.
SEGMENT_FIT_MIN_SPAN_DEG = 120.0

#: Годный замер: курс на разворотах всего не меньше, σ оси и невязка не больше.
OK_MIN_SPAN_DEG = 270.0
OK_MAX_SIGMA_M = 0.010
OK_MAX_RMS_M = 0.020
#: Оси по направлениям расходятся больше этого — предупреждение, м.
DIRECTION_MISMATCH_M = 0.03

#: Стоп сторожа на развороте (``proximity.Thresholds.spin_stop_m``), м.
DEFAULT_SPIN_STOP_M = 0.10
#: Запаздывание стопа 0,18 с (скан 0,10 + такт сторожа 0,05 + цикл CM 0,02 + транспорт) и отклик привода 0,10 с
#: (допущение, не мерено) — разбор торможения, доска KEK 19:03Z 20.12.2026.
DEFAULT_REACTION_S = 0.28
#: Скорости разворота, для которых печатается путь угла до стопа: замер 0,3/0,5 и ``max_vel_theta`` 0,6.
DEFAULT_CHECK_RATES = (0.3, 0.5, 0.6)

#: Запасные значения, если конфиг не прочитан: footprint local_costmap (nav2_params.yaml), diff_drive
#: (controllers/controller_manager.yaml). В выводе тогда предупреждение.
FALLBACK_FOOTPRINT: Tuple[Tuple[float, float], ...] = (
    (0.3064, 0.3025),
    (0.3064, -0.3025),
    (-0.3036, -0.3025),
    (-0.3036, 0.3025),
)
FALLBACK_WHEEL_SEPARATION = 0.67
FALLBACK_DECEL = 3.0
NAV2_FOOTPRINT_PATH = ("local_costmap", "local_costmap", "ros__parameters", "footprint")
#: Ось разворота робота в том же разделе nav2_params, что и ``footprint`` (#6629, доска KEK 19:27Z 20.12.2026):
#: оттуда её берут сторож и ``turn_in_place``. Замер даёт значение для этого ключа.
ROTATION_CENTER_KEY = "rotation_center_x"
#: Ось вбок дальше этого — предупреждение: борта тянут по-разному, а ключа для ``y`` нет, м.
LATERAL_WARN_M = 0.02

#: Кручение (``--drive``).
DRIVE_RATE_HZ = 20.0
MAX_DRIVE_RATE = 1.0  # рад/с
MAX_TURNS = 3.0
DEFAULT_TURNS = 1.25
DEFAULT_SETTLE_S = 2.0
#: Срок кручения в одну сторону: заказанное время × запас + разгон и отставание ICP.
SPIN_TIMEOUT_FACTOR = 1.5
SPIN_TIMEOUT_EXTRA_S = 3.0
#: Перед кручением робот стоит: колёсная одометрия не быстрее этого.
STILL_SPEED = 0.02  # м/с
STILL_RATE = 0.05  # рад/с
#: Сколько ждать первых поз ICP и колёс перед кручением, с.
DATA_WAIT_S = 5.0

#: Ковариация, которой ``OdometryROS`` помечает пустую позу потерявшейся одометрии.
LOST_COVARIANCE = 9999.0


def say(message: str) -> None:
    print(f"[{PROCESS_NAME}] {message}", file=sys.stderr, flush=True)


# ── Данные ───────────────────────────────────────────────────────────────────


@dataclass(frozen=True)
class PoseSample:
    """Поза базы по ICP: штамп, с; положение, м; курс, рад."""

    t: float
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class WheelSample:
    """Колёсная одометрия: штамп, с; курс, рад; скорости корпуса из ``twist``, м/с и рад/с."""

    t: float
    yaw: float
    vx: float
    wz: float


@dataclass
class Segment:
    """Отрезок разворота в одну сторону: позы с курсом без скачков на ±π и |ω| в каждой."""

    direction: int  # +1 — против часовой (ω > 0), −1 — по часовой
    poses: List[PoseSample] = field(default_factory=list)
    rates: List[float] = field(default_factory=list)

    @property
    def yaw_span(self) -> float:
        return abs(self.poses[-1].yaw - self.poses[0].yaw) if self.poses else 0.0


@dataclass(frozen=True)
class AxisFit:
    """Ось разворота в ``base_footprint`` и качество подгонки. ``centers`` — точка оси на полу по отрезкам."""

    x: float
    y: float
    sigma: float
    rms: float
    max_residual: float
    samples: int
    yaw_span: float
    centers: Tuple[Tuple[float, float], ...]


@dataclass(frozen=True)
class Robot:
    """Что о роботе берётся из конфига: контур корпуса, ``wheel_separation``, торможение разворота ``diff_drive`` и
    записанная ось разворота ``rotation_center_x`` (рядом с ``footprint``, #6629; ``None`` — ключа нет)."""

    footprint: Tuple[Tuple[float, float], ...]
    wheel_separation: float
    decel: float
    source: str
    notes: Tuple[str, ...] = ()
    rotation_center_x: Optional[float] = None


def yaw_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def unwrap(angles: Sequence[float]) -> List[float]:
    """Курс без скачков на ±π: каждый следующий — ближайший к предыдущему из ``angle + 2πk``."""
    result: List[float] = []
    for angle in angles:
        if result:
            previous = result[-1]
            angle = previous + math.remainder(angle - previous, 2.0 * math.pi)
        result.append(angle)
    return result


def unwrapped_poses(poses: Sequence[PoseSample]) -> List[PoseSample]:
    ordered = sorted(poses, key=lambda pose: pose.t)
    yaws = unwrap([pose.yaw for pose in ordered])
    return [PoseSample(pose.t, pose.x, pose.y, yaw) for pose, yaw in zip(ordered, yaws)]


def unwrapped_wheels(wheels: Sequence[WheelSample]) -> List[WheelSample]:
    ordered = sorted(wheels, key=lambda wheel: wheel.t)
    yaws = unwrap([wheel.yaw for wheel in ordered])
    return [WheelSample(wheel.t, yaw, wheel.vx, wheel.wz) for wheel, yaw in zip(ordered, yaws)]


def nearest_wheel(wheels: Sequence[WheelSample], times: Sequence[float], t: float,
                  match_s: float = WHEEL_MATCH_S) -> Optional[WheelSample]:
    """Состояние колёс с ближайшим штампом, если он не дальше ``match_s``."""
    index = bisect.bisect_left(times, t)
    best: Optional[WheelSample] = None
    for candidate in (index - 1, index):
        if 0 <= candidate < len(wheels) and abs(wheels[candidate].t - t) <= match_s:
            if best is None or abs(wheels[candidate].t - t) < abs(best.t - t):
                best = wheels[candidate]
    return best


def wheel_yaw_at(wheels: Sequence[WheelSample], times: Sequence[float], t: float,
                 match_s: float = WHEEL_MATCH_S) -> Optional[float]:
    """Курс колёс на штамп ``t`` линейно между соседними выборками (курс уже без скачков). За краем записи — не
    дальше ``match_s``, по ``ω`` крайней выборки: последняя поза ICP бывает позже последней выборки колёс."""
    if not wheels or t < times[0] - match_s or t > times[-1] + match_s:
        return None
    if t <= times[0]:
        return wheels[0].yaw + wheels[0].wz * (t - times[0])
    if t >= times[-1]:
        return wheels[-1].yaw + wheels[-1].wz * (t - times[-1])
    index = bisect.bisect_left(times, t)
    if times[index] == t:
        return wheels[index].yaw
    before, after = wheels[index - 1], wheels[index]
    share = (t - before.t) / (after.t - before.t)
    return before.yaw + share * (after.yaw - before.yaw)


# ── Отбор и подгонка ─────────────────────────────────────────────────────────


def spinning_segments(poses: Sequence[PoseSample], wheels: Sequence[WheelSample],
                      min_rate: float = MIN_SPIN_RATE, max_speed: float = MAX_SPIN_SPEED,
                      max_gap_s: float = MAX_GAP_S, min_samples: int = MIN_SEGMENT_SAMPLES) -> List[Segment]:
    """Отрезки разворота на месте. С колёсной одометрией — по её ``ω`` и ``v`` на штамп позы; без неё — по курсу ICP
    (центральная разность, ``v`` не проверяется). Отрезок рвётся сменой знака ``ω``, выборкой вне отбора и разрывом
    в позах длиннее ``max_gap_s``; короче ``min_samples`` — отбрасывается."""
    ordered = unwrapped_poses(poses)
    wheel_list = sorted(wheels, key=lambda wheel: wheel.t)
    wheel_times = [wheel.t for wheel in wheel_list]
    segments: List[Segment] = []
    current: Optional[Segment] = None
    previous_t: Optional[float] = None
    for index, pose in enumerate(ordered):
        rate: Optional[float] = None
        if wheel_list:
            state = nearest_wheel(wheel_list, wheel_times, pose.t)
            if state is not None and abs(state.vx) <= max_speed:
                rate = state.wz
        elif 0 < index < len(ordered) - 1:
            before, after = ordered[index - 1], ordered[index + 1]
            if after.t > before.t:
                rate = (after.yaw - before.yaw) / (after.t - before.t)
        selected = rate is not None and abs(rate) >= min_rate
        direction = (1 if rate > 0 else -1) if selected else 0
        broken = (current is None or not selected or direction != current.direction
                  or (previous_t is not None and pose.t - previous_t > max_gap_s))
        if broken and current is not None:
            if len(current.poses) >= min_samples:
                segments.append(current)
            current = None
        if selected:
            if current is None:
                current = Segment(direction)
            current.poses.append(pose)
            current.rates.append(abs(rate))
        previous_t = pose.t
    if current is not None and len(current.poses) >= min_samples:
        segments.append(current)
    return segments


def fit_axis(segments: Sequence[Segment]) -> Optional[AxisFit]:
    """Ось разворота МНК: ``p_i = C_k − R(θ_i)·a``, центр ``C_k`` свой у отрезка ``k``, ось ``a`` общая.

    Центр при заданной оси — среднее ``p + R·a`` по отрезку, и невязка ``r_i = b_i + U_i·a``, где ``b_i = p_i − p̄``,
    ``U_i = R(θ_i) − R̄``. ``U = [[Δc, −Δs], [Δs, Δc]]`` (``Δc = cos θ_i − mean cos``, ``Δs`` так же), поэтому
    ``UᵀU = (Δc² + Δs²)·I`` и ``a = −Σ Uᵢᵀbᵢ / S``, ``S = Σ(Δc² + Δs²)``. σ оси: ``√(RSS / (2N − 2 − 2K) / S)``.
    """
    spread = 0.0
    along = 0.0
    across = 0.0
    prepared = []
    for segment in segments:
        count = len(segment.poses)
        if count == 0:
            continue
        mean_x = sum(pose.x for pose in segment.poses) / count
        mean_y = sum(pose.y for pose in segment.poses) / count
        mean_cos = sum(math.cos(pose.yaw) for pose in segment.poses) / count
        mean_sin = sum(math.sin(pose.yaw) for pose in segment.poses) / count
        rows = []
        for pose in segment.poses:
            dc = math.cos(pose.yaw) - mean_cos
            ds = math.sin(pose.yaw) - mean_sin
            bx = pose.x - mean_x
            by = pose.y - mean_y
            spread += dc * dc + ds * ds
            along += dc * bx + ds * by
            across += dc * by - ds * bx
            rows.append((dc, ds, bx, by))
        prepared.append((mean_x, mean_y, mean_cos, mean_sin, rows))
    if not prepared or spread <= 1e-12:
        return None
    axis_x = -along / spread
    axis_y = -across / spread
    squares = 0.0
    worst = 0.0
    samples = 0
    centers = []
    for mean_x, mean_y, mean_cos, mean_sin, rows in prepared:
        centers.append((mean_x + mean_cos * axis_x - mean_sin * axis_y, mean_y + mean_sin * axis_x + mean_cos * axis_y))
        for dc, ds, bx, by in rows:
            rx = bx + dc * axis_x - ds * axis_y
            ry = by + ds * axis_x + dc * axis_y
            residual = rx * rx + ry * ry
            squares += residual
            worst = max(worst, math.sqrt(residual))
            samples += 1
    freedom = 2 * samples - 2 - 2 * len(prepared)
    sigma = math.sqrt(squares / freedom / spread) if freedom > 0 else math.inf
    return AxisFit(
        x=axis_x,
        y=axis_y,
        sigma=sigma,
        rms=math.sqrt(squares / samples),
        max_residual=worst,
        samples=samples,
        yaw_span=sum(segment.yaw_span for segment in segments),
        centers=tuple(centers),
    )


def yaw_ratio(segments: Sequence[Segment], wheels: Sequence[WheelSample]) -> Optional[float]:
    """Курс ICP к курсу колёс на тех же отрезках: ``Σ|Δθ_icp| / Σ|Δψ_колёс|``. Нет колёс — ``None``."""
    wheel_list = unwrapped_wheels(wheels)
    times = [wheel.t for wheel in wheel_list]
    icp_total = 0.0
    wheel_total = 0.0
    for segment in segments:
        start = wheel_yaw_at(wheel_list, times, segment.poses[0].t)
        end = wheel_yaw_at(wheel_list, times, segment.poses[-1].t)
        if start is None or end is None:
            continue
        icp_total += segment.yaw_span
        wheel_total += abs(end - start)
    if wheel_total <= 1e-9:
        return None
    return icp_total / wheel_total


# ── Что это значит для сторожа ───────────────────────────────────────────────


def corner_radius(footprint: Sequence[Tuple[float, float]], axis_x: float, axis_y: float) -> float:
    """Радиус, по которому при развороте вокруг оси ходит дальний угол корпуса, м."""
    return max(math.hypot(x - axis_x, y - axis_y) for x, y in footprint)


def stop_travel(radius: float, rate: float, reaction_s: float, decel: float) -> float:
    """Путь угла корпуса от решения сторожа до остановки: запаздывание с прежней скоростью, потом торможение."""
    return radius * (rate * reaction_s + rate * rate / (2.0 * decel))


def max_safe_rate(radius: float, clearance: float, reaction_s: float, decel: float) -> float:
    """Скорость разворота, при которой путь угла до стопа равен ``clearance``: корень ``ω²/(2α) + ω·t = s/r``."""
    if radius <= 0.0 or clearance <= 0.0:
        return 0.0
    return decel * (-reaction_s + math.sqrt(reaction_s * reaction_s + 2.0 * clearance / (radius * decel)))


def load_robot(config_dir: Optional[str]) -> Robot:
    """Контур корпуса из ``nav2/nav2_params.yaml`` (local_costmap, тот же, что у сторожа), ``wheel_separation`` и
    торможение разворота из ``controllers/controller_manager.yaml``. Не прочитано — запасные значения и пометка."""
    notes: List[str] = []
    footprint = FALLBACK_FOOTPRINT
    separation = FALLBACK_WHEEL_SEPARATION
    decel = FALLBACK_DECEL
    if not config_dir:
        return Robot(footprint, separation, decel, "встроенные", ("конфиг не задан: контур и diff_drive встроенные",))
    root = Path(config_dir)
    try:
        import yaml
    except ImportError:
        return Robot(footprint, separation, decel, "встроенные", ("нет PyYAML: контур и diff_drive встроенные",))
    rotation_center_x: Optional[float] = None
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
        separation = float(drive["wheel_separation"]) * float(drive.get("wheel_separation_multiplier", 1.0))
        decel = abs(float(drive["angular.z.max_deceleration"]))
    except (OSError, KeyError, TypeError, ValueError) as error:
        notes.append(f"wheel_separation и торможение встроенные: controller_manager.yaml не прочитан ({error})")
    return Robot(footprint, separation, decel, str(root), tuple(notes), rotation_center_x)


# ── Сводка ───────────────────────────────────────────────────────────────────


def _fit_json(fit: Optional[AxisFit]) -> Optional[dict]:
    if fit is None:
        return None
    return {
        "x_m": round(fit.x, 4),
        "y_m": round(fit.y, 4),
        "sigma_m": round(fit.sigma, 4) if math.isfinite(fit.sigma) else None,
        "rms_m": round(fit.rms, 4),
        "max_residual_m": round(fit.max_residual, 4),
        "samples": fit.samples,
        "yaw_span_deg": round(math.degrees(fit.yaw_span), 1),
    }


def analyze(poses: Sequence[PoseSample], wheels: Sequence[WheelSample], robot: Robot, lost: int = 0,
            spin_stop: float = DEFAULT_SPIN_STOP_M, reaction_s: float = DEFAULT_REACTION_S,
            check_rates: Sequence[float] = DEFAULT_CHECK_RATES, min_rate: float = MIN_SPIN_RATE,
            max_speed: float = MAX_SPIN_SPEED) -> dict:
    """Весь разбор замера: ось, по направлениям, отрезки, отношение курса, запас сторожа. Словарь для JSON."""
    warnings: List[str] = list(robot.notes)
    if not wheels:
        warnings.append("нет колёсной одометрии: отрезки по курсу ICP, без проверки |v|; отношения курса нет")
    segments = spinning_segments(poses, wheels, min_rate=min_rate, max_speed=max_speed)
    fit = fit_axis(segments)
    by_direction = {
        name: fit_axis([segment for segment in segments if segment.direction == sign])
        for name, sign in (("ccw", 1), ("cw", -1))
    }
    wheel_list = unwrapped_wheels(wheels)
    wheel_times = [wheel.t for wheel in wheel_list]
    origin = min((pose.t for pose in poses), default=0.0)
    segment_rows = []
    first_center: Optional[Tuple[float, float]] = None
    for index, segment in enumerate(segments):
        row = {
            "direction": "ccw" if segment.direction > 0 else "cw",
            "start_s": round(segment.poses[0].t - origin, 2),
            "duration_s": round(segment.poses[-1].t - segment.poses[0].t, 2),
            "mean_rate": round(sum(segment.rates) / len(segment.rates), 3),
            "yaw_span_deg": round(math.degrees(segment.yaw_span), 1),
            "samples": len(segment.poses),
        }
        if fit is not None:
            center = fit.centers[index]
            if first_center is None:
                first_center = center
            row["center_shift_m"] = round(math.hypot(center[0] - first_center[0], center[1] - first_center[1]), 4)
        own = fit_axis([segment]) if math.degrees(segment.yaw_span) >= SEGMENT_FIT_MIN_SPAN_DEG else None
        if own is not None:
            row.update({"axis_x_m": round(own.x, 4), "axis_y_m": round(own.y, 4), "rms_m": round(own.rms, 4)})
        start = wheel_yaw_at(wheel_list, wheel_times, segment.poses[0].t)
        end = wheel_yaw_at(wheel_list, wheel_times, segment.poses[-1].t)
        if start is not None and end is not None and abs(end - start) > 1e-9:
            row["yaw_ratio"] = round(segment.yaw_span / abs(end - start), 3)
        segment_rows.append(row)

    ratios = {name: yaw_ratio([segment for segment in segments if segment.direction == sign], wheels)
              for name, sign in (("ccw", 1), ("cw", -1))}
    ratio = yaw_ratio(segments, wheels)
    ratio_json = None
    if ratio is not None:
        ratio_json = {
            "all": round(ratio, 3),
            "ccw": round(ratios["ccw"], 3) if ratios["ccw"] is not None else None,
            "cw": round(ratios["cw"], 3) if ratios["cw"] is not None else None,
            "wheel_separation": robot.wheel_separation,
            "wheel_separation_suggested": round(robot.wheel_separation / ratio, 3),
        }

    axis_x, axis_y = (fit.x, fit.y) if fit is not None else (0.0, 0.0)
    radius = corner_radius(robot.footprint, axis_x, axis_y)
    radius_base = corner_radius(robot.footprint, 0.0, 0.0)
    safety = {
        "axis_from": "замер" if fit is not None else "base_footprint (замера нет)",
        "corner_radius_m": round(radius, 4),
        "corner_radius_about_base_m": round(radius_base, 4),
        "spin_stop_m": spin_stop,
        "reaction_s": reaction_s,
        "decel_rad_s2": robot.decel,
        "max_rate": round(max_safe_rate(radius, spin_stop, reaction_s, robot.decel), 3),
        "max_rate_about_base": round(max_safe_rate(radius_base, spin_stop, reaction_s, robot.decel), 3),
        "at": [
            {
                "rate": rate,
                "corner_speed_mps": round(radius * rate, 3),
                "travel_m": round(stop_travel(radius, rate, reaction_s, robot.decel), 4),
                "margin_m": round(spin_stop - stop_travel(radius, rate, reaction_s, robot.decel), 4),
            }
            for rate in check_rates
        ],
    }

    span_deg = math.degrees(fit.yaw_span) if fit is not None else 0.0
    if fit is None:
        warnings.append(
            f"нет отрезков разворота: нужно |ω| ≥ {min_rate:g} рад/с и |v| ≤ {max_speed:g} м/с по колёсной одометрии "
            f"не меньше {MIN_SEGMENT_SAMPLES} поз ICP подряд"
        )
    else:
        if span_deg < OK_MIN_SPAN_DEG:
            warnings.append(f"курс на разворотах {span_deg:.0f}° меньше {OK_MIN_SPAN_DEG:.0f}°: крутить дольше")
        if not math.isfinite(fit.sigma) or fit.sigma > OK_MAX_SIGMA_M:
            warnings.append(f"σ оси больше {OK_MAX_SIGMA_M * 1000:.0f} мм: мало курса или ICP дрожит")
        if fit.rms > OK_MAX_RMS_M:
            warnings.append(
                f"невязка {fit.rms * 1000:.0f} мм больше {OK_MAX_RMS_M * 1000:.0f}: ось гуляла по полу "
                "(пробуксовка, неровный пол, ковёр) или ICP дрожит"
            )
        if abs(fit.y) > LATERAL_WARN_M:
            warnings.append(f"ось смещена вбок на {fit.y * 1000:+.0f} мм: борта тянут по-разному (давление в шинах, "
                            "износ, груз сбоку); у ключа оси только x")
        both = by_direction["ccw"], by_direction["cw"]
        if all(item is not None for item in both):
            gap = math.hypot(both[0].x - both[1].x, both[0].y - both[1].y)
            if gap > DIRECTION_MISMATCH_M:
                warnings.append(f"оси по направлениям расходятся на {gap * 1000:.0f} мм: трение бортов разное")
    if lost:
        warnings.append(f"ICP терялась: {lost} пустых поз пропущено")
    ok = bool(fit is not None and span_deg >= OK_MIN_SPAN_DEG and math.isfinite(fit.sigma)
              and fit.sigma <= OK_MAX_SIGMA_M and fit.rms <= OK_MAX_RMS_M)

    if fit is not None:
        summary = (
            f"ось разворота: {fit.x:+.3f} м вдоль корпуса, {fit.y:+.3f} м вбок от base_footprint "
            f"(σ {fit.sigma * 1000:.1f} мм, невязка {fit.rms * 1000:.1f} мм, курс {span_deg:.0f}°); "
            f"дальний угол корпуса на {radius:.3f} м (вокруг базы {radius_base:.3f}); "
            f"сторож (spin_stop_m {spin_stop:.2f}) успевает до {safety['max_rate']:.2f} рад/с"
        )
        configured = ("нет ключа: сторож берёт 0" if robot.rotation_center_x is None
                      else f"сейчас {robot.rotation_center_x:g}")
        summary += f"; в nav2_params {ROTATION_CENTER_KEY}: {fit.x:.3f} ({configured})"
        if ratio is not None:
            summary += (f"; курс ICP/колёса {ratio:.3f} → wheel_separation "
                        f"{robot.wheel_separation / ratio:.3f} (сейчас {robot.wheel_separation:g})")
    else:
        summary = "ось не найдена: отрезков разворота нет"
    return {
        "ok": ok,
        "summary": summary,
        "samples": {
            "icp": len(poses),
            "icp_lost": lost,
            "wheel": len(wheels),
            "spinning": sum(len(segment.poses) for segment in segments),
            "segments": len(segments),
        },
        "axis": _fit_json(fit),
        ROTATION_CENTER_KEY: {
            "measured": round(fit.x, 3) if fit is not None else None,
            "config": robot.rotation_center_x,
        },
        "by_direction": {name: _fit_json(item) for name, item in by_direction.items()},
        "segments": segment_rows,
        "yaw_ratio": ratio_json,
        "spin_safety": safety,
        "config": robot.source,
        "warnings": warnings,
    }


# ── Кручение ─────────────────────────────────────────────────────────────────


def parse_directions(text: str) -> List[int]:
    if not text or any(character not in "+-" for character in text):
        raise ValueError(f"--directions: строка из «+» и «-», получено {text!r}")
    return [1 if character == "+" else -1 for character in text]


class SpinPlan:
    """Расписание ``--drive``: стоять ``settle_s``, потом по каждому направлению крутить ``rate`` рад/с, пока курс
    по ICP не уйдёт на ``turns`` оборотов или не выйдет срок, и снова стоять ``settle_s``.

    ``command(now, yaw)`` — угловая скорость на этот такт (0 — стоять), ``None`` — план кончился. ``yaw`` —
    последний курс ICP без скачков (или ``None``, пока поз нет); ``now`` — монотонные часы, с.
    """

    def __init__(self, rate: float, turns: float, directions: Sequence[int], settle_s: float, start: float) -> None:
        self.rate = abs(rate)
        self.target = turns * 2.0 * math.pi
        spin_timeout = self.target / self.rate * SPIN_TIMEOUT_FACTOR + SPIN_TIMEOUT_EXTRA_S
        self.phases: List[Tuple[int, float]] = [(0, settle_s)]
        for direction in directions:
            self.phases += [(direction, spin_timeout), (0, settle_s)]
        self.index = 0
        self.phase_start = start
        self.yaw_start: Optional[float] = None
        self.timed_out: List[int] = []
        self.turned: List[float] = []

    def _advance(self, now: float) -> None:
        self.index += 1
        self.phase_start = now
        self.yaw_start = None

    def command(self, now: float, yaw: Optional[float]) -> Optional[float]:
        while self.index < len(self.phases):
            direction, duration = self.phases[self.index]
            if direction == 0:
                if now - self.phase_start < duration:
                    return 0.0
                self._advance(now)
                continue
            if self.yaw_start is None and yaw is not None:
                self.yaw_start = yaw
            turned = direction * (yaw - self.yaw_start) if yaw is not None and self.yaw_start is not None else 0.0
            if turned >= self.target:
                self.turned.append(turned)
                self._advance(now)
                continue
            if now - self.phase_start >= duration:
                self.timed_out.append(direction)
                self.turned.append(turned)
                self._advance(now)
                continue
            return direction * self.rate
        return None

    def total_s(self) -> float:
        return sum(duration for _direction, duration in self.phases)


# ── Запись и файлы ───────────────────────────────────────────────────────────


def save_recording(path: str, poses: Sequence[PoseSample], wheels: Sequence[WheelSample], lost: int,
                   meta: Dict[str, object]) -> None:
    data = {
        "format": "rotation_axis/1",
        "meta": meta,
        "lost": lost,
        "poses": [[pose.t, pose.x, pose.y, pose.yaw] for pose in poses],
        "wheels": [[wheel.t, wheel.yaw, wheel.vx, wheel.wz] for wheel in wheels],
    }
    Path(path).write_text(json.dumps(data), encoding="utf-8")


def load_recording(path: str) -> Tuple[List[PoseSample], List[WheelSample], int, Dict[str, object]]:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if data.get("format") != "rotation_axis/1":
        raise ValueError(f"{path}: не запись rotation_axis (format={data.get('format')!r})")
    poses = [PoseSample(*map(float, row)) for row in data["poses"]]
    wheels = [WheelSample(*map(float, row)) for row in data["wheels"]]
    return poses, wheels, int(data.get("lost", 0)), dict(data.get("meta", {}))


def run_measure(arguments: argparse.Namespace, ros_arguments: Sequence[str]) -> int:
    """Запись поз ICP и колёс (и кручение с ``--drive``), потом разбор. Печатает JSON."""
    import rclpy
    from nav_msgs.msg import Odometry as OdometryMessage
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time

    stopping: List[int] = []
    rclpy.init(args=list(ros_arguments), signal_handler_options=SignalHandlerOptions.NO)
    for number in (signal.SIGTERM, signal.SIGINT):
        signal.signal(number, lambda signum, _frame: stopping.append(signum))
    node = Node(f"{PROCESS_NAME}_measure")
    poses: List[PoseSample] = []
    wheels: List[WheelSample] = []
    lost = [0]
    icp_yaw: List[Optional[float]] = [None]

    def on_icp(message: OdometryMessage) -> None:
        orientation = message.pose.pose.orientation
        norm = math.sqrt(orientation.x ** 2 + orientation.y ** 2 + orientation.z ** 2 + orientation.w ** 2)
        if message.pose.covariance[0] >= LOST_COVARIANCE or norm < 0.5:
            lost[0] += 1
            return
        yaw = yaw_from_quaternion(orientation.x, orientation.y, orientation.z, orientation.w)
        if icp_yaw[0] is not None:
            yaw = icp_yaw[0] + math.remainder(yaw - icp_yaw[0], 2.0 * math.pi)
        icp_yaw[0] = yaw
        position = message.pose.pose.position
        stamp = Time.from_msg(message.header.stamp).nanoseconds / 1e9
        poses.append(PoseSample(stamp, position.x, position.y, yaw))

    def on_wheel(message: OdometryMessage) -> None:
        orientation = message.pose.pose.orientation
        stamp = Time.from_msg(message.header.stamp).nanoseconds / 1e9
        wheels.append(WheelSample(stamp, yaw_from_quaternion(orientation.x, orientation.y, orientation.z,
                                                             orientation.w),
                                  message.twist.twist.linear.x, message.twist.twist.angular.z))

    node.create_subscription(OdometryMessage, arguments.odom_topic, on_icp, 50)
    node.create_subscription(OdometryMessage, arguments.wheel_odom_topic, on_wheel, 100)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    plan: Optional[SpinPlan] = None
    refused = ""
    meta: Dict[str, object] = {"odom_topic": arguments.odom_topic, "wheel_odom_topic": arguments.wheel_odom_topic}
    try:
        if arguments.drive:
            from geometry_msgs.msg import Twist

            publisher = node.create_publisher(Twist, arguments.cmd_topic, 10)

            def send(rate: float) -> None:
                message = Twist()
                message.angular.z = float(rate)
                publisher.publish(message)

            wait_until = time.monotonic() + DATA_WAIT_S
            while not stopping and time.monotonic() < wait_until and not (poses and wheels):
                executor.spin_once(timeout_sec=0.05)
            if not poses or not wheels:
                refused = (f"кручение не начато: за {DATA_WAIT_S:g} с нет "
                           f"{'поз ICP ' + arguments.odom_topic if not poses else ''}"
                           f"{' и ' if not poses and not wheels else ''}"
                           f"{'колёсной одометрии ' + arguments.wheel_odom_topic if not wheels else ''}")
            elif abs(wheels[-1].vx) > STILL_SPEED or abs(wheels[-1].wz) > STILL_RATE:
                refused = (f"кручение не начато: робот едет (v {wheels[-1].vx:+.2f} м/с, ω {wheels[-1].wz:+.2f} "
                           "рад/с по колёсам) — сначала остановить")
            if refused:
                say(refused)
            else:
                directions = parse_directions(arguments.directions)
                plan = SpinPlan(arguments.drive, arguments.turns, directions, arguments.settle, time.monotonic())
                meta["drive"] = {"rate": arguments.drive, "turns": arguments.turns,
                                 "directions": arguments.directions, "cmd_topic": arguments.cmd_topic}
                say(f"кручу робота: {arguments.drive:g} рад/с, по {arguments.turns:g} об. в стороны "
                    f"{arguments.directions}, вход {arguments.cmd_topic}; до {plan.total_s():.0f} с")
                period = 1.0 / DRIVE_RATE_HZ
                next_tick = time.monotonic()
                while not stopping:
                    executor.spin_once(timeout_sec=0.01)
                    now = time.monotonic()
                    if now < next_tick:
                        continue
                    next_tick = max(next_tick + period, now)
                    rate = plan.command(now, icp_yaw[0])
                    if rate is None:
                        break
                    send(rate)
        else:
            deadline = time.monotonic() + arguments.seconds
            say(f"слушаю {arguments.seconds:g} с: крутите робота на месте с пульта")
            while not stopping and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.05)
    finally:
        if plan is not None:
            # Ноль несколько раз: twist_mux отдаёт вход по сроку 1,0 с, а стоять робот должен сразу.
            for _ in range(5):
                send(0.0)
                time.sleep(0.05)
        try:
            node.destroy_node()
        finally:
            rclpy.try_shutdown()

    if arguments.save:
        save_recording(arguments.save, poses, wheels, lost[0], meta)
        say(f"запись: {arguments.save}")
    result = analyze(poses, wheels, load_robot(arguments.config_dir), lost=lost[0], spin_stop=arguments.spin_stop,
                     reaction_s=arguments.reaction, check_rates=arguments.check_rates)
    if plan is not None:
        result["drive"] = dict(meta["drive"], timed_out=["ccw" if d > 0 else "cw" for d in plan.timed_out],
                               turned_deg=[round(math.degrees(value), 1) for value in plan.turned])
        if plan.timed_out and max((abs(value) for value in plan.turned), default=0.0) < math.radians(10.0):
            result["warnings"].append(
                "команда ушла, а курс почти не менялся: вход глушат замки twist_mux (/joystick_lock — пульт вооружён, "
                "/teleop_lock), сторож (cmd_vel_emergency) или пульт; либо diff_drive не активен"
            )
    if refused:
        result["warnings"].insert(0, refused)
    if stopping:
        result["warnings"].append("остановлено сигналом до конца плана: разбор по записанному")
    print(json.dumps(result, ensure_ascii=False, indent=1), flush=True)
    if refused or not poses:
        return 2
    return 0 if result["ok"] else 1


def _rates(text: str) -> Tuple[float, ...]:
    try:
        values = tuple(float(item) for item in text.split(",") if item.strip())
    except ValueError as error:
        raise argparse.ArgumentTypeError(f"список скоростей через запятую: {error}") from error
    if not values or any(value <= 0.0 for value in values):
        raise argparse.ArgumentTypeError("скорости больше нуля")
    return values


def main(argv: Optional[Sequence[str]] = None) -> int:
    raw = list(sys.argv[1:] if argv is None else argv)
    ros_arguments: List[str] = []
    if "--ros-args" in raw:
        split = raw.index("--ros-args")
        raw, ros_arguments = raw[:split], raw[split:]
    parser = argparse.ArgumentParser(description="Ось разворота на месте по лидарной одометрии (#6629)")
    commands = parser.add_subparsers(dest="command", required=True)

    def add_analysis_options(command: argparse.ArgumentParser) -> None:
        command.add_argument("--config-dir", default=DEFAULT_CONFIG_DIR,
                             help="каталог конфига Main (nav2/nav2_params.yaml, controllers/controller_manager.yaml)")
        command.add_argument("--spin-stop", type=float, default=DEFAULT_SPIN_STOP_M,
                             help="порог стопа сторожа на развороте (spin_stop_m), м")
        command.add_argument("--reaction", type=float, default=DEFAULT_REACTION_S,
                             help="запаздывание стопа и отклик привода, с")
        command.add_argument("--check-rates", type=_rates, default=DEFAULT_CHECK_RATES,
                             help="скорости разворота через запятую для таблицы пути до стопа, рад/с")

    measure = commands.add_parser("measure", help="записать разворот (и покрутить с --drive) и разобрать, JSON")
    measure.add_argument("--seconds", type=float, default=60.0, help="без --drive: сколько слушать, с")
    measure.add_argument("--odom-topic", default=DEFAULT_ODOM_TOPIC, help="лидарная одометрия (nav_msgs/Odometry)")
    measure.add_argument("--wheel-odom-topic", default=DEFAULT_WHEEL_ODOM_TOPIC, help="колёсная одометрия")
    measure.add_argument("--drive", type=float, default=0.0,
                         help="крутить самому с этой скоростью, рад/с (0 — не крутить, только слушать)")
    measure.add_argument("--turns", type=float, default=DEFAULT_TURNS, help="оборотов в каждую сторону по ICP")
    measure.add_argument("--directions", default="+-", help="стороны по порядку: + против часовой, - по часовой")
    measure.add_argument("--settle", type=float, default=DEFAULT_SETTLE_S, help="стоять до, между и после, с")
    measure.add_argument("--cmd-topic", default=DEFAULT_CMD_TOPIC, help="вход twist_mux (geometry_msgs/Twist)")
    measure.add_argument("--save", default="", help="сохранить записанные позы в JSON (для analyze)")
    add_analysis_options(measure)
    analysis = commands.add_parser("analyze", help="разобрать сохранённую запись, JSON")
    analysis.add_argument("recording", help="файл из measure --save")
    add_analysis_options(analysis)
    commands.add_parser("selftest", help="код 0, если ROS-часть запустится")
    arguments = parser.parse_args(raw)

    if arguments.command == "selftest":
        try:
            import rclpy  # noqa: F401
            from geometry_msgs.msg import Twist as _  # noqa: F401
            from nav_msgs.msg import Odometry as __  # noqa: F401
        except ImportError as error:
            say(f"ROS-часть не запустится: {error}")
            return 1
        return 0
    if arguments.spin_stop <= 0.0 or arguments.reaction < 0.0:
        parser.error("--spin-stop больше нуля, --reaction не меньше нуля")
    if arguments.command == "analyze":
        poses, wheels, lost, _meta = load_recording(arguments.recording)
        result = analyze(poses, wheels, load_robot(arguments.config_dir), lost=lost, spin_stop=arguments.spin_stop,
                         reaction_s=arguments.reaction, check_rates=arguments.check_rates)
        print(json.dumps(result, ensure_ascii=False, indent=1), flush=True)
        if not poses:
            return 2
        return 0 if result["ok"] else 1
    if arguments.drive:
        if not 0.0 < abs(arguments.drive) <= MAX_DRIVE_RATE:
            parser.error(f"--drive: от 0 до {MAX_DRIVE_RATE:g} рад/с")
        if not 0.0 < arguments.turns <= MAX_TURNS:
            parser.error(f"--turns: от 0 до {MAX_TURNS:g}")
        try:
            parse_directions(arguments.directions)
        except ValueError as error:
            parser.error(str(error))
        if arguments.settle < 0.0:
            parser.error("--settle не меньше нуля")
    elif arguments.seconds <= 0.0:
        parser.error("--seconds больше нуля")
    return run_measure(arguments, ros_arguments)


if __name__ == "__main__":
    sys.exit(main())
