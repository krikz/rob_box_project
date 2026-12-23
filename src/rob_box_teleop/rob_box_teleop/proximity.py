"""proximity — зона безопасности вокруг корпуса по лидару (#4365). Чистый модуль, без ROS.

Решение Шифу 04.11: предупреждать **только в движении**. Умолчания координатора:

* «внимание» — препятствие ближе ``warn_m`` = 0.40 м от КОРПУСА: маячок «дорожные работы» и мерный бипер
  заднего хода, без голоса;
* «стоп» — ближе ``stop_m`` = 0.20 м в коридоре хода (полоса корпуса ± 5 см впереди/сзади по ходу), ближе
  ``side_stop_m`` = 0.08 м для косяков и бортов сбоку (HIL 05.11, #4365), при развороте на месте — по скорости
  разворота, ``max(0.05, 0.02 + 0.13·|w|)`` м (#6783; было 0.10 м при любой), а на ходу быстрее ≈0.3 м/с и на
  крутой дуге — ещё и по пути остановки (#7016): нулевой Twist в ``cmd_vel_emergency`` (twist_mux priority 255),
  маячок, частый бипер и голосом «Осторожно!» — одним событием тревоги, с одним началом и одним концом (решение
  Шифу 04.11).

Расстояние считается от прямоугольника корпуса (footprint из ``nav2_params.yaml``), а не от центра.
Угрозой считается только точка, к которой корпус СЕЙЧАС приближается (скорость ближайшей точки корпуса
направлена на препятствие): робот, который стоит у стены, едет вдоль неё в проёме или отъезжает назад,
не тревожит. Точки внутри корпуса (колёса, сам корпус, отражения) отбрасываются. Стоп держится, пока команда,
идущая в twist_mux, толкает корпус в то же препятствие (``assess``).

Здесь вся логика решения: геометрия, классификация зоны, гистерезис, расписание мигалки, писка и голоса.
Нода (``proximity_guard_node``) только подаёт сюда скан и скорость и публикует то, что решено.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from typing import Iterable, List, Mapping, Optional, Sequence, Tuple

import numpy as np

Point = Tuple[float, float]

ZONE_CLEAR = "clear"
ZONE_WARN = "warn"
ZONE_STOP = "stop"
#: Порядок — по тяжести.
ZONES: Tuple[str, ...] = (ZONE_CLEAR, ZONE_WARN, ZONE_STOP)

#: Где лежит габарит корпуса — единственный источник: тот же прямоугольник, что у local_costmap Nav2.
NAV2_FOOTPRINT_PATH: Tuple[str, ...] = ("local_costmap", "local_costmap", "ros__parameters", "footprint")
#: Ось разворота на месте — рядом с ``footprint`` (#6629, решение Штурмана 20.12.2026): x точки корпуса, вокруг
#: которой он крутится, в ``base_footprint``, м. Узлы Nav2 этот ключ не читают; нет ключа — 0 (ось в ``base_footprint``).
NAV2_ROTATION_CENTER_KEY = "rotation_center_x"


def severity(zone: str) -> int:
    """Тяжесть зоны: ``clear`` 0 < ``warn`` 1 < ``stop`` 2."""
    return ZONES.index(zone)


# -- геометрия ------------------------------------------------------------------------------------


@dataclass(frozen=True)
class Body:
    """Прямоугольник корпуса в ``base_footprint`` (оси x — вперёд, y — влево).

    ``rotation_center_x`` — где на продольной оси корпуса лежит ось разворота на месте, м (#6629). Колёсная
    одометрия даёт ``(vx, wz)`` так, будто корпус крутится вокруг ``base_footprint``; в симе Gazebo ось — у задних
    колёс (−0,146 м, Кузнец 20.12.2026), на роботе — по замеру на полу. Скорость точки корпуса считается вокруг неё.
    """

    x_min: float
    x_max: float
    y_min: float
    y_max: float
    rotation_center_x: float = 0.0

    @classmethod
    def from_polygon(cls, points: Sequence[Sequence[float]], rotation_center_x: float = 0.0) -> "Body":
        """Охватывающий прямоугольник многоугольника footprint (у РОББОКСа он и есть прямоугольник)."""
        if len(points) < 3:
            raise ValueError(f"footprint: нужно ≥ 3 точек, получено {len(points)}")
        xs = [float(p[0]) for p in points]
        ys = [float(p[1]) for p in points]
        return cls(min(xs), max(xs), min(ys), max(ys), float(rotation_center_x))

    def nearest(self, x: float, y: float) -> Point:
        """Ближайшая к ``(x, y)`` точка корпуса (для точки внутри — она сама)."""
        return min(max(x, self.x_min), self.x_max), min(max(y, self.y_min), self.y_max)

    def gap(self, x: float, y: float) -> float:
        """Расстояние от точки до корпуса, м; 0 — точка на корпусе или внутри."""
        qx, qy = self.nearest(x, y)
        return math.hypot(x - qx, y - qy)

    @property
    def swing_radius(self) -> float:
        """От оси разворота до дальнего угла корпуса, м: столько метров проходит этот угол за радиан поворота."""
        along = max(self.x_max - self.rotation_center_x, self.rotation_center_x - self.x_min)
        return math.hypot(along, max(self.y_max, -self.y_min))


def parse_footprint(text: str) -> List[Point]:
    """Строка footprint Nav2 ``"[[x, y], ...]"`` -> список точек."""
    raw = json.loads(text) if isinstance(text, str) else text
    return [(float(p[0]), float(p[1])) for p in raw]


def body_from_nav2_params(doc: Mapping) -> Body:
    """Корпус из разобранного ``nav2_params.yaml``: footprint local_costmap и ось разворота рядом с ним
    (``rotation_center_x``; нет ключа — 0)."""
    node = doc
    for key in NAV2_FOOTPRINT_PATH:
        if not isinstance(node, Mapping) or key not in node:
            raise KeyError(f"nav2_params: нет {'.'.join(NAV2_FOOTPRINT_PATH)}")
        params, node = node, node[key]
    return Body.from_polygon(parse_footprint(node), float(params.get(NAV2_ROTATION_CENTER_KEY, 0.0)))


@dataclass(frozen=True)
class Mount:
    """Положение лидара в ``base_footprint``: смещение и поворот вокруг z."""

    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0


def yaw_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    """Рыскание кватерниона (лидар стоит горизонтально — крен и тангаж не нужны)."""
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def scan_points(
    ranges: Iterable[float], angle_min: float, angle_increment: float, range_min: float, range_max: float, mount: Mount
) -> np.ndarray:
    """Точки ``LaserScan`` в ``base_footprint`` массивом ``N×2``; бесконечные, ближе ``range_min`` и дальше
    ``range_max`` — мимо. Векторно (numpy): нода считает скан 10 раз в секунду на Main Pi (CPU, HIL 05.11)."""
    r = np.asarray(ranges, dtype=float).reshape(-1)
    a = angle_min + np.arange(r.size) * angle_increment
    with np.errstate(invalid="ignore"):
        ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    r, a = r[ok], a[ok]
    lx, ly = r * np.cos(a), r * np.sin(a)
    cos_m, sin_m = math.cos(mount.yaw), math.sin(mount.yaw)
    return np.column_stack((mount.x + cos_m * lx - sin_m * ly, mount.y + sin_m * lx + cos_m * ly))


def closing_speed(body: Body, x: float, y: float, vx: float, wz: float) -> float:
    """Скорость, с которой корпус приближается к точке, м/с (> 0 — приближается).

    Берётся скорость ближайшей точки корпуса ``q`` (поступательная ``vx`` плюс вращение ``wz`` вокруг оси
    разворота ``body.rotation_center_x``) и проецируется на направление от ``q`` к препятствию.
    """
    qx, qy = body.nearest(x, y)
    dx, dy = x - qx, y - qy
    d = math.hypot(dx, dy)
    if d <= 0.0:
        return 0.0
    vqx, vqy = vx - wz * qy, wz * (qx - body.rotation_center_x)
    return (vqx * dx + vqy * dy) / d


# -- решение о зоне -----------------------------------------------------------------------------------


@dataclass(frozen=True)
class Thresholds:
    """Пороги зоны. Умолчания — из issue #4365 и HIL 05.11 (Шифу может поменять параметрами ноды).

    Стоп разный по тому, ГДЕ точка (HIL 05.11: 81 % стопов в проёмах давал косяк впереди-сбоку при прямом ходе):

    * ``stop_m`` — точка в коридоре хода: полоса шириной корпуса ± ``corridor_margin_m`` впереди при v > 0,
      сзади при v < 0 — туда корпус въедет;
    * ``side_stop_m`` — прочие точки при ходе (косяк сбоку, угол, борт): корпус проходит мимо, тормозим только
      у самого касания;
    * ``spin_stop(w)`` — разворот на месте (|v| ≤ ``moving_v``, |w| > ``moving_w``): углы корпуса заметают круг,
      порог растёт со скоростью разворота (#6783): ``max(spin_stop_min_m, spin_stop_base_m + spin_stop_per_radps·|w|)``.
      Цепочка стопа замерена 21.12 (доска KEK 16:53Z, 17:12Z): от точки скана до нулевого Twist 0.03–0.15 с, спад
      колеса на кирпичах 12 мм на 0.3 рад/с и 26–29 мм на 0.6. Угол корпуса (0.445 м от оси при колее 0.67)
      проходит до остановки в худшем 3.6 см на 0.3 рад/с, 7.9 см на 0.6, 13.0 см на 1.0 — порог выше на 1.9–2.3 см.
      Прежние постоянные 0.10 м на медленном развороте Nav2 в тесноте обрывали допустимый разворот (сим ``dead_end``
      4 из 6 на 0.3 рад/с, с порогом от скорости — 9 из 9), а выше 0.6 рад/с не успевали.
      Скорость — из колёсной одометрии: порог верен, пока одометрия знает настоящую колею (0.67, #6778).

    Путь остановки (#7016). ``stop_m`` и ``side_stop_m`` скорости не знают, а джойстик и шлем ведут робота до
    1.0 м/с: с 0.5 м/с корпус проходит до остановки 0.30 м, с 1.0 — 0.88. Поэтому на ходу к ним добавлено правило:
    если стоп придёт сейчас, корпус, доехав по дуге свой путь остановки, останется от каждой точки не ближе запаса.

    * путь — ``|v|·reaction_s + v²/(2·brake_mps2)``, поворот — так же с ``turn_brake_radps2`` (``stop_travel``);
    * ``reaction_s`` — вся цепочка: новый оборот лидара 0.1 с, возраст точки в скане 0.1, такт ноды 0.05, отклик
      колеса 0.07. Торможение — на десятую мягче предела diff_drive_controller (1.0 м/с², 3.0 рад/с²); с такими
      числами остановка с 0.2 м/с длится 0.29 с, на кирпичах намерено 0.16–0.31 (#6733). Быстрее 0.2 м/с на полу
      не мерено — числа подстроить по выбегу рулеткой;
    * запас — ``brake_margin_m``; пока дальний угол проходит до остановки не больше ``free_reach_m`` (вся езда Nav2:
      0.15 м/с и 0.3 рад/с — 0.11 м), хватает постоянных порогов и правило не считается, дальше запас растёт с нуля;
    * ``top_speed_mps``, ``top_turn_radps`` — потолок контроллера: команда шлема 2.0 м/с колёсам не достаётся.

    Порог на прямой (``forward_stop``): до 0.3 м/с — 0.20 м, 0.4 — 0.27, 0.5 — 0.35, 0.8 — 0.66, 1.0 — 0.93.

    «Внимание» (``warn_m``) — по всем точкам, к которым едет корпус, без коридора: это только маячок и бипер,
    движению не мешает, а у косяка сбоку оператору как раз нужно слышать, что тесно.
    """

    warn_m: float = 0.40
    stop_m: float = 0.20
    side_stop_m: float = 0.08
    #: Разворот на месте: порог ``max(spin_stop_min_m, spin_stop_base_m + spin_stop_per_radps·|w|)``, м (#6783).
    spin_stop_min_m: float = 0.05
    spin_stop_base_m: float = 0.02
    #: м на рад/с.
    spin_stop_per_radps: float = 0.13
    #: Путь остановки (#7016): от «точка появилась» до «колёса начали тормозить», с.
    reaction_s: float = 0.32
    #: Торможение хода, м/с², и разворота, рад/с².
    brake_mps2: float = 0.9
    turn_brake_radps2: float = 2.7
    #: Быстрее контроллер команду не исполнит, м/с и рад/с.
    top_speed_mps: float = 1.0
    top_turn_radps: float = 2.0
    #: Сколько оставить до препятствия после остановки, м.
    brake_margin_m: float = 0.05
    #: Пока дальний угол корпуса проходит до остановки не больше этого, м, — только постоянные пороги.
    free_reach_m: float = 0.125
    corridor_margin_m: float = 0.05
    #: Зона отпускается, только когда препятствие дальше порога на этот запас.
    release_margin_m: float = 0.05
    #: …и держится так ``release_s`` подряд.
    release_s: float = 0.5
    #: Сколько минимум держать стоп, с: робот должен успеть встать.
    stop_hold_s: float = 1.5
    #: «В движении»: |v| > moving_v (м/с) или |w| > moving_w (рад/с).
    moving_v: float = 0.03
    moving_w: float = 0.10
    #: Точка — угроза, если корпус приближается к ней быстрее этого, м/с.
    closing_mps: float = 0.02
    #: Угроза — не меньше стольких точек скана ближе порога: одиночный луч-призрак не тормозит
    #: (в симе луч 225 давал точку в 0.2 м от корпуса при пустом мире, прогон run5 04.11).
    min_points: int = 2

    def __post_init__(self) -> None:
        if not 0.0 < self.stop_m < self.warn_m:
            raise ValueError(f"нужно 0 < stop_m < warn_m, получено stop_m={self.stop_m}, warn_m={self.warn_m}")
        for name in ("side_stop_m", "spin_stop_min_m"):
            if not 0.0 < getattr(self, name) <= self.stop_m:
                raise ValueError(
                    f"нужно 0 < {name} ≤ stop_m, получено {name}={getattr(self, name)}, " f"stop_m={self.stop_m}"
                )
        for name in ("spin_stop_base_m", "spin_stop_per_radps", "reaction_s", "free_reach_m"):
            if not getattr(self, name) >= 0.0:
                raise ValueError(f"нужно {name} ≥ 0, получено {getattr(self, name)}")
        for name in ("brake_mps2", "turn_brake_radps2", "top_speed_mps", "top_turn_radps"):
            if not getattr(self, name) > 0.0:
                raise ValueError(f"нужно {name} > 0, получено {getattr(self, name)}")
        if not 0.0 <= self.brake_margin_m < self.stop_m:
            raise ValueError(f"нужно 0 ≤ brake_margin_m < stop_m, получено {self.brake_margin_m}, stop_m={self.stop_m}")
        if self.corridor_margin_m < 0.0:
            raise ValueError(f"corridor_margin_m ≥ 0, получено {self.corridor_margin_m}")
        if self.min_points < 1:
            raise ValueError(f"min_points ≥ 1, получено {self.min_points}")


def is_moving(vx: float, wz: float, th: Thresholds) -> bool:
    """Робот едет или крутится."""
    return abs(vx) > th.moving_v or abs(wz) > th.moving_w


def spin_stop(wz: float, th: Thresholds) -> float:
    """Порог стопа на развороте на месте со скоростью ``wz`` (рад/с), м (#6783)."""
    return max(th.spin_stop_min_m, th.spin_stop_base_m + th.spin_stop_per_radps * abs(wz))


def stop_limits(body: Body, points: np.ndarray, vx: float, wz: float, th: Thresholds) -> np.ndarray:
    """Порог стопа для каждой точки, м: коридор хода — ``stop_m``, прочие — ``side_stop_m``;
    разворот на месте (|v| ≤ ``moving_v``) — ``spin_stop(wz)`` для всех."""
    if abs(vx) <= th.moving_v:
        return np.full(len(points), spin_stop(wz, th))
    x, y = points[:, 0], points[:, 1]
    band = (y >= body.y_min - th.corridor_margin_m) & (y <= body.y_max + th.corridor_margin_m)
    ahead = x > body.x_max if vx > 0.0 else x < body.x_min
    return np.where(band & ahead, th.stop_m, th.side_stop_m)


# -- путь остановки (#7016) -----------------------------------------------------------------------------

#: Шаг, с которым просматривается торможение, с: на 1 м/с корпус между позами проходит 5 см, на 2 рад/с угол — 4.5 см.
STOP_STEP_S = 0.05


def stop_travel(v: float, w: float, th: Thresholds) -> Tuple[float, float]:
    """Путь остановки со скорости ``(v, w)``, м и рад, без знака: цепочка стопа и торможение колёс."""
    v, w = abs(v), abs(w)
    return (
        v * th.reaction_s + v * v / (2.0 * th.brake_mps2),
        w * th.reaction_s + w * w / (2.0 * th.turn_brake_radps2),
    )


def stop_reach(body: Body, v: float, w: float, th: Thresholds) -> float:
    """Сколько до остановки пройдёт дальний угол корпуса, м, — оценка сверху: путь оси и дуга вокруг неё."""
    path, turn = stop_travel(v, w, th)
    return path + turn * body.swing_radius


def stop_margin(reach: float, th: Thresholds) -> float:
    """Запас до препятствия после остановки, м: 0 до ``free_reach_m`` пути, дальше растёт до ``brake_margin_m``."""
    return min(th.brake_margin_m, max(0.0, reach - th.free_reach_m))


def forward_stop(v: float, th: Thresholds) -> float:
    """Порог стопа в коридоре хода на прямой со скоростью ``v``, м: ``stop_m`` или путь остановки с запасом."""
    path, _ = stop_travel(v, 0.0, th)
    return max(th.stop_m, path + stop_margin(path, th))


def _coasted(speed: float, brake: float, reaction: float, t: np.ndarray) -> np.ndarray:
    """Сколько пройдено к моментам ``t``: ``reaction`` — с прежней скоростью ``speed`` ≥ 0, дальше торможение."""
    braking = np.clip(t - reaction, 0.0, speed / brake)
    return speed * (np.minimum(t, reaction) + braking) - brake * braking**2 / 2.0


def stop_poses(body: Body, v: float, w: float, th: Thresholds) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Где будет корпус от «сейчас» до полной остановки: x и y оси разворота в нынешнем ``base_footprint`` и курс.

    Ось едет вдоль курса, корпус крутится вокруг неё. Путь и угол к каждому моменту — точно, направление шага — по
    курсу в его середине.
    """
    lasts = th.reaction_s + max(abs(v) / th.brake_mps2, abs(w) / th.turn_brake_radps2)
    t = np.linspace(0.0, lasts, int(math.ceil(lasts / STOP_STEP_S)) + 1)
    along = math.copysign(1.0, v) * _coasted(abs(v), th.brake_mps2, th.reaction_s, t)
    yaw = math.copysign(1.0, w) * _coasted(abs(w), th.turn_brake_radps2, th.reaction_s, t)
    step, course = np.diff(along), (yaw[1:] + yaw[:-1]) / 2.0
    x = body.rotation_center_x + np.concatenate(([0.0], np.cumsum(step * np.cos(course))))
    y = np.concatenate(([0.0], np.cumsum(step * np.sin(course))))
    return x, y, yaw


def left_after_stop(body: Body, points: np.ndarray, gap: np.ndarray, v: float, w: float, th: Thresholds) -> np.ndarray:
    """Сколько останется от корпуса до каждой точки, м, — наименьшее за торможение со скорости ``(v, w)``.

    ``gap`` — расстояние сейчас. Позы просматриваются только для точек, у которых ``gap − stop_reach`` меньше запаса
    с гистерезисом; прочим и тем, что корпус накроет, отдаётся сама эта разность: первым её хватает, а у вторых она не
    больше нуля.
    """
    reach = stop_reach(body, v, w, th)
    left = gap - reach
    near = left < stop_margin(reach, th) + th.release_margin_m
    if not near.any():
        return left
    axis_x, axis_y, yaw = (row[:, None] for row in stop_poses(body, v, w, th))
    dx, dy = points[near, 0] - axis_x, points[near, 1] - axis_y
    x = body.rotation_center_x + np.cos(yaw) * dx + np.sin(yaw) * dy
    y = np.cos(yaw) * dy - np.sin(yaw) * dx
    off_x = np.maximum(np.maximum(body.x_min - x, x - body.x_max), 0.0)
    off_y = np.maximum(np.maximum(body.y_min - y, y - body.y_max), 0.0)
    passed = np.hypot(off_x, off_y).min(axis=0)
    left[near] = np.where(passed > 0.0, passed, left[near])
    return left


def path_slack(
    body: Body, points: np.ndarray, gap: np.ndarray, speed: Tuple[float, float], th: Thresholds
) -> np.ndarray:
    """Запас каждой точки до стопа по пути остановки, м (< 0 — стоп); ``inf`` — хватает постоянных порогов."""
    reach = stop_reach(body, speed[0], speed[1], th)
    if reach <= th.free_reach_m:
        return np.full(len(points), math.inf)
    return left_after_stop(body, points, gap, speed[0], speed[1], th) - stop_margin(reach, th)


def capped(cmd: Tuple[float, float], th: Thresholds) -> Tuple[float, float]:
    """Команда, как её исполнит контроллер: не быстрее ``top_speed_mps`` и ``top_turn_radps``."""
    return (
        max(-th.top_speed_mps, min(th.top_speed_mps, cmd[0])),
        max(-th.top_turn_radps, min(th.top_turn_radps, cmd[1])),
    )


def _sped_up(now: float, commanded: float, gain: float) -> float:
    if now * commanded < 0.0 or abs(commanded) <= abs(now):
        return now
    return math.copysign(min(abs(commanded), abs(now) + gain), commanded)


def speed_ahead(vel: Tuple[float, float], cmd: Optional[Tuple[float, float]], th: Thresholds) -> Tuple[float, float]:
    """С какой скорости корпус начнёт тормозить: пока стоп идёт до колёс, они слушаются команды ``cmd``.

    Команда туда же и быстрее — нынешняя скорость плюс то, что колёса наберут за ``reaction_s``, но не больше самой
    команды; медленнее, навстречу или её нет — нынешняя.
    """
    if cmd is None:
        return vel
    return (
        _sped_up(vel[0], cmd[0], th.brake_mps2 * th.reaction_s),
        _sped_up(vel[1], cmd[1], th.turn_brake_radps2 * th.reaction_s),
    )


@dataclass(frozen=True)
class Threat:
    """Что видно по ходу корпуса.

    ``gap``/``point`` — ближайшая точка, к которой едет корпус (для «внимания»).
    ``slack``/``stop_point``/``stop_gap`` — точка, ближе всех подошедшая к СВОЕМУ порогу стопа:
    ``slack = gap − порог`` (< 0 — стоп). ``inf`` и ``None`` — угрозы нет.
    ``stop_speed`` — ``(v, w)``, с которой считался путь остановки, если ближе всех к стопу подвело он (#7016);
    ``None`` — постоянный порог.
    """

    gap: float = math.inf
    point: Optional[Point] = None
    slack: float = math.inf
    stop_point: Optional[Point] = None
    stop_gap: float = math.inf
    stop_speed: Optional[Tuple[float, float]] = None

    def worse(self, other: "Threat") -> "Threat":
        """Худшее из двух: ближайшая точка «внимания» и наименьший запас до стопа — каждое от своего."""
        near = self if self.gap <= other.gap else other
        tight = self if self.slack <= other.slack else other
        return Threat(near.gap, near.point, tight.slack, tight.stop_point, tight.stop_gap, tight.stop_speed)


NO_THREAT = Threat()
#: Угроза «вслепую» (#6456): скан или одометрия не приходят, а команда ведёт корпус вперёд или крутит.
#: Запас до стопа ``-inf`` — зона «стоп»; расстояния нет (в журнале «до корпуса —»).
BLIND_THREAT = Threat(slack=-math.inf)


def _as_points(points) -> np.ndarray:
    return np.asarray(points, dtype=float).reshape(-1, 2)


def _kth(values: np.ndarray, k: int) -> int:
    """Индекс ``k``-го (с нуля) по возрастанию значения."""
    return int(np.argpartition(values, k)[k]) if k else int(np.argmin(values))


def nearest_threat(
    body: Body, points, vx: float, wz: float, th: Thresholds, ahead: Optional[Tuple[float, float]] = None
) -> Threat:
    """Угроза по точкам, к которым корпус едет со скоростью ``(vx, wz)``; ``NO_THREAT`` — таких меньше ``min_points``.

    Для «внимания» — ``min_points``-я по близости к корпусу точка, для стопа — ``min_points``-я по запасу до своего
    порога: постоянного (``stop_limits``) или, на ходу, пути остановки (``path_slack``) со скорости ``ahead``
    (``speed_ahead``; нет — ``(vx, wz)``) — что раньше. Стоит — угрозы нет (решение Шифу: только в движении). Точки
    внутри корпуса не считаются.
    """
    if not is_moving(vx, wz, th):
        return NO_THREAT
    p = _as_points(points)
    if len(p) < th.min_points:
        return NO_THREAT
    qx = np.clip(p[:, 0], body.x_min, body.x_max)
    qy = np.clip(p[:, 1], body.y_min, body.y_max)
    dx, dy = p[:, 0] - qx, p[:, 1] - qy
    gap = np.hypot(dx, dy)
    outside = gap > 0.0
    with np.errstate(divide="ignore", invalid="ignore"):
        closing = ((vx - wz * qy) * dx + wz * (qx - body.rotation_center_x) * dy) / gap
    keep = outside & (closing > th.closing_mps)
    if int(keep.sum()) < th.min_points:
        return NO_THREAT
    p, gap = p[keep], gap[keep]
    slack = fixed = gap - stop_limits(body, p, vx, wz, th)
    speed = (vx, wz) if ahead is None else ahead
    if abs(vx) > th.moving_v:
        slack = np.minimum(fixed, path_slack(body, p, gap, speed, th))
    k = th.min_points - 1
    i_near, i_tight = _kth(gap, k), _kth(slack, k)
    return Threat(
        float(gap[i_near]),
        (float(p[i_near, 0]), float(p[i_near, 1])),
        float(slack[i_tight]),
        (float(p[i_tight, 0]), float(p[i_tight, 1])),
        float(gap[i_tight]),
        speed if slack[i_tight] < fixed[i_tight] else None,
    )


def blind_threat(cmd: Optional[Tuple[float, float]], th: Thresholds) -> Threat:
    """Угроза, когда сторож ослеп (#6456, вариант 2 владельца): данных о препятствиях нет.

    Скан лидара или колёсная одометрия не приходили дольше ``STALE_S`` ноды. Раньше это была «угроза нет»: робот
    продолжал ехать по команде вслепую. Теперь как у штатного ``nav2_collision_monitor`` (источник старше
    ``source_timeout`` — STOP): команда в twist_mux ведёт корпус вперёд или крутит — стоп и держится, пока команда
    толкает и данных нет. Команда «назад» стоп не держит, как у обычного стопа; ноль или нет свежей команды —
    угрозы нет (стоящему роботу слепота не опасна, решение Шифу «только в движении»).
    """
    if cmd is None or not is_moving(cmd[0], cmd[1], th):
        return NO_THREAT
    v, w = cmd
    if v < -th.moving_v and abs(w) <= th.moving_w:
        return NO_THREAT
    return BLIND_THREAT


def assess(
    body: Body, points, vel: Tuple[float, float], cmd: Optional[Tuple[float, float]], holding: bool, th: Thresholds
) -> Threat:
    """Угроза на такт: по скорости из одометрии, а пока держится стоп — ещё и по команде, что идёт в twist_mux.

    Стоящий в стопе робот по одометрии никуда не едет, и без команды стоп отпускался через ``stop_hold_s``:
    робот трогался на 0.1 с и снова вставал (HIL 05.11, толчок в стену: период 1.65 с). Пока команда толкает
    корпус в препятствие ближе порога, стоп держится; команда «назад», в сторону или ноль — отпускает
    (решение Шифу 05.11 «держать стоп, пока команда толкает»). Порог у быстрой команды длиннее (#7016): полный стик
    держит стоп дальше 0.9 м от стены, ослабленный до 0.3 м/с подпускает на 0.20 м.
    """
    cmd = None if cmd is None else capped(cmd, th)
    threat = nearest_threat(body, points, vel[0], vel[1], th, speed_ahead(vel, cmd, th))
    if holding and cmd is not None:
        threat = threat.worse(nearest_threat(body, points, cmd[0], cmd[1], th))
    return threat


def classify(threat: Threat, th: Thresholds, margin: float = 0.0) -> str:
    """Зона по угрозе; ``margin`` раздвигает пороги (отпускание с гистерезисом)."""
    if threat.slack < margin:
        return ZONE_STOP
    if threat.gap < th.warn_m + margin:
        return ZONE_WARN
    return ZONE_CLEAR


@dataclass(frozen=True)
class Transition:
    """Смена зоны: откуда, куда, расстояние в момент смены."""

    previous: str
    zone: str
    gap: float


@dataclass
class ZoneTracker:
    """Зона с гистерезисом: вход сразу, выход — после ``release_s`` с запасом, стоп — не раньше ``stop_hold_s``."""

    th: Thresholds = field(default_factory=Thresholds)
    zone: str = ZONE_CLEAR
    entered_at: float = 0.0
    _calm_since: Optional[float] = None

    def update(self, now: float, threat: Threat) -> Optional[Transition]:
        """Новый замер; вернуть ``Transition``, если зона сменилась."""
        raw = classify(threat, self.th)
        if severity(raw) > severity(self.zone):
            return self._enter(now, raw, threat)
        relaxed = classify(threat, self.th, self.th.release_margin_m)
        if severity(relaxed) >= severity(self.zone):
            self._calm_since = None
            return None
        if self._calm_since is None:
            self._calm_since = now
        held = self.zone != ZONE_STOP or now - self.entered_at >= self.th.stop_hold_s
        if held and now - self._calm_since >= self.th.release_s:
            return self._enter(now, relaxed, threat)
        return None

    @property
    def stopping(self) -> bool:
        """Держать ли сейчас аварийный стоп."""
        return self.zone == ZONE_STOP

    def _enter(self, now: float, zone: str, threat: Threat) -> Transition:
        tr = Transition(self.zone, zone, threat.stop_gap if zone == ZONE_STOP else threat.gap)
        self.zone, self.entered_at, self._calm_since = zone, now, None
        return tr


# -- команда в twist_mux: что сейчас велят корпусу ------------------------------------------------


@dataclass(frozen=True)
class MuxSource:
    """Вход twist_mux: топик, таймаут свежести, с, приоритет."""

    topic: str
    timeout: float
    priority: int


def mux_sources(doc: Mapping, skip_topic: str) -> List[MuxSource]:
    """Входы twist_mux из его ``twist_mux.yaml`` (единственный источник приоритетов), кроме ``skip_topic`` —
    аварийного входа, куда пишет сама нода (петли нет)."""
    topics = doc["twist_mux"]["ros__parameters"]["topics"]
    return [
        MuxSource(str(t["topic"]), float(t["timeout"]), int(t["priority"]))
        for t in topics.values()
        if str(t["topic"]) != skip_topic
    ]


@dataclass
class CommandMux:
    """Какая команда сейчас прошла бы через twist_mux: самый приоритетный СВЕЖИЙ вход (как сам mux).

    Замки (``/joystick_lock``, ``/teleop_lock``) не учитываются: при замке нода может посчитать командой то,
    что mux заглушил, — это лишь продлит стоп, пока заглушённый источник толкает в препятствие, а робот
    в это время и так стоит.
    """

    sources: Sequence[MuxSource]
    _last: dict = field(default_factory=dict)

    def update(self, topic: str, now: float, v: float, w: float) -> None:
        """Пришла команда на вход ``topic``."""
        self._last[topic] = (now, v, w)

    def current(self, now: float) -> Optional[Tuple[float, float]]:
        """``(v, w)`` самого приоритетного свежего входа; ``None`` — свежих нет."""
        best: Optional[Tuple[int, float, float]] = None
        for src in self.sources:
            last = self._last.get(src.topic)
            if last is None or (src.timeout > 0.0 and now - last[0] > src.timeout):
                continue
            if best is None or src.priority > best[0]:
                best = (src.priority, last[1], last[2])
        return None if best is None else (best[1], best[2])


# -- тревога: мигалка, писк, голос -----------------------------------------------------------------


@dataclass(frozen=True)
class Alarm:
    """Что делает зона — одним событием тревоги (решение Шифу 04.11): все каналы начинаются на входе в зону
    и кончаются на выходе из неё.

    ``animation`` — сцена LED-лица (``rob_box_animations.face.states``), ``gesture`` в ``ExpressionRequest``;
    живёт ``LIGHTS_TTL_MS`` и продлевается каждые ``LIGHTS_EVERY_S``, пока зона держится, — гаснет не позже
    ``LIGHTS_TTL_MS`` после выхода.
    ``sound`` — триггер sound_pack (``/voice/sound/trigger``): на входе и каждые ``sound_every_s``, пока зона
    держится (``None`` — только на входе).
    ``phrase`` — фраза кода голосом робота (``SpeechRequest``, не LLM): на входе, не чаще ``PHRASE_COOLDOWN_S``;
    ``None`` — без голоса.
    """

    animation: str
    sound: str
    sound_every_s: Optional[float]
    phrase: Optional[str]


#: Мигалка тревоги — янтарный маячок «дорожные работы» (решение Шифу 05.11: не полицейская).
ALARM_LIGHTS = "roadworks_beacon"
#: Писк — бипер заднего хода грузовика (решение Шифу 05.11; ``sound_pack/make_backup_beep.py``): бип 0.45 с.
#: «Внимание» повторяет его каждые 0.9 с (бип 0.45 / пауза 0.45), «стоп» — короткий бип 0.2 с каждые 0.4 с.
WARN_BEEP, WARN_BEEP_EVERY_S = "robot_backup_beep", 0.9
STOP_BEEP, STOP_BEEP_EVERY_S = "robot_backup_beep_fast", 0.4
#: «Внимание» (< 0.40 м): маячок и мерный бипер, без голоса. «Стоп» (< 0.20 м): маячок, частый бипер, пока стоит
#: стоп, и «Осторожно!» на входе.
ALARMS: Mapping[str, Alarm] = {
    ZONE_WARN: Alarm(ALARM_LIGHTS, WARN_BEEP, WARN_BEEP_EVERY_S, None),
    ZONE_STOP: Alarm(ALARM_LIGHTS, STOP_BEEP, STOP_BEEP_EVERY_S, "Осторожно!"),
}
#: Время жизни мигалки на лице и шаг продления, пока зона держится.
LIGHTS_TTL_MS = 1000
LIGHTS_EVERY_S = 0.5
#: Голосовую фразу — не чаще раза в столько секунд (повторные стопы подряд не тараторят).
PHRASE_COOLDOWN_S = 10.0

#: Допуск сравнения времени тактов: ритм бипера не съезжает на такт из-за погрешности float (0.4 → 0.45 с).
TICK_EPS_S = 1e-6

EFFECT_LIGHTS = "lights"
EFFECT_SOUND = "sound"
EFFECT_SPEECH = "speech"


@dataclass(frozen=True)
class Effect:
    """Одно действие для ноды: ``kind`` — ``lights`` (сцена, ``ttl_ms``) | ``sound`` (триггер) | ``speech`` (фраза)."""

    kind: str
    name: str
    ttl_ms: int = 0


@dataclass
class AlarmScheduler:
    """Расписание тревоги: на входе в зону — все каналы зоны в одном такте; пока держится — продление мигалки и
    повтор писка; на выходе — ничего нового (мигалка гаснет по ``LIGHTS_TTL_MS``)."""

    alarms: Mapping[str, Alarm] = field(default_factory=lambda: ALARMS)
    _zone: str = ZONE_CLEAR
    _lights_at: float = -math.inf
    _sound_at: float = -math.inf
    _phrase_at: float = -math.inf

    def tick(self, now: float, zone: str) -> List[Effect]:
        """Действия на этот такт."""
        entered = zone != self._zone
        self._zone = zone
        alarm = self.alarms.get(zone)
        if alarm is None:
            return []
        effects: List[Effect] = []
        if entered or now - self._lights_at >= LIGHTS_EVERY_S - TICK_EPS_S:
            self._lights_at = now
            effects.append(Effect(EFFECT_LIGHTS, alarm.animation, LIGHTS_TTL_MS))
        repeat = alarm.sound_every_s is not None and now - self._sound_at >= alarm.sound_every_s - TICK_EPS_S
        if entered or repeat:
            self._sound_at = now
            effects.append(Effect(EFFECT_SOUND, alarm.sound))
        if entered and alarm.phrase and now - self._phrase_at >= PHRASE_COOLDOWN_S:
            self._phrase_at = now
            effects.append(Effect(EFFECT_SPEECH, alarm.phrase))
        return effects


#: Переменная окружения, по которой контейнер знает, что едет на симе (HIL): ``docker/main/compose.hil.yaml``,
#: ``docker/common/scripts/use_sim_time.sh``. Один источник признака HIL для защиты.
SIM_TIME_ENV = "USE_SIM_TIME"

#: ``HIL_GUARD_SOUND`` (hil.conf -> compose.hil.yaml): off (умолчание) глушит звук и голос защиты в HIL;
#: on — звучат на настоящем роботе. Боевой режим (без USE_SIM_TIME) не глушится.
GUARD_SOUND_ENV = "HIL_GUARD_SOUND"

#: Эффекты, которые при выключенном звуке HIL не уходят на настоящего робота: звук и голос слышны в мастерской (#4470).
#: Мигалка (``lights``) остаётся — она на лице, а не в воздухе.
HIL_MUTED_KINDS = frozenset({EFFECT_SOUND, EFFECT_SPEECH})


def hil_mute_sound(env: Mapping[str, str]) -> bool:
    """Глушить звук и голос: только в HIL и только при ``HIL_GUARD_SOUND=off``. Боевой режим не глушится никогда."""
    return hil_active(env) and env.get(GUARD_SOUND_ENV, "off").strip().lower() == "off"


def hil_active(env: Mapping[str, str]) -> bool:
    """HIL включён, если ``USE_SIM_TIME=true`` (допустимы только true/false, как в use_sim_time.sh)."""
    return env.get(SIM_TIME_ENV, "false").strip().lower() == "true"


def split_hil_effects(effects: Sequence[Effect], mute: bool) -> Tuple[List[Effect], List[Effect]]:
    """(что публиковать, что заглушено). Без ``mute`` заглушённых нет. Стоп сюда не попадает — он не ``Effect``."""
    if not mute:
        return list(effects), []
    kept = [e for e in effects if e.kind not in HIL_MUTED_KINDS]
    return kept, [e for e in effects if e.kind in HIL_MUTED_KINDS]


def describe(tr: Transition) -> str:
    """Строка журнала о смене зоны (её строит код, не LLM)."""
    gap = "—" if math.isinf(tr.gap) else f"{tr.gap:.2f} м"
    return f"зона {tr.previous} → {tr.zone} (до корпуса {gap})"


__all__ = [
    "ALARMS",
    "ALARM_LIGHTS",
    "Alarm",
    "AlarmScheduler",
    "BLIND_THREAT",
    "Body",
    "CommandMux",
    "EFFECT_LIGHTS",
    "EFFECT_SOUND",
    "EFFECT_SPEECH",
    "Effect",
    "GUARD_SOUND_ENV",
    "HIL_MUTED_KINDS",
    "LIGHTS_EVERY_S",
    "LIGHTS_TTL_MS",
    "MuxSource",
    "PHRASE_COOLDOWN_S",
    "Mount",
    "SIM_TIME_ENV",
    "NAV2_FOOTPRINT_PATH",
    "NAV2_ROTATION_CENTER_KEY",
    "NO_THREAT",
    "STOP_BEEP",
    "STOP_BEEP_EVERY_S",
    "Threat",
    "Thresholds",
    "Transition",
    "WARN_BEEP",
    "WARN_BEEP_EVERY_S",
    "ZONES",
    "ZONE_CLEAR",
    "ZONE_STOP",
    "ZONE_WARN",
    "ZoneTracker",
    "assess",
    "blind_threat",
    "body_from_nav2_params",
    "capped",
    "classify",
    "closing_speed",
    "describe",
    "forward_stop",
    "hil_active",
    "hil_mute_sound",
    "is_moving",
    "left_after_stop",
    "mux_sources",
    "nearest_threat",
    "parse_footprint",
    "path_slack",
    "scan_points",
    "severity",
    "speed_ahead",
    "spin_stop",
    "split_hil_effects",
    "stop_limits",
    "stop_margin",
    "stop_poses",
    "stop_reach",
    "stop_travel",
    "yaw_from_quaternion",
]
