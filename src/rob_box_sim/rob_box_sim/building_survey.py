"""Съёмка карты этажа перед заездом по точкам (#4468): маршрут проезда и закон руления. Без ROS.

Решение Шифу 08.12.2026: карту сначала снимают и сохраняют, и только потом едут по точкам. До этого блок
``map`` прогона здания слал цели Nav2 по ещё не снятой карте: планировщик знал стены только в радиусе
скана и строил путь сквозь не увиденную стену (первый прогон этажа 08.12 — 4 точки из 8).

Съёмку ведёт «оператор»: шаг ``survey`` в ``scripts/hil/video/building_step.py`` едет по истине Gazebo
через вход веб-пульта twist_mux (``/cmd_vel_web``), как человек с джойстиком. Nav2 в съёмке не участвует.
Защита корпуса (proximity-guard) остаётся в цепочке, как у настоящего пульта.

Что решает этот модуль:

  * **маршрут съёмки** (:func:`survey_route`) из той же геометрии, что мир ``building``
    (``building_floor``): круг по холлу с тамбуром и вахтой, ось коридора, заезд в каждую дверь до точки
    кабинета и выезд; у комнат с двумя дверями — насквозь; в конце — назад в холл (замыкание петли);
  * **объезд внутри холла и каждой комнаты** (:func:`zone_plans`, ``rob_box_sim.view_plan``): с оси двери за
    мебелью остаются тени — серые клинья «не снято» на карте (первая съёмка 08.12, замечание Шифу). Код
    выбирает точки обзора, откуда лидар увидит всё свободное место, и путь корпуса между ними;
  * **зазор корпуса** на всём маршруте (:func:`route_clearance`): отрезки и развороты на месте;
  * **закон руления** по отрезку (:func:`steer`) и доворот на месте (:func:`turn_to`);
  * **проезд отрезка целиком** (:class:`LegRun`): команда на каждый такт и что делать, если корпус встал.

По ломаной маршрута идёт **центр вращения** корпуса, а не ``base_footprint``. У сим-шасси он на задней
оси, в ``PIVOT_M`` за центром корпуса (CONTEXT.md, «Центр вращения»): на развороте на месте эта точка стоит,
а центр корпуса описывает дугу. Первая съёмка 08.12 вела по ломаной центр корпуса: после поворота на 90°
отрезок начинался с бокового ухода 0.13 м, после разворота на 180° — 0.29 м от вершины. Когда по линии идёт
центр вращения, корпус после разворота уже стоит на новом отрезке, а в конце отрезка заезжает за вершину
на ``PIVOT_M`` — под это вершины и стоят с запасом разворота ``view_plan.ViewSpec.turn_clear_m``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache
from typing import Iterable, Sequence

from rob_box_sim.geometry2d import Box, Pose2D, clearance, wrap_angle

from rob_box_sim import building_floor as bf
from rob_box_sim import view_plan as vp

#: Точки круга по холлу, которых нет среди именованных точек этажа (координаты мира).
HALL_NORTH = (-2.0, 4.0)
HALL_WEST = (-4.5, 0.0)
CORRIDOR_MOUTH = (2.0, 0.0)
#: Шаг точек вдоль уже пройденного пути, с которых считается «лидар это видел».
SEEN_STEP_M = 0.25
#: Центр вращения сим-шасси в системе корпуса — задняя ось, столько метров за ``base_footprint``
#: (замер ``rob_box_sim.turn_calibration`` 09.11: (−0.144, 0); съёмка 08.12 — дуга радиусом 0.143 м).
PIVOT_M = 0.144


@dataclass(frozen=True)
class Leg:
    """Отрезок съёмки: центр вращения корпуса идёт по прямой от конца предыдущего отрезка до ``(x, y)``.

    ``slow`` — отрезок через дверь (едем медленнее). ``yaw`` — курс, в который довернуться на месте в
    конце отрезка (рад); ``None`` — не доворачиваться.
    """

    name: str
    x: float
    y: float
    slow: bool = False
    yaw: float | None = None


def _room_y(room: bf.Room) -> float:
    return bf.room_point(room).y


def _rect(box: Box) -> vp.Rect:
    if abs(box.yaw) > 1e-9:
        raise ValueError(f"{box.name}: повёрнутая коробка, точки обзора считаются только для осей вдоль координат")
    return (box.cx - box.sx / 2, box.cy - box.sy / 2, box.cx + box.sx / 2, box.cy + box.sy / 2)


def _along(points: Sequence[tuple[float, float]], zone: vp.Rect) -> list[tuple[float, float]]:
    """Точки ломаной с шагом ``SEEN_STEP_M``, попавшие внутрь зоны: где лидар уже был."""
    out = []
    for a, b in zip(points, points[1:]):
        n = max(1, int(math.ceil(math.dist(a, b) / SEEN_STEP_M)))
        for k in range(n + 1):
            p = (a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
            if zone[0] < p[0] < zone[2] and zone[1] < p[1] < zone[3]:
                out.append(p)
    return out


def room_zone(room: bf.Room) -> vp.Rect:
    """Комната изнутри: от лица стены коридора до наружной стены, между лицами перегородок."""
    t2 = bf.WALL_T / 2
    near, far = bf.CORRIDOR_AXIS + t2, bf.Y_OUT - t2
    y0, y1 = (near, far) if room.side == "north" else (-far, -near)
    return (room.x0 + t2, y0, room.x1 - t2, y1)


def hall_zone() -> vp.Rect:
    t2 = bf.WALL_T / 2
    return (bf.X_WEST + t2, -bf.Y_OUT + t2, bf.CORRIDOR_X0 - t2, bf.Y_OUT - t2)


def _hall_loop() -> list[tuple[str, float, float, bool]]:
    extra = {p.name: p for p in bf.EXTRA_POINTS}
    entrance, reception = extra["entrance"], extra["reception"]
    return [
        ("hall_north", *HALL_NORTH, False),
        ("hall_west", *HALL_WEST, False),
        ("entrance", entrance.x, entrance.y, True),
        ("hall_west_back", *HALL_WEST, True),
        ("reception", reception.x, reception.y, False),
    ]


@lru_cache(maxsize=None)
def _room_plan(room: bf.Room) -> vp.ZonePlan:
    doors = bf.room_doors(room)
    y = _room_y(room)
    start, goal = (round(doors[0].center, 3), y), (round(doors[-1].center, 3), y)
    zone = room_zone(room)
    edge = zone[1] if room.side == "north" else zone[3]
    items = [_rect(b) for b in bf.room_items(room)]
    return vp.plan_zone(zone, items, _along([(start[0], edge), start], zone), start, goal)


@lru_cache(maxsize=None)
def _hall_plan() -> vp.ZonePlan:
    loop = _hall_loop()
    path = [(0.0, 0.0)] + [(x, y) for _, x, y, _ in loop]
    zone = hall_zone()
    return vp.plan_zone(zone, [_rect(b) for b in bf.HALL_ITEMS], _along(path, zone), path[-1], CORRIDOR_MOUTH)


def zone_plans() -> dict[str, vp.ZonePlan]:
    """Объезд холла и каждой комнаты: точки обзора, вершины пути и сколько клеток видно до и после."""
    plans = {"hall": _hall_plan()}
    plans.update({room.id: _room_plan(room) for room in bf.ROOMS})
    return plans


def _room_legs(room: bf.Room) -> list[Leg]:
    """Комната: с оси коридора напротив двери — до точки кабинета, объезд по точкам обзора и выезд
    (через вторую дверь, если она есть)."""
    doors = bf.room_doors(room)
    y = _room_y(room)
    first, last = round(doors[0].center, 3), round(doors[-1].center, 3)
    legs = [Leg(f"{room.id}_axis", first, 0.0), Leg(f"{room.id}_in", first, y, slow=True)]
    vertices = _room_plan(room).vertices
    for k, (vx, vy) in enumerate(vertices, 1):
        final = k == len(vertices)
        name = ("across" if last != first else "back") if final else f"v{k}"
        legs.append(Leg(f"{room.id}_{name}", vx, vy))
    legs.append(Leg(f"{room.id}_out", last, 0.0, slow=True))
    return legs


def survey_route() -> list[Leg]:
    """Проезд-съёмка этажа от спавна (0, 0, 0): холл, тамбур, вахта и объезд холла, все комнаты с запада
    на восток (северная раньше южной при одной и той же двери) с объездом внутри, конец коридора и
    возврат в холл курсом 0."""
    extra = {p.name: p for p in bf.EXTRA_POINTS}
    end, hall = extra["corridor_end"], extra["hall"]
    legs = [Leg(name, x, y, slow) for name, x, y, slow in _hall_loop()]
    hall_vertices = _hall_plan().vertices
    for k, (vx, vy) in enumerate(hall_vertices, 1):
        legs.append(Leg("corridor_mouth" if k == len(hall_vertices) else f"hall_v{k}", vx, vy))
    rooms = sorted(bf.ROOMS, key=lambda r: (bf.room_doors(r)[0].center, r.side != "north"))
    for room in rooms:
        legs += _room_legs(room)
    legs.append(Leg("corridor_end", end.x, end.y))
    legs.append(Leg("home", hall.x, hall.y, yaw=hall.yaw))
    return legs


SPAWN = Pose2D(0.0, 0.0, 0.0)


def pivot_of(pose: Pose2D, pivot_m: float = PIVOT_M) -> tuple[float, float]:
    """Центр вращения корпуса в позе ``pose`` (``base_footprint``)."""
    return (pose.x - pivot_m * math.cos(pose.yaw), pose.y - pivot_m * math.sin(pose.yaw))


def _base_at(x: float, y: float, yaw: float, pivot_m: float) -> Pose2D:
    return Pose2D(x + pivot_m * math.cos(yaw), y + pivot_m * math.sin(yaw), yaw)


def route_length(legs: Sequence[Leg], start: tuple[float, float] | None = None) -> float:
    """Длина пути центра вращения от ``start`` (по умолчанию — от его места на спавне)."""
    pts = [pivot_of(SPAWN) if start is None else start] + [(leg.x, leg.y) for leg in legs]
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


def _sweep(a: float, b: float, step: float) -> list[float]:
    """Курсы разворота на месте от ``a`` к ``b`` кратчайшей дугой, с шагом не больше ``step``."""
    d = wrap_angle(b - a)
    n = max(1, int(math.ceil(abs(d) / step)))
    return [wrap_angle(a + d * i / n) for i in range(n + 1)]


def route_poses(
    legs: Sequence[Leg],
    start: Pose2D = SPAWN,
    step_m: float = 0.05,
    step_rad: float = math.radians(5),
    pivot_m: float = PIVOT_M,
) -> Iterable[tuple[str, Pose2D]]:
    """Позы корпуса (``base_footprint``) на маршруте: разворот вокруг центра вращения в начале отрезка,
    ход центра вращения по прямой, доворот в конце."""
    (x, y), yaw = pivot_of(start, pivot_m), start.yaw
    for leg in legs:
        dx, dy = leg.x - x, leg.y - y
        length = math.hypot(dx, dy)
        heading = math.atan2(dy, dx) if length > 1e-9 else yaw
        for a in _sweep(yaw, heading, step_rad):
            yield leg.name, _base_at(x, y, a, pivot_m)
        n = max(1, int(math.ceil(length / step_m)))
        for i in range(1, n + 1):
            yield leg.name, _base_at(x + dx * i / n, y + dy * i / n, heading, pivot_m)
        x, y, yaw = leg.x, leg.y, heading
        if leg.yaw is not None:
            for a in _sweep(heading, leg.yaw, step_rad):
                yield leg.name, _base_at(x, y, a, pivot_m)
            yaw = leg.yaw


def route_clearance(
    legs: Sequence[Leg], boxes: Sequence[Box] | None = None, start: Pose2D = SPAWN, pivot_m: float = PIVOT_M
) -> tuple[float, str]:
    """Наименьший зазор корпуса до стен и мебели на всём маршруте и имя отрезка, где он достигнут."""
    boxes = list(bf.floor_boxes()) if boxes is None else list(boxes)
    best, where = math.inf, ""
    for name, pose in route_poses(legs, start, pivot_m=pivot_m):
        gap = clearance(pose, boxes, search_radius=1.5)
        if gap < best:
            best, where = gap, name
    return best, where


# ── Закон руления ────────────────────────────────────────────────────────────────────────────


@dataclass(frozen=True)
class Drive:
    """Темп и усиления «оператора». Скорости — ниже пределов пульта (1.0 м/с, joystick_params.yaml)."""

    v_max: float = 0.30
    v_slow: float = 0.18
    v_min: float = 0.05
    w_max: float = 0.6
    w_min: float = 0.12
    k_w: float = 1.8
    #: точка прицеливания — на линии отрезка, на столько впереди проекции робота
    lookahead_m: float = 0.4
    #: отрезок пройден, когда до его конца вдоль линии осталось не больше
    arrive_m: float = 0.04
    #: сбрасывать скорость линейно на последних метрах отрезка
    slow_before_m: float = 0.5
    #: разворот на месте: начать, если курс мимо точки прицеливания больше, закончить — когда меньше
    turn_start_rad: float = 0.5
    turn_done_rad: float = 0.06
    #: допуск доворота в заданный курс в конце отрезка
    yaw_tol_rad: float = 0.04
    #: центр вращения корпуса — столько метров за ``base_footprint``: по линии отрезка ведётся он
    pivot_m: float = PIVOT_M


@dataclass(frozen=True)
class Command:
    """Команда и состояние: ``turning`` — разворот на месте, ``done`` — отрезок пройден."""

    vx: float
    wz: float
    turning: bool
    done: bool
    along: float
    cross: float


def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def _spin_rate(err: float, drive: Drive) -> float:
    return math.copysign(_clamp(drive.k_w * abs(err), drive.w_min, drive.w_max), err)


def steer(
    pose: Pose2D,
    a: tuple[float, float],
    b: tuple[float, float],
    turning: bool,
    slow: bool = False,
    drive: Drive = Drive(),
) -> Command:
    """Команда на отрезке ``a → b`` из позы ``pose`` (истина, ``base_footprint``).

    По линии ведётся центр вращения корпуса (``pivot_m`` за ``base_footprint``): ``along`` и ``cross`` —
    его путь вдоль отрезка и боковой уход от линии (влево — плюс). Прицел — точка на линии на
    ``lookahead_m`` впереди его проекции (линия продолжается за конец: у самого конца курс не дёргается).
    Курс мимо прицела больше ``turn_start_rad`` — разворот на месте до ``turn_done_rad``, потом ход.
    """
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = math.hypot(dx, dy)
    if length < 1e-9:
        return Command(0.0, 0.0, False, True, 0.0, 0.0)
    ux, uy = dx / length, dy / length
    px, py = pivot_of(pose, drive.pivot_m)
    rx, ry = px - a[0], py - a[1]
    along = rx * ux + ry * uy
    cross = -rx * uy + ry * ux
    remaining = length - along
    if remaining <= drive.arrive_m:
        return Command(0.0, 0.0, False, True, along, cross)
    aim = along + drive.lookahead_m
    tx, ty = a[0] + ux * aim, a[1] + uy * aim
    err = wrap_angle(math.atan2(ty - py, tx - px) - pose.yaw)
    if abs(err) > drive.turn_start_rad or (turning and abs(err) > drive.turn_done_rad):
        return Command(0.0, _spin_rate(err, drive), True, False, along, cross)
    limit = drive.v_slow if slow else drive.v_max
    ramp = drive.v_min + (limit - drive.v_min) * _clamp(remaining / drive.slow_before_m, 0.0, 1.0)
    vx = max(drive.v_min, ramp * max(0.0, math.cos(err)))
    wz = _clamp(drive.k_w * err, -drive.w_max, drive.w_max)
    return Command(vx, wz, False, False, along, cross)


def turn_to(yaw: float, target: float, drive: Drive = Drive()) -> tuple[float, bool]:
    """Доворот на месте в курс ``target``: угловая скорость и «готово»."""
    err = wrap_angle(target - yaw)
    if abs(err) <= drive.yaw_tol_rad:
        return 0.0, True
    return _spin_rate(err, drive), False


@dataclass(frozen=True)
class StallPolicy:
    """Что делает «оператор», когда корпус встал (защита держит стоп, пока команда толкает в препятствие):
    отпускает стик, ждёт и пробует снова; после ``retries`` повторов на одном отрезке съёмка прервана."""

    #: корпус стоит, если за это время (sim-секунды) не сдвинулся на ``move_m`` и не повернулся на ``move_rad``
    stall_s: float = 8.0
    move_m: float = 0.03
    move_rad: float = 0.03
    #: на сколько отпустить стик перед новой попыткой
    release_s: float = 2.5
    retries: int = 3

    def moved(self, was: Pose2D, now: Pose2D) -> bool:
        turned = abs(wrap_angle(now.yaw - was.yaw)) > self.move_rad
        return math.hypot(now.x - was.x, now.y - was.y) > self.move_m or turned

    def stalled(self, still_s: float) -> bool:
        return still_s > self.stall_s

    def give_up(self, retries: int) -> bool:
        return retries > self.retries


class LegRun:
    """Проезд одного отрезка «оператором»: на каждый такт — команда стику. Часов и ROS не знает.

    Куда рулить, решают :func:`steer` и :func:`turn_to`, что делать, когда корпус встал, —
    :class:`StallPolicy`. Один и тот же проезд ведут съёмка карты на стенде (``building_step.py``) и прогон
    слоя карты (``map_layer_bench``).
    """

    def __init__(
        self,
        leg: Leg,
        a: tuple[float, float],
        now: float,
        pose: Pose2D,
        drive: Drive = Drive(),
        stall: StallPolicy = StallPolicy(),
    ):
        self.leg = leg
        #: None — едем; True — отрезок пройден; False — корпус стоит, повторы кончились
        self.passed: bool | None = None
        #: наибольший боковой уход от линии на ходу (разворот на месте не считается)
        self.cross_max_m = 0.0
        self.retries = 0
        self._a = a
        self._drive = drive
        self._stall = stall
        self._turning = False
        self._line_done = False
        self._mark = (now, pose)
        self._released_till: float | None = None

    def command(self, now: float, pose: Pose2D) -> tuple[float, float]:
        """Команда на такт ``now``: ``(vx, wz)``. Стик отпущен или отрезок кончился — нули."""
        if self.passed is not None or self._released(now, pose):
            return 0.0, 0.0
        command = self._aim(pose)
        if self.passed is None and self._stuck(now, pose):
            return 0.0, 0.0
        return command

    def _aim(self, pose: Pose2D) -> tuple[float, float]:
        """Ход по линии отрезка, потом доворот в его курс."""
        if not self._line_done:
            cmd = steer(pose, self._a, (self.leg.x, self.leg.y), self._turning, self.leg.slow, self._drive)
            self._turning = cmd.turning
            if not cmd.turning:
                self.cross_max_m = max(self.cross_max_m, abs(cmd.cross))
            if not cmd.done:
                return cmd.vx, cmd.wz
            self._line_done = True
        wz, turned = (0.0, True) if self.leg.yaw is None else turn_to(pose.yaw, self.leg.yaw, self._drive)
        if turned:
            self.passed = True
        return 0.0, wz

    def _released(self, now: float, pose: Pose2D) -> bool:
        """Стик отпущен после остановки. Выждали — отсчёт «стоит» начинается заново."""
        if self._released_till is None:
            return False
        if now < self._released_till:
            return True
        self._released_till, self._mark = None, (now, pose)
        return False

    def _stuck(self, now: float, pose: Pose2D) -> bool:
        """Корпус встал: отпустить стик и попробовать ещё раз, а после последнего повтора — бросить отрезок."""
        since, was = self._mark
        if self._stall.moved(was, pose):
            self._mark = (now, pose)
            return False
        if not self._stall.stalled(now - since):
            return False
        self.retries += 1
        if self._stall.give_up(self.retries):
            self.passed = False
        else:
            self._released_till = now + self._stall.release_s
        return True


def estimate_s(legs: Sequence[Leg], drive: Drive = Drive(), start: Pose2D = SPAWN) -> float:
    """Оценка времени съёмки, sim-секунд: ход на предельных скоростях отрезков и развороты на ``w_max``.

    Нижняя оценка: разгон, сброс скорости у конца отрезка и остановки защиты не учтены.
    """
    total, (x, y), yaw = 0.0, pivot_of(start, drive.pivot_m), start.yaw
    for leg in legs:
        dx, dy = leg.x - x, leg.y - y
        length = math.hypot(dx, dy)
        heading = math.atan2(dy, dx) if length > 1e-9 else yaw
        total += abs(wrap_angle(heading - yaw)) / drive.w_max
        total += length / (drive.v_slow if leg.slow else drive.v_max)
        x, y, yaw = leg.x, leg.y, heading
        if leg.yaw is not None:
            total += abs(wrap_angle(leg.yaw - heading)) / drive.w_max
            yaw = leg.yaw
    return total
