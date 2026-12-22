"""Разворот на месте до свободного курса (#4475). Решение — код, не контроллер и не LLM.

HIL 06.11 / 09.11 (`docs/research/2026-11-05-nav2-hil-tuning.md` §8, §10): путь к цели есть,
робот стоит лицом в перегородку проёма или в торец тупика, прогресс нулевой. DWB в этой позе
не выбирает разворот (`path=0`), а recovery `Spin` на фиксированные 1.57 рад в тупике 1.1 м
честно падает «Collision Ahead»: вокруг задней оси полный оборот не влезает.

Здесь только выбор угла. «Свободен» — тот же зазор, который уже измеряет защита
(`proximity.gap` и её порог, вызывающий передаёт его сам): нового числа модуль не вводит.
Вызывающий шлёт `Spin` на возвращённый угол и только потом `FollowPath`. Угол `None` —
Spin не слать.

Что из этого работает на роботе (08.12.2026). Узел дерева зовёт `turn_before_follow`, и в ней
один случай: цель позади и смотрит назад — разворот лицом к пути (`turn_to_path_behind`), проверен
в HIL. Ветка «нос в стене» (`free_spin`) узлом не вызывается. До 08.12 она не работала ни разу:
узел дерева не получал скан, а штатный `Spin` Humble читал угол до его появления на доске (в Nav2 1.5.4 `Spin`
читает угол на каждом старте — опись уборки §12.2). Её
проверка дуги ничего не отсекает (`ARC_CLEARANCE_M = 0`, зазор отрицательным не бывает), а при
зазоре носа меньше 0.09 м угол корпуса вокруг задней оси выходит вперёд за линию носа на 0.092 м.
Включать её можно после прогона в HIL со сценой «нос в перегородке»; функция и её тесты оставлены.

Кто ведёт ход назад (#5444). Когда путь уходит назад, а разворота не будет («сдай назад», тупик), DWB едет по
нему задом. Его критик `PreferForward` штрафует любой ход назад — он решает ничью оценок у дверей (#4475) и не
знает, куда ведёт путь: стенд разворотов 11.12.2026, 0.8 м назад — 8.6–15.5 с и 7–17 смен знака скорости вместо
6.5–7.0 с без единой. Узел дерева поэтому спрашивает ещё и `path_behind` и такой путь отдаёт второму
экземпляру DWB, без этого критика. Путь сбоку ему не отдаётся: граница «позади» здесь —
``BACK_UP_BEARING_RAD``, а не ±90° разворота.
"""

from __future__ import annotations

import math
from typing import Optional, Sequence, Tuple

from rob_box_teleop.proximity import Body

Point = Tuple[float, float]
Pose = Tuple[float, float, float]

#: Шаг перебора курса, рад. На носу корпуса (~0.31 м) это ~1.5 см — мельче клетки costmap 0.05 м.
HEADING_STEP_RAD = 0.05
#: Сколько точек должны подтвердить стену по курсу: один луч-призрак не разворачивает.
WALL_MIN_POINTS = 2
#: Дуга разворота не должна пересекать точки скана. 0 — контур не задевает стену.
#: Это не порог стопа защиты на развороте (``proximity.spin_stop``): тот стопит уже крутящийся корпус, а здесь
#: робот ещё стоит и только выбирает, влезет ли короткий поворот. Ослаблять порог защиты нельзя.
ARC_CLEARANCE_M = 0.0
#: Смещение центра вращения от base_footprint назад по x, м. HIL 09.11 §10: в Gazebo
#: разворот идёт вокруг задней оси (−0.144, 0), base_footprint ходит по кругу R = 0.144 м.
#: Центр живого робота не мерен (там же) — пока берётся измеренный сим, не новое число.
#: None — крутить вокруг базы (проверка «влезает ли контур на месте»).
REAR_AXLE_X_M = -0.144
#: Первая точка пути дальше этого — уже «куда ехать», а не сама поза робота.
PATH_STEP_M = 0.05
#: Задним ходом — только короткий путь («сдай назад»). Длиннее — разворот лицом к пути, куда бы ни смотрела
#: цель. Граница — где два разворота на 180° окупаются ходом вперёд: 2·π / 0.6 рад/с ≈ 10.5 с против разницы
#: хода назад 0.10 м/с и вперёд 0.15 м/с, 3.3 с на метр, — около 3 м (скорости DWB из nav2_params.yaml).
BACK_UP_MAX_M = 3.0
#: Задом — когда путь уходит от курса дальше этого, рад. Путь сбоку (90–130°) ведёт обычный контроллер: доворачивать
#: корпус всё равно надо, а задний на таком пути топчется. Чистый сим 22.12.2026
#: (`docs/research/2026-12-22-path-aside-back-up.md`): под 90–120° задом 11 путей из 24 не доехали и 10 вышли
#: дольше, чем носом; со 125° доехали все 30, и задом быстрее. Носом доехали все, поэтому запас 5° — в его сторону.
BACK_UP_BEARING_RAD = math.radians(130.0)


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _world_to_body(pose: Pose, x: float, y: float) -> Point:
    px, py, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = x - px, y - py
    return c * dx + s * dy, -s * dx + c * dy


def body_gap(body: Body, pose: Pose, points: Sequence[Point]) -> float:
    """Наименьший зазор корпуса в позе ``pose`` до точек, м. Точек нет — ``inf``."""
    best = math.inf
    for x, y in points:
        bx, by = _world_to_body(pose, x, y)
        best = min(best, body.gap(bx, by))
    return best


def facing_wall(
    body: Body,
    pose: Pose,
    points: Sequence[Point],
    clearance_m: float,
    min_points: int = WALL_MIN_POINTS,
) -> bool:
    """Нос упирается в стену: в коридоре хода ближе ``clearance_m`` не меньше ``min_points`` точек.

    Коридор — полоса корпуса по ширине впереди носа. Боковая стена тупика в коридор не входит:
    стоя лицом вдоль неё, робот не «лицом в стену».
    """
    if clearance_m <= 0.0 or min_points < 1:
        raise ValueError(f"нужно clearance_m > 0 и min_points ≥ 1, получено {clearance_m}, {min_points}")
    hits = 0
    for x, y in points:
        bx, by = _world_to_body(pose, x, y)
        if bx > body.x_max and body.y_min <= by <= body.y_max and body.gap(bx, by) < clearance_m:
            hits += 1
            if hits >= min_points:
                return True
    return False


def _first_ahead(pose: Pose, path: Sequence[Point]) -> Optional[Point]:
    """Первая точка пути, которая ещё впереди носа. Точка сзади — разворот её не догоняет."""
    px, py, yaw = pose
    fx, fy = math.cos(yaw), math.sin(yaw)
    for x, y in path:
        dx, dy = float(x) - px, float(y) - py
        if dx * dx + dy * dy < PATH_STEP_M * PATH_STEP_M:
            continue
        if dx * fx + dy * fy > 0.0:
            return float(x), float(y)
    return None


def _bearing(pose: Pose, point: Point) -> float:
    """Угол от курса до точки пути, рад. > 0 — точка слева."""
    _px, _py, yaw = pose
    return wrap_angle(math.atan2(point[1] - pose[1], point[0] - pose[0]) - yaw)


def _swept_pose(pose: Pose, spin: float, pivot_x: float) -> Pose:
    """Поза базы после поворота на ``spin`` вокруг точки корпуса ``pivot_x`` (0 — вокруг базы)."""
    px, py, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    # Точка вращения в мире, затем база относительно неё на новом курсе.
    ox, oy = px + c * pivot_x, py + s * pivot_x
    ny = yaw + spin
    nc, ns = math.cos(ny), math.sin(ny)
    return ox - nc * pivot_x, oy - ns * pivot_x, ny


def _arc_holds(
    body: Body,
    pose: Pose,
    points: Sequence[Point],
    spin: float,
    clearance_m: float,
    step_rad: float,
    pivot_x: float,
) -> bool:
    """Каждый шаг поворота до ``spin`` держит зазор корпуса не меньше ``clearance_m``."""
    n = max(1, int(math.ceil(abs(spin) / step_rad)))
    for i in range(1, n + 1):
        if body_gap(body, _swept_pose(pose, spin * i / n, pivot_x), points) < clearance_m:
            return False
    return True


def _outside_body(body: Body, pose: Pose, points: Sequence[Point]) -> Tuple[Point, ...]:
    """Точки вне корпуса в позе ``pose``.

    Колёса, сам корпус и отражения внутри контура отбрасываются — так же, как у защиты
    (`proximity.nearest_threat`, ``gap > 0``): иначе любой разворот «задевал» бы их.
    """
    return tuple((x, y) for x, y in points if body.gap(*_world_to_body(pose, x, y)) > 0.0)


def _arc_clear(
    body: Body,
    pose: Pose,
    points: Sequence[Point],
    spin: float,
    clearance_m: float,
    step_rad: float,
    pivot_x: float,
    min_points: int,
) -> bool:
    """На каждом шаге поворота до ``spin`` ближе ``clearance_m`` меньше ``min_points`` точек.

    Счёт точек — как у защиты: одиночный луч-призрак её не останавливает (`min_points`),
    значит и разворот не запрещает.
    """
    n = max(1, int(math.ceil(abs(spin) / step_rad)))
    for i in range(1, n + 1):
        turned = _swept_pose(pose, spin * i / n, pivot_x)
        close = 0
        for x, y in points:
            if body.gap(*_world_to_body(turned, x, y)) < clearance_m:
                close += 1
                if close >= min_points:
                    return False
    return True


def _path_heading_point(body: Body, pose: Pose, path: Sequence[Point]) -> Optional[Point]:
    """Точка, по которой судят, куда уходит путь: первая дальше длины корпуса от базы.

    Путь NavFn идёт по клеткам costmap и у старта гуляет на клетку вбок (0.05 м). На полдлины
    корпуса это 9° ошибки азимута — HIL 08.12: разворот на 170° вместо 177°, нос в 0.17 м от
    проёма смотрит мимо оси, защита стопит по косяку. На длину корпуса — вдвое меньше. Мера
    взята из того же footprint, нового числа нет. Путь короче корпуса — ``None``: цель рядом,
    разворот до хода ничего не даёт.
    """
    px, py, _yaw = pose
    reach = body.x_max - body.x_min
    for x, y in path:
        if math.hypot(float(x) - px, float(y) - py) > reach:
            return float(x), float(y)
    return None


def turn_to_path_behind(
    body: Body,
    pose: Pose,
    points: Sequence[Point],
    path: Sequence[Point],
    clearance_m: float,
    *,
    min_points: int = WALL_MIN_POINTS,
    step_rad: float = HEADING_STEP_RAD,
    pivot_x: float = REAR_AXLE_X_M,
) -> Optional[float]:
    """Разворот на месте лицом к пути, который уходит назад. ``None`` — не крутить.

    HIL 08.12 (#4475, `docs/research/2026-11-05-nav2-hil-tuning.md` §14): цель позади —
    DWB при `min_vel_x: -0.1` едет к ней задним ходом, 0.1 м/с, корпус уводит к стене,
    защита стопит. У проёма 0.90 м так прошли 16 прогонов из 20, без стопов и восстановлений — два.

    Путь позади — первая его точка дальше длины корпуса лежит дальше ±90° от курса:
    идти по нему можно только задом. Тогда угол — азимут этой точки, в короткую сторону;
    если та дуга занята, в длинную. Зазор на всей дуге не меньше ``clearance_m`` — не меньше
    порога защиты для разворота на месте (``proximity.spin_stop`` на пределе разворота Nav2): на меньшем
    она остановит корпус посреди поворота. В тупике 1.1 м такой дуги нет — ``None``, и DWB пятится как раньше.

    Дуга проверяется дважды: вокруг ``pivot_x`` (задняя ось, так вращается сим-шасси) и
    вокруг базы. Центр вращения живого робота не мерен (§10.4), а углы корпуса в этих двух
    случаях заметают разное: передние шире вокруг задней оси, задние — вокруг базы.
    """
    if step_rad <= 0.0:
        raise ValueError(f"step_rad > 0, получено {step_rad}")
    if clearance_m <= 0.0 or min_points < 1:
        raise ValueError(f"нужно clearance_m > 0 и min_points ≥ 1, получено {clearance_m}, {min_points}")
    target = _path_heading_point(body, pose, path)
    if target is None:
        return None
    toward = _bearing(pose, target)
    if abs(toward) <= math.pi / 2:
        return None
    pts = _outside_body(body, pose, tuple((float(x), float(y)) for x, y in points))
    pivots = tuple(dict.fromkeys((pivot_x, 0.0)))
    sign = 1.0 if toward >= 0.0 else -1.0
    for spin in (toward, toward - sign * 2.0 * math.pi):
        if all(_arc_clear(body, pose, pts, spin, clearance_m, step_rad, pivot, min_points) for pivot in pivots):
            return spin
    return None


def path_behind(body: Body, pose: Pose, path: Sequence[Point]) -> bool:
    """Путь уходит назад: по нему от позы ``pose`` быстрее идти задом (#5444).

    Точка та же, что у разворота (`turn_to_path_behind`): первая точка пути дальше длины корпуса. Граница другая:
    дальше ±``BACK_UP_BEARING_RAD`` от курса, а не ±90°. Путь короче корпуса судят по его концу, если тот дальше
    ``PATH_STEP_M``: цель в полуметре позади — тоже ход назад, а разворот перед таким ходом не нужен и там, и там.

    Сама по себе функция не решает, ехать ли задом: путь позади узел дерева сначала предлагает развернуть
    (`turn_before_follow`). Задом едут, когда разворота нет, — тогда FollowPath получает контроллер без штрафа
    за ход назад.
    """
    target = _path_heading_point(body, pose, path)
    if target is None and path:
        x, y = path[-1]
        if math.hypot(float(x) - pose[0], float(y) - pose[1]) > PATH_STEP_M:
            target = (float(x), float(y))
    return target is not None and abs(_bearing(pose, target)) > BACK_UP_BEARING_RAD


def path_length(path: Sequence[Point]) -> float:
    """Длина пути по его точкам, м."""
    points = [(float(x), float(y)) for x, y in path]
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))


def turn_before_follow(
    body: Body,
    pose: Pose,
    points: Sequence[Point],
    path: Sequence[Point],
    clearance_m: float,
    goal_yaw: Optional[float],
    *,
    min_points: int = WALL_MIN_POINTS,
    step_rad: float = HEADING_STEP_RAD,
    pivot_x: float = REAR_AXLE_X_M,
) -> Optional[float]:
    """Угол разворота, который дерево шлёт перед FollowPath. ``None`` — не крутить.

    ``goal_yaw`` — курс цели в системе ``pose``; ``None`` — неизвестен.
    Путь уходит назад и дуга свободна — разворот лицом к пути (`turn_to_path_behind`), если верно
    хотя бы одно:

    * цель смотрит от текущего курса дальше ±90°: корпусу всё равно разворачиваться, и лучше
      сделать это до хода, чем ехать метры задом и доворачивать у цели;
    * путь длиннее ``BACK_UP_MAX_M``: это не «сдай назад», а дорога. HIL 08.12 на этаже: из
      комнаты в комнату с тем же курсом (обе по одну сторону коридора) робот выезжал задом через
      дверь и дальше по коридору — 8–31 восстановление на выезд, до отказа цели; из комнаты в
      комнату напротив (курс цели обратный, разворот был) — 39 с без единого восстановления.

    Короткий путь назад к цели, которая смотрит туда же, куда нос («сдай назад»), или с неизвестным
    курсом — разворота нет, DWB пятится как раньше.

    `free_spin` («нос в стене») сюда не входит — см. заголовок модуля.
    """
    same_way = goal_yaw is None or abs(wrap_angle(float(goal_yaw) - pose[2])) <= math.pi / 2
    if same_way and path_length(path) <= BACK_UP_MAX_M:
        return None
    return turn_to_path_behind(
        body, pose, points, path, clearance_m, min_points=min_points, step_rad=step_rad, pivot_x=pivot_x
    )


def free_spin(
    body: Body,
    pose: Pose,
    points: Sequence[Point],
    path: Sequence[Point],
    clearance_m: float,
    *,
    min_points: int = WALL_MIN_POINTS,
    step_rad: float = HEADING_STEP_RAD,
    pivot_x: float = REAR_AXLE_X_M,
) -> Optional[float]:
    """Кратчайший разворот на месте до курса, где нос свободен и путь впереди. ``None`` — не крутить.

    Все условия сразу: путь не пуст; нос упёрт в стену (зазор коридора хода меньше
    ``clearance_m``); есть поворот не длиннее 180°, на котором контур не пересекает
    точки скана, и после него первая точка пути лежит впереди носа (±90°). Бросок сразу
    на азимут пути не годится: нос ещё в перегородке, а путь уходит в щель сбоку —
    крутим только до щели. ``clearance_m`` на дугу не переносится: это порог «нос в стене»,
    не запас крутящегося корпуса (его держит защита, и здесь он не ослабляется).

    Уже свободный курс, пустой путь и дуга, которая задевает стену (тупик 1.1 м, полный
    оборот), возвращают ``None``. Фиксированный Spin туда не шлётся.
    """
    if step_rad <= 0.0:
        raise ValueError(f"step_rad > 0, получено {step_rad}")
    pts = tuple((float(x), float(y)) for x, y in points)
    goal = _first_ahead(pose, path)
    if goal is None or not facing_wall(body, pose, pts, clearance_m, min_points):
        return None
    toward = _bearing(pose, goal)
    sign = 1.0 if toward >= 0.0 else -1.0
    n = int(math.ceil(abs(toward) / step_rad))
    for k in range(1, n + 1):
        spin = wrap_angle(sign * k * step_rad)
        turned = _swept_pose(pose, spin, pivot_x)
        if not _arc_holds(body, pose, pts, spin, ARC_CLEARANCE_M, step_rad, pivot_x):
            return None
        if facing_wall(body, turned, pts, clearance_m, min_points):
            continue
        if abs(_bearing(turned, goal)) > math.pi / 2:
            continue
        return spin
    return None
