"""Ехать за человеком (#6036): удержать его от кадра к кадру, решить, куда ехать и когда он потерян.

Модуль без ROS. Точки человека в кадре карты считает тул (``tools.follow``) так же, как подъезд (``core.approach``):
глубина, а без неё - бокс и лидар. Здесь - остальное, по шагам (:func:`step`):

* :class:`Track` - где человек был в последний раз, каким путём шёл, его скорость и когда его видели;
* :func:`associate` - какое из свежих наблюдений - он: то же лицо (``candidate_id``), иначе ближайшее к предсказанной
  точке в воротах, которые растут со временем без наблюдений (человек идёт до :data:`GATE_SPEED_MPS`);
* :func:`aim` - цель, пока он виден: по прямой, если робот проходит по ней до самого человека, иначе - по его следу;
* :func:`chase` - цель, когда он скрылся: туда, где его видели, лицом туда, куда он шёл; там робот осматривается;
* :func:`lost` - потерян: стоп и фраза;
* :func:`no_way` - человек виден, а робот стоит вдали от цели: пути нет - тоже стоп и фраза.

Почему по положению, а не по лицу: человек, за которым едут, идёт от робота - лица в кадре нет, есть только
``person`` YOLO. Лицо узнаётся в начале (по имени) и помогает, если снова в кадре.

Почему не всегда по прямой (#7023): человек сворачивает за угол, и точка за дистанцию до него на прямой попадает в стену
этого угла. Nav2 пути в стену не строит, контроллер упирается в неё и обрывает слежение, а скрывшегося робот раньше ждал
на месте. Где прошёл человек, там обычно пройдёт и робот, поэтому за углом и в проёме цель стоит на его следе.
Мало, чтобы робот помещался в самой цели: на прямой к свернувшему он встаёт носом к стене угла, дальше его не пускает
сторож, и контроллер обрывает слежение (стенд 23.12.2026). Поэтому свободна должна быть вся прямая до человека, а
курс в цели не упирает нос в стену.

Почему скрывшегося робот ищет не ровно там, где видел (#7059): точка человека на роботе - из глубины OAK-D, в 6 м она
ошибается на 0.2 м, а детектор на ходу теряет его на 3 с и дольше. «Скорость» стоящего вдали от этого смотрит куда
попало - бывает, что и к роботу, а идущий пропадает из виду за два метра до угла. Поэтому от того, кто не успел бы
дойти до робота, робот не отворачивается; место поиска - куда человек успел дойти, пока там видно, что пусто; а если в
его ходе стена, он свернул.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import Iterable, List, NamedTuple, Optional, Sequence, Tuple

from . import approach as ap

Vec2 = Tuple[float, float]

#: Человека не видно дольше, а робот стоит - потерян: стоп, цель Nav2 снимается. В карточке #6036 было «~1,5 с», но
#: стенд 16.12.2026 показал: наблюдения человека идут 2 в секунду, а когда он поворачивается и начинает идти - провал до
#: 3 с (0, 0, 0 наблюдений в секунду при живом кадре); с 2 с слежение терялось на первом шаге человека три раза из трёх.
#: С 4 с слежение тоже терялось: провал на стенде длился 4 с и больше (замер подписчиком рядом: 0, 0, 0, 0 наблюдений
#: в секунду, потом снова 2 в секунду), а за 6 с человек на ходу уходит из ворот не дальше их предела.
LOST_S = 6.0
#: Дольше человека, которого не видно, робот не ищет, даже если ещё едет, с: 8 м на 0.15 м/с и осмотреться.
SEARCH_S = 90.0
#: Ворота совпадения: наблюдение дальше от предсказанной точки - другой человек, м.
GATE_M = 0.8
#: Насколько ворота растут за секунду без наблюдений: быстрый шаг человека с запасом, м/с.
GATE_SPEED_MPS = 1.6
#: Дольше без наблюдений ворота так не растут: за пару секунд рядом окажется кто угодно.
GATE_MAX_AGE_S = 1.5
#: Сглаживание скорости человека: новая оценка весит столько.
VELOCITY_WEIGHT = 0.5
#: Скорость по двум точкам ближе по времени не считается: дрожание детектора дало бы метры в секунду.
MIN_VELOCITY_DT_S = 0.15
#: Предсказание дальше не тянется: человек мог остановиться.
MAX_PREDICT_S = 1.0

#: Ближе к препятствию центр робота на ходу не проходит, м: полуширина корпуса с запасом Nav2 - 0.333
#: (``footprint`` и ``footprint_padding`` в ``nav2_params.yaml``). Цель ближе планировщик отвергает.
BODY_M = 0.35
#: Ближе к препятствию робот на месте не повернётся, м: угол корпуса с запасом Nav2 - в 0.473 от центра базы, плюс
#: полклетки костмапа. В проёме уже метра курс цели - вдоль следа: недостижимый поворот контроллер сочтёт упором.
TURN_M = 0.5
#: Столько перед центром робота должно быть свободно по курсу цели, м: корпус кончается в 0.306, а за 0.20 до преграды
#: сторож (``proximity_guard``, ``stop_m``) останавливает ход вперёд.
NOSE_M = 0.5
#: Нос упирается в стену - курс отворачивается от неё с таким шагом, рад.
NOSE_STEP_RAD = 0.1
#: Человек прошёл вплотную к стене - место на его следе отодвигается от неё до этого, м: у корпуса, который движется
#: к стене боком, сторож срабатывает в 0.38 от центра (``side_stop_m``).
WALL_M = 0.42
#: Точки лидара в этом квадрате вокруг центра базы - сам робот, м (корпус - до 0.306).
SELF_M = 0.34
#: Лидар видит что-то ближе этого к месту человека - там он сам (или стена вплотную к нему), м.
PERSON_M = 0.25
#: Человек скрылся, а что-то ближе этого к его дороге - там кто-то стоит, м. Косяк двери 0.8 м бывает в 0.2 от неё:
#: камера меряет до груди, и место человека выходит на полкорпуса ближе к роботу.
BLOCKED_M = 0.15

#: След: точки, где человек был, не чаще этого, м, и не больше стольких: 8 м - дальше робот от него не отстаёт
#: (камера и сама видит человека примерно до 8 м).
TRAIL_STEP_M = 0.2
TRAIL_POINTS = 40
#: Место для цели ищется по следу с этим шагом, м.
PATH_STEP_M = 0.1
#: Курс следа считается по стольким шагам назад и вперёд (0.3 м): точки человека дрожат на 5-10 см. На столько же
#: раньше цели Nav2 начинает доворот (``xy_goal_tolerance`` 0.25 м).
PATH_SPAN = 3

#: Не видно столько - пора проверять, не скрылся ли он, с: три кадра подряд при 2 в секунду.
HIDDEN_S = 1.5
#: Медленнее человек стоял, а не шёл, м/с: точка стоящего дрожит, и скорость у неё не ноль.
WALKING_MPS = 0.15
#: За место, где он скрылся, робот заезжает не дальше, м: в двери корпусу не повернуться, а за ней - можно.
ONWARD_M = 1.0
#: Осмотрелся и не нашёл - столько раз проезжает по его ходу ещё :data:`ONWARD_M` и осматривается снова.
ROUNDS = 1
#: В его ходе стена - он свернул: ближайший свободный ход ищется с этим шагом до этого угла, рад.
COURSE_STEP_RAD = math.radians(10.0)
COURSE_TURN_RAD = math.radians(120.0)
#: Стена - сплошное шире этого, м, где соседние точки лидара не дальше :data:`WALL_GAP_M`. Уже - может быть он сам.
WALL_WIDTH_M = 0.5
WALL_GAP_M = 0.2
#: Робот стоит столько и никого не видит - пора посмотреть в другую сторону, с.
LOOK_S = 2.0
#: Осматриваясь, робот поворачивается на столько в обе стороны от хода человека, рад (камера видит ±35°).
LOOK_RAD = math.pi / 2.0
#: Сдвиг и поворот меньше - робот стоит, м и рад.
STILL_M = 0.05
STILL_RAD = 0.1
#: Человек виден, робот стоит столько, с, а до цели ему дальше :data:`NO_WAY_M` - пути нет: щель уже корпуса,
#: загорожено. Ближе - он у цели: контроллер считает её достигнутой в 0.25 м (``xy_goal_tolerance``).
NO_WAY_S = 10.0
NO_WAY_M = 0.5

#: Какая цель выбрана (к ``OPTION_DIRECT`` и ``OPTION_TURN`` подъезда): на следе человека; там, где он скрылся;
#: осмотреться на месте.
OPTION_TRAIL = "trail"
OPTION_HIDDEN = "hidden"
OPTION_LOOK = "look"


class Candidate(NamedTuple):
    """Наблюдение-кандидат: точка в карте, время кадра, улика лица (``candidate_id``, может быть пустой)."""

    point: Vec2
    stamp: float
    candidate_id: str = ""


@dataclass(frozen=True)
class Track:
    """Человек, за которым едем: последняя точка (карта), время её кадра, скорость, улика лица и когда его видели
    (``seen_at`` - часы тула).

    ``trail`` - где он шёл (старые точки первыми), ``solid_at`` - когда на его месте что-то видел лидар, ``course`` -
    скрылся, а шёл туда, рад (``None`` - не скрылся), ``looks`` - куда ещё посмотреть, осматриваясь (первым - куда
    робот смотрит сейчас; ``None`` - ещё едет туда, где его видел), ``rounds`` - сколько раз после осмотра проехал
    дальше, ``robot`` - поза последнего сдвига робота, ``moved_at`` - когда он двигался или стоял у цели. Все времена -
    часы тула.
    """

    point: Vec2
    stamp: float
    seen_at: float
    velocity: Vec2 = (0.0, 0.0)
    candidate_id: str = ""
    trail: Tuple[Vec2, ...] = ()
    solid_at: float = -math.inf
    course: Optional[float] = None
    looks: Optional[Tuple[float, ...]] = None
    rounds: int = 0
    robot: Optional[Tuple[float, float, float]] = None
    moved_at: float = -math.inf


# ============================================================
# Удержание
# ============================================================


def predict(track: Track, stamp: float) -> Vec2:
    """Где человек на момент кадра ``stamp`` по последней точке и скорости (не дальше :data:`MAX_PREDICT_S`)."""
    dt = min(MAX_PREDICT_S, max(0.0, stamp - track.stamp))
    return track.point[0] + track.velocity[0] * dt, track.point[1] + track.velocity[1] * dt


def gate(track: Track, stamp: float) -> float:
    """Радиус ворот для кадра ``stamp``, м."""
    age = min(GATE_MAX_AGE_S, max(0.0, stamp - track.stamp))
    return GATE_M + GATE_SPEED_MPS * age


def _walked_on(track: Track, candidate: Candidate) -> float:
    """Насколько шире ворота, м: пока робот ехал к углу, человек шёл дальше - вперёд или вбок, но не назад."""
    speed, away = math.hypot(*track.velocity), _minus(candidate.point, track.point)
    if _dot(track.velocity, away) < -0.5 * speed * math.hypot(*away):
        return 0.0
    return speed * max(0.0, candidate.stamp - track.stamp - GATE_MAX_AGE_S)


def _same_face(track: Track, candidate: Candidate) -> bool:
    ours, theirs = track.candidate_id, candidate.candidate_id
    return bool(ours and theirs) and (ours.startswith(theirs) or theirs.startswith(ours))


def associate(track: Track, candidates: Sequence[Candidate]) -> Optional[Candidate]:
    """Наблюдение того же человека или ``None``.

    То же лицо в двойных воротах - он (лицо надёжнее положения, а точка лица и тела расходятся). Иначе - ближайшее к
    предсказанной точке в воротах; два человека рядом - ближайший к тому, где был наш.
    """
    best: Optional[Candidate] = None
    best_distance = math.inf
    for candidate in candidates:
        distance = math.dist(candidate.point, predict(track, candidate.stamp))
        limit = gate(track, candidate.stamp) + _walked_on(track, candidate)
        if _same_face(track, candidate) and distance <= 2.0 * limit:
            return candidate
        if distance <= limit and distance < best_distance:
            best, best_distance = candidate, distance
    return best


def advance(track: Track, candidate: Candidate, seen_at: float) -> Track:
    """Трек после совпадения: новая точка, сглаженная скорость, улика лица (если пришла), прежняя точка - в след."""
    track = replace(track, seen_at=seen_at, course=None, looks=None, rounds=0)
    dt = candidate.stamp - track.stamp
    if dt < 0.0:
        return track
    velocity = track.velocity
    if dt >= MIN_VELOCITY_DT_S:
        measured = ((candidate.point[0] - track.point[0]) / dt, (candidate.point[1] - track.point[1]) / dt)
        velocity = (
            VELOCITY_WEIGHT * measured[0] + (1.0 - VELOCITY_WEIGHT) * track.velocity[0],
            VELOCITY_WEIGHT * measured[1] + (1.0 - VELOCITY_WEIGHT) * track.velocity[1],
        )
    trail = track.trail
    if not trail or math.dist(trail[-1], track.point) >= TRAIL_STEP_M:
        trail = (*trail, track.point)[-TRAIL_POINTS:]
    return replace(
        track,
        point=candidate.point,
        stamp=candidate.stamp,
        velocity=velocity,
        candidate_id=candidate.candidate_id or track.candidate_id,
        trail=trail,
    )


# ============================================================
# Что вокруг: лидар и дорога к человеку
# ============================================================


def _minus(a: Vec2, b: Vec2) -> Vec2:
    return a[0] - b[0], a[1] - b[1]


def _dot(a: Vec2, b: Vec2) -> float:
    return a[0] * b[0] + a[1] * b[1]


def _heading(start: Vec2, end: Vec2) -> float:
    return math.atan2(end[1] - start[1], end[0] - start[0])


def obstacle_points(scan: ap.Scan, laser_in_base, robot: Vec2, yaw: float) -> List[Vec2]:
    """Что видит лидар, в кадре карты - без лучей в сам корпус. ``laser_in_base`` - база ← кадр лидара."""
    return [
        ap.base_to_map(point, robot, yaw)
        for point in ap._beam_points(scan, laser_in_base)
        if max(abs(point[0]), abs(point[1])) > SELF_M
    ]


def clear(obstacles: Iterable[Vec2], start: Vec2, end: Vec2, radius: float) -> bool:
    """Ни одной точки лидара ближе ``radius`` к отрезку ``start`` - ``end`` (или к точке, если они совпали)."""
    along = _minus(end, start)
    length = math.hypot(*along)
    ux, uy = (along[0] / length, along[1] / length) if length > 1e-9 else (0.0, 0.0)
    limit = radius * radius
    for x, y in obstacles:
        dx, dy = x - start[0], y - start[1]
        reach = min(length, max(0.0, dx * ux + dy * uy))
        dx, dy = dx - ux * reach, dy - uy * reach
        if dx * dx + dy * dy < limit:
            return False
    return True


def _sampled(line: Sequence[Vec2]) -> List[Vec2]:
    """Точки ломаной не реже чем через :data:`PATH_STEP_M`, вершины - среди них."""
    samples = [line[0]]
    for start, end in zip(line, line[1:]):
        pieces = math.ceil(math.dist(start, end) / PATH_STEP_M)
        dx, dy = _minus(end, start)
        samples.extend((start[0] + dx * k / pieces, start[1] + dy * k / pieces) for k in range(1, pieces + 1))
    return samples


def _path(track: Track, robot: Vec2) -> List[Vec2]:
    """Дорога от человека к роботу: назад по следу до места, ближайшего к роботу, оттуда - прямо к нему."""
    walked = _sampled((track.point, *reversed(track.trail)))
    nearest = min(range(len(walked)), key=lambda i: math.dist(walked[i], robot))
    return walked[:nearest] + _sampled((walked[nearest], robot))


def _forward(place: Vec2, heading: float, distance: float) -> Vec2:
    return place[0] + distance * math.cos(heading), place[1] + distance * math.sin(heading)


def _fitted(place: Vec2, obstacles: Sequence[Vec2]) -> Optional[Vec2]:
    """Место для корпуса: ``place``, а вплотную к стене - отодвинутое от неё; тесно и там - ``None``."""
    wall = min(obstacles, key=lambda point: math.dist(point, place), default=None)
    gap = math.inf if wall is None else math.dist(wall, place)
    if gap >= BODY_M:
        return place
    moved = _forward(place, _heading(wall, place), WALL_M - gap)
    return moved if clear(obstacles, moved, moved, BODY_M) else None


def _facing(path: Sequence[Vec2], index: int, heading: float, obstacles: Sequence[Vec2]) -> float:
    """Курс в точке ``path[index]``: ``heading``, а если нос упрётся в стену - ближайший к нему свободный.

    Свободный ищется в сторону дороги. Где корпусу не повернуться, курс - вдоль дороги.
    """
    place, behind = path[index], path[min(index + PATH_SPAN, len(path) - 1)]
    along = _heading(behind, path[max(index - PATH_SPAN, 0)])
    if not clear(obstacles, behind, place, TURN_M):
        return along
    turn = ap.wrap(along - heading)
    steps = math.ceil(abs(turn) / NOSE_STEP_RAD)
    for k in range(steps):
        course = ap.wrap(heading + turn * k / steps)
        if clear(obstacles, place, _forward(place, course, NOSE_M), BODY_M):
            return course
    return along


# ============================================================
# Куда ехать
# ============================================================


def _stand(track: Track, robot: Vec2, yaw: float, heading: float, obstacles: Sequence[Vec2],
           option: str = ap.OPTION_TURN) -> ap.ApproachPlan:
    """Стоять: повернуться на ``heading``, а в тесноте - остаться прежним курсом."""
    if not clear(obstacles, robot, robot, TURN_M):
        heading = yaw
    return ap.ApproachPlan(robot, heading, math.dist(robot, track.point), 0.0, True, option)


def aim(track: Track, robot: Vec2, yaw: float, stop_m: float,
        obstacles: Optional[Sequence[Vec2]]) -> ap.ApproachPlan:
    """Цель, пока человек виден: робот встанет в ``stop_m`` от него.

    Прямая - если корпус проходит по ней почти до человека (или лидар молчит: ``obstacles`` - ``None``). Иначе - самое
    близкое к человеку место на дороге к нему (:func:`_path`), где робот помещается. Нет и такого, или человек уже
    рядом - стоять.
    """
    direct = ap.plan_approach(robot, yaw, track.point, stop_m, slack_m=0.0)
    if obstacles is None:
        return direct
    if not direct.turn_only:
        near_him = _forward(robot, direct.heading, direct.distance_m - ap.MIN_GOAL_GAP_M)
        if clear(obstacles, robot, near_him, BODY_M):
            return direct
        path = _path(track, robot)
        for index, place in enumerate(path):
            fitted = _fitted(place, obstacles)
            if fitted is not None and math.dist(fitted, track.point) >= stop_m:
                path[index] = fitted
                heading = _facing(path, index, _heading(fitted, track.point), obstacles)
                travel = math.dist(robot, fitted)
                return ap.ApproachPlan(fitted, heading, direct.distance_m, travel, False, OPTION_TRAIL)
    return _stand(track, robot, yaw, direct.heading, obstacles)


def _is_wall(obstacles: Sequence[Vec2], index: int) -> bool:
    """Точка лидара ``index`` - на сплошном шире :data:`WALL_WIDTH_M` (точки идут по порядку лучей)."""
    for side in (1, -1):
        near = index
        while 0 <= near + side < len(obstacles) and math.dist(obstacles[near], obstacles[near + side]) < WALL_GAP_M:
            near += side
            if math.dist(obstacles[near], obstacles[index]) > WALL_WIDTH_M:
                return True
    return False


def _open_course(track: Track, obstacles: Sequence[Vec2]) -> float:
    """Куда он мог пойти: ``course``, а если там стена - ближайший к нему свободный ход.

    После поворота камера успевает увидеть человека раз-другой, и прежний ход ещё смотрит в стену угла. Узкое на его
    ходу курса не меняет: там может стоять он сам.
    """

    def ahead(course: float) -> Tuple[Vec2, Vec2]:
        return _forward(track.point, course, PERSON_M), _forward(track.point, course, ONWARD_M)

    start, end = ahead(track.course)
    hits = [index for index, point in enumerate(obstacles) if not clear((point,), start, end, PERSON_M)]
    if not hits or not _is_wall(obstacles, min(hits, key=lambda index: math.dist(obstacles[index], start))):
        return track.course
    steps = range(1, round(COURSE_TURN_RAD / COURSE_STEP_RAD) + 1)
    courses = (ap.wrap(track.course + side * k * COURSE_STEP_RAD) for k in steps for side in (1, -1))
    return next((course for course in courses if clear(obstacles, *ahead(course), PERSON_M)), track.course)


def _further(track: Track, robot: Vec2, course: float, distance: float, obstacles: Sequence[Vec2]) -> Track:
    """Искать его дальше по ходу ``course``, до ``distance``: где робот повернётся и докуда видно, что его там нет."""
    place = track.point
    for k in range(1, math.floor(distance / PATH_STEP_M) + 1):
        ahead = _forward(track.point, course, k * PATH_STEP_M)
        if not clear(obstacles, track.point, ahead, PERSON_M) or not clear(obstacles, robot, ahead, BLOCKED_M):
            break
        if clear(obstacles, ahead, ahead, TURN_M):
            place = ahead
    if place == track.point:
        return track
    return replace(track, course=course, point=place, trail=(*track.trail, track.point)[-TRAIL_POINTS:])


def chase(track: Track, robot: Vec2, yaw: float, stop_m: float, obstacles: Sequence[Vec2]) -> ap.ApproachPlan:
    """Цель, когда человек скрылся: туда, где его видели последний раз, лицом туда, куда он шёл.

    Там надо повернуться, поэтому робот заезжает по его ходу дальше (до :data:`ONWARD_M`) - на первое место, где корпус
    поворачивается. Нет такого или на дороге кто-то стоит (он мог встать сразу за углом) - робот встаёт раньше: где
    помещается и ``stop_m`` впереди свободны.

    Пока того места не видно (его закрывает угол), в карте препятствий Nav2 человек там ещё стоит: лучи лидара его не
    стёрли, и планировщик пути туда не даёт. Поэтому сначала цель - перед ним, а дальше - когда место открылось.
    """
    course = _open_course(track, obstacles)
    open_to_view = clear(obstacles, robot, track.point, BLOCKED_M)
    onward = _sampled((_forward(track.point, course, ONWARD_M), track.point))[:-1]
    path = onward + _path(track, robot)
    room = [min((math.dist(place, point) for point in obstacles), default=math.inf) for place in path]
    seen = len(onward)

    def plan(index: int) -> ap.ApproachPlan:
        heading = _facing(path, index, course, obstacles)
        distance, travel = math.dist(robot, track.point), math.dist(robot, path[index])
        return ap.ApproachPlan(path[index], heading, distance, travel, False, OPTION_HIDDEN)

    for index in range(seen, -1, -1):
        if not open_to_view or room[index] < BLOCKED_M:
            break
        if min(room[index:index + PATH_SPAN + 1]) >= TURN_M:
            return plan(index)
    ahead = round(stop_m / PATH_STEP_M)
    for index in range(seen, len(path)):
        if not open_to_view and math.dist(path[index], track.point) < ap.MIN_GOAL_GAP_M:
            continue
        if room[index] >= BODY_M and min(room[max(0, index - ahead):index]) >= BLOCKED_M:
            return plan(index)
    return _stand(track, robot, yaw, _heading(robot, track.point), obstacles)


def _looks(track: Track, robot: Vec2, obstacles: Sequence[Vec2]) -> Tuple[float, ...]:
    """Куда посмотреть, осматриваясь: вбок от хода человека, где просторнее, потом в другой бок и снова вперёд.

    Повернуться негде или на месте человека кто-то есть (он сам стоит, а камера его пропускает) - никуда.
    """
    if not clear(obstacles, robot, robot, TURN_M) or not clear(obstacles, track.point, track.point, BLOCKED_M):
        return ()

    def openness(heading: float) -> float:
        ranges = sorted(
            math.dist(robot, point)
            for point in obstacles
            if abs(ap.wrap(_heading(robot, point) - heading)) < math.pi / 4.0
        )
        return ranges[len(ranges) // 2] if ranges else math.inf

    sides = sorted((track.course + LOOK_RAD, track.course - LOOK_RAD), key=openness, reverse=True)
    return (*sides, track.course)


def _look_on(track: Track, robot: Vec2, obstacles: Sequence[Vec2], now: float) -> Track:
    """Посмотреть в следующую сторону; осмотрелся и не нашёл - искать дальше по его ходу (:data:`ROUNDS` раз)."""
    looks = _looks(track, robot, obstacles) if track.looks is None else track.looks[1:]
    if looks:
        return replace(track, looks=looks, moved_at=now)
    further = track
    if track.rounds < ROUNDS:
        further = _further(track, robot, _open_course(track, obstacles), ONWARD_M, obstacles)
    if further is track:
        return replace(track, looks=())
    return replace(further, looks=None, rounds=track.rounds + 1, moved_at=now)


# ============================================================
# Шаг слежения и его конец
# ============================================================


def slipped_away(track: Track, obstacles: Sequence[Vec2], now: float) -> bool:
    """Скрылся: не виден :data:`HIDDEN_S`, и он шёл или его место уже пусто.

    За тем, чего не видел лидар (картинка, отражение, предмет на полу), робот за угол не едет.
    """
    return (
        now - track.seen_at > HIDDEN_S
        and track.seen_at - track.solid_at <= LOST_S
        and (math.hypot(*track.velocity) > WALKING_MPS or clear(obstacles, track.point, track.point, PERSON_M))
    )


def _hide(track: Track, robot: Vec2, obstacles: Sequence[Vec2], now: float) -> Track:
    """Трек скрывшегося: куда он шёл (стоял - от робота к нему) и докуда успел дойти, если роботу там всё видно.

    Шёл к роботу и успел дойти - прошёл мимо назад: посмотреть ему вслед. Не успел - к роботу он и не шёл: это дрожит
    точка стоящего вдали, и отворачиваться от него нельзя.
    """
    ahead, speed = _heading(robot, track.point), math.hypot(*track.velocity)
    walked = speed * (now - track.seen_at)
    course = math.atan2(track.velocity[1], track.velocity[0]) if speed > WALKING_MPS else ahead
    if abs(ap.wrap(course - ahead)) > 2.0 * math.pi / 3.0:
        if walked >= math.dist(robot, track.point) - ap.STOP_DISTANCE_M:
            return replace(track, course=course, looks=(course,), moved_at=now)
        course, walked = ahead, 0.0
    track = replace(track, course=course, moved_at=now)
    if not clear(obstacles, robot, track.point, BLOCKED_M):
        return track
    return _further(track, robot, course, walked, obstacles)


def _with_robot(track: Track, robot: Vec2, yaw: float, now: float) -> Track:
    """Трек с позой робота: сдвинулся или повернулся - запомнить, где и когда."""
    if track.robot is not None:
        x, y, theta = track.robot
        if math.dist(robot, (x, y)) < STILL_M and abs(ap.wrap(yaw - theta)) < STILL_RAD:
            return track
    return replace(track, robot=(robot[0], robot[1], yaw), moved_at=now)


def step(track: Track, candidates: Sequence[Candidate], robot: Vec2, yaw: float, stop_m: float,
         obstacles: Optional[Sequence[Vec2]], now: float) -> Tuple[Track, Optional[ap.ApproachPlan]]:
    """Шаг слежения: трек по свежим наблюдениям и новая цель; ``None`` - едем к прежней.

    ``obstacles`` - точки лидара в карте (:func:`obstacle_points`), ``None`` - свежего скана нет: тогда цель только на
    прямой, и скрывшегося робот не ищет.
    """
    track = _with_robot(track, robot, yaw, now)
    found = associate(track, candidates)
    if found is not None:
        track = advance(track, found, now)
        if obstacles is not None and not clear(obstacles, track.point, predict(track, math.inf), PERSON_M):
            track = replace(track, solid_at=now)
        plan = aim(track, robot, yaw, stop_m, obstacles)
        return (replace(track, moved_at=now) if plan.travel_m <= NO_WAY_M else track), plan
    if obstacles is None:
        return track, None
    if track.course is None:
        if not slipped_away(track, obstacles, now):
            return track, None
        track = _hide(track, robot, obstacles, now)
    elif track.looks != () and now - track.moved_at > LOOK_S:
        track = _look_on(track, robot, obstacles, now)
    if track.looks is None:
        return track, chase(track, robot, yaw, stop_m, obstacles)
    if track.looks:
        return track, _stand(track, robot, yaw, track.looks[0], obstacles, OPTION_LOOK)
    return track, None


def lost(track: Track, now: float, limit_s: float = LOST_S) -> bool:
    """Не видели дольше ``limit_s`` по часам тула (а не по времени кадров: кадров может не быть вовсе).

    Пока робот едет туда, где его видели, или осматривается, время не идёт - но не дольше :data:`SEARCH_S`.
    """
    return now - max(track.seen_at, track.moved_at) > limit_s or now - track.seen_at > SEARCH_S


def no_way(track: Track, now: float) -> bool:
    """Робот стоит вдали от цели дольше :data:`NO_WAY_S`: планировщик не даёт пути или что-то не пускает.

    Без этого при отказах планировщика робот стоял бы молча до конца срока слежения. Скрывшегося раньше снимает
    :func:`lost`.
    """
    return track.robot is not None and now - track.moved_at > NO_WAY_S
