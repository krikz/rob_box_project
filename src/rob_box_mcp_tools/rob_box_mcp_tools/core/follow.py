"""Ехать за человеком (#6036): удержать его от кадра к кадру, решить, куда ехать и когда он потерян.

Модуль без ROS. Точки человека в кадре карты считает тул (``tools.follow``) так же, как подъезд (``core.approach``):
глубина, а без неё - бокс и лидар. Здесь - остальное, по шагам (:func:`step`):

* :class:`Track` - где человек был в последний раз, каким путём шёл, его скорость и когда его видели;
* :func:`associate` - какое из свежих наблюдений - он: то же лицо (``candidate_id``), иначе ближайшее к предсказанной
  точке в воротах, которые растут со временем без наблюдений (человек идёт до :data:`GATE_SPEED_MPS`);
* :func:`aim` - цель, пока он виден: по прямой, если робот по ней проходит, иначе - по следу человека;
* :func:`chase` - цель, когда он скрылся: туда, где его видели, лицом туда, куда он шёл; там робот осматривается;
* :func:`lost` - потерян: стоп и фраза.

Почему по положению, а не по лицу: человек, за которым едут, идёт от робота - лица в кадре нет, есть только
``person`` YOLO. Лицо узнаётся в начале (по имени) и помогает, если снова в кадре.

Почему не всегда по прямой (#7023): человек сворачивает за угол, и точка за дистанцию до него на прямой попадает в стену
этого угла. Nav2 пути в стену не строит, контроллер упирается в неё и обрывает слежение, а скрывшегося робот раньше ждал
на месте. Где прошёл человек, там обычно пройдёт и робот, поэтому за углом и в проёме цель стоит на его следе.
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
#: Робот стоит столько и никого не видит - пора посмотреть в другую сторону, с.
LOOK_S = 2.0
#: Осматриваясь, робот поворачивается на столько в обе стороны от хода человека, рад (камера видит ±35°).
LOOK_RAD = math.pi / 2.0
#: Сдвиг и поворот меньше - робот стоит, м и рад.
STILL_M = 0.05
STILL_RAD = 0.1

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
    робот смотрит сейчас; ``None`` - ещё едет туда, где его видел), ``robot`` и ``moved_at`` - поза последнего сдвига
    робота и его время. Все времена - часы тула.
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
    track = replace(track, seen_at=seen_at, course=None, looks=None)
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


def _facing(path: Sequence[Vec2], index: int, heading: float, obstacles: Sequence[Vec2]) -> float:
    """Курс в точке ``path[index]``: ``heading``, а где корпусу не повернуться - вдоль дороги."""
    behind = path[min(index + PATH_SPAN, len(path) - 1)]
    ahead = path[max(index - PATH_SPAN, 0)]
    if behind == ahead or clear(obstacles, behind, path[index], TURN_M):
        return heading
    return _heading(behind, ahead)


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

    Прямая - если корпус по ней проходит (или лидар молчит: ``obstacles`` - ``None``). Иначе - самое близкое к человеку
    место на дороге к нему (:func:`_path`), где робот помещается. Нет и такого, или человек уже рядом - стоять.
    """
    direct = ap.plan_approach(robot, yaw, track.point, stop_m, slack_m=0.0)
    if obstacles is None:
        return direct
    if not direct.turn_only:
        if clear(obstacles, robot, direct.goal, BODY_M):
            return direct
        path = _path(track, robot)
        for index, place in enumerate(path):
            if math.dist(place, track.point) >= stop_m and clear(obstacles, place, place, BODY_M):
                heading = _facing(path, index, _heading(place, track.point), obstacles)
                travel = math.dist(robot, place)
                return ap.ApproachPlan(place, heading, direct.distance_m, travel, False, OPTION_TRAIL)
    return _stand(track, robot, yaw, direct.heading, obstacles)


def chase(track: Track, robot: Vec2, yaw: float, stop_m: float, obstacles: Sequence[Vec2]) -> ap.ApproachPlan:
    """Цель, когда человек скрылся: туда, где его видели последний раз, лицом туда, куда он шёл.

    Там надо повернуться, поэтому робот заезжает по его ходу дальше (до :data:`ONWARD_M`) - на первое место, где корпус
    поворачивается. Нет такого или на дороге кто-то стоит (он мог встать сразу за углом) - робот встаёт раньше: где
    помещается и ``stop_m`` впереди свободны.
    """
    course = track.course
    end = track.point[0] + ONWARD_M * math.cos(course), track.point[1] + ONWARD_M * math.sin(course)
    onward = _sampled((end, track.point))[:-1]
    path = onward + _path(track, robot)
    room = [min((math.dist(place, point) for point in obstacles), default=math.inf) for place in path]
    seen = len(onward)

    def plan(index: int) -> ap.ApproachPlan:
        heading = _facing(path, index, course, obstacles)
        distance, travel = math.dist(robot, track.point), math.dist(robot, path[index])
        return ap.ApproachPlan(path[index], heading, distance, travel, False, OPTION_HIDDEN)

    for index in range(seen, -1, -1):
        if room[index] < BLOCKED_M:
            break
        if min(room[index:index + PATH_SPAN + 1]) >= TURN_M:
            return plan(index)
    ahead = round(stop_m / PATH_STEP_M)
    for index in range(seen, len(path)):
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


def _hide(track: Track, robot: Vec2, now: float) -> Track:
    """Трек скрывшегося: куда он шёл (стоял - от робота к нему). Шёл мимо робота назад - посмотреть ему вслед."""
    ahead = _heading(robot, track.point)
    walked = math.hypot(*track.velocity) > WALKING_MPS
    course = math.atan2(track.velocity[1], track.velocity[0]) if walked else ahead
    past = abs(ap.wrap(course - ahead)) > 2.0 * math.pi / 3.0
    return replace(track, course=course, looks=(course,) if past else None, moved_at=now)


def _with_robot(track: Track, robot: Vec2, yaw: float, now: float) -> Track:
    """Трек с позой робота: сдвинулся или повернулся - запомнить, где и когда."""
    pose = robot[0], robot[1], yaw
    if track.robot is None:
        return replace(track, robot=pose)
    x, y, theta = track.robot
    if math.dist(robot, (x, y)) < STILL_M and abs(ap.wrap(yaw - theta)) < STILL_RAD:
        return track
    return replace(track, robot=pose, moved_at=now)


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
        return track, aim(track, robot, yaw, stop_m, obstacles)
    if obstacles is None:
        return track, None
    if track.course is None:
        if not slipped_away(track, obstacles, now):
            return track, None
        track = _hide(track, robot, now)
    elif track.looks != () and now - track.moved_at > LOOK_S:
        looks = _looks(track, robot, obstacles) if track.looks is None else track.looks[1:]
        track = replace(track, looks=looks, moved_at=now if looks else track.moved_at)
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
