"""Кто из увиденных - тот, за кем едем (#7023): вокруг него стоят и ходят другие.

Модуль без ROS. Человек идёт от робота, лица не видно - остаётся, где он, как шёл и, если зрение это сказало, во что
одет (``core.person_look``). Поэтому робот помнит и остальных (:class:`Other`). Кадр за кадром (:func:`recognise`):

* у каждого, кого робот знает, в кадре не больше одного наблюдения - ближайшее к его дороге (:func:`_owners`);
* кто виден вместе с ним - посторонний (``stranger``): за ним робот уже не поедет. Посторонний и тот, кого впервые видно
  там, куда он ещё не успел бы дойти, и тот, кто шёл к его дороге со стороны;
* его не видно, а незнакомца робот увидел на его дороге и последил за ним (:data:`WATCH_S`) - это он (:func:`_again`);
* в стороне от дороги незнакомец идёт - это он, если робот уже у места, где его видел. Стоит - если робот осмотрелся и
  больше никого не нашёл: чужие стоят повсюду. Осматривается он не дольше, чем надо: где лидар видит одни стены,
  смотреть незачем (:attr:`Around.unseen`);
* мелькнул в проёме, там уже пусто (:attr:`Other.left`), а дальше, куда он успел бы дойти, стоит один - это тот же
  человек (:func:`_unknown`);
* двое на равных - робот не гадает: честно потерять человека лучше, чем уехать за чужим;
* одет иначе - не он, где бы ни стоял; пропал, а нашёлся один одетый так же, и дойти туда он мог, - это он, даже в
  стороне от дороги. Вида нет или он ничего не говорит - судим по дороге, как без него.

Стенд 23.12.2026: человек прошёл в дверь комнаты, где стояли трое, и робот оба раза доехал до чужого. В счёте из 160
сцен с посторонними прежний робот догнал своего в 29 и в 127 уехал за чужим, этот - в 117 и в 16, остальных честно
потерял. На стенде с одеждой (``rob_box_sim.follow_crowd``, вид - с кадров настоящих прохожих, 160 сцен) без неё он
догнал 102 и за чужим уехал 17 раз, с ней - 153 и 4: там чужой одет почти так же.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from itertools import groupby
from typing import List, NamedTuple, Optional, Sequence, Tuple

from .approach import Vec2
from .person_look import ALIKE, UNLIKE, Clothes, Look

#: Человека не видно дольше - он скрылся, с: три кадра подряд при 2 в секунду.
HIDDEN_S = 1.6
#: След: точки, где человек был, не чаще этого, м, и не больше стольких: 8 м - дальше робот от него не отстаёт
#: (камера и сама видит человека примерно до 8 м).
TRAIL_STEP_M = 0.2
TRAIL_POINTS = 40

#: Наблюдение дальше от места, где он был, - другой человек, м, и насколько дальше он уходит за секунду, м/с: быстрый
#: шаг с запасом.
GATE_M = 0.8
GATE_SPEED_MPS = 1.6
#: Дорога: наблюдение не дальше этого в стороне от неё, м. Между соседними кадрами (пауза не дольше второго, с) он мог
#: и свернуть: тогда дорога шире на столько за секунду, м/с.
ROAD_M = 0.5
NEXT_FRAME_S = 1.1
TURN_MPS = 0.5
#: По дороге он мог пройти дальше, чем со скоростью, которую робот намерил.
FASTER = 1.4
#: Дальнего человека камера ставит не туда: глубина OAK-D на 6 м ошибается на 4 %, и ошибка растёт как квадрат
#: дальности. Две такие ошибки на каждый м², м.
BLUR_PER_M2 = 0.0134
#: Ход человека - по наблюдениям за столько, с. Дольше без него узнавать на дороге с одного взгляда нельзя.
STEPS_S = 4.0
#: Прямой кусок хода: точки не дальше этого от прямой, м.
BEND_M = 0.25
#: Сдвиг больше этого и стольких ошибок камеры - идёт, м; за меньшее время, с, не судим.
SHIFT_M = 0.3
WALK_BLURS = 1.5
WALK_MIN_S = 0.4
#: Идёт ли чужой, робот решает строже: сдвиг больше стольких порогов - идёт, меньше стольких - стоит, между ними рано
#: судить. А быстрее этого, м/с, в помещении не ходят - это ошибка камеры.
SURELY = 1.5
HARDLY = 0.5
TOO_FAST_MPS = 2.0
#: Точек не меньше первого, и легли на прямую ровно: сдвиг больше стольких отклонений от неё - идёт, камера здесь точна.
EVEN_TIMES = 4
EVEN = 10.0

#: Двое ближе этого друг к другу - один человек: лицо и тело, два узла зрения, м.
SAME_M = 0.6
#: Незнакомец - он, если за ним следили столько, с, и видели столько раз. Не сдвинулся за это время - стоит.
WATCH_S = 0.9
WATCH_TIMES = 3
#: Из двоих он - тот, кто к его дороге вдвое ближе, но разница не меньше первого, м, а второго довольно всегда.
CLEARLY_M = 0.5
ENOUGH_M = 1.0
#: В стороне от его дороги идущий - он не дальше этого, м, и если робот уже у места, где его видел, - ближе этого, м:
#: издали не отличить того, кто свернул, от того, мимо кого он прошёл.
ASIDE_MAX_M = 3.0
AT_PLACE_M = 2.0
#: Робот осмотрелся, а незнакомец один - он, но не дальше этого от его дороги, м.
FAR_ASIDE_M = 8.0
#: Мелькнувшего один раз робот ждёт рассмотреть столько, с, помнит - столько; остальных - столько, и не больше стольких.
GLIMPSE_S = 2.0
GLIMPSE_KEEP_S = 10.0
OTHER_KEEP_S = 120.0
OTHERS_MAX = 10

#: Стоит на месте. Он сам медленнее этого, м/с, - тоже.
STANDS: Vec2 = (0.0, 0.0)
WALKING_MPS = 0.2


class Candidate(NamedTuple):
    """Наблюдение-кандидат: точка в карте, время кадра, улика лица (``candidate_id``, может быть пустой), где был робот
    и как человек выглядит (``None`` - зрение не сказало)."""

    point: Vec2
    stamp: float
    candidate_id: str = ""
    eye: Optional[Vec2] = None
    look: Optional[Look] = None

    @property
    def reach(self) -> float:
        """С какой дальности видели, м."""
        return 0.0 if self.eye is None else math.dist(self.eye, self.point)


class Around(NamedTuple):
    """Что вокруг показал лидар: мог ли человек уйти оттуда, где его видели (``gone``); куда свернул, рад, если его
    ход упёрся в стену (``turned``); ``unseen`` - насколько в стороне от его дороги может стоять тот, кого камера ещё
    не показала, м (0 - рядом с ней, ``inf`` - там никого)."""

    gone: bool = True
    turned: Optional[float] = None
    unseen: float = 0.0


@dataclass(frozen=True)
class Other:
    """Ещё один человек: первое наблюдение, свежие (за :data:`STEPS_S`), сколько их всего; ``stranger`` - не он,
    ``came`` - с какой скоростью и куда он шёл, когда его увидели (``None`` - рано судить), ``left`` - лидар его там
    уже не находит."""

    first: Candidate
    steps: Tuple[Candidate, ...]
    times: int = 1
    stranger: bool = False
    came: Optional[Vec2] = None
    left: bool = False

    @property
    def last(self) -> Candidate:
        """Последнее наблюдение."""
        return self.steps[-1]

    @property
    def walks(self) -> bool:
        """Когда его увидели, он шёл, а не стоял."""
        return self.came not in (None, STANDS)

    @property
    def watched(self) -> bool:
        """За ним последили."""
        return self.times >= WATCH_TIMES and self.last.stamp - self.first.stamp >= WATCH_S


@dataclass(frozen=True)
class Track:
    """Человек, за которым едем: последняя точка (карта), время её кадра, скорость, улика лица и когда его видели
    (``seen_at`` - часы тула).

    ``steps`` - свежие наблюдения, ``others`` - кто ещё рядом. ``trail`` - где он шёл (старые точки первыми),
    ``solid_at`` - когда на его месте что-то видел лидар, ``course`` - скрылся, а шёл туда, рад (``None`` - не скрылся;
    ``point`` тогда - где его искать), ``looks`` - куда ещё посмотреть, осматриваясь (первым - куда робот смотрит
    сейчас; ``None`` - ещё едет туда, где его видел), ``looked`` - куда уже посмотрел, рад, ``rounds`` - сколько раз
    после осмотра проехал дальше, ``robot`` - поза последнего сдвига робота, ``moved_at`` - когда он двигался или стоял
    у цели. ``clothes`` - во что он одет. Все времена - часы тула.
    """

    point: Vec2
    stamp: float
    seen_at: float
    velocity: Vec2 = STANDS
    candidate_id: str = ""
    trail: Tuple[Vec2, ...] = ()
    solid_at: float = -math.inf
    course: Optional[float] = None
    looks: Optional[Tuple[float, ...]] = None
    looked: Tuple[float, ...] = ()
    rounds: int = 0
    robot: Optional[Tuple[float, float, float]] = None
    moved_at: float = -math.inf
    steps: Tuple[Candidate, ...] = ()
    others: Tuple[Other, ...] = ()
    clothes: Clothes = Clothes()

    @property
    def last(self) -> Candidate:
        """Последнее наблюдение."""
        return self.steps[-1] if self.steps else Candidate(self.point, self.stamp, self.candidate_id)


# ============================================================
# На плоскости
# ============================================================


def minus(a: Vec2, b: Vec2) -> Vec2:
    return a[0] - b[0], a[1] - b[1]


def dot(a: Vec2, b: Vec2) -> float:
    return a[0] * b[0] + a[1] * b[1]


def heading(start: Vec2, end: Vec2) -> float:
    return math.atan2(end[1] - start[1], end[0] - start[0])


def ahead(place: Vec2, velocity: Vec2, seconds: float) -> Vec2:
    """Куда приходят из ``place`` за ``seconds``."""
    return place[0] + velocity[0] * seconds, place[1] + velocity[1] * seconds


def off(point: Vec2, start: Vec2, end: Vec2) -> float:
    """Расстояние от точки до отрезка ``start`` - ``end``."""
    along = minus(end, start)
    square = dot(along, along)
    part = min(1.0, max(0.0, dot(minus(point, start), along) / square)) if square > 1e-12 else 0.0
    return math.dist(point, ahead(start, along, part))


def aside(one: Candidate, corners: Sequence[Vec2], reach: float = 0.0) -> float:
    """Насколько наблюдение в стороне от точки, отрезка или треугольника, м (внутри - 0).

    Вдоль луча камеры расстояния сжаты: там она ошибается, и чем дальше человек, тем больше. ``reach`` - с какой
    дальности видели сами ``corners``.
    """
    if one.eye is not None:
        ray, blur = minus(one.point, one.eye), BLUR_PER_M2 * max(one.reach, reach) ** 2
        soft = (1.0 - ROAD_M / math.hypot(ROAD_M, blur)) / max(one.reach, 1e-9) ** 2
        corners = [ahead(corner, ray, -soft * dot(minus(corner, one.point), ray)) for corner in corners]
    edges = list(zip(corners, (*corners[1:], corners[0])))
    turns = [_turn(a, b, one.point) for a, b in edges]
    if len(corners) == 3 and (min(turns) > 0.0 or max(turns) < 0.0):
        return 0.0
    return min(off(one.point, a, b) for a, b in edges)


def _turn(a: Vec2, b: Vec2, point: Vec2) -> float:
    (x, y), (dx, dy) = minus(b, a), minus(point, a)
    return x * dy - y * dx


# ============================================================
# Ход человека
# ============================================================


def advance(track: Track, candidate: Candidate, seen_at: float) -> Track:
    """Трек после совпадения: новая точка, ход по свежим наблюдениям, улика лица (если пришла), прежняя точка - в
    след. Кадр старше трека человека не двигает, но во что он одет, видно и на нём."""
    clothes = _dressed(track, candidate)
    track = replace(track, seen_at=seen_at, course=None, looks=None, looked=(), rounds=0, clothes=clothes)
    if candidate.stamp < track.stamp:
        return track
    trail = track.trail
    if not trail or math.dist(trail[-1], track.point) >= TRAIL_STEP_M:
        trail = (*trail, track.point)[-TRAIL_POINTS:]
    steps = _steps(track.steps, candidate)
    pace = _his_going(steps).pace
    return replace(
        track,
        point=candidate.point,
        stamp=candidate.stamp,
        velocity=track.velocity if pace is None else pace,
        candidate_id=candidate.candidate_id or track.candidate_id,
        trail=trail,
        steps=steps,
    )


def _dressed(track: Track, him: Candidate) -> Clothes:
    """Во что он одет, с этим взглядом. После провала взгляд запоминается, только если одет так же: вдруг это не он."""
    like = track.clothes.like(him.look)
    known = like is None or like >= (UNLIKE if him.stamp - track.stamp <= NEXT_FRAME_S else ALIKE)
    return track.clothes.seen(him.look, him.stamp) if known else track.clothes


def _steps(steps: Tuple[Candidate, ...], candidate: Candidate) -> Tuple[Candidate, ...]:
    return (*(step for step in steps if candidate.stamp - step.stamp <= STEPS_S), candidate)


class Going(NamedTuple):
    """Где человек на последнем кадре и куда идёт; рано судить, идёт ли, - ``pace`` ``None``."""

    place: Vec2
    pace: Optional[Vec2]


def going(steps: Sequence[Candidate], sure: float = 1.0) -> Going:
    """Последний прямой кусок хода; сдвиг не больше ошибки камеры (``sure`` таких) - стоит."""
    last, piece = steps[-1], [steps[-1]]
    for step in reversed(steps[:-1]):
        if any(aside(one, (step.point, last.point), step.reach) > BEND_M for one in piece):
            break
        piece.append(step)
    lasts = last.stamp - piece[-1].stamp
    if lasts < WALK_MIN_S:
        return Going(last.point, None)
    middle, centre, pace = _fit(piece)
    shift = _shifted(steps, sure)
    if math.hypot(*pace) * lasts > shift:
        return Going(ahead(centre, pace, last.stamp - middle), pace)
    if lasts < WATCH_S:
        return Going(last.point, None)
    return Going(last.point if math.dist(last.point, centre) > shift else centre, STANDS)


def _fit(steps: Sequence[Candidate]) -> Tuple[float, Vec2, Vec2]:
    """Прямая по точкам: среднее время, место в это время и скорость."""
    middle, x, y = (sum(values) / len(steps) for values in zip(*((step.stamp, *step.point) for step in steps)))
    spread = sum((step.stamp - middle) ** 2 for step in steps)
    vx, vy = (sum((step.stamp - middle) * step.point[axis] for step in steps) / spread for axis in (0, 1))
    return middle, (x, y), (vx, vy)


def _even_pace(steps: Sequence[Candidate]) -> Optional[Vec2]:
    """Скорость, если точки идут по прямой ровно; ``None`` - нет."""
    if len(steps) < EVEN_TIMES:
        return None
    middle, centre, pace = _fit(steps)
    shift = math.hypot(*pace) * (steps[-1].stamp - steps[0].stamp)
    rough = max(math.dist(step.point, ahead(centre, pace, step.stamp - middle)) for step in steps)
    return pace if shift > max(SHIFT_M, EVEN * rough) else None


def _shifted(steps: Sequence[Candidate], sure: float = 1.0) -> float:
    """Сдвиг меньше этого - ошибка камеры, м."""
    return sure * (SHIFT_M + WALK_BLURS * BLUR_PER_M2 * steps[-1].reach ** 2)


def _his_going(steps: Sequence[Candidate]) -> Going:
    """То же для него самого: шагнул - уже идёт. Последний шаг быстрее прежнего хода - ход по нему."""
    now, last = going(steps), steps[-1]
    if len(steps) < 2:
        return now
    lasts = max(last.stamp - steps[-2].stamp, WALK_MIN_S)
    dx, dy = minus(last.point, steps[-2].point)
    if math.hypot(dx, dy) <= _shifted(steps):
        return now
    stride = Going(last.point, (dx / lasts, dy / lasts))
    return stride if now.pace is None or math.hypot(*stride.pace) >= 1.5 * math.hypot(*now.pace) else now


# ============================================================
# Он или не он
# ============================================================


def _same_face(track: Track, candidate: Candidate) -> bool:
    ours, theirs = track.candidate_id, candidate.candidate_id
    return bool(ours and theirs) and (ours.startswith(theirs) or theirs.startswith(ours))


def _dressed_like(track: Track, other: Other) -> Optional[float]:
    """Насколько другой одет, как он: среднее по свежим взглядам; ``None`` - не сказать."""
    likes = [like for like in (track.clothes.like(step.look) for step in other.steps) if like is not None]
    return sum(likes) / len(likes) if likes else None


def _same_clothes(track: Track, other: Other) -> bool:
    """Одет так же."""
    like = _dressed_like(track, other)
    return like is not None and like >= ALIKE


def _otherwise(track: Track, other: Other) -> bool:
    """Одет иначе."""
    like = _dressed_like(track, other)
    return like is not None and like < UNLIKE


def _his(track: Track) -> Tuple[Vec2, Vec2]:
    """Где его видели последний раз и с какой скоростью и куда он шёл."""
    place, pace = _his_going(track.steps or (track.last,))
    return place, track.velocity if pace is None else pace


def _in_reach(track: Track, one: Candidate, slack_m: float = GATE_M) -> bool:
    """Успел бы он туда дойти."""
    passed = max(0.0, one.stamp - track.stamp)
    return aside(one, (track.last.point,), track.last.reach) <= slack_m + GATE_SPEED_MPS * passed


def _off_his_road(track: Track, one: Candidate, gone: bool) -> Optional[float]:
    """Насколько наблюдение в стороне от его дороги, м; слишком далеко - ``None``. То же лицо - он и дальше."""
    if _same_face(track, one) and _in_reach(track, one, 2.0 * GATE_M):
        return -1.0
    passed = max(0.0, one.stamp - track.stamp)
    if gone and passed > STEPS_S:
        return None
    place, pace = _his(track)
    if not gone and passed > HIDDEN_S:
        pace = STANDS
    distance = aside(one, (place, ahead(place, pace, FASTER * passed), track.last.point), track.last.reach)
    turned = TURN_MPS * passed if passed <= NEXT_FRAME_S else 0.0
    return distance if distance <= ROAD_M + turned else None


def _off_road(other: Other, one: Candidate, sure: float = 1.0) -> Optional[float]:
    """То же для другого человека: он стоит или идёт дальше своим ходом. Идёт ли, ещё не ясно - мог и шагнуть."""
    last, (place, pace) = other.last, going(other.steps, sure)
    passed = max(0.0, one.stamp - last.stamp)
    distance = aside(one, (place, ahead(place, pace or STANDS, FASTER * passed), last.point), last.reach)
    near = SHIFT_M + min(1.0, passed) if pace is None and passed <= GLIMPSE_S else SAME_M
    return distance if distance <= near else None


def _people(frame: Sequence[Candidate]) -> List[Candidate]:
    """Люди одного кадра: лицо и тело ближе :data:`SAME_M` - один человек."""
    people, bodies = [], [one for one in frame if not one.candidate_id]
    for face in (one for one in frame if one.candidate_id):
        body = min(bodies, key=lambda one: math.dist(one.point, face.point), default=face)
        if body is not face and math.dist(body.point, face.point) < SAME_M:
            bodies.remove(body)
            people.append(body._replace(candidate_id=face.candidate_id))
        else:
            people.append(face)
    return people + bodies


def _claim(track: Track, one: Candidate, away: float, rivals: Sequence[float], alone: bool) -> Optional[float]:
    """Насколько вернее считать наблюдение его: меньше - вернее, ``None`` - не его.

    ``away`` - насколько оно в стороне от его дороги, ``rivals`` - от мест и дорог других. Не точно на его дороге, а
    рядом с другим - не его: другой там и стоит. Одет так же - скорее его, иначе - не его; но в следующем же кадре там,
    где его ждали, - он, каким бы ни вышел: если в кадре один (``alone``) или с ним ещё не знакомы.
    """
    like = track.clothes.like(one.look)
    if like is not None and like >= ALIKE:
        return away - ROAD_M
    expected = one.stamp - track.stamp <= NEXT_FRAME_S and (alone or not track.clothes.known)
    if like is not None and like < UNLIKE and not expected:
        return None
    if away > 0.5 * ROAD_M and rivals and min(rivals) - away < CLEARLY_M:
        return None
    return away


def _owners(track: Track, people: Sequence[Candidate], gone: bool) -> List[Optional[int]]:
    """Чьё каждое наблюдение кадра: -1 - его, номер - одного из ``others``, ``None`` - ничьё. Ближайшие - первыми."""
    pairs = []
    for index, one in enumerate(people):
        away, theirs = _off_his_road(track, one, gone), [_off_road(other, one) for other in track.others]
        if away is not None:
            rivals = [distance for distance in theirs if distance is not None]
            away = _claim(track, one, away, rivals, alone=len(people) == 1)
        claims = enumerate((away, *theirs), -1)
        pairs += [(distance, index, owner) for owner, distance in claims if distance is not None]
    owners: List[Optional[int]] = [None] * len(people)
    for _distance, index, owner in sorted(pairs):
        if owners[index] is None and owner not in owners:
            owners[index] = owner
    return owners


def _frame(track: Track, people: Sequence[Candidate], gone: bool, now: float) -> Tuple[Track, bool]:
    """Один кадр: где он, где остальные и кто появился."""
    owners, others, him = _owners(track, people, gone), list(track.others), None
    for one, owner in zip(people, owners):
        if owner == -1:
            him = one
        elif owner is not None:
            others[owner] = _met(track, others[owner], one)
        else:
            others.append(Other(one, (one,), stranger=not _in_reach(track, one)))
    track = replace(track, others=_kept(others, max(one.stamp for one in people)))
    return (track, False) if him is None else (_found(track, him, now), True)


def _met(track: Track, other: Other, one: Candidate) -> Other:
    """Другого видели ещё раз. Идёт не по его дороге и не от неё, а к ней - посторонний."""
    other = replace(other, steps=_steps(other.steps, one), times=other.times + 1, left=False)
    came = None if other.times < WATCH_TIMES or other.walks else _how_came(other.steps)
    if came is None:
        return other
    other = replace(other, came=came)
    if other.walks and dot(minus(other.first.point, track.last.point), came) <= 0.0:
        aside_of_him = _off_his_way(track, other) > ROAD_M and not _same_clothes(track, other)
        return replace(other, stranger=other.stranger or aside_of_him)
    return other


def _how_came(steps: Sequence[Candidate]) -> Optional[Vec2]:
    """С какой скоростью и куда идёт чужой или стоит он; рано судить - ``None``."""
    pace = going(steps, SURELY).pace
    if pace == STANDS:
        pace = _even_pace(steps) or (STANDS if going(steps, HARDLY).pace == STANDS else None)
    return None if pace is not None and math.hypot(*pace) > TOO_FAST_MPS else pace


def _kept(others: Sequence[Other], stamp: float) -> Tuple[Other, ...]:
    """Кого ещё помнить."""
    fresh = [other for other in others if stamp - other.last.stamp <= OTHER_KEEP_S]
    return tuple(sorted(fresh, key=lambda other: other.last.stamp)[-OTHERS_MAX:])


def _found(track: Track, him: Candidate, now: float) -> Track:
    """Он в кадре - остальные посторонние. Кроме мелькнувших и тех, кто стоит на его месте, если одеты не иначе: это
    был он."""
    others = []
    for other in track.others:
        if other.last.stamp == him.stamp:
            his = math.dist(other.last.point, him.point) < SAME_M
        else:
            his = other.times == 1 or _off_road(other, him) is not None
        if other.stranger or not his or _otherwise(track, other):
            others.append(replace(other, stranger=True))
    return advance(replace(track, others=tuple(others)), him, now)


# ============================================================
# Он пропал, а кого-то видно
# ============================================================


class Unknown(NamedTuple):
    """Незнакомец и насколько в стороне от его дороги он появился, м."""

    away: float
    other: Other


def _unknown(track: Track, turned: Optional[float]) -> List[Unknown]:
    """Незнакомцы, кроме одетых иначе. Где видели одного, уже пусто, а дойти оттуда мог только один другой - это один
    человек."""
    paths: List[List[Other]] = []
    maybe = (one for one in track.others if not one.stranger and not _otherwise(track, one))
    for one in sorted(maybe, key=lambda one: -one.last.stamp):
        later = [path for path in paths if _went_on(one, path[-1])]
        if one.left and len(later) == 1:
            later[0].append(one)
        else:
            paths.append([one])
    return [Unknown(min(_off_his_way(track, one, turned) for one in path), path[0]) for path in paths]


def _off_his_way(track: Track, other: Other, turned: Optional[float] = None) -> float:
    """Насколько в стороне от его дороги незнакомца увидели впервые, м.

    Идущий мог по пути свернуть: сначала шёл прежним ходом, потом - тем, с которым его увидели. Стоящий - на прежнем
    ходу или на том, куда пускают стены (``turned``). Сам он стоял - его дорога от робота.
    """
    (place, pace), passed = _his(track), FASTER * (other.first.stamp - track.stamp)
    eye = track.last.eye
    if eye is not None and math.hypot(*pace) < WALKING_MPS and math.dist(eye, place) > 0.0:
        pace = ahead(STANDS, minus(place, eye), GATE_SPEED_MPS / FASTER / math.dist(eye, place))
    way = [place, ahead(place, pace, passed)]
    if other.walks:
        way.append(ahead(place, other.came, passed))
    away = aside(other.first, way, track.last.reach)
    if turned is None or not other.walks:
        return away
    passed *= math.hypot(*pace)
    bent = track.point, ahead(track.point, (math.cos(turned), math.sin(turned)), passed)
    return min(away, aside(other.first, bent, track.last.reach))


def aside_of_his_way(track: Track, point: Vec2, now: float, turned: float) -> float:
    """Насколько в стороне от его дороги стоял бы человек в точке ``point``, м."""
    return _off_his_way(track, Other(Candidate(point, now), ()), turned)


def _went_on(one: Other, later: Other) -> bool:
    """Может быть, это один человек: сначала видели ``one``, а потом, куда он успел бы дойти, - ``later``."""
    passed = later.first.stamp - one.last.stamp
    if passed <= 0.0 or one.came == STANDS and not one.left:
        return False
    return aside(later.first, (one.last.point,), one.last.reach) <= GATE_M + GATE_SPEED_MPS * passed


def _came_out(one: Other, unknown: Sequence[Unknown]) -> bool:
    """Мельком виденного рассмотрели позже: на его дороге."""
    return any(
        later.watched and _went_on(one, later) and _off_road(one, later.first, HARDLY) is not None
        for _away, later in unknown
    )


def _nearest(unknown: Sequence[Unknown]) -> Optional[Unknown]:
    """Ближайший к его дороге, если за ним последили, а остальные заметно дальше - или это он же, раньше и позже."""
    ranked = [one for one in unknown if one.other.watched or not _came_out(one.other, unknown)]
    if not ranked:
        return None
    ranked.sort(key=lambda one: one.away)
    him, away = ranked[0], ranked[0].away
    for one in ranked[1:]:
        if _clearly(away, one.away):
            break
        if _went_on(him.other, one.other):
            him = one._replace(away=away)
        elif not _went_on(one.other, him.other):
            return None
    stays = him.other.walks or not him.other.left
    return him if him.other.watched and stays else None


def _clearly(away: float, other: float) -> bool:
    """Из двоих, что в стороне от его дороги на ``away`` и ``other``, он - первый."""
    return other - away >= min(ENOUGH_M, max(CLEARLY_M, away))


def _again(track: Track, around: Around) -> Optional[Other]:
    """Незнакомец, который и есть он: на его дороге, а нет там никого - в стороне."""
    newest = max((other.last.stamp for other in track.others), default=0.0)
    unknown = [
        one
        for one in (_unknown(track, around.turned) if around.gone else [])
        if one.other.times > 1 or newest - one.other.last.stamp <= GLIMPSE_KEEP_S
    ]
    same = [one.other for one in unknown if one.other.times > 1 and _same_clothes(track, one.other)]
    if len(same) == 1:
        return same[0]
    best = _nearest(unknown)
    him = _on_his_road(track, unknown, clear=best is not None)
    return _aside_of_road(track, best, around.unseen) if him is None and best is not None else him


def _on_his_road(track: Track, unknown: Sequence[Unknown], clear: bool) -> Optional[Other]:
    """Идёт по его дороге - он. Стоит на ней - он, когда рассмотрены и остальные, и ясно (``clear``), кто ближе."""
    newest = max((other.last.stamp for other in track.others), default=0.0)
    lately = [one.other for one in unknown if newest - one.other.last.stamp <= GLIMPSE_S]
    near = _nearest([one for one in unknown if one.other.times > 1 or one.other in lately])
    if near is None or near.away > ROAD_M:
        return None
    return near.other if near.other.walks or clear and all(other.watched for other in lately) else None


def _aside_of_road(track: Track, best: Unknown, unseen: float) -> Optional[Other]:
    """В стороне от дороги и идёт оттуда - он, когда робот уже у места, где его видел. Стоит - когда робот осмотрелся,
    а больше никого не видел (или это сразу показал лидар): чужие стоят повсюду, а он пока, может быть, за углом."""
    if best.other.walks and best.away <= ASIDE_MAX_M and _at_his_place(track, best.other):
        return best.other
    looked = best.other.came is not None and (track.rounds > 0 or track.looks == () or _clearly(best.away, unseen))
    return best.other if looked and best.away <= FAR_ASIDE_M else None


def _at_his_place(track: Track, other: Other) -> bool:
    """Робот уже у места, где его видел последний раз."""
    if track.rounds > 0 or track.looks is not None:
        return True
    eye = other.last.eye
    return eye is not None and math.dist(eye, track.last.point) <= AT_PLACE_M


def _joined(track: Track, him: Other, now: float) -> Track:
    """Незнакомец оказался им: его наблюдения - в трек. Остальные - посторонние, если это не он же, раньше или
    позже."""
    others = tuple(
        replace(other, stranger=other.stranger or not _went_on(him, other))
        for other in track.others
        if other is not him and other.times > 1 and (other.stranger or not _went_on(other, him))
    )
    track = replace(track, others=others, steps=())
    for step in him.steps:
        track = advance(track, step, now)
    return track


def glimpsed(track: Track) -> Optional[Vec2]:
    """Где мелькнул незнакомец, которого робот не рассмотрел: ближайший к его дороге, а одет так же - и вдали от неё.
    Может быть, это он."""
    unclear = tuple(other for other in track.others if not other.watched or other.came is None or other.left)
    unseen = _unknown(replace(track, others=unclear), None)
    same = [one for one in unseen if one.away <= FAR_ASIDE_M and _same_clothes(track, one.other)]
    near = same or [one for one in unseen if one.away <= ASIDE_MAX_M]
    return min(near, key=lambda one: one.away).other.last.point if near else None


def recognise(
    track: Track, candidates: Sequence[Candidate], eye: Vec2, around: Around, now: float
) -> Tuple[Track, bool]:
    """Кто из увиденных - он: трек с новыми наблюдениями (его и остальных) и нашёлся ли он. ``eye`` - где робот."""
    found = False
    seen = sorted((one._replace(eye=eye) for one in candidates), key=lambda one: one.stamp)
    for _stamp, frame in groupby(seen, key=lambda one: one.stamp):
        track, here = _frame(track, _people(list(frame)), around.gone, now)
        found = found or here
    if found:
        return track, True
    him = _again(track, around)
    return (track, False) if him is None else (_joined(track, him, now), True)
