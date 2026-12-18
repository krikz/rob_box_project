"""Поиск человека по журналу встреч - чистое ядро без ROS («найди Максима», слово владельца 17.12.2026).

Владелец: «робот при каждой встрече ведёт журнал, где он встречал лицо, чтобы иметь какую-то карту распределения
вероятностей, где искать это лицо». Журнал пишет узел ``face_sightings`` (#6146), места с вероятностью считает
:func:`rob_box_mcp_tools.core.sightings.places`. Здесь - что с ними делает тул ``find_person``:

* :func:`search_goals` - места по убыванию вероятности → куда встать, чтобы посмотреть: точка обзора места (поза
  робота на самой свежей встрече там, оттуда видно лицо): встать перед лицом за 2 м в её сторону (не встать -
  :func:`here_goal`, осмотр с места остановки; точка обзора - запасная, :func:`view_goal`); без точки обзора - на
  прямой к месту за ``stop_m`` до него;
* :func:`glance_headings` - куда ещё повернуться на точке обзора, если в первом взгляде человека нет;
* :func:`last_seen` - не нашёл: когда и где видел последний раз - словами (МСК) и ближайшей точкой реестра.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

from . import approach as ap
from .sightings import Place, Point2, Pose2, row_point

#: Часовой пояс слов «сегодня в 19:32», ч: МСК, как у «того же времени дня» мест (``sightings.hour_of_day``).
LOCAL_UTC_OFFSET_H = 3.0
#: Свежее этого, с, - «только что».
JUST_NOW_S = 120.0
#: Точка реестра называет место встречи, если до неё не дальше, м.
NEAR_WAYPOINT_M = 3.0
#: Место без точки обзора: встать на прямой к нему, не доезжая, м.
VIEW_STOP_M = 1.5
#: Повороты на точке обзора после первого взгляда, рад (±40°): с полем зрения OAK-D 69° - около 150° обзора.
GLANCE_OFFSETS_RAD: Tuple[float, ...] = (0.7, -0.7)
#: Сколько мест объезжать по умолчанию и пределы аргумента.
DEFAULT_PLACES = 3
PLACES_RANGE = (1, 5)

VIEW_SOURCE_JOURNAL = "journal"
VIEW_SOURCE_LINE = "line"
#: Встать перед человеком - со стороны лица: на прямой от места к точке обзора журнала (оттуда робот видел его лицо),
#: за :data:`FRONT_STOP_M` от места, а не в самой точке обзора. Стенд 18.12.2026: из санузла к Петру Сергеевичу робот
#: ехал в (0; 0), откуда видел его утром (владелец 16:08Z: «едет в холл, а потом к Сергеичу»). Подъезд со стороны робота
#: (#6244, #6258, #6261) не помог: Пётр Сергеевич стоит лицом к холлу (сим: «начальник… лицом к роботу» на старте), и из
#: (5,48; 0,69) и (4,82; 1,67) со стороны коридора робот видел затылок - лицо не узнал, ехал в точку обзора. Узнаёт
#: робот по лицу, поэтому встаёт перед лицом. Точка обзора остаётся запасной (:func:`view_goal`).
VIEW_SOURCE_FRONT = "front"
#: Точка обзора не дальше ``FRONT_STOP_M`` + столько, м, от места - она сама и есть «перед лицом».
FRONT_VIEW_SLACK_M = 0.5
#: Перед местом встать за столько, м: лицо стоящего взрослого в кадре наклонной камеры (подъезд - за 1,75 м, #6215).
FRONT_STOP_M = 2.0
#: Перед местом не встать (цель на препятствии) - осмотреться с места остановки, если до места не дальше, м. Стенд
#: 18.12.2026, №79: цель (4,86; 0,77) у украшения холла, Nav2 минуту не строил к ней путь; робот стоял в 3,2 м от
#: Петра Сергеевича лицом к нему, а поехал в запасную точку обзора за ним.
LOOK_FROM_HERE_M = 5.0
VIEW_SOURCE_HERE = "here"
#: Кандидаты «перед лицом», если точка на прямой к точке обзора занята: с поворотом вокруг места, рад, и дальше от
#: места, м. Стенд 18.12.2026, №81: (4,87; 0,78) у украшения холла - Nav2 с самого старта не строил путь, «Goal failed»
#: через 52 с у санузла. Какой кандидат годится, решает планировщик Nav2 до поездки (как цель подъезда, #6053).
FRONT_STOPS_M = (FRONT_STOP_M, 2.6, 3.2)
FRONT_SWINGS_RAD = (0.0, 0.45, -0.45, 0.9, -0.9)
#: Встреча во время самого поиска (журнал записал человека, пока робот ехал или смотрел): съездить туда ещё раз.
VIEW_SOURCE_FRESH = "fresh"

#: Подъехать посмотреть на далёкого человека без узнанного лица (стенд 17.12: Максим в кадре в 5,8 м - лицо ≈26 px при
#: пороге узнавания 48): дальше :data:`CLOSER_MIN_M` - подъехать до :data:`CLOSER_STOP_M` и взглянуть ещё раз; за поиск
#: не больше :data:`CLOSER_MAX` таких подъездов.
CLOSER_MIN_M = 3.0
CLOSER_STOP_M = 2.0
CLOSER_MAX = 2

_MONTHS_GENITIVE = (
    "января", "февраля", "марта", "апреля", "мая", "июня",
    "июля", "августа", "сентября", "октября", "ноября", "декабря",
)


@dataclass(frozen=True)
class SearchGoal:
    """Куда встать и куда смотреть, чтобы проверить место."""

    x: float
    y: float
    yaw: float
    place: Place
    source: str

    def as_dict(self) -> Dict[str, object]:
        return {
            "x": round(self.x, 3),
            "y": round(self.y, 3),
            "yaw": round(self.yaw, 3),
            "source": self.source,
            "place": self.place.as_dict(),
        }


def clamp_places(value: object) -> int:
    """Сколько мест объезжать: целое в :data:`PLACES_RANGE`; мусор - :data:`DEFAULT_PLACES`."""
    try:
        number = int(round(float(value)))
    except (TypeError, ValueError):
        return DEFAULT_PLACES
    low, high = PLACES_RANGE
    return min(high, max(low, number))


def line_view(robot: Pose2, place: Point2, stop_m: float = VIEW_STOP_M) -> Pose2:
    """Точка обзора без журнала: на прямой от робота к месту за ``stop_m`` до него, лицом к месту."""
    dx, dy = place[0] - robot[0], place[1] - robot[1]
    distance = math.hypot(dx, dy)
    if distance <= 1e-6:
        return robot
    heading = math.atan2(dy, dx)
    if distance <= stop_m:
        return robot[0], robot[1], heading
    travel = distance - stop_m
    return robot[0] + dx / distance * travel, robot[1] + dy / distance * travel, heading


def face_front(place: Point2, view: Pose2, stop_m: float = FRONT_STOP_M, swing: float = 0.0) -> Pose2:
    """Точка за ``stop_m`` от места в сторону точки обзора ``view`` (с поворотом вокруг места на ``swing``), лицом к
    месту."""
    toward_face = math.atan2(view[1] - place[1], view[0] - place[0]) + swing
    x, y = place[0] + stop_m * math.cos(toward_face), place[1] + stop_m * math.sin(toward_face)
    return x, y, math.atan2(place[1] - y, place[0] - x)


def search_goals(places: Sequence[Place], robot: Pose2, limit: int = DEFAULT_PLACES,
                 stop_m: float = VIEW_STOP_M) -> List[SearchGoal]:
    """Места (уже по убыванию вероятности) → цели осмотра, не больше ``limit``.

    Есть точка обзора из журнала (поза робота на свежей встрече, оттуда видно лицо) - встать перед лицом за
    :data:`FRONT_STOP_M` в её сторону (:data:`VIEW_SOURCE_FRONT`), а если она сама не дальше - в ней. Без точки обзора -
    на прямой к месту за ``stop_m``.
    """
    goals: List[SearchGoal] = []
    for place in list(places)[:max(0, int(limit))]:
        point = (place.x, place.y)
        far_view = place.view is not None and (
            math.hypot(place.view[0] - place.x, place.view[1] - place.y) > FRONT_STOP_M + FRONT_VIEW_SLACK_M
        )
        if far_view:
            x, y, yaw = face_front(point, place.view)
            goals.append(SearchGoal(x, y, yaw, place, VIEW_SOURCE_FRONT))
        elif place.view is not None:
            x, y, yaw = place.view
            goals.append(SearchGoal(x, y, yaw, place, VIEW_SOURCE_JOURNAL))
        else:
            x, y, yaw = line_view(robot, point, stop_m)
            goals.append(SearchGoal(x, y, yaw, place, VIEW_SOURCE_LINE))
    return goals


def front_options(goal: SearchGoal) -> List[SearchGoal]:
    """Цели «перед лицом» по порядку: на :data:`FRONT_STOP_M` - на прямой к точке обзора, затем сбоку (поворот вокруг
    места на :data:`FRONT_SWINGS_RAD`); потом так же дальше от места (:data:`FRONT_STOPS_M`). Каждая лицом к месту;
    первая - та же точка, что у :func:`search_goals`. Без точки обзора у места - только ``goal``.

    Сначала сбоку, а не дальше по той же прямой: если точка на прямой занята, препятствие стоит на прямой и дальше по
    ней заслонит человека (стенд 18.12.2026, №83).
    """
    view = goal.place.view
    if view is None:
        return [goal]
    place = (goal.place.x, goal.place.y)
    return [
        SearchGoal(*face_front(place, view, stop, swing), goal.place, VIEW_SOURCE_FRONT)
        for stop in FRONT_STOPS_M for swing in FRONT_SWINGS_RAD
    ]


def here_goal(pose: Any, goal: SearchGoal, reach_m: float = LOOK_FROM_HERE_M) -> Optional[SearchGoal]:
    """Осмотр с места остановки ``pose`` (``ok``, ``x``, ``y``) курсом на место; дальше ``reach_m`` - ``None``."""
    if not getattr(pose, "ok", False):
        return None
    dx, dy = goal.place.x - pose.x, goal.place.y - pose.y
    if math.hypot(dx, dy) > reach_m:
        return None
    return SearchGoal(pose.x, pose.y, math.atan2(dy, dx), goal.place, VIEW_SOURCE_HERE)


def view_goal(goal: SearchGoal) -> Optional[SearchGoal]:
    """Запасная цель «перед местом» (не встать или не видно оттуда): точка обзора места из журнала, иначе ``None``."""
    if goal.source != VIEW_SOURCE_FRONT or goal.place.view is None:
        return None
    x, y, yaw = goal.place.view
    return SearchGoal(x, y, yaw, goal.place, VIEW_SOURCE_JOURNAL)


def glance_headings(yaw: float, offsets: Iterable[float] = GLANCE_OFFSETS_RAD) -> List[float]:
    """Курсы взглядов после первого: ``yaw`` + сдвиги, в пределах ±π."""
    return [math.atan2(math.sin(yaw + offset), math.cos(yaw + offset)) for offset in offsets]


def _plural(number: int, one: str, few: str, many: str) -> str:
    tail = number % 100
    if 11 <= tail <= 14:
        return many
    last = number % 10
    if last == 1:
        return one
    if 2 <= last <= 4:
        return few
    return many


def when_words(t: float, now: float, utc_offset_h: float = LOCAL_UTC_OFFSET_H) -> str:
    """Когда - словами: «только что», «5 минут назад», «сегодня в 19:32», «вчера в 18:05», «15 декабря в 10:20»."""
    age = max(0.0, now - t)
    if age < JUST_NOW_S:
        return "только что"
    if age < 3600.0:
        minutes = int(age // 60)
        return f"{minutes} {_plural(minutes, 'минуту', 'минуты', 'минут')} назад"
    offset = utc_offset_h * 3600.0
    seen = time.gmtime(t + offset)
    today = time.gmtime(now + offset)
    clock = f"{seen.tm_hour}:{seen.tm_min:02d}"
    day_gap = (int((now + offset) // 86400) - int((t + offset) // 86400))
    if day_gap == 0:
        return f"сегодня в {clock}"
    if day_gap == 1:
        return f"вчера в {clock}"
    date = f"{seen.tm_mday} {_MONTHS_GENITIVE[seen.tm_mon - 1]}"
    if seen.tm_year != today.tm_year:
        date += f" {seen.tm_year} года"
    return f"{date} в {clock}"


def nearest_waypoint(point: Optional[Point2], waypoints: Iterable[Dict[str, object]],
                     radius_m: float = NEAR_WAYPOINT_M) -> Tuple[Optional[str], Optional[float]]:
    """Ближайшая точка реестра не дальше ``radius_m``: ``(имя, расстояние)`` или ``(None, None)``."""
    if point is None:
        return None, None
    best: Tuple[Optional[str], Optional[float]] = (None, None)
    for waypoint in waypoints:
        try:
            distance = math.hypot(float(waypoint["x"]) - point[0], float(waypoint["y"]) - point[1])
        except (KeyError, TypeError, ValueError):
            continue
        if distance <= radius_m and (best[1] is None or distance < best[1]):
            best = (str(waypoint.get("name") or "") or None, distance)
    return best


def last_seen(rows: Sequence[Dict[str, object]], now: float,
              waypoints: Iterable[Dict[str, object]] = ()) -> Dict[str, object]:
    """Последняя встреча словами: поля данных исхода «не нашёл». Журнал пуст - пустой словарь."""
    if not rows:
        return {}
    latest = max(rows, key=lambda row: float(row["t_end"]))
    t_end = float(latest["t_end"])
    point = row_point(latest)
    place, distance = nearest_waypoint(point, waypoints)
    return {
        "last_seen_t": round(t_end, 1),
        "last_seen_ago_s": round(max(0.0, now - t_end), 1),
        "last_seen_words": when_words(t_end, now),
        "last_seen_point": None if point is None else [round(point[0], 3), round(point[1], 3)],
        "last_seen_place": place,
        "last_seen_place_m": None if distance is None else round(distance, 2),
    }


def _inside(bbox: Tuple[float, float, float, float], u: float, v: float) -> bool:
    cx, cy, w, h = bbox
    return abs(u - cx) <= w / 2.0 and abs(v - cy) <= h / 2.0


def unknown_people(sightings: Sequence[ap.Sighting], ids: Sequence[str]) -> List[ap.Sighting]:
    """Люди в кадре, которые могут оказаться искомым: свежие тела передней камеры, в чьём боксе нет лица другого
    узнанного знакомого. Самый высокий бокс (ближний) - первым."""
    people = ap.fresh([s for s in sightings if ap.is_person(s)])
    wanted = tuple(i for i in ids if i)
    others = [
        s for s in people
        if s.class_name == "face" and s.candidate_id and not any(s.candidate_id.startswith(i) for i in wanted)
    ]
    bodies = [
        s for s in people
        if s.class_name == "person" and not any(_inside(s.bbox, f.bbox[0], f.bbox[1]) for f in others)
    ]
    return sorted(bodies, key=lambda s: -s.bbox[3])


def fresh_rows(rows: Sequence[Dict[str, object]], since: float) -> List[Dict[str, object]]:
    """Встречи, закрытые после ``since`` (время unix): человека видели, пока искали."""
    return [row for row in rows if float(row["t_end"]) >= since]


def fresh_goal(row: Dict[str, object], robot: Pose2, stop_m: float = VIEW_STOP_M) -> Optional[SearchGoal]:
    """Цель «съездить туда, где только что видели»: на прямой к точке встречи за ``stop_m`` до неё, лицом к ней."""
    point = row_point(row)
    if point is None:
        return None
    x, y, yaw = line_view(robot, point, stop_m)
    place = Place(x=point[0], y=point[1], weight=1.0, probability=1.0, visits=1, last_seen=float(row["t_end"]),
                  view=(x, y, yaw))
    return SearchGoal(x, y, yaw, place, VIEW_SOURCE_FRESH)
