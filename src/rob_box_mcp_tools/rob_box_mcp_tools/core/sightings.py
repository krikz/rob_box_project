"""Журнал встреч и «где искать человека» - чистое ядро без ROS (rob_box_project: «найди человека», слово владельца 17.12).

Владелец: «робот при каждой встрече ведёт журнал, где он встречал лицо, чтобы иметь какую-то карту распределения
вероятностей, где искать это лицо».

Три шага:

* :class:`VisitTracker` - кадры наблюдений одного лица (``candidate_id`` записи галереи) складывает во **встречу**:
  непрерывную видимость с паузами не длиннее ``gap_s``. Встреча закрывается паузой или долгим сроком ``max_s`` (долгое
  стояние даёт несколько записей - больше вес места). Короче ``min_samples`` кадров - не встреча (мелькнул).
* :func:`person_point` - где стоял человек: точка ``position_map`` наблюдения, когда глубина и TF дали её честно
  (``source='depth'``), иначе оценка по позе робота, направлению на бокс лица и его ширине (``'estimate'``).
* :func:`places` - **карта вероятностей**: встречи одного человека собираются в места радиусом ``radius_m``, вес
  встречи - давность (``exp(-возраст/tau)``), длительность и то же время дня. Вероятность места - его доля веса.
  У места есть **точка обзора** - поза робота на самой свежей встрече этого места: робот там стоял и человека оттуда
  видел, значит, туда можно доехать и оттуда смотреть.
"""

from __future__ import annotations

import math
import statistics
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

#: Пауза видимости, после которой встреча закрыта, с.
VISIT_GAP_S = 10.0
#: Самая длинная встреча, с: дольше - закрываем и начинаем новую (вес долгого стояния).
VISIT_MAX_S = 120.0
#: Меньше кадров - не встреча, а мелькание.
VISIT_MIN_SAMPLES = 2

#: Горизонтальный угол обзора цветного потока OAK-D, градусы (оценка направления без глубины).
CAMERA_HFOV_DEG = 69.0
#: Ширина лица для оценки дальности по боксу, м.
FACE_WIDTH_M = 0.16
#: Пределы оценки дальности без глубины, м.
ESTIMATE_RANGE_M = (0.5, 6.0)

#: Радиус места, м: встречи ближе к центру места - то же место.
PLACE_RADIUS_M = 1.5
#: Давность, ч: вес встречи падает в e раз за ``PLACE_TAU_H``.
PLACE_TAU_H = 72.0
#: Окно «то же время дня», ч, и множитель веса встречи в нём.
PLACE_TOD_WINDOW_H = 1.5
PLACE_TOD_BONUS = 1.5
#: Сколько мест отдаём.
PLACE_MAX = 5

SOURCE_DEPTH = "depth"
SOURCE_ESTIMATE = "estimate"

Pose2 = Tuple[float, float, float]
Point2 = Tuple[float, float]


@dataclass(frozen=True)
class Sample:
    """Кадр наблюдения лица: когда, чьё, где стоял робот, где человек (если известно), ширина лица, сходство."""

    t: float
    person_id: str
    robot: Optional[Pose2]
    person: Optional[Point2]
    source: str = ""
    face_px: float = 0.0
    similarity: float = -1.0


@dataclass
class Visit:
    """Встреча: непрерывная видимость одного лица."""

    person_id: str
    t_start: float
    t_end: float
    samples: List[Sample] = field(default_factory=list)

    def add(self, sample: Sample) -> None:
        self.samples.append(sample)
        self.t_end = max(self.t_end, sample.t)

    @property
    def duration_s(self) -> float:
        return max(0.0, self.t_end - self.t_start)

    def summary(self) -> Dict[str, object]:
        """Строка журнала: медианы позы робота и точки человека; источник - большинством кадров."""
        sims = [s.similarity for s in self.samples if s.similarity >= 0.0]
        row: Dict[str, object] = {
            "person_id": self.person_id,
            "t_start": self.t_start,
            "t_end": self.t_end,
            "samples": len(self.samples),
            "max_face_px": max((s.face_px for s in self.samples), default=0.0),
            "similarity": max(sims) if sims else -1.0,
        }
        row.update(robot_median(self.samples))
        row.update(person_median(self.samples))
        return row


def robot_median(samples: Sequence[Sample]) -> Dict[str, Optional[float]]:
    """Медиана позы робота по кадрам встречи (курс - круговое среднее); позы нет - ``None``."""
    robots = [s.robot for s in samples if s.robot is not None]
    if not robots:
        return {"robot_x": None, "robot_y": None, "robot_yaw": None}
    return {
        "robot_x": statistics.median(r[0] for r in robots),
        "robot_y": statistics.median(r[1] for r in robots),
        "robot_yaw": circular_mean([r[2] for r in robots]),
    }


def person_median(samples: Sequence[Sample]) -> Dict[str, object]:
    """Медиана точки человека: кадры с глубиной, если есть, иначе оценки; точки нет - ``None``."""
    people = [s for s in samples if s.person is not None]
    depth = [s for s in people if s.source == SOURCE_DEPTH]
    chosen = depth or people
    if not chosen:
        return {"person_x": None, "person_y": None, "person_source": ""}
    return {
        "person_x": statistics.median(s.person[0] for s in chosen),
        "person_y": statistics.median(s.person[1] for s in chosen),
        "person_source": SOURCE_DEPTH if depth else SOURCE_ESTIMATE,
    }


def circular_mean(angles: Sequence[float]) -> float:
    """Средний курс (рад) без скачка через ±π."""
    if not angles:
        return 0.0
    return math.atan2(sum(math.sin(a) for a in angles), sum(math.cos(a) for a in angles))


class VisitTracker:
    """Кадры → встречи. ``feed`` отдаёт встречи, закрытые сроком ``max_s``; ``tick`` - закрытые паузой."""

    def __init__(self, gap_s: float = VISIT_GAP_S, max_s: float = VISIT_MAX_S,
                 min_samples: int = VISIT_MIN_SAMPLES) -> None:
        self.gap_s = float(gap_s)
        self.max_s = float(max_s)
        self.min_samples = int(min_samples)
        self.open: Dict[str, Visit] = {}

    def feed(self, sample: Sample) -> List[Visit]:
        closed: List[Visit] = []
        visit = self.open.get(sample.person_id)
        if visit is not None and (sample.t - visit.t_end > self.gap_s or sample.t - visit.t_start >= self.max_s):
            closed.extend(self._close(sample.person_id))
            visit = None
        if visit is None:
            visit = Visit(sample.person_id, sample.t, sample.t)
            self.open[sample.person_id] = visit
        visit.add(sample)
        return closed

    def tick(self, now: float) -> List[Visit]:
        closed: List[Visit] = []
        for person_id, visit in list(self.open.items()):
            if now - visit.t_end > self.gap_s:
                closed.extend(self._close(person_id))
        return closed

    def flush(self) -> List[Visit]:
        """Закрыть всё (остановка узла)."""
        closed: List[Visit] = []
        for person_id in list(self.open):
            closed.extend(self._close(person_id))
        return closed

    def _close(self, person_id: str) -> List[Visit]:
        visit = self.open.pop(person_id, None)
        if visit is None or len(visit.samples) < self.min_samples:
            return []
        return [visit]


def bearing_of(bbox_cx_px: float, image_width: int, hfov_deg: float = CAMERA_HFOV_DEG) -> float:
    """Под каким углом от носа робота середина рамки, рад. Пиксель правее центра - человек правее: угол отрицательный."""
    focal_px = (image_width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    return -math.atan((bbox_cx_px - image_width / 2.0) / focal_px)


def person_point(robot: Optional[Pose2], map_point: Optional[Point2], bbox_cx_px: float, image_width: int,
                 face_w_px: float, hfov_deg: float = CAMERA_HFOV_DEG,
                 face_width_m: float = FACE_WIDTH_M) -> Tuple[Optional[Point2], str]:
    """Где человек на карте: ``(точка, источник)``. Точка глубины - как есть; иначе оценка от позы робота."""
    if map_point is not None and all(math.isfinite(v) for v in map_point):
        return (float(map_point[0]), float(map_point[1])), SOURCE_DEPTH
    if robot is None or image_width <= 0 or face_w_px <= 0.0:
        return None, ""
    half = math.radians(hfov_deg) / 2.0
    focal_px = (image_width / 2.0) / math.tan(half)
    bearing = bearing_of(bbox_cx_px, image_width, hfov_deg)
    distance = focal_px * face_width_m / face_w_px
    distance = min(ESTIMATE_RANGE_M[1], max(ESTIMATE_RANGE_M[0], distance))
    heading = robot[2] + bearing
    return (robot[0] + distance * math.cos(heading), robot[1] + distance * math.sin(heading)), SOURCE_ESTIMATE


@dataclass
class Place:
    """Место, где встречали человека, с вероятностью найти его там."""

    x: float
    y: float
    weight: float
    probability: float
    visits: int
    last_seen: float
    view: Optional[Pose2]

    def as_dict(self) -> Dict[str, object]:
        return {
            "x": round(self.x, 3),
            "y": round(self.y, 3),
            "probability": round(self.probability, 4),
            "visits": self.visits,
            "last_seen": self.last_seen,
            "view": None if self.view is None else [round(v, 3) for v in self.view],
        }


def hour_of_day(t: float, utc_offset_h: float = 3.0) -> float:
    """Час дня (местный: МСК по умолчанию) по времени unix."""
    return ((t / 3600.0) + utc_offset_h) % 24.0


def visit_weight(row: Dict[str, object], now: float, tau_h: float = PLACE_TAU_H,
                 tod_window_h: float = PLACE_TOD_WINDOW_H, tod_bonus: float = PLACE_TOD_BONUS) -> float:
    """Вес встречи: давность × длительность × «то же время дня»."""
    t_end = float(row["t_end"])
    age_h = max(0.0, now - t_end) / 3600.0
    recency = math.exp(-age_h / tau_h) if tau_h > 0 else 1.0
    duration = max(0.0, t_end - float(row["t_start"]))
    stay = 1.0 + min(duration, VISIT_MAX_S) / 60.0
    gap = abs(hour_of_day(now) - hour_of_day(t_end))
    same_time = min(gap, 24.0 - gap) <= tod_window_h
    return recency * stay * (tod_bonus if same_time else 1.0)


def row_point(row: Dict[str, object]) -> Optional[Point2]:
    """Точка встречи для мест: где был человек, а без неё - где стоял робот."""
    if row.get("person_x") is not None and row.get("person_y") is not None:
        return float(row["person_x"]), float(row["person_y"])
    if row.get("robot_x") is not None and row.get("robot_y") is not None:
        return float(row["robot_x"]), float(row["robot_y"])
    return None


def _new_cluster(point: Point2) -> Dict[str, object]:
    return {"x": point[0], "y": point[1], "weight": 0.0, "visits": 0, "last_seen": 0.0, "view": None, "view_t": -1.0}


def _nearest_cluster(clusters: List[Dict[str, object]], point: Point2, radius_m: float) -> Dict[str, object]:
    """Место в пределах ``radius_m`` от точки или новое."""
    for cluster in clusters:
        if math.hypot(point[0] - cluster["x"], point[1] - cluster["y"]) <= radius_m:
            return cluster
    cluster = _new_cluster(point)
    clusters.append(cluster)
    return cluster


def _absorb(cluster: Dict[str, object], point: Point2, weight: float, row: Dict[str, object]) -> None:
    """Встреча в место: центр - средневзвешенный, точка обзора - поза робота самой свежей встречи."""
    total = cluster["weight"] + weight
    if total > 0:
        cluster["x"] = (cluster["x"] * cluster["weight"] + point[0] * weight) / total
        cluster["y"] = (cluster["y"] * cluster["weight"] + point[1] * weight) / total
    cluster["weight"] = total
    cluster["visits"] += 1
    t_end = float(row["t_end"])
    cluster["last_seen"] = max(cluster["last_seen"], t_end)
    has_robot = row.get("robot_x") is not None and row.get("robot_y") is not None
    if has_robot and t_end > cluster["view_t"]:
        cluster["view_t"] = t_end
        cluster["view"] = (float(row["robot_x"]), float(row["robot_y"]), float(row.get("robot_yaw") or 0.0))


def _view_facing(cluster: Dict[str, object]) -> Optional[Pose2]:
    """Точка обзора, развёрнутая на центр места (если стоит не в самом центре)."""
    view = cluster["view"]
    if view is None:
        return None
    dx, dy = cluster["x"] - view[0], cluster["y"] - view[1]
    if math.hypot(dx, dy) <= 0.2:
        return view
    return view[0], view[1], math.atan2(dy, dx)


def places(rows: Iterable[Dict[str, object]], now: float, radius_m: float = PLACE_RADIUS_M,
           tau_h: float = PLACE_TAU_H, max_places: int = PLACE_MAX) -> List[Place]:
    """Встречи одного человека → места по убыванию вероятности (жадная кластеризация по весу)."""
    weighted = []
    for row in rows:
        point = row_point(row)
        if point is not None:
            weighted.append((visit_weight(row, now, tau_h=tau_h), point, row))
    weighted.sort(key=lambda item: item[0], reverse=True)
    clusters: List[Dict[str, object]] = []
    for weight, point, row in weighted:
        _absorb(_nearest_cluster(clusters, point, radius_m), point, weight, row)
    total_weight = sum(c["weight"] for c in clusters)
    result = [
        Place(
            x=cluster["x"], y=cluster["y"], weight=cluster["weight"],
            probability=cluster["weight"] / total_weight if total_weight > 0 else 0.0,
            visits=cluster["visits"], last_seen=cluster["last_seen"], view=_view_facing(cluster),
        )
        for cluster in clusters
    ]
    result.sort(key=lambda place: place.probability, reverse=True)
    return result[:max_places]
