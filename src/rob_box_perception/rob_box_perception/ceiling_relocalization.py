"""Перелокализация по меткам потолка (#5896, вариант 2): поза робота по метке над головой → ``/rtabmap/initialpose``.

Чистый Python, без rclpy. Тонкая нода - ``ceiling_relocalization_node`` (выключена по умолчанию).

Зачем. rtabmap по одному лидару не лечит ошибку позы больше ~15° по курсу и ~0,2 м по положению (рабочий конверт
§5.2, §5.4; стенд 15.12, замер 2 в #5896): после перезапуска узла с чужой позой (#5882), после переноса робота руками,
после сбоя локализации робот так и ездит со сдвигом. Метка потолка с известным местом даёт независимую позу с точностью
1-2 см (стенд, замер 1), и её видно, пока робот почти под ней.

Поза по одной детекции (:func:`robot_pose_from_tag`). Раскладка (``/ceiling_tags/layout``, ``<мир>.tags.json``,
``rob_box_sim.ceiling_tags``): центр метки в ``map`` и ``yaw`` - курс верха рисунка, если смотреть снизу, в радианах.
Кадр метки apriltag_ros: x - вправо по рисунку, y - вниз, z - в метку (от камеры). Снизу «вправо» - это курс верха
плюс 90°: ось x метки в карте смотрит в ``yaw + π/2`` (сверено на стенде: медиана 89,997°). Курс робота - ось x метки в
карте минус ось x метки в корпусе (``base_footprint``); положение - центр метки минус метка в корпусе, повёрнутая на
курс робота. Наклон метки не берётся: он шумит до 8° на одной метке (замер 1), а для центра и курса не нужен.

Решение (:class:`CeilingRelocalizer`, ADR-0148 - кодом, не моделью). Каждая детекция сравнивается с оценкой rtabmap
**на штамп кадра** (TF ``map → base_footprint`` на это время, а не последняя: на поворотах последняя TF отстаёт,
прототип так съедал запас по курсу - 3,6° при пороге 5°). Расхождение больше ``correct_if_m`` или ``correct_if_deg`` в
``frames_needed`` кадрах подряд, и сами расхождения между собой согласны (сдвиг оценки постоянный, а не шум детекции), -
решение ``correct``: поза по последней метке. Нода переносит её на «сейчас» одометрией (на ходу поза по метке иначе
отстаёт на время кадра) и шлёт в ``/rtabmap/initialpose``. После поправки - пауза ``cooldown_s``: rtabmap принимает позу
не мгновенно. Согласие - ``agree``: это и есть проверка «правильно ли локализовался» (для журнала и метрик).

Когда не верить самой раскладке. Метку перевесили или раскладка снята на другой карте: верную позу поправка портит,
лидар её возвращает, метка снова «поправляет» - и так по кругу. У сбитой позы метка по оценке rtabmap каждый раз в новом
месте, а здесь - в одном и том же (:func:`tag_in_map`). Поэтому ``same_place_limit`` поправок одной метки с одного места
за ``same_place_window_s`` - предел: дальше решение ``distrust`` (один раз), и поправок нет, пока не придёт другая
раскладка (:meth:`CeilingRelocalizer.set_layout`).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

from rob_box_perception.tag_relocalization import Transform

Pose2 = Tuple[float, float, float]  # x, y, курс (рад)

#: Ось x метки (вправо по рисунку) в карте повёрнута на столько от курса верха рисунка из раскладки (смотрим снизу).
LAYOUT_X_FROM_TOP = math.pi / 2


def wrap(angle: float) -> float:
    """Угол в (-π, π]."""
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class CeilingTag:
    """Метка потолка из раскладки: центр в карте, курс верха рисунка (рад, смотрим снизу)."""

    x: float
    y: float
    z: float
    yaw: float = 0.0


def parse_layout(message: str) -> Tuple[Dict[int, CeilingTag], str]:
    """JSON ``/ceiling_tags/layout`` → ``(метки по id, кадр)``. Кадр должен быть ``map``: иначе меток нет.

    Строка без x или y пропускается: одна битая метка не должна выключать остальные.
    """
    data = json.loads(message)
    frame = str(data.get("frame", ""))
    if frame != "map":
        return {}, frame
    tags: Dict[int, CeilingTag] = {}
    for key, entry in (data.get("tags") or {}).items():
        try:
            tags[int(key)] = CeilingTag(
                float(entry["x"]), float(entry["y"]), float(entry.get("z", 0.0)), float(entry.get("yaw", 0.0))
            )
        except (KeyError, TypeError, ValueError):
            continue
    return tags, frame


def tag_id_from_frame(child_frame_id: str) -> Optional[int]:
    """``tag36h11:107`` → 107; кадр не метки - ``None``."""
    _family, sep, number = child_frame_id.rpartition(":")
    if not sep:
        return None
    try:
        return int(number)
    except ValueError:
        return None


def robot_pose_from_tag(tag: CeilingTag, tag_in_base: Transform) -> Pose2:
    """``(x, y, курс)`` ``base_footprint`` в ``map`` по одной детекции; ``tag_in_base`` - метка потолка в корпусе."""
    axis = tag_in_base.rotate((1.0, 0.0, 0.0))
    yaw = wrap(tag.yaw + LAYOUT_X_FROM_TOP - math.atan2(axis[1], axis[0]))
    c, s = math.cos(yaw), math.sin(yaw)
    return (
        tag.x - (c * tag_in_base.x - s * tag_in_base.y),
        tag.y - (s * tag_in_base.x + c * tag_in_base.y),
        yaw,
    )


def tag_in_map(robot: Pose2, tag_in_base: Transform) -> CeilingTag:
    """Метка потолка в ``map`` по позе робота - обратное к :func:`robot_pose_from_tag`. Наклон метки не берётся."""
    c, s = math.cos(robot[2]), math.sin(robot[2])
    axis = tag_in_base.rotate((1.0, 0.0, 0.0))
    return CeilingTag(
        robot[0] + c * tag_in_base.x - s * tag_in_base.y,
        robot[1] + s * tag_in_base.x + c * tag_in_base.y,
        tag_in_base.z,
        wrap(robot[2] + math.atan2(axis[1], axis[0]) - LAYOUT_X_FROM_TOP),
    )


def discrepancy(pose: Pose2, estimate: Pose2) -> Tuple[float, float, float]:
    """``(dx, dy, dyaw)`` позы по метке от оценки rtabmap (оба в ``map``)."""
    return pose[0] - estimate[0], pose[1] - estimate[1], wrap(pose[2] - estimate[2])


def compose2d(pose: Pose2, delta: Pose2) -> Pose2:
    """Поза ``pose`` и сдвиг ``delta`` в её собственных осях (одометрия за время от кадра до «сейчас»)."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return pose[0] + c * delta[0] - s * delta[1], pose[1] + s * delta[0] + c * delta[1], wrap(pose[2] + delta[2])


def relative2d(start: Pose2, end: Pose2) -> Pose2:
    """Сдвиг от ``start`` к ``end`` в осях ``start`` (обратное к :func:`compose2d`)."""
    dx, dy = end[0] - start[0], end[1] - start[1]
    c, s = math.cos(start[2]), math.sin(start[2])
    return c * dx + s * dy, -s * dx + c * dy, wrap(end[2] - start[2])


@dataclass(frozen=True)
class CeilingRelocConfig:
    """Пороги решения. По стенду 16.12 (прототип, #5896): шум метки против оценки на маршруте - p99 6,4 см и 3,5°."""

    correct_if_m: float = 0.15
    correct_if_deg: float = 5.0
    frames_needed: int = 3
    #: Кадры серии - в этом окне, с: метку видно ~0,7 м пути, на 5 Гц это несколько кадров.
    window_s: float = 2.0
    #: Расхождения кадров серии между собой: сдвиг оценки постоянный, а шум детекции - нет.
    spread_m: float = 0.05
    spread_deg: float = 2.0
    cooldown_s: float = 5.0
    #: Столько поправок одной метки с одного и того же места (по оценке rtabmap, допуск - пороги поправки) за окно -
    #: предел: дело не в позе, а в раскладке. Окно - чтобы не копить перезапуски rtabmap на стоянке под меткой за дни.
    same_place_limit: int = 3
    same_place_window_s: float = 1800.0


@dataclass(frozen=True)
class Decision:
    """Решение по кадру метки ``tag_id`` на штамп ``t``.

    ``kind``: ``correct`` - поправить оценку позой ``pose``; ``agree`` - оценка верна; ``distrust`` - поправки не
    держатся, раскладке больше не верим. ``place`` - где метка висит по оценке rtabmap (кроме ``agree``).
    """

    kind: str
    tag_id: int
    t: float
    pose: Pose2
    error_m: float
    error_deg: float
    place: Optional[CeilingTag] = None


@dataclass
class CeilingRelocalizer:
    """Серия расхождений «метка - оценка rtabmap» и решение по ней (правила - в описании модуля)."""

    config: CeilingRelocConfig = field(default_factory=CeilingRelocConfig)
    tags: Dict[int, CeilingTag] = field(default_factory=dict)
    #: Раскладке не верим: поправок нет до :meth:`set_layout` с другими метками.
    distrusted: bool = False
    _series: List[Tuple[float, Tuple[float, float, float]]] = field(default_factory=list)
    _last_correct_t: Optional[float] = None
    #: Прошлые поправки: когда, какая метка и где она была по оценке rtabmap.
    _corrected: List[Tuple[float, int, CeilingTag]] = field(default_factory=list)

    def set_layout(self, tags: Dict[int, CeilingTag]) -> None:
        """Раскладка. Другая - серия, прошлые поправки и недоверие были про прежнюю; та же - ничего не сбрасывает."""
        if tags == self.tags:
            return
        self.tags = tags
        self.distrusted = False
        self._series.clear()
        self._corrected.clear()

    def observe(self, t: float, tag_id: int, tag_in_base: Transform, estimate: Optional[Pose2]) -> Optional[Decision]:
        """Одна детекция метки ``tag_id`` на штамп ``t`` и оценка rtabmap на тот же штамп (``None`` - её нет)."""
        tag = self.tags.get(tag_id)
        if tag is None or estimate is None:
            return None
        pose = robot_pose_from_tag(tag, tag_in_base)
        delta = discrepancy(pose, estimate)
        error_m, error_deg = math.hypot(delta[0], delta[1]), abs(math.degrees(delta[2]))
        if error_m <= self.config.correct_if_m and error_deg <= self.config.correct_if_deg:
            self._series.clear()
            return Decision("agree", tag_id, t, pose, error_m, error_deg)
        if self._paused(t) or not self._series_complete(t, delta):
            return None
        place = tag_in_map(estimate, tag_in_base)
        return Decision(self._judge(t, tag_id, place), tag_id, t, pose, error_m, error_deg, place)

    def _paused(self, t: float) -> bool:
        """Поправок сейчас нет: раскладке не верим или прошлую поправку rtabmap ещё принимает (``cooldown_s``)."""
        if self.distrusted:
            return True
        return self._last_correct_t is not None and t - self._last_correct_t < self.config.cooldown_s

    def _series_complete(self, t: float, delta: Tuple[float, float, float]) -> bool:
        """Расхождение - в серию; ``True`` - последние ``frames_needed`` кадров согласны, и серия закрыта."""
        cfg = self.config
        self._series = [item for item in self._series if t - item[0] <= cfg.window_s] + [(t, delta)]
        last = [d for _t, d in self._series[-cfg.frames_needed :]]
        if len(last) < cfg.frames_needed or not _consistent(last, cfg):
            return False
        self._series.clear()
        return True

    def _judge(self, t: float, tag_id: int, place: CeilingTag) -> str:
        """``correct``; если эту метку уже поправляли с этого места ``same_place_limit`` раз за окно - ``distrust``."""
        cfg = self.config
        self._corrected = [item for item in self._corrected if t - item[0] <= cfg.same_place_window_s]
        repeats = sum(1 for _t, seen_id, seen in self._corrected if seen_id == tag_id and _same_place(seen, place, cfg))
        if repeats >= cfg.same_place_limit:
            self.distrusted = True
            return "distrust"
        self._corrected.append((t, tag_id, place))
        self._last_correct_t = t
        return "correct"


def _same_place(a: CeilingTag, b: CeilingTag, cfg: CeilingRelocConfig) -> bool:
    """Метка на том же месте в пределах порогов поправки."""
    return (
        math.hypot(a.x - b.x, a.y - b.y) <= cfg.correct_if_m
        and abs(math.degrees(wrap(a.yaw - b.yaw))) <= cfg.correct_if_deg
    )


def _consistent(deltas: Sequence[Tuple[float, float, float]], cfg: CeilingRelocConfig) -> bool:
    """Расхождения серии согласны: каждое не дальше ``spread_m`` / ``spread_deg`` от среднего."""
    n = len(deltas)
    mean_x = sum(d[0] for d in deltas) / n
    mean_y = sum(d[1] for d in deltas) / n
    mean_yaw = math.atan2(sum(math.sin(d[2]) for d in deltas), sum(math.cos(d[2]) for d in deltas))
    return all(
        math.hypot(d[0] - mean_x, d[1] - mean_y) <= cfg.spread_m
        and abs(math.degrees(wrap(d[2] - mean_yaw))) <= cfg.spread_deg
        for d in deltas
    )
