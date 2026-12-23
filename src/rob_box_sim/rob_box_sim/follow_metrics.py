"""Числа стенда слежения (#6080): отставание от человека, догнал ли робот, стопы сторожа, торможение. Без ROS.

Дистанция до человека - от центра робота до ближней стороны человека: так её меряет тул ``follow_person``, который
встаёт в 1.2 м. Зазор - от корпуса (geometry2d.ROBOT_FOOTPRINT) до человека и до стен мира.

Таблицы по каталогу прогонов (run_follow_bench.sh печатает их в конце)::

    PYTHONPATH=src/rob_box_sim python3 -m rob_box_sim.follow_metrics docker/sim/follow
"""

from __future__ import annotations

import bisect
import json
import math
import statistics
import sys
from collections import Counter
from pathlib import Path
from typing import NamedTuple, Sequence

from rob_box_sim.geometry2d import ROBOT_FOOTPRINT, Box, Point, Pose2D, clearance, wrap_angle
from rob_box_sim.nav_metrics import path_length
from rob_box_sim.walking_person import PERSON_RADIUS_M, Walk

# Догнал: стоит не дальше остановки тула (1.2 м) с допуском цели Nav2 (0.25 м) и запасом 0.1 м.
CAUGHT_GAP_M = 1.55
STILL_S = 2.0
STILL_M = 0.02
# Сторож держит стоп потоком нулей; пауза длиннее - отпустил.
STOP_PAUSE_S = 0.3
# Остановился: за полсекунды сдвиг меньше 2 мм. Скорость в миг стопа - по пути за 0.3 с до него.
HALT_S, HALT_M = 0.5, 0.002
SPEED_WINDOW_S = 0.3


class Sample(NamedTuple):
    t: float
    robot: Pose2D
    person: Point


def pose_at(truth: Sequence[tuple[float, float, float, float]], t: float) -> Pose2D | None:
    """Поза робота в момент ``t`` между соседними образцами (t, x, y, yaw); вне записи - ``None``."""
    after = bisect.bisect_right(truth, t, key=lambda row: row[0])
    if not 0 < after < len(truth):
        return None
    (t0, x0, y0, yaw0), (t1, x1, y1, yaw1) = truth[after - 1], truth[after]
    k = (t - t0) / (t1 - t0)
    return Pose2D(x0 + k * (x1 - x0), y0 + k * (y1 - y0), wrap_angle(yaw0 + k * wrap_angle(yaw1 - yaw0)))


def pair(truth: Sequence[tuple], person: Sequence[tuple[float, float, float]]) -> list[Sample]:
    """Робот и человек в одни моменты: у каждого своя тема и свои штампы, поза робота берётся на штамп человека."""
    poses = ((t, pose_at(truth, t), (x, y)) for t, x, y in person)
    return [Sample(t, pose, place) for t, pose, place in poses if pose is not None]


def gap(sample: Sample) -> float:
    """Дистанция до человека, как у тула."""
    return math.dist((sample.robot.x, sample.robot.y), sample.person) - PERSON_RADIUS_M


def person_clearance(robot: Pose2D, person: Point) -> float:
    """Зазор корпус - человек; человек задет - меньше нуля."""
    local, box = robot.inverse().compose(Pose2D(*person)), ROBOT_FOOTPRINT
    dx = max(box.x_min - local.x, 0.0, local.x - box.x_max)
    dy = max(box.y_min - local.y, 0.0, local.y - box.y_max)
    return math.hypot(dx, dy) - PERSON_RADIUS_M


def stops_of(zeros: Sequence[float]) -> list[tuple[float, float]]:
    """Стопы сторожа (начало, конец) из моментов его нулей."""
    stops: list[tuple[float, float]] = []
    for t in zeros:
        if stops and t - stops[-1][1] <= STOP_PAUSE_S:
            stops[-1] = (stops[-1][0], t)
        else:
            stops.append((t, t))
    return stops


def caught_up(samples: Sequence[Sample], since: float) -> float | None:
    """Когда робот встал у человека: с этого момента (не раньше ``since``) он STILL_S стоит не дальше CAUGHT_GAP_M."""
    rest = samples[bisect.bisect_left(samples, since, key=lambda sample: sample.t) :]
    for index, first in enumerate(rest):
        if gap(first) > CAUGHT_GAP_M:
            continue
        for later in rest[index:]:
            if first.robot.distance_to(later.robot) > STILL_M:
                break
            if later.t - first.t >= STILL_S:
                return first.t
    return None


def braking(truth: Sequence[tuple[float, float, float, float]], stop_at: float) -> dict | None:
    """Скорость в миг ``stop_at``, путь и время до остановки; не остановился за запись - ``None``."""
    start, before = pose_at(truth, stop_at), pose_at(truth, stop_at - SPEED_WINDOW_S)
    if start is None or before is None:
        return None
    after = truth[bisect.bisect_right(truth, stop_at, key=lambda row: row[0]) :]
    for index, (t, x, y, _) in enumerate(after):
        later = pose_at(truth, t + HALT_S)
        if later is not None and math.hypot(later.x - x, later.y - y) < HALT_M:
            points = [(start.x, start.y), *((px, py) for _, px, py, _ in after[: index + 1])]
            return {
                "speed_mps": round(before.distance_to(start) / SPEED_WINDOW_S, 3),
                "path_m": round(path_length(points), 3),
                "time_s": round(t - stop_at, 2),
            }
    return None


def run_metrics(samples: Sequence[Sample], walk: Walk, boxes: Sequence[Box], zeros: Sequence[float]) -> dict:
    """Числа одного прогона; ``samples`` - с приёма цели до исхода."""
    walking = [sample for sample in samples if walk.start <= sample.t <= walk.end]
    if len(walking) < 2:
        raise ValueError("человек не пошёл: мерить нечего")
    path = path_length([(sample.robot.x, sample.robot.y) for sample in walking])
    caught = caught_up(samples, walk.end)
    stops = stops_of([t for t in zeros if samples[0].t <= t <= samples[-1].t])
    return {
        "gap_start_m": round(gap(walking[0]), 2),
        "gap_end_m": round(gap(walking[-1]), 2),
        "gap_max_m": round(max(map(gap, samples)), 2),
        "catch_up_s": None if caught is None else round(caught - walk.end, 1),
        "robot_mean_mps": round(path / (walking[-1].t - walking[0].t), 3),
        "person_clearance_m": round(min(person_clearance(sample.robot, sample.person) for sample in samples), 3),
        "wall_clearance_m": round(min(clearance(sample.robot, boxes) for sample in samples), 3),
        "guard_stops": len(stops),
        "guard_stop_s": round(sum(end - begin for begin, end in stops), 1),
    }


OUTCOMES = {
    "caught_up": "догнал",
    "lost": "потерял",
    "no_way": "пути нет",
    "timeout": "не догнал",
    "rejected": "цель не принята",
}
RUN_COLUMNS = (
    ("gap_end_m", "отстал к концу ходьбы, м"),
    ("gap_max_m", "наибольшее, м"),
    ("catch_up_s", "догнал через, с"),
    ("robot_mean_mps", "робот на ходу, м/с"),
    ("person_clearance_m", "зазор до человека, м"),
    ("wall_clearance_m", "зазор до стен, м"),
    ("guard_stops", "стопов сторожа"),
)
BRAKE_COLUMNS = (
    ("speed_mps", "скорость в миг стопа, м/с"),
    ("path_m", "путь до остановки, м"),
    ("time_s", "время, с"),
    ("clearance_at_stop_m", "зазор в миг стопа, м"),
    ("clearance_left_m", "зазор после остановки, м"),
)


def _spread(rows: Sequence[dict], key: str) -> str:
    """Медиана и размах значений по прогонам."""
    values = [row[key] for row in rows if row[key] is not None]
    if not values:
        return "-"
    middle, low, high = statistics.median(values), min(values), max(values)
    return f"{middle:g}" if low == high else f"{middle:g} ({low:g}…{high:g})"


def _table(rows: Sequence[dict], keys: Sequence[tuple[str, str]], columns, count: str, note=None) -> str:
    """Строка на группу ``keys``: сколько прогонов, пометка ``note`` и разброс ``columns``."""
    groups: dict[tuple, list[dict]] = {}
    for row in rows:
        groups.setdefault(tuple(row[key] for key, _ in keys), []).append(row)
    head = [title for _, title in keys] + [count] + (["исход"] if note else []) + [title for _, title in columns]
    lines = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    for group in sorted(groups):
        members = groups[group]
        cells = [*map(str, group), str(len(members)), *([note(members)] if note else [])]
        lines.append("| " + " | ".join(cells + [_spread(members, key) for key, _ in columns]) + " |")
    return "\n".join(lines)


def _outcomes(rows: Sequence[dict]) -> str:
    counts = Counter(row["outcome"] for row in rows)
    return ", ".join(f"{OUTCOMES.get(outcome, outcome)} {count}" for outcome, count in counts.most_common())


def report(root: Path) -> str:
    """Таблицы Markdown по ``<root>/<прогон>/run.json`` и ``<root>/brake/brake.json``."""
    parts = []
    # У прогонов до шумной камеры поля camera нет: они сняты точной.
    runs = [
        {"camera": "exact", **json.loads(path.read_text(encoding="utf-8"))} for path in sorted(root.glob("*/run.json"))
    ]
    if runs:
        keys = (("scene", "сцена"), ("robot_mps", "робот, м/с"), ("person_mps", "человек, м/с"), ("camera", "камера"))
        parts.append(_table(runs, keys, RUN_COLUMNS, "прогонов", _outcomes))
    brake = root / "brake" / "brake.json"
    if brake.is_file():
        rows = json.loads(brake.read_text(encoding="utf-8"))
        parts.append(_table(rows, (("command_mps", "команда, м/с"),), BRAKE_COLUMNS, "остановок"))
    return "\n\n".join(parts) or f"прогонов в {root} нет"


if __name__ == "__main__":
    print(report(Path(sys.argv[1])))
