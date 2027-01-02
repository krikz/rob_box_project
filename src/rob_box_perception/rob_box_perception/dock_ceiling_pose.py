"""Поза станции зарядки по меткам на потолке - для ``opennav_docking`` (#6302).

Слово владельца 29.12.2026: робот заезжает на станцию задом, поэтому метка на стене у него за спиной - пусть метки
висят на потолке и их видит потолочная камера. Со стенной меткой (:mod:`rob_box_perception.dock_tag_pose`) камера
видит станцию только до разворота, дальше робот сдаёт назад по запомненной позе. Потолочная метка видна весь заезд, и
сервер стыковки поправляет позу станции до самого конца.

Раскладка меток - в кадре ``dock``: это ``base_footprint`` робота, который уже стоит на станции. Поэтому точное место
станции в комнате и карта не нужны, а постоянный перекос камеры сокращается: раскладку снимает та же камера с того же
места. Поза робота по одной метке - готовая :func:`rob_box_perception.ceiling_relocalization.robot_pose_from_tag`;
видно несколько - берётся среднее. Чистый Python, без rclpy; узел - :mod:`rob_box_perception.dock_ceiling_pose_node`.
"""

from __future__ import annotations

import json
import math
from typing import Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

from rob_box_perception.ceiling_relocalization import CeilingTag, Pose2, robot_pose_from_tag, wrap
from rob_box_perception.tag_relocalization import Transform

#: Кадр раскладки станции: ``base_footprint`` робота, стоящего на станции.
DOCK_FRAME = "dock"


def parse_dock_layout(message: str) -> Dict[int, CeilingTag]:
    """JSON раскладки станции -> метки по id. Не тот кадр, нет меток или битая строка - ``ValueError`` с причиной.

    Строгий разбор: по этим числам робот едет назад, угадывать пропущенное нельзя.
    """
    data = json.loads(message)
    frame = str(data.get("frame", ""))
    if frame != DOCK_FRAME:
        raise ValueError(f"кадр раскладки {frame!r}, нужен {DOCK_FRAME!r}")
    tags: Dict[int, CeilingTag] = {}
    for key, entry in (data.get("tags") or {}).items():
        try:
            tag = CeilingTag(float(entry["x"]), float(entry["y"]), float(entry["z"]), float(entry["yaw"]))
        except (KeyError, TypeError) as error:
            raise ValueError(f"метка {key}: нет поля {error}") from error
        if not all(math.isfinite(value) for value in (tag.x, tag.y, tag.z, tag.yaw)):
            raise ValueError(f"метка {key}: не число")
        tags[int(key)] = tag
    if not tags:
        raise ValueError("в раскладке станции нет меток")
    return tags


def static_chain(links: Mapping[str, Tuple[str, Transform]], base: str, child: str) -> Optional[Transform]:
    """``base <- child`` по неподвижным звеньям ``{ребёнок: (родитель, трансформ)}``; цепочки нет - ``None``."""
    result = Transform(0.0, 0.0, 0.0)
    frame = child
    for _ in range(len(links) + 1):
        if frame == base:
            return result
        if frame not in links:
            return None
        frame, transform = links[frame]
        result = transform.compose(result)
    return None


def mean_pose(poses: Sequence[Pose2]) -> Pose2:
    """Среднее место и средний курс (по окружности)."""
    count = len(poses)
    return (
        sum(pose[0] for pose in poses) / count,
        sum(pose[1] for pose in poses) / count,
        math.atan2(sum(math.sin(pose[2]) for pose in poses), sum(math.cos(pose[2]) for pose in poses)),
    )


def robot_in_dock(tags: Mapping[int, CeilingTag], seen: Iterable[Tuple[int, Transform]]) -> Optional[Pose2]:
    """Поза ``base_footprint`` в кадре станции по меткам одного кадра; своих меток нет - ``None``.

    ``seen`` - пары ``(id, метка в корпусе)``. Чужие метки потолка (не из раскладки станции) пропускаются.
    """
    poses: List[Pose2] = [robot_pose_from_tag(tags[tag_id], in_base) for tag_id, in_base in seen if tag_id in tags]
    return mean_pose(poses) if poses else None


def dock_in_base(robot: Pose2) -> Pose2:
    """Станция в корпусе робота по его позе в кадре станции. Курс станции - внутрь, то есть назад у стоящего робота.

    Так задана станция и в базе ``docking_server`` при заезде задом: курс внутрь станции, робот к ней спиной.
    """
    c, s = math.cos(robot[2]), math.sin(robot[2])
    return -(c * robot[0] + s * robot[1]), s * robot[0] - c * robot[1], wrap(math.pi - robot[2])
