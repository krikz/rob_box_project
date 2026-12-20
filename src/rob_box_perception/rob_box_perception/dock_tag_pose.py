"""Поза метки станции зарядки для ``opennav_docking``: TF метки -> ``PoseStamped`` (#6302).

``apriltag_ros`` (christianrauch, 3.4.0 на Lyrical) кладёт в ``/detections`` только id, углы и
гомографию - позы метки там нет. Поза есть только в TF: ``<кадр камеры> -> tag36h11:<id>``
(``AprilTagNode.cpp``: ``child_frame_id`` - ``family->name + ":" + id``), тот же узел и тот же
кадр. ``SimpleChargingDock`` с ``use_external_detection_pose: true`` ждёт
``geometry_msgs/PoseStamped`` в теме ``detected_dock_pose`` (``nav2_docking/README.md`` 1.5.4).
Здесь - чистое ядро моста; узел - :mod:`rob_box_perception.dock_tag_pose_node`.

Ось z метки у ``apriltag_ros`` 3.4.0 развёрнута к камере (``pose_estimation.cpp``) - та же
договорённость, что у ``image_proc/TrackMarkerNode`` и ``isaac_ros``, под которую в Nav2 заданы
умолчания ``external_detection_rotation_*``.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Iterable, Optional, Tuple

Vector3 = Tuple[float, float, float]
Quaternion = Tuple[float, float, float, float]
#: lookup(родительский кадр, кадр метки, метка времени) -> (перенос, поворот) или None без TF.
Lookup = Callable[[str, str, object], Optional[Tuple[Vector3, Quaternion]]]


@dataclass(frozen=True)
class DockTagPose:
    """Поза метки станции в кадре камеры на момент кадра, по которому её нашли."""

    frame_id: str
    stamp: object
    position: Vector3
    orientation: Quaternion


def tag_frame(family: str, tag_id: int) -> str:
    """Имя кадра метки, как его публикует ``apriltag_ros``: ``tag36h11:21``.

    Семейство можно задать и как ``36h11``, и как ``tag36h11``.
    """
    family = family.strip()
    if not family:
        raise ValueError('пустое семейство меток')
    if not family.startswith('tag'):
        family = f'tag{family}'
    if int(tag_id) < 0:
        raise ValueError(f'id метки станции {tag_id} - отрицательный: задайте параметр tag_id')
    return f'{family}:{int(tag_id)}'


def dock_tag_pose(
    frame_id: str,
    stamp: object,
    detection_ids: Iterable[int],
    tag_id: int,
    family: str,
    lookup: Lookup,
) -> Optional[DockTagPose]:
    """Поза метки станции, если она есть в кадре и её TF известен на время кадра; иначе None.

    ``frame_id`` и ``stamp`` - заголовок ``AprilTagDetectionArray`` (кадр камеры и время кадра):
    в нём ``apriltag_ros`` публикует TF метки, поэтому поза - в кадре камеры, а в свой fixed
    frame её переводит ``docking_server``.
    """
    if int(tag_id) not in {int(i) for i in detection_ids}:
        return None
    found = lookup(frame_id, tag_frame(family, tag_id), stamp)
    if found is None:
        return None
    position, orientation = found
    return DockTagPose(
        frame_id=frame_id,
        stamp=stamp,
        position=tuple(position),
        orientation=tuple(orientation),
    )
