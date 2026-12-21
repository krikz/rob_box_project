"""Поза метки станции зарядки для ``opennav_docking``: TF метки -> ``PoseStamped`` (#6302).

``apriltag_ros`` (christianrauch, 3.4.0 на Lyrical) кладёт в ``/detections`` только id, углы и
гомографию - позы метки там нет. Поза есть только в ``/tf``: ``<кадр камеры> -> tag36h11:<id>``
(``AprilTagNode.cpp``: ``child_frame_id`` - ``family->name + ":" + id``, заголовок - кадр и
время изображения). ``SimpleChargingDock`` с ``use_external_detection_pose: true`` ждёт
``geometry_msgs/PoseStamped`` в теме ``detected_dock_pose`` (``nav2_docking/README.md`` 1.5.4).
Здесь - чистое ядро моста; узел - :mod:`rob_box_perception.dock_tag_pose_node`.

Преобразование метки берётся прямо из сообщения ``/tf``, без поиска в буфере tf2: в симе
докстанции буфер Python-слушателя отставал от ``/detections`` на ~1 с («Lookup would require
extrapolation into the future»), а сообщение ``/tf`` с меткой приходит сразу (возраст позы
~0,01 с; Штурман, 20.12.2026). Родитель - сам кадр камеры, цепочка не нужна.

Ось z метки у ``apriltag_ros`` 3.4.0 развёрнута из метки к камере (``pose_estimation.cpp``);
в симе станция встала с ``external_detection_rotation_roll: -1.5708``, ``pitch: 1.5708``.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, Optional, Protocol, Tuple

Vector3 = Tuple[float, float, float]
Quaternion = Tuple[float, float, float, float]


class _Stamped(Protocol):
    """То, что нужно от ``geometry_msgs/TransformStamped`` (поля как у сообщения)."""

    header: object
    child_frame_id: str
    transform: object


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


def dock_tag_pose(transforms: Iterable[_Stamped], frame: str) -> Optional[DockTagPose]:
    """Поза метки ``frame`` из преобразований одного сообщения ``/tf``; нет такой метки - None.

    Поза - в кадре родителя (кадре камеры) с его меткой времени: в свой fixed frame её
    переводит ``docking_server``. Если метка в сообщении дважды, берётся последняя.
    """
    found = None
    for stamped in transforms:
        if stamped.child_frame_id == frame:
            found = stamped
    if found is None:
        return None
    t, r = found.transform.translation, found.transform.rotation
    return DockTagPose(
        frame_id=found.header.frame_id,
        stamp=found.header.stamp,
        position=(t.x, t.y, t.z),
        orientation=(r.x, r.y, r.z, r.w),
    )
