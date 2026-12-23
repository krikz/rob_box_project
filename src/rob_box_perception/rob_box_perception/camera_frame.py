"""Кадр камеры глазами детектора: тема ``/perception/frames``, её формат и разбор (ADR-0169 §2.1, #4369).

Издатель — детектор предметов, читатель — слой карты. ``/perception/observations`` рассказывает о каждом предмете
отдельно, а слою нужен кадр целиком: что предмета нет, видно только по кадру, где его не нашли. Поэтому сообщение — это
один обработанный кадр, и пустой тоже.

Сообщение — ``std_msgs/String`` с JSON из полей этих классов и номера версии::

    {"v": 1, "stamp": 1797957123.52, "image_width": 1280, "camera": [1.2, -0.4, 0.31], "camera_status": "ok",
     "detections": [{"class_name": "chair", "center_px": 640.0, "width_px": 210.0,
                     "place": {"x": 2.9, "y": 0.1, "distance_m": 1.8, "depth_m": 1.78}}]}
"""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass
from typing import Any, Dict, Mapping, Optional, Tuple

TOPIC = "/perception/frames"
VERSION = 1


@dataclass(frozen=True)
class Place:
    """Где предмет: точка в ``map``, дальность от камеры и глубина вдоль её оси, м."""

    x: float
    y: float
    distance_m: float
    depth_m: float


@dataclass(frozen=True)
class Detection:
    """Рамка детектора: середина и ширина по горизонтали, пиксели. ``place`` — ``None``, если место неизвестно."""

    class_name: str
    center_px: float
    width_px: float
    place: Optional[Place] = None


@dataclass(frozen=True)
class CameraFrame:
    """Кадр, который детектор обработал целиком, со всеми рамками."""

    #: Когда снят, секунды часов ROS.
    stamp: float
    image_width: int
    #: Камера в ``map``: x, y, м, и куда смотрит, рад. ``None`` — причина в ``camera_status``.
    camera: Optional[Tuple[float, float, float]]
    #: Слово из ``observation_frames.FRAME_STATUSES``.
    camera_status: str
    detections: Tuple[Detection, ...] = ()


def detection(observation: Mapping[str, Any]) -> Detection:
    """Рамка из наблюдения детектора — полей ``Observation.msg``. Точка в ``map`` неизвестна — там NaN."""
    x, y, _ = map(float, observation["position_map"])
    place = None
    if not math.isnan(x):
        place = Place(x, y, distance_m=float(observation["distance_m"]), depth_m=float(observation["position"][2]))
    return Detection(
        class_name=observation["class_name"],
        center_px=float(observation["bbox_cx_px"]),
        width_px=float(observation["bbox_w_px"]),
        place=place,
    )


def payload(frame: CameraFrame) -> str:
    """Текст сообщения темы. Не число вместо координаты — ``ValueError``: неизвестное место — это ``place=None``."""
    return json.dumps(_rounded({"v": VERSION, **asdict(frame)}), ensure_ascii=False, allow_nan=False)


def parse(text: Any) -> Optional[CameraFrame]:
    """Кадр из сообщения темы. Не JSON, чужая версия или не те поля — ``None``."""
    try:
        body = json.loads(text)
        if body.pop("v") != VERSION:
            return None
        x_y_yaw = body.pop("camera")
        camera = None if x_y_yaw is None else tuple(x_y_yaw)
        return CameraFrame(camera=camera, detections=tuple(map(_detection, body.pop("detections"))), **body)
    except (AttributeError, KeyError, TypeError, ValueError):
        return None


def _detection(body: Dict[str, Any]) -> Detection:
    place = body.pop("place")
    return Detection(place=None if place is None else Place(**place), **body)


def _rounded(value: Any) -> Any:
    """Тысячные — это миллиметр, миллисекунда и двадцатая градуса: дальше только шум и байты."""
    if isinstance(value, float):
        return round(value, 3)
    if isinstance(value, dict):
        return {key: _rounded(one) for key, one in value.items()}
    if isinstance(value, (list, tuple)):
        return [_rounded(one) for one in value]
    return value
