"""Поза людей в кадре: тема ``/perception/poses``, её формат и разбор (#7602).

Издатель — ``pose_node`` на Vision Pi, читатели — правила: тренер, жесты. Сообщение — один посчитанный кадр целиком, и
пустой тоже: что человек ушёл, видно только по кадру, где его нет.

Здесь только где у человека суставы — в кадре и, если камера видит глубину, как далеко. Что он делает, решают правила
в коде (ADR-0148).

Сообщение — ``std_msgs/String`` с JSON из полей этих классов и номера версии::

    {"v": 2, "stamp": 1798737226.52, "width": 1280, "height": 720,
     "camera": {"fx": 919.0, "fy": 919.0, "cx": 640.0, "cy": 360.0, "up": [0.0, -0.966, 0.259],
                "mount": [-0.108, 0.0, 0.441, 0.43, -0.43, 0.561, -0.561]},
     "people": [{"score": 0.91, "box": [410.0, 96.5, 640.2, 702.0], "points": [[512.3, 130.8, 0.98], ...],
                 "deep": [3.12, null, ...]}]}
"""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass
from typing import Any, Dict, Optional, Tuple

TOPIC = "/perception/poses"
VERSION = 2

#: Точки тела по порядку, как их отдаёт модель (COCO). Лево и право — самого человека, а не кадра.
JOINTS: Tuple[str, ...] = (
    "nose",
    "left_eye",
    "right_eye",
    "left_ear",
    "right_ear",
    "left_shoulder",
    "right_shoulder",
    "left_elbow",
    "right_elbow",
    "left_wrist",
    "right_wrist",
    "left_hip",
    "right_hip",
    "left_knee",
    "right_knee",
    "left_ankle",
    "right_ankle",
)

#: x и y в пикселях кадра и уверенность, что точку видно, 0…1. Точка может лежать и за краем кадра.
Point = Tuple[float, float, float]


@dataclass(frozen=True)
class Person:
    """Человек в кадре."""

    #: Уверенность модели, что это человек, 0…1.
    score: float
    #: Рамка: левый, верхний, правый и нижний край, пиксели.
    box: Tuple[float, float, float, float]
    #: По точке на каждое имя из ``JOINTS``.
    points: Tuple[Point, ...]
    #: Сколько метров до каждого сустава вдоль оси камеры, а у пяти точек головы — до глаз; не измерено — ``None``. Нет
    #: глубины во всём кадре — пусто.
    deep: Tuple[Optional[float], ...] = ()

    def joint(self, name: str) -> Point:
        """Точка по имени из ``JOINTS``."""
        return self.points[JOINTS.index(name)]


@dataclass(frozen=True)
class Camera:
    """Чем снято: фокус и центр в пикселях этого кадра и где у камеры верх.

    ``up`` — отвес вверх, единичная длина, в осях снимка: x вправо, y вниз, z вперёд. Камера робота смотрит вверх на
    15°, и отвесная линия на краю кадра наклонена — без ``up`` наклон спины считается с ошибкой.
    """

    fx: float
    fy: float
    cx: float
    cy: float
    up: Tuple[float, float, float]
    #: Как камера стоит на роботе: сдвиг, м, и поворот кватернионом x, y, z, w — из осей снимка в оси корпуса (``base_link``).
    mount: Optional[Tuple[float, ...]] = None

    def rise(self, x: float, y: float) -> float:
        """Насколько точка кадра выше камеры, в долях расстояния до неё по полу. Отсчёт - от отвеса, а не от края кадра."""
        ray = ((x - self.cx) / self.fx, (y - self.cy) / self.fy, 1.0)
        tall = sum(one * other for one, other in zip(ray, self.up))
        return tall / math.sqrt(max(1e-9, sum(one * one for one in ray) - tall * tall))


@dataclass(frozen=True)
class PoseFrame:
    """Кадр, на котором посчитали позу, со всеми, кто в нём есть."""

    #: Когда снят, секунды часов ROS.
    stamp: float
    width: int
    height: int
    #: ``None`` — камера ещё не сказала параметров или неизвестно, как она стоит.
    camera: Optional[Camera] = None
    people: Tuple[Person, ...] = ()


def payload(frame: PoseFrame) -> str:
    """Текст сообщения темы. Не число вместо координаты — ``ValueError``."""
    return json.dumps(_rounded({"v": VERSION, **asdict(frame)}), allow_nan=False)


def parse(text: Any) -> Optional[PoseFrame]:
    """Кадр из сообщения темы. Не JSON, чужая версия или не те поля — ``None``."""
    try:
        body = json.loads(text)
        if body.pop("v") != VERSION:
            return None
        camera, people = body.pop("camera"), body.pop("people")
        return PoseFrame(camera=_camera(camera), people=tuple(map(_person, people)), **body)
    except (AttributeError, KeyError, TypeError, ValueError):
        return None


def _camera(body: Optional[Dict[str, Any]]) -> Optional[Camera]:
    if body is None:
        return None
    x, y, z = body.pop("up")
    mount = body.pop("mount")
    if mount is not None and len(mount) != 7:
        raise ValueError(f"крепление камеры - семь чисел, а не {len(mount)}")
    return Camera(up=(x, y, z), mount=None if mount is None else tuple(mount), **body)


def _person(body: Dict[str, Any]) -> Person:
    left, top, right, bottom = body["box"]
    points, deep = tuple((x, y, seen) for x, y, seen in body["points"]), tuple(body["deep"])
    if len(points) != len(JOINTS) or len(deep) not in (0, len(JOINTS)):
        raise ValueError(f"точек {len(points)} и глубин {len(deep)}, а должно быть {len(JOINTS)}")
    return Person(score=body["score"], box=(left, top, right, bottom), points=points, deep=deep)


def _rounded(value: Any) -> Any:
    """Тысячные: десятые пикселя — уже шум модели, а штампу нужна миллисекунда."""
    if isinstance(value, float):
        return round(value, 3)
    if isinstance(value, dict):
        return {key: _rounded(one) for key, one in value.items()}
    if isinstance(value, (list, tuple)):
        return [_rounded(one) for one in value]
    return value
