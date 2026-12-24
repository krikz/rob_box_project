"""Данные семантического слоя карты (ADR-0169 §2.2): кадр, наблюдение, Предмет карты, событие слоя.

Плоскость пола, кадр ``map``, метры и радианы; время — секунды штампа кадра камеры.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Dict, Optional, Tuple

from rob_box_nav_common import map_layer_status

#: Состояния Предмета (ADR-0169 §2.3). Кандидат из слоя не выходит, остальные знает и читатель темы.
CANDIDATE = "candidate"
CONFIRMED = map_layer_status.CONFIRMED
STALE = map_layer_status.STALE
GONE = map_layer_status.GONE

#: Вид события слоя — новое состояние Предмета (``confirmed``, ``stale``, ``gone``) или одно из этих.
#: Видели снова: ``stale`` или ``gone`` опять ``confirmed``, id прежний.
RETURNED = "returned"
#: Два Предмета оказались одним; ``other_id`` — поглощённый.
MERGED = "merged"
#: Мебели нет там, где она стоит на карте: похоже, неверна поза робота, а не карта.
SUSPICION = "suspicion"
#: Подозрение снято.
TRUSTED = "trusted"
#: Предмету дали кличку или описали его.
NAMED = "named"
#: Рассмотреть пробовали, а портрет не готов: почему — в ``detail``.
UNNAMED = "unnamed"

#: Кто дал Предмету кличку (ADR-0169 §3): последнее слово за человеком.
ROBOT = "robot"
HUMAN = "human"


@dataclass(frozen=True)
class Pose:
    """Поза в плоскости пола; у кадра — поза камеры, ``yaw`` — куда она смотрит."""

    x: float
    y: float
    yaw: float

    def distance_to(self, x: float, y: float) -> float:
        """Расстояние до точки, м."""
        return math.hypot(x - self.x, y - self.y)

    def turn_to(self, other: "Pose") -> float:
        """Модуль поворота между курсами, рад."""
        return abs(wrap(other.yaw - self.yaw))


def wrap(angle: float) -> float:
    """Угол в пределах ±π."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


@dataclass(frozen=True)
class MapObservation:
    """Одна детекция кадра с точкой в ``map``."""

    class_name: str
    x: float
    y: float
    distance_m: float
    extent_m: float = 0.5
    #: Рамка обрезана краем кадра: видна часть предмета, место и ширина по ней неверны.
    cut_off: bool = False


@dataclass(frozen=True)
class Blocker:
    """Человек в кадре: за ним и на его месте мебели не видно."""

    #: Пеленг от оси камеры, рад; плюс — влево, как у курса.
    bearing: float
    half_width: float
    #: 0 — дальность неизвестна: заслоняет всё на своём пеленге.
    distance_m: float = 0.0


@dataclass(frozen=True)
class MapFrame:
    """Кадр, который детектор обработал целиком. Пустой — тоже кадр: что предмета нет, видно только по нему."""

    stamp: float
    camera: Pose
    observations: Tuple[MapObservation, ...] = ()
    blockers: Tuple[Blocker, ...] = ()


@dataclass(frozen=True)
class Portrait:
    """Каков Предмет на вид и как его зовут (ADR-0169 §3)."""

    #: Приметы, которые увидела облачная модель: «рыжая обивка».
    features: Tuple[str, ...] = ()
    nickname: str = ""
    #: ``robot`` или ``human``; клички нет — пусто.
    nickname_source: str = ""
    #: Прежние клички, от старой к новой: по ним о Предмете ещё спросят.
    former: Tuple[str, ...] = ()
    #: Сколько раз подряд модель сказала, что это другая вещь.
    rejections: int = 0
    #: Сколько раз модель ответила и когда её спрашивали последний раз.
    tries: int = 0
    asked_at: Optional[float] = None


@dataclass(frozen=True)
class MapItem:
    """Предмет карты: что стоит, где, и откуда это известно."""

    item_id: str
    class_name: str
    state: str
    x: float
    y: float
    extent_m: float
    hits: int
    first_seen: float
    last_seen: float
    #: Позы камеры, из которых Предмет видели; новая — если сдвиг или поворот от всех прежних не мал.
    seen_from: Tuple[Pose, ...] = ()
    #: Промахи при Ожидаемой видимости в нынешнем состоянии.
    misses: int = 0
    last_missed: Optional[float] = None
    portrait: Portrait = Portrait()


def item_from(body: Dict[str, Any]) -> MapItem:
    """Предмет из ``asdict(MapItem)``, прошедшего через JSON: так он лежит в файле слоя и едет в его теме.

    Записан до кличек — портрета у него нет. Не те поля — ``AttributeError``, ``KeyError`` или ``TypeError``.
    """
    portrait = dict(body.get("portrait", {}))
    portrait.update((field, tuple(portrait.get(field, ()))) for field in ("features", "former"))
    return MapItem(
        **{
            **body,
            "seen_from": tuple(Pose(**pose) for pose in body["seen_from"]),
            "portrait": Portrait(**portrait),
        }
    )


@dataclass(frozen=True)
class LayerEvent:
    """Перемена в слое; у подозрения на локализацию Предмета нет."""

    kind: str
    item: Optional[MapItem] = None
    other_id: str = ""
    detail: str = ""
