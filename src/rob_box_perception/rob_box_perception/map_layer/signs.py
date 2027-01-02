"""Надписи на карте (#7302): что написано, на чём, где висит и с какой стороны это читают.

Робот читает табличку, когда его просят (``rob_box_perception.read_text``). Итог приходит темой ``RESULT_TOPIC``:
текст, на чём он, и место от камеры — вперёд, вправо, вверх, наклон. Где в тот миг стояла камера, слой знает по кадрам
детектора. Надпись ждёт у ворот локализации, как ответ модели о Предмете: пока поза кадра не подтвердилась, на карту
она не идёт.
"""

from __future__ import annotations

import json
import math
import uuid
from collections import deque
from dataclasses import dataclass, replace
from difflib import SequenceMatcher
from typing import TYPE_CHECKING, Any, Callable, Deque, Dict, List, NamedTuple, Optional, Sequence, Tuple, Union

from rob_box_perception.map_layer.model import MapFrame, Pose, wrap
from rob_box_perception.map_layer.params import SignParams
from rob_box_perception.read_agree import UNREAD

if TYPE_CHECKING:
    from rob_box_perception.map_layer.gate import LayerFeed

#: Что случилось с надписью — и как об этом сказать в журнале.
NEW = "new"
READ_AGAIN = "read_again"
REPLACED = "replaced"
_EVENT_WORDS = {
    NEW: "новая надпись",
    READ_AGAIN: "надпись прочитана снова",
    REPLACED: "надписи больше нет, на её месте другая",
}


@dataclass(frozen=True)
class Sighting:
    """Надпись, прочитанная с одного кадра, на карте."""

    text: str
    place: str
    x: float
    y: float
    #: Куда табличка смотрит: курс от неё к читателю, рад.
    facing: float
    width_m: float
    #: Насколько выше камеры, м.
    up_m: float = 0.0


@dataclass(frozen=True)
class Reading:
    """Всё, что робот прочёл с одного кадра."""

    #: Кадр детектора, по которому узнали, где камера: его позу и подтверждают ворота.
    stamp: float
    sightings: Tuple[Sighting, ...] = ()
    #: Почему на карту это не положить.
    trouble: str = ""


@dataclass(frozen=True)
class Sign:
    """Надпись карты."""

    sign_id: str
    text: str
    #: На чём написано: «табличка на двери».
    place: str
    x: float
    y: float
    facing: float
    width_m: float
    up_m: float
    first_read: float
    last_read: float
    reads: int = 1


class SignEvent(NamedTuple):
    """Перемена среди надписей: ``NEW``, ``READ_AGAIN`` или ``REPLACED`` (на её месте теперь другая)."""

    kind: str
    sign: Sign


def sign_from(body: Dict[str, Any]) -> Sign:
    """Надпись из файла слоя; не те поля — ``TypeError``."""
    return Sign(**body)


class CameraTrack:
    """Где стояла камера последние минуты: модель думает до 20 с, и кадр прочитанного к ответу давно не последний."""

    #: Кадров детектора помним столько: на роботе их два в секунду.
    _REMEMBER = 300

    def __init__(self, params: Optional[SignParams] = None) -> None:
        self._params = params or SignParams()
        self._poses: Deque[Tuple[float, Pose]] = deque(maxlen=self._REMEMBER)

    def put(self, stamp: float, pose: Pose) -> None:
        """Кадр детектора: где была камера."""
        self._poses.append((stamp, pose))

    def at(self, stamp: float) -> Tuple[Optional[Tuple[float, Pose]], str]:
        """Ближайший по времени кадр детектора и где в миг ``stamp`` была камера — либо ``None`` и почему не узнать.
        Робот ехал — место берём по прямой между соседними кадрами: до одного из них он проехал бы лишние сантиметры."""
        around = [(at, pose) for at, pose in self._poses if abs(at - stamp) <= self._params.near_sec]
        if not around:
            return None, "где стояла камера, неизвестно"
        before = max((one for one in around if one[0] <= stamp), key=lambda one: one[0], default=around[0])
        after = min((one for one in around if one[0] >= stamp), key=lambda one: one[0], default=around[-1])
        if before[1].turn_to(after[1]) > self._params.turn_rad:
            return None, "робот поворачивал, когда читал"
        nearest = min(before, after, key=lambda one: abs(one[0] - stamp))
        if before[0] <= stamp <= after[0]:
            return (nearest[0], _between(before, after, stamp)), ""
        others = [pose for _at, pose in around]
        if max(nearest[1].distance_to(pose.x, pose.y) for pose in others) > self._params.still_m:
            return None, "робот ехал, когда читал, а следующего кадра нет"
        return nearest, ""


def _between(before: Tuple[float, Pose], after: Tuple[float, Pose], stamp: float) -> Pose:
    """Поза между двумя кадрами: едут и поворачивают за полсекунды равномерно."""
    share = (stamp - before[0]) / (after[0] - before[0]) if after[0] > before[0] else 0.0
    was, now = before[1], after[1]
    return Pose(
        was.x + share * (now.x - was.x),
        was.y + share * (now.y - was.y),
        wrap(was.yaw + share * wrap(now.yaw - was.yaw)),
    )


def reading_of(message: str, track: CameraTrack, params: Optional[SignParams] = None) -> Optional[Reading]:
    """Итог чтения — надписями на карте. Не итог, отказ или надписей нет — ``None``."""
    params = params or SignParams()
    try:
        body = json.loads(message)
        rows = [row for row in body.get("texts") or () if row.get("text")]
        if not body.get("ok") or not rows:
            return None
        found, trouble = track.at(float(body["stamp"]))
        if found is None:
            return Reading(float(body["stamp"]), trouble=trouble)
        stamp, camera = found
        seen = [_sighting(row, camera, params) for row in rows]
    except (AttributeError, KeyError, TypeError, ValueError):
        return None
    sightings = tuple(one for one in seen if one is not None)
    return Reading(stamp, sightings, "" if sightings else "глубины у надписей нет")


def _sighting(row: Dict[str, Any], camera: Pose, params: SignParams) -> Optional[Sighting]:
    """Надпись на карте; места от камеры нет или оно слишком далеко, чтобы глубине верить, — ``None``."""
    spot = row.get("spot") or {}
    if "ahead_m" not in spot:
        return None
    ahead, right = float(spot["ahead_m"]), float(spot["right_m"])
    if math.hypot(ahead, right) > params.max_distance_m:
        return None
    ahead_x, ahead_y = math.cos(camera.yaw), math.sin(camera.yaw)
    right_x, right_y = ahead_y, -ahead_x
    x, y = camera.x + ahead * ahead_x + right * right_x, camera.y + ahead * ahead_y + right * right_y
    slope = spot.get("slope")
    if slope is None:  # наклона не измерили: читали её отсюда — отсюда и видно
        facing = math.atan2(camera.y - y, camera.x - x)
    else:
        facing = math.atan2(slope * right_y - ahead_y, slope * right_x - ahead_x)
    return Sighting(
        text=str(row["text"]),
        place=str(row.get("place") or ""),
        x=x,
        y=y,
        facing=facing,
        width_m=float(spot["width_m"]),
        up_m=float(spot["up_m"]),
    )


class SignBoard:
    """Надписи одной карты."""

    def __init__(self, signs: Sequence[Sign] = (), params: Optional[SignParams] = None) -> None:
        self._params = params or SignParams()
        self._signs: List[Sign] = list(signs)

    def signs(self) -> Tuple[Sign, ...]:
        """Надписи карты, давно прочитанные первыми."""
        return tuple(sorted(self._signs, key=lambda sign: (sign.last_read, sign.sign_id)))

    def put(self, reading: Reading) -> List[SignEvent]:
        """Прочитанное с кадра: знакомые надписи уточнить, новые добавить, а на чьём месте теперь другая — убрать."""
        events: List[SignEvent] = []
        fresh: List[Sign] = []
        for seen in reading.sightings:
            known = self._known(seen)
            if known is None:
                # Номер - из самого чтения: черновик и подтверждённая надпись - одна и та же.
                sign_id = uuid.uuid5(uuid.NAMESPACE_OID, repr((reading.stamp, seen))).hex
                sign = Sign(sign_id, first_read=reading.stamp, last_read=reading.stamp, **vars(seen))
                events.append(SignEvent(NEW, sign))
            else:
                self._signs.remove(known)
                sign = self._refined(known, seen, reading.stamp)
                events.append(SignEvent(READ_AGAIN, sign))
            fresh.append(sign)
        gone = [old for old in self._signs if any(self._took_place(new, old) for new in fresh)]
        events.extend(SignEvent(REPLACED, old) for old in gone)
        kept = [old for old in self._signs if old not in gone]
        self._signs = sorted(kept + fresh, key=lambda sign: sign.last_read)
        del self._signs[: -self._params.max_signs]
        return events

    def _known(self, seen: Sighting) -> Optional[Sign]:
        """Та же надпись, прочитанная раньше."""
        near = [sign for sign in self._signs if self._same(sign, seen)]
        return min(near, key=lambda sign: _apart(sign, seen), default=None)

    def _same(self, sign: Sign, seen: Sighting) -> bool:
        """Тот же текст рядом — или то же место, если в один из разов разобрали не всё: букву или мелкую подпись."""
        if _apart(sign, seen) <= self._params.same_sign_m:
            if same_text(sign.text, seen.text, self._params.same_text_share):
                return True
        partly = UNREAD in sign.text + seen.text or part_of(sign.text, seen.text) or part_of(seen.text, sign.text)
        return partly and self._took_place(seen, sign)

    def _refined(self, known: Sign, seen: Sighting, stamp: float) -> Sign:
        """Знакомая надпись после нового чтения: место — среднее последних, сторона — свежая. Текст — тоже, но
        неразобранная буква прочитанную раньше не стирает, и издали — один номер без подписи — тоже."""
        weight = 1.0 / min(known.reads + 1, self._params.place_memory_reads)
        worse = UNREAD in seen.text and UNREAD not in known.text or part_of(seen.text, known.text)
        return replace(
            known,
            text=known.text if worse else seen.text,
            place=seen.place or known.place,
            x=known.x + weight * (seen.x - known.x),
            y=known.y + weight * (seen.y - known.y),
            facing=seen.facing,
            width_m=seen.width_m,
            up_m=seen.up_m,
            last_read=stamp,
            reads=known.reads + 1,
        )

    def _took_place(self, new: Union[Sighting, Sign], old: Sign) -> bool:
        """Висит ли ``new`` там, где висела ``old``: листок сменили. Таблички одна под другой друг другу не мешают."""
        same_side = abs(wrap(new.facing - old.facing)) <= self._params.same_side_rad
        same_height = abs(new.up_m - old.up_m) <= self._params.same_height_m
        return same_side and same_height and _apart(new, old) <= self._params.same_spot_m


class SignDesk:
    """Надписи активной карты за работой: кадры детектора и итоги чтения → ворота → доска."""

    def __init__(self, feed: "LayerFeed", log: Callable[[str, str], None]) -> None:
        self._feed = feed
        self._log = log
        self._track = CameraTrack()
        self._board = SignBoard()

    def use(self, signs: Sequence[Sign]) -> None:
        """Сменилась карта: дальше — её надписи."""
        self._board = SignBoard(signs)

    def signs(self) -> Tuple[Sign, ...]:
        """Надписи карты: им место в её файле."""
        return self._board.signs()

    def shown(self, suspected: bool) -> Tuple[Sign, ...]:
        """Они же и черновик - надписи, которые ждут привязки. Стоящий робот её не получает, а к табличке, которую
        только что прочёл, ехать уже может: и она, и он - в одной системе, верна поза или нет. Слой подозревает, что
        неверна (``suspected``), - черновику места нет."""
        board = SignBoard(self._board.signs())
        for reading in () if suspected else self._feed.unproven():
            board.put(reading)
        return board.signs()

    def on_frame(self, frame: MapFrame) -> None:
        """Кадр детектора: где камера."""
        self._track.put(frame.stamp, frame.camera)

    def on_reading(self, message: str) -> None:
        """Сообщение ``/perception/read/result``: что робот прочёл перед собой."""
        reading = reading_of(message, self._track)
        if reading is not None:
            self._feed.put_reading(reading)

    def take(self) -> List[SignEvent]:
        """Положить на карту то, чья поза подтвердилась; что случилось — в журнал."""
        events: List[SignEvent] = []
        for reading in self._feed.readings():
            if reading.trouble:
                self._log("info", f"прочитанное на карту не положил: {reading.trouble}")
            else:
                events.extend(self._board.put(reading))
        for kind, sign in events:
            self._log("info", f"{_EVENT_WORDS[kind]}: {sign.place or 'надпись'} в ({sign.x:.2f}, {sign.y:.2f})")
        return events


def _apart(one: Any, other: Any) -> float:
    return math.hypot(one.x - other.x, one.y - other.y)


def same_text(one: str, other: str, share: float) -> bool:
    """Одна ли это надпись: модель может прочесть букву иначе, но номер — нет («Каб. 312» и «Каб. 313» — разные)."""
    first, second = _plain(one), _plain(other)
    if _digits(first) != _digits(second):
        return False
    return first == second or SequenceMatcher(None, first, second).ratio() >= share


def part_of(one: str, whole: str) -> bool:
    """Прочли ли в ``one`` только часть надписи ``whole``: «201» — от «201 АУДИТОРИЯ»."""
    first, second = _plain(one), _plain(whole)
    return len(second) > len(first) >= 2 and first in second


def _plain(text: str) -> str:
    return "".join(char for char in text.casefold().replace("ё", "е") if char.isalnum())


def _digits(text: str) -> str:
    return "".join(char for char in text if char.isdigit())
