"""Что стоит на карте и где — словами (#4369, ADR-0169 §4).

Без ROS. Предметы приносит тема слоя карты (``rob_box_nav_common.map_layer_status``), точки и имя карты — реестр, позу
робота — ``map_pose``. Спрашивают тулы ``map_items`` («что стоит») и ``go_to_map_item`` («к какому ехать»).

Человеку место понятно от знакомого ориентира и от самого робота: «диван — 1.2 м от точки «кухня», от меня 3.0 м слева».
Ориентир — ближайшая точка реестра; спросили «что рядом с диваном» — диван. Координаты — только когда больше сказать
нечего.
"""

from __future__ import annotations

import math
from typing import Any, Callable, Dict, Iterable, List, NamedTuple, Optional, Sequence, Tuple

from rob_box_core.object_classes import STATIC_INANIMATE_CLASSES

from rob_box_nav_common import map_layer_status

from .. import map_places, waypoint_names
from ..map_pose import MapPose
from ..perception_projection import ru_class
from .find_person import NEAR_WAYPOINT_M, nearest_waypoint, when_words

#: Больше стольких предметов в одном ответе не перечисляем.
MAX_SHOWN = 12

#: Как ещё зовут предметы, которые отмечает слой. Первое имя класса — ``ru_class``.
_SYNONYMS: Dict[str, Tuple[str, ...]] = {
    "couch": ("софа", "тахта"),
    "bed": ("койка",),
    "dining table": ("стол", "столик"),
    "refrigerator": ("холодос",),
    "oven": ("плита", "печь", "печка"),
    "sink": ("мойка", "умывальник"),
    "toilet": ("туалет",),
    "tv": ("телик", "экран", "монитор"),
    "bench": ("скамья", "лавка", "лавочка"),
    "potted plant": ("растение", "цветок", "цветы"),
    "microwave": ("микроволновая печь", "свч"),
    "chair": ("кресло", "табурет", "табуретка", "стулья"),
}
_CLASS_BY_WORD = {
    word: class_name
    for class_name in STATIC_INANIMATE_CLASSES
    for word in (ru_class(class_name), *_SYNONYMS.get(class_name, ()))
}
#: Стороны робота против часовой стрелки, через 45°.
_SIDES = ("впереди", "впереди слева", "слева", "сзади слева", "сзади", "сзади справа", "справа", "впереди справа")


class Place(NamedTuple):
    """Карта, о которой рассказываем."""

    name: str
    #: Точки реестра на ней: ``name``, ``x``, ``y``.
    points: Sequence[Dict[str, Any]] = ()
    #: Почему точек нет, хотя в реестре они есть.
    trouble: str = ""

    @property
    def where(self) -> str:
        """Начало фразы."""
        return f"На карте «{self.name}»" if self.name else "На карте"


class _Spot(NamedTuple):
    """Где стоит предмет. Нет ориентира рядом или позы робота — ``None``."""

    item: Dict[str, Any]
    mark: Optional[str]
    mark_m: Optional[float]
    robot_m: Optional[float]
    side: str


class Choice(NamedTuple):
    """Предмет, к которому просят подъехать. Не выбран — почему, словами."""

    item: Optional[Dict[str, Any]] = None
    #: Он же в данных тула.
    facts: Optional[Dict[str, Any]] = None
    trouble: str = ""
    #: Подошли несколько — они в данных тула.
    options: Sequence[Dict[str, Any]] = ()


def class_of(said: str) -> Optional[str]:
    """Класс предмета по слову человека в любом падеже: «дивана», «красный диван». Такого слой не отмечает — ``None``."""
    for phrase in (said, *waypoint_names.tokens(said)):
        word = waypoint_names.resolve(phrase, _CLASS_BY_WORD).name
        if word is not None:
            return _CLASS_BY_WORD[word]
    return None


def place_of(layer_map: str, active: Optional[Dict[str, Any]], points: Sequence[Dict[str, Any]]) -> Place:
    """Карта слоя (``map`` темы) глазами реестра: ``active`` — его активная карта, ``points`` — её точки.

    Слой знает карту по базе, открытой в rtabmap, реестр — по своей записи. Разошлись — верим слою: предметы его, а
    точки реестра стоят в координатах другой карты.
    """
    if active is None:
        return Place(layer_map)
    name = active["name"] or "без имени"
    file = active["db_path"]
    if layer_map and file and file != f"{map_places.MAPS_ROOT}/{layer_map}{map_places.DB_SUFFIX}":
        return Place(layer_map, trouble=f"Точки записаны на другой карте, «{name}»: по ним место не скажу")
    return Place(name, points)


def answer(
    layer: Dict[str, Any],
    place: Place,
    pose_source: Callable[[], MapPose],
    now: float,
    target: str = "",
    near: str = "",
) -> Tuple[str, Dict[str, Any]]:
    """Что стоит на карте: всё, только предмет ``target``, только рядом с ``near`` — точкой или предметом.

    Возвращает фразу и данные тула.
    """
    items, marks, refusal = _found(layer, place, target, near)
    if refusal:
        return _sentences(refusal, place.trouble), {"map_name": place.name, "total": 0, "items": []}
    pose = pose_source()
    spots = _spots(items, marks, pose, class_of(target), bool(near))
    lost = "" if pose.ok else f"Где я сам, не знаю: {pose.reason}"
    told = _sentences(f"{place.where}: {_listing(spots, now, target, marks)}", lost, place.trouble)
    facts = [_facts(spot, now) for spot in spots[:MAX_SHOWN]]
    return told, {"map_name": place.name, "total": len(spots), "items": facts}


def choose(
    layer: Dict[str, Any],
    place: Place,
    pose: MapPose,
    now: float,
    target: str,
    near: str = "",
    nearest: bool = False,
) -> Choice:
    """К какому предмету ехать: ``target`` рядом с ``near``, а подошли несколько — ``nearest`` к роботу или переспрос."""
    if not target:
        return Choice(trouble="К чему ехать, не сказано")
    items, marks, refusal = _found(layer, place, target, near)
    if refusal:
        return Choice(trouble=refusal)
    spots = _spots(items, marks, pose, class_of(target), bool(near))
    if not spots:
        return Choice(trouble=f"{place.where}: {_listing(spots, now, target, marks)}")
    if nearest:
        spots = [min(spots, key=lambda spot: spot.robot_m)]
    if len(spots) > 1:
        options = [_facts(spot, now) for spot in spots[:MAX_SHOWN]]
        return Choice(
            trouble=f"{place.where} несколько: {_listing(spots, now, '', marks)}. К какому ехать?", options=options
        )
    return Choice(spots[0].item, _facts(spots[0], now))


def _found(
    layer: Dict[str, Any], place: Place, target: str, near: str
) -> Tuple[List[Dict[str, Any]], List[Dict[str, Any]], str]:
    """Предметы на карте, ориентиры к ним и, если говорить не о чем, почему."""
    items = [item for item in layer["items"] if item["state"] != map_layer_status.GONE]
    marks = _marks(near, place.points, items)
    return items, marks, _refusal(layer, place, items, marks, target, near)


def _marks(near: str, points: Sequence[Dict[str, Any]], items: Sequence[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """От чего называем места: от точек карты, а названо ``near`` — только от него.

    Имя точке дал человек, поэтому «кухня» — сначала точка и только потом предмет.
    """
    chosen = points
    if near:
        match = waypoint_names.resolve(near, [point["name"] for point in points])
        names = match.candidates if match.name is None else (match.name,)
        chosen = [point for point in points if point["name"] in names]
    if chosen or not near:
        return [{"name": f"точки «{point['name']}»", "x": point["x"], "y": point["y"]} for point in chosen]
    wanted = class_of(near)
    return [
        {"name": f"предмета «{ru_class(wanted)}»", "x": item["x"], "y": item["y"], "item_id": item["item_id"]}
        for item in items
        if item["class_name"] == wanted
    ]


def _refusal(
    layer: Dict[str, Any],
    place: Place,
    items: Sequence[Dict[str, Any]],
    marks: Sequence[Dict[str, Any]],
    target: str,
    near: str,
) -> str:
    """Почему рассказать не о чем. Есть о чём — пусто."""
    wanted = class_of(target)
    if target and wanted is None:
        return f"«{target}» на карте не отмечаю. Отмечаю: {_listed(STATIC_INANIMATE_CLASSES)}"
    marked = [item["class_name"] for item in items]
    missing = ""
    if not marked:
        missing = f"{place.where} пока ничего не отмечено"
    elif target and wanted not in marked:
        missing = f"{place.where} не отмечено: {ru_class(wanted)}. Есть: {_listed(marked)}"
    if missing:
        return missing if layer["collecting"] else f"{missing}. Сейчас ничего не отмечаю: {layer['why']}"
    if near and not marks:
        return f"Места «{near}» не знаю: на карте нет ни такой точки, ни такого предмета"
    return ""


def _spots(
    items: Sequence[Dict[str, Any]], marks: Sequence[Dict[str, Any]], pose: MapPose, wanted: Optional[str], near: bool
) -> List[_Spot]:
    """Предметы класса ``wanted`` (``None`` — все), ближние первыми. ``near`` — только те, что рядом с ориентиром."""
    spots = [_spot(item, marks, pose) for item in items if wanted in (None, item["class_name"])]
    if near:
        return sorted((spot for spot in spots if spot.mark), key=lambda spot: spot.mark_m)
    if pose.ok:
        spots.sort(key=lambda spot: spot.robot_m)
    return spots


def _spot(item: Dict[str, Any], marks: Sequence[Dict[str, Any]], pose: MapPose) -> _Spot:
    others = [mark for mark in marks if mark.get("item_id") != item["item_id"]]
    mark, mark_m = nearest_waypoint((item["x"], item["y"]), others)
    if not pose.ok:
        return _Spot(item, mark, mark_m, None, "")
    dx, dy = item["x"] - pose.x, item["y"] - pose.y
    eighth = round((math.atan2(dy, dx) - pose.theta) / (math.pi / 4.0))
    return _Spot(item, mark, mark_m, math.hypot(dx, dy), _SIDES[eighth % len(_SIDES)])


def _listing(spots: Sequence[_Spot], now: float, target: str, marks: Sequence[Dict[str, Any]]) -> str:
    """Предметы через точку с запятой. Рядом с ориентиром пусто — так и сказать, назвав его."""
    if not spots:
        what = f"не отмечено: {ru_class(class_of(target))}" if target else "ничего не отмечено"
        named = " или ".join(dict.fromkeys(mark["name"] for mark in marks))
        return f"ближе {NEAR_WAYPOINT_M:.0f} м от {named} {what}"
    listed = "; ".join(_words(spot, now, bool(target)) for spot in spots[:MAX_SHOWN])
    rest = len(spots) - MAX_SHOWN
    return f"{listed}; ещё {rest}" if rest > 0 else listed


def _words(spot: _Spot, now: float, with_time: bool) -> str:
    """«диван — 1.2 м от точки «кухня», от меня 3.0 м слева, видел сегодня в 19:32»."""
    item = spot.item
    stale = item["state"] == map_layer_status.STALE
    words = []
    if spot.mark:
        words.append(f"{spot.mark_m:.1f} м от {spot.mark}")
    if spot.robot_m is not None:
        words.append(f"от меня {spot.robot_m:.1f} м {spot.side}")
    if not words:
        words.append(f"место на карте ({item['x']:.1f}, {item['y']:.1f})")
    if with_time or stale:
        words.append(f"видел {when_words(item['last_seen'], now)}")
    if stale:
        words.append("потом на месте не нашёл")
    return f"{ru_class(item['class_name'])} — {', '.join(words)}"


def _facts(spot: _Spot, now: float) -> Dict[str, Any]:
    """Предмет в данных тула."""
    item = spot.item
    facts = {
        "name": ru_class(item["class_name"]),
        "x": round(item["x"], 2),
        "y": round(item["y"], 2),
        "on_place": item["state"] == map_layer_status.CONFIRMED,
        "last_seen": when_words(item["last_seen"], now),
    }
    if spot.robot_m is not None:
        facts["distance_m"] = round(spot.robot_m, 1)
    return facts


def _listed(classes: Iterable[str]) -> str:
    """Русские имена классов через запятую, без повторов."""
    return ", ".join(dict.fromkeys(ru_class(name) for name in classes))


def _sentences(*parts: str) -> str:
    return ". ".join(part for part in parts if part)
