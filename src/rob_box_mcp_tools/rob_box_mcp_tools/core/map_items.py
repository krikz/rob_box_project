"""Что стоит на карте и где — словами (#4369, ADR-0169 §4).

Без ROS. Предметы приносит тема слоя карты (``rob_box_nav_common.map_layer_status``), точки и имя карты — реестр, позу
робота — ``map_pose``. Спрашивают тулы ``map_items`` («что стоит»), ``go_to_map_item`` («к какому ехать»),
``rename_map_item`` («какой назвать») и ``map_item_photo`` («какой показать»).

Предмет человек называет кличкой, нынешней или прежней, или словом класса: «Барсик» — один, «диван» — все диваны.
Прочитанные роботом надписи (#7302, ``map_signs``) отвечают на вопрос и зовут подъехать так же, как предметы.

Человеку место понятно от знакомого ориентира и от самого робота: «диван Барсик — у стены, 1.2 м от точки «кухня», от
меня 3.0 м слева». Ориентир — ближайшая точка реестра; спросили «что рядом с диваном» — диван. Координаты — только
когда больше сказать нечего.
"""

from __future__ import annotations

import math
from typing import Any, Callable, Dict, Iterable, List, NamedTuple, Optional, Sequence, Tuple

from rob_box_core.object_classes import STATIC_INANIMATE_CLASSES

from rob_box_nav_common import map_layer_status
from rob_box_nav_common.map_item_words import CLASS_WORDS

from .. import map_places, waypoint_names
from ..map_pose import MapPose
from ..perception_projection import ru_class
from . import map_signs
from .find_person import NEAR_WAYPOINT_M, nearest_waypoint, when_words

#: Почему тул не сделал, о чём просили, - ``reason`` его данных.
LAYER_SILENT = "layer_silent"
SEVERAL = "several"

#: Больше стольких предметов в одном ответе не перечисляем.
MAX_SHOWN = 12
#: Предмет не дальше этого от стены стоит у неё, м. Место предмета — лицевая сторона, что видна роботу, а за ней сам
#: предмет: диван в глубину бывает 0,9 м.
BY_WALL_M = 1.0
#: Стену между предметом и ориентиром не ищем ближе этого к ним самим, м: лицо шкафа или холодильника, вплотную стоящего
#: к стене, на карте само - отрезок стены.
OWN_FACE_M = 0.3

_CLASS_BY_WORD = {word: class_name for class_name, words in CLASS_WORDS.items() for word in words}
#: Этими словами на предмет показывают: «этот диван» — тот, что перед роботом, а не любой.
_THIS = frozenset("это этот эта эту этого этой этому эти вот вон то тот та ту того той тому".split())
_WALL_WORDS = ("стена", "стенка")
#: Стороны робота против часовой стрелки, через 45°.
SIDES = ("впереди", "впереди слева", "слева", "сзади слева", "сзади", "сзади справа", "справа", "впереди справа")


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


class _Question(NamedTuple):
    """О чём спросили."""

    #: Подходящие предметы; спросили обо всём — все.
    items: Sequence[Dict[str, Any]]
    #: От чего называем их места.
    marks: Sequence[Dict[str, Any]]
    #: Стены карты: концы отрезков.
    walls: Sequence[Dict[str, float]]
    #: Спросили про те, что у стены.
    by_wall: bool
    #: Предмет для фразы: «диван Барсик», «диван». Спросили обо всём — пусто.
    asked: str
    #: Почему рассказать не о чем. Есть о чём — пусто.
    refusal: str


class _Spot(NamedTuple):
    """Где стоит предмет. Нет ориентира рядом или позы робота — ``None``."""

    item: Dict[str, Any]
    by_wall: bool
    mark: Optional[str]
    mark_m: Optional[float]
    robot_m: Optional[float]
    side: str


class Choice(NamedTuple):
    """Предмет, о котором говорит человек. Не выбран — почему, словами."""

    item: Optional[Dict[str, Any]] = None
    #: Он же в данных тула.
    facts: Optional[Dict[str, Any]] = None
    trouble: str = ""
    #: Подошли несколько — они в данных тула.
    options: Sequence[Dict[str, Any]] = ()


class Goal(NamedTuple):
    """К чему едем — словами: «Подъехал к … », «Уже стою у …, смотрю на …»."""

    #: «диван Барсик», «надпись «Склад»».
    word: str
    #: К чему: «предмету «диван Барсик»», «надписи «Склад»».
    to: str
    #: У чего: «предмета «диван Барсик»», «надписи «Склад»».
    at: str
    #: На него или на неё.
    him: str


class Pointed(NamedTuple):
    """Предмет, которому дают кличку: выбран по словам или показан камере."""

    #: Пусто, а ``trouble`` нет — тот, что перед роботом, класса ``class_name`` (пусто — любой).
    item_id: str = ""
    class_name: str = ""
    trouble: str = ""
    options: Sequence[Dict[str, Any]] = ()


def class_of(said: str) -> Optional[str]:
    """Класс предмета по слову человека в любом падеже: «дивана», «красный диван». Слой таких не знает — ``None``."""
    for phrase in (said, *waypoint_names.tokens(said)):
        word = waypoint_names.resolve(phrase, _CLASS_BY_WORD).name
        if word is not None:
            return _CLASS_BY_WORD[word]
    return None


def name_of(item: Dict[str, Any]) -> str:
    """Предмет вслух: «диван Барсик», а клички нет — «диван»."""
    return f"{ru_class(item['class_name'])} {_portrait(item).get('nickname', '')}".rstrip()


def described(item: Dict[str, Any]) -> str:
    """Он же с приметами и прежними кличками: «диван Барсик (рыжая обивка, деревянные ножки; раньше — Рыжик)»."""
    about = _about(item)
    return f"{name_of(item)} ({about})" if about else name_of(item)


def on_the_road(item: Dict[str, Any]) -> Goal:
    """Предмет в словах о поездке к нему."""
    if item["class_name"] == map_signs.SIGN:
        text = _portrait(item)["nickname"]
        return Goal(name_of(item), f"надписи {text}", f"надписи {text}", "неё")
    name = name_of(item)
    return Goal(name, f"предмету «{name}»", f"предмета «{name}»", "него")


def sentence(told: str) -> str:
    """Фраза тула целиком — поле ``summary`` его данных: ядро диалога говорит её вслух как есть."""
    return told if told.endswith((".", "!", "?")) else f"{told}."


def called(said: str, items: Iterable[Dict[str, Any]]) -> str:
    """Предмет для фразы: «к Барсику» — «диван Барсик», «к дивану» — «диван», не узнали — как сказал человек."""
    named = _by_nickname(said, items)
    if named:
        return name_of(named[0])
    class_name = class_of(said)
    return ru_class(class_name) if class_name else said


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
    """Что стоит на карте: всё, только предмет ``target``, только рядом с ``near`` — точкой, предметом или стеной.

    Возвращает фразу и данные тула.
    """
    question = _question(layer, place, target, near, now, map_signs.as_items(layer))
    if question.refusal:
        return _sentences(question.refusal, place.trouble), {"map_name": place.name, "total": 0, "items": []}
    pose = pose_source()
    spots = _spots(question, pose, bool(near))
    lost = "" if pose.ok else f"Где я сам, не знаю: {pose.reason}"
    told = _sentences(f"{place.where}: {_listing(spots, now, question)}", lost, place.trouble)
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
    signs: Sequence[Dict[str, Any]] = (),
) -> Choice:
    """Один предмет: ``target`` рядом с ``near``. Подошли несколько — ``nearest`` к роботу, а без него их список.

    ``signs`` — надписи карты записями предметов, если годятся и они.
    """
    question = _question(layer, place, target, near, now, signs)
    if question.refusal:
        return Choice(trouble=question.refusal)
    spots = _spots(question, pose, bool(near))
    if not spots:
        return Choice(trouble=f"{place.where}: {_listing(spots, now, question)}")
    if nearest:
        spots = [min(spots, key=lambda spot: spot.robot_m)]
    if len(spots) > 1:
        options = [_facts(spot, now) for spot in spots[:MAX_SHOWN]]
        listing = _listing(spots, now, question._replace(asked=""))
        return Choice(trouble=f"{place.where} несколько: {listing}", options=options)
    return Choice(spots[0].item, _facts(spots[0], now))


def pointed(
    layer: Dict[str, Any],
    place: Place,
    pose_source: Callable[[], MapPose],
    now: float,
    target: str,
    near: str = "",
) -> Pointed:
    """Какому предмету дают кличку.

    «Этот диван» и просто «это» — тому, что перед роботом: какой он, решит камера. Ей же — «диван», которого на карте
    пока нет: робот мог увидеть его только что.
    """
    words = waypoint_names.tokens(target)
    named = " ".join(word for word in words if word not in _THIS)
    if not named:
        return Pointed()
    class_name = class_of(named)
    if class_name and not _by_nickname(named, layer["items"]):
        shown = len(named.split()) < len(words)
        on_map = any(item["class_name"] == class_name for item in _standing(layer["items"]))
        if shown or not (on_map or near):
            return Pointed(class_name=class_name)
    choice = choose(layer, place, pose_source(), now, target, near)
    if choice.item is None:
        return Pointed(trouble=choice.trouble, options=choice.options)
    return Pointed(item_id=choice.item["item_id"])


def _question(
    layer: Dict[str, Any], place: Place, target: str, near: str, now: float, signs: Sequence[Dict[str, Any]] = ()
) -> _Question:
    """Слова человека — предметами карты и ориентирами к ним. ``signs`` — надписи, если годятся и они."""
    on_map, walls = _standing(layer["items"]), layer.get("walls", ())
    if map_signs.named(target):  # «табличка на холодильнике» — о табличке
        items = map_signs.meant(target, signs)
    else:
        # Кличку ищем и среди пропавших: спросили про пропавшего Барсика — другой диван вместо него не подходит.
        known = _standing(_meant(target, layer["items"]))
        items = known or map_signs.meant(target, signs) if target else [*known, *signs]
    by_wall = _is_wall(near) and not _marks(near, place.points, on_map)
    marks = _marks("" if by_wall else near, place.points, on_map)
    refusal = ""
    if not items:
        refusal = _missing(layer, place, on_map, target, now, signs)
    elif by_wall and not walls:
        refusal = f"{place.where} стен пока не нашёл"
    elif near and not marks and not by_wall:
        refusal = f"Места «{near}» не знаю: на карте нет ни такой точки, ни такого предмета"
    return _Question(items, marks, walls, by_wall, called(target, on_map), refusal)


def _standing(items: Iterable[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """Кроме тех, что с карты пропали."""
    return [item for item in items if item["state"] != map_layer_status.GONE]


def _meant(said: str, items: Sequence[Dict[str, Any]]) -> Sequence[Dict[str, Any]]:
    """Предметы, которые назвал человек: с этой кличкой, а нет её ни у кого — все этого класса. Не назвал — все."""
    if not said:
        return items
    class_name = class_of(said)
    return _by_nickname(said, items) or [item for item in items if item["class_name"] == class_name]


def _by_nickname(said: str, items: Iterable[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """Предметы, чья кличка прозвучала целиком, в любом падеже: «к Барсику», «диван Барсик».

    Прежние клички — если так теперь никого не зовут: переименовали вчера, а говорят ещё по-старому.
    """
    items = list(items)
    heard = waypoint_names.tokens(said)

    def sounded(nickname: str) -> bool:
        words = waypoint_names.tokens(nickname)
        return bool(words) and all(any(waypoint_names.same_word(word, other) for other in heard) for word in words)

    named_so = [item for item in items if sounded(_portrait(item).get("nickname", ""))]
    return named_so or [item for item in items if any(map(sounded, _portrait(item).get("former", ())))]


def _portrait(item: Dict[str, Any]) -> Dict[str, Any]:
    """Приметы и кличка предмета. Слой, писавший тему до кличек, их не слал."""
    return item.get("portrait") or {}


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
    return [
        {"name": f"предмета «{name_of(item)}»", "x": item["x"], "y": item["y"], "item_id": item["item_id"]}
        for item in _meant(near, items)
    ]


def _is_wall(said: str) -> bool:
    """«У стены», «к стенке»: названа стена."""
    return any(waypoint_names.same_word(word, wall) for word in waypoint_names.tokens(said) for wall in _WALL_WORDS)


def _missing(
    layer: Dict[str, Any],
    place: Place,
    on_map: Sequence[Dict[str, Any]],
    target: str,
    now: float,
    signs: Sequence[Dict[str, Any]],
) -> str:
    """Почему ``target`` на карте нет: пропал, такого слой не отмечает или пока не отметил."""
    read = f"Прочитал: {_names(signs)}" if signs else ""
    if map_signs.named(target):
        return _sentences(f"{place.where} такой надписи нет", read or "Ни одной ещё не прочитал")
    lost = _by_nickname(target, (item for item in layer["items"] if item["state"] == map_layer_status.GONE))
    if lost:
        seen = when_words(lost[0]["last_seen"], now)
        return f"{place.where} больше нет: {name_of(lost[0])}. Видел {seen}, потом на месте не нашёл"
    class_name = class_of(target)
    if target and class_name is None:
        nicknamed = _names(item for item in on_map if _portrait(item).get("nickname"))
        return _sentences(
            f"«{target}» на карте не отмечаю",
            f"Отмечаю: {', '.join(ru_class(name) for name in STATIC_INANIMATE_CLASSES)}",
            f"По кличкам знаю: {nicknamed}" if nicknamed else "",
            read,
        )
    missing = f"{place.where} пока ничего не отмечено"
    if on_map:
        missing = f"{place.where} не отмечено: {ru_class(class_name)}. Есть: {_names(on_map)}"
    return missing if layer["collecting"] else f"{missing}. Сейчас ничего не отмечаю: {layer['why']}"


def _spots(question: _Question, pose: MapPose, near: bool) -> List[_Spot]:
    """Предметы вопроса, ближние первыми. ``near`` — только те, что рядом с ориентиром или у стены."""
    spots = [_spot(item, question, pose) for item in question.items]
    if question.by_wall:
        spots = [spot for spot in spots if spot.by_wall]
    elif near:
        # Все, кто ближе трёх метров, - за стеной: лучше назвать их, чем никого. Стеной на карте бывает и шкаф.
        if not any(spot.mark for spot in spots):
            spots = [_spot(item, question, pose, through_walls=True) for item in question.items]
        return sorted((spot for spot in spots if spot.mark), key=lambda spot: spot.mark_m)
    if pose.ok:
        spots.sort(key=lambda spot: spot.robot_m)
    return spots


def _spot(item: Dict[str, Any], question: _Question, pose: MapPose, through_walls: bool = False) -> _Spot:
    others = [mark for mark in question.marks if mark.get("item_id") != item["item_id"]]
    beside = [mark for mark in others if _beside(item, mark, () if through_walls else question.walls)]
    mark, mark_m = nearest_waypoint((item["x"], item["y"]), beside)
    by_wall = any(_off_wall(item, wall) <= BY_WALL_M for wall in question.walls)
    if not pose.ok:
        return _Spot(item, by_wall, mark, mark_m, None, "")
    dx, dy = item["x"] - pose.x, item["y"] - pose.y
    return _Spot(item, by_wall, mark, mark_m, math.hypot(dx, dy), side_word(math.atan2(dy, dx) - pose.theta))


def side_word(turn: float) -> str:
    """Сторона робота словом: 0 - впереди, плюс - влево, рад."""
    return SIDES[round(turn / (math.pi / 4.0)) % len(SIDES)]


def _beside(item: Dict[str, Any], mark: Dict[str, Any], walls: Iterable[Dict[str, float]]) -> bool:
    """Рядом ли предмет с ориентиром: не дальше :data:`NEAR_WAYPOINT_M` и не за стеной - та уже в другой комнате."""
    return math.dist((item["x"], item["y"]), (mark["x"], mark["y"])) <= NEAR_WAYPOINT_M and not behind_wall(item, mark, walls)


def behind_wall(item: Dict[str, Any], mark: Dict[str, Any], walls: Iterable[Dict[str, float]]) -> bool:
    """Закрывает ли предмет от ориентира стена; у самих предмета и ориентира её не ищем: край шкафа на карте - тоже стена."""
    distance = math.dist((item["x"], item["y"]), (mark["x"], mark["y"]))
    return distance > 2.0 * OWN_FACE_M and any(_cuts(wall, item, mark, OWN_FACE_M / distance) for wall in walls)


def _cuts(wall: Dict[str, float], item: Dict[str, Any], mark: Dict[str, Any], margin: float) -> bool:
    """Проходит ли стена между предметом и ориентиром; ``margin`` - доля прямой у каждого из них, где её не ищем."""
    dx, dy = mark["x"] - item["x"], mark["y"] - item["y"]
    along_x, along_y = wall["x2"] - wall["x1"], wall["y2"] - wall["y1"]
    turn = dx * along_y - dy * along_x
    if turn == 0.0:  # стена идёт вдоль прямой
        return False
    to_x, to_y = wall["x1"] - item["x"], wall["y1"] - item["y"]
    on_line, on_wall = (to_x * along_y - to_y * along_x) / turn, (to_x * dy - to_y * dx) / turn
    return margin <= on_line <= 1.0 - margin and 0.0 <= on_wall <= 1.0


def _off_wall(item: Dict[str, Any], wall: Dict[str, float]) -> float:
    """Как далеко предмет от стены, м."""
    dx, dy = wall["x2"] - wall["x1"], wall["y2"] - wall["y1"]
    x, y = item["x"] - wall["x1"], item["y"] - wall["y1"]
    along = min(max((x * dx + y * dy) / (dx * dx + dy * dy), 0.0), 1.0)
    return math.hypot(x - along * dx, y - along * dy)


def _listing(spots: Sequence[_Spot], now: float, question: _Question) -> str:
    """Предметы через точку с запятой. Рядом с ориентиром пусто — так и сказать, назвав его."""
    if not spots:
        what = f"не отмечено: {question.asked}" if question.asked else "ничего не отмечено"
        if question.by_wall:
            return f"у стены {what}"
        named = " или ".join(dict.fromkeys(mark["name"] for mark in question.marks))
        return f"ближе {NEAR_WAYPOINT_M:.0f} м от {named} {what}"
    listed = "; ".join(_words(spot, now, bool(question.asked)) for spot in spots[:MAX_SHOWN])
    rest = len(spots) - MAX_SHOWN
    return f"{listed}; ещё {rest}" if rest > 0 else listed


def _words(spot: _Spot, now: float, in_full: bool) -> str:
    """«диван Барсик (рыжая обивка) — у стены, 1.2 м от точки «кухня», от меня 3.0 м слева, видел сегодня в 19:32».

    Приметы, прежние клички и время — ``in_full``: спросили про этот предмет, а не про всё, что стоит.
    """
    item = spot.item
    stale = item["state"] == map_layer_status.STALE
    name = described(item) if in_full else name_of(item)
    words = []
    if spot.by_wall:
        words.append("у стены")
    if spot.mark:
        words.append(f"{spot.mark_m:.1f} м от {spot.mark}")
    if spot.robot_m is not None:
        words.append(f"от меня {spot.robot_m:.1f} м {spot.side}")
    if not words:
        words.append(f"место на карте ({item['x']:.1f}, {item['y']:.1f})")
    if in_full or stale:
        seen = "читал" if item["class_name"] == map_signs.SIGN else "видел"
        words.append(f"{seen} {when_words(item['last_seen'], now)}")
    if stale:
        words.append("потом на месте не нашёл")
    return f"{name} — {', '.join(words)}"


def _about(item: Dict[str, Any]) -> str:
    """«рыжая обивка, деревянные ножки; раньше — Рыжик»."""
    portrait = _portrait(item)
    features, former = ", ".join(portrait.get("features", ())), ", ".join(portrait.get("former", ()))
    return "; ".join(part for part in (features, former and f"раньше — {former}") if part)


def _facts(spot: _Spot, now: float) -> Dict[str, Any]:
    """Предмет в данных тула. Клички, примет или стены рядом нет — нет и поля. У надписи — её текст и на чём она."""
    item = spot.item
    portrait = _portrait(item)
    if item["class_name"] == map_signs.SIGN:
        about = {"text": item["text"], "on": ", ".join(portrait["features"])}
    else:
        about = {field: portrait[field] for field in ("nickname", "features", "former") if portrait.get(field)}
    facts = {
        "name": ru_class(item["class_name"]),
        **about,
        "x": round(item["x"], 2),
        "y": round(item["y"], 2),
        "on_place": item["state"] == map_layer_status.CONFIRMED,
        "last_seen": when_words(item["last_seen"], now),
    }
    if spot.by_wall:
        facts["by_wall"] = True
    if spot.robot_m is not None:
        facts["distance_m"] = round(spot.robot_m, 1)
    return facts


def _names(items: Iterable[Dict[str, Any]]) -> str:
    """Предметы через запятую, без повторов: «диван Барсик, стул»."""
    names = list(dict.fromkeys(name_of(item) for item in items))
    rest = len(names) - MAX_SHOWN
    return ", ".join(names[:MAX_SHOWN]) + (f" и ещё {rest}" if rest > 0 else "")


def _sentences(*parts: str) -> str:
    return ". ".join(part for part in parts if part)
