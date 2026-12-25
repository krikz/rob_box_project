"""О чём Vision Pi и слой карты договорились про описание Предмета (ADR-0169 §3, #4369).

Vision Pi видит предмет и спрашивает о нём облачную модель (``rob_box_perception.item_portrait``); что из ответа взять,
решает слой на Main (``naming``). Здесь — вопрос, разбор ответа и тема, по которой он едет: ``std_msgs/String`` с JSON
из полей ``Answer`` и номера версии::

    {"v": 1, "item_id": "1a2b3c4d…", "stamp": 1797957123.52, "matches_class": "yes",
     "features": ["рыжая обивка", "клетчатый плед"], "nickname": "Рыжик", "trouble": "", "photo": "/9j/4AAQ…"}

``photo`` — сам снимок, JPEG в base64: слой хранит его, чтобы показать предмет человеку. Едет, только если модель
узнала на нём предмет.
"""

from __future__ import annotations

import base64
import json
from dataclasses import asdict, dataclass
from typing import Any, Dict, Iterable, Optional, Tuple

TOPIC = "/map_layer/portraits"
VERSION = 1

#: Та ли вещь на снимке, что назвал детектор.
YES = "yes"
NO = "no"
UNSURE = "unsure"

SCHEMA: Dict[str, Any] = {
    "type": "object",
    "properties": {
        "matches_class": {"type": "string", "enum": [YES, NO, UNSURE]},
        "features": {"type": "array", "items": {"type": "string"}, "maxItems": 4},
        "nickname": {"type": "string"},
    },
    "required": ["matches_class", "features", "nickname"],
}


@dataclass(frozen=True)
class Answer:
    """Что модель сказала о Предмете. Не ответила — почему, в ``trouble``."""

    item_id: str
    #: Кадр, о котором спросили, секунды часов ROS — с тем же округлением, что в ``camera_frame``.
    stamp: float
    matches_class: str = UNSURE
    features: Tuple[str, ...] = ()
    nickname: str = ""
    trouble: str = ""
    #: Уменьшенный снимок, JPEG. Модель не узнала на нём предмет — пусто.
    photo: bytes = b""


def question(name: str, taken: Iterable[str]) -> str:
    """Вопрос модели о снимке предмета, который детектор назвал ``name``; ``taken`` — занятые клички."""
    text = (
        f"На снимке с камеры домашнего робота — предмет, который детектор назвал «{name}». "
        f"matches_class: yes — это «{name}» или похожий предмет того же назначения; no — явно другая вещь; "
        "unsure — не разглядеть. "
        "features: до четырёх примет по-русски, каждая из одного–трёх слов: цвет, материал, форма, что на нём лежит. "
        "Только то, что видно на снимке: «рыжая обивка», «потёртый кожаный». Ничего не разглядеть — пустой список. "
        "nickname: весёлая добрая кличка этому предмету по его приметам, как у домашнего питомца: одно или два слова "
        "по-русски, от 5 до 20 букв, с большой буквы, например «Рыжик». Не имя человека, не название предмета и не "
        "слово, от него образованное."
    )
    busy = ", ".join(f"«{nickname}»" for nickname in taken)
    ending = " Ответ — только JSON по схеме, без пояснений."
    return f"{text} Эти клички заняты: {busy}.{ending}" if busy else f"{text}{ending}"


def read(raw: str, item_id: str, stamp: float) -> Answer:
    """Ответ модели о Предмете из её текста. Не по схеме — ``ValueError``, чем именно."""
    start, end = raw.find("{"), raw.rfind("}")
    if start < 0 or end < start:
        raise ValueError("в ответе нет JSON")
    body = json.loads(raw[start : end + 1])
    verdict, features, nickname = body.get("matches_class"), body.get("features") or [], body.get("nickname") or ""
    if verdict not in (YES, NO, UNSURE):
        raise ValueError(f"matches_class — {verdict!r}")
    if not isinstance(features, list) or not all(isinstance(one, str) for one in features):
        raise ValueError(f"features — {features!r}")
    if not isinstance(nickname, str):
        raise ValueError(f"nickname — {nickname!r}")
    return Answer(item_id, stamp, verdict, tuple(features), nickname)


def payload(answer: Answer) -> str:
    """Текст сообщения темы."""
    body = {"v": VERSION, **asdict(answer)}
    photo = body.pop("photo")
    if photo:
        body["photo"] = base64.b64encode(photo).decode("ascii")
    return json.dumps(body, ensure_ascii=False)


def parse(text: Any) -> Optional[Answer]:
    """Ответ из сообщения темы. Не JSON, чужая версия или не те поля — ``None``."""
    try:
        body = json.loads(text)
        if body.pop("v") != VERSION:
            return None
        photo = base64.b64decode(body.pop("photo", ""), validate=True)
        return Answer(**{**body, "features": tuple(body["features"]), "photo": photo})
    except (AttributeError, KeyError, TypeError, ValueError):
        return None
