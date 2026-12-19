"""face_notes - память о человеке в кадре по id его лица (канал «дела -> лицо»).

Слово владельца 18.12.2026 13:38Z: «а робот понимает, что аркадный герой курит? модели эта инфа уходит в
размышления?». Стенд №72 (11:53Z): ``observe`` -> «курит», модель сама записала в книжку маршрута «застал курящего
человека с лицом из базы без имени, id 8de909a7» - id только в тексте, у лица своей памяти нет. Встретив его снова
не на остановке, модель этого не видит; кличка лица о делах не знает (материал клички - снимок и число встреч).

Канал: ``memory_save(about=<id лица>)`` кладёт факт ещё и под владельцем :func:`face_owner` и шлёт его владельцу лиц
темой :data:`DEED_TOPIC` (на Vision Pi - материал клички, ``persona_deeds``, у ``vector``); ``get_perception_context``
отдаёт последние факты лица в кадре полем ``notes`` (:func:`with_face_notes`). Это данные и инструкция в описании
поля, а не правило кода: что записать о человеке, решает модель.
"""

from __future__ import annotations

import json
import re
import time
from typing import Any, Callable, Dict, List, Optional

#: Тема дел человека: ``std_msgs/String`` с JSON ``{"person_id": <id лица>, "text": <факт>, "ts": <unix>}``,
#: надёжная доставка, глубина 10, не защёлкнута. Читатель - владелец лиц (``vision_face``, Vision Pi).
DEED_TOPIC = "/perception/face/deed"
#: id лица - 8 знаков 0-9a-f, как в ``faces`` контекста восприятия и в ``people_list``.
FACE_ID_RE = re.compile(r"^[0-9a-f]{8}$")
#: Владелец памяти о лице: под ним лежат факты ``about``, их читает ``get_perception_context``.
FACE_OWNER_PREFIX = "face:"
#: Сколько последних фактов лица идёт в ``notes`` и сколько знаков в каждом (``persona.ITEM_MAX_LEN``).
FACE_NOTES_MAX = 3
NOTE_MAX_LEN = 200
#: Сколько строк памяти читается на лицо: ``get_facts`` с владельцем отдаёт ещё и старые общие строки
#: (без владельца) - их отсеиваем, поэтому берём с запасом.
FACTS_READ_LIMIT = 20


def face_ref(value: Any) -> Optional[str]:
    """id лица из поля ``about``: 8 знаков 0-9a-f (регистр и пробелы по краям прощаются); иначе ``None``."""
    text = str(value or "").strip().lower()
    return text if FACE_ID_RE.match(text) else None


def face_owner(face_id: str) -> str:
    """Владелец памяти о лице ``face_id``."""
    return f"{FACE_OWNER_PREFIX}{face_id}"


def deed_message(face_id: str, text: str, ts: float) -> str:
    """Тело сообщения темы :data:`DEED_TOPIC`."""
    return json.dumps({"person_id": face_id, "text": text, "ts": round(float(ts), 3)}, ensure_ascii=False)


def _note(fact: Any) -> str:
    return " ".join(str(fact or "").split())[:NOTE_MAX_LEN]


def face_notes(memory: Any, face_id: str, limit: int = FACE_NOTES_MAX) -> List[str]:
    """Последние факты о лице (свежие первыми), только его владельца. Память молчит или падает - ``[]``."""
    owner = face_owner(face_id)
    try:
        facts = memory.get_facts(limit=FACTS_READ_LIMIT, speaker_id=owner)
    except Exception:  # noqa: BLE001 - память вторична: без неё контекст восприятия тот же
        return []
    notes = [_note(f.get("fact")) for f in facts or [] if isinstance(f, dict) and f.get("speaker_id") == owner]
    return [note for note in notes if note][:limit]


def _with_notes(face: Any, memory: Any) -> Any:
    face_id = face_ref(face.get("id")) if isinstance(face, dict) else None
    notes = face_notes(memory, face_id) if face_id else []
    return dict(face, notes=notes) if notes else face


def with_face_notes(context: Dict[str, Any], memory: Any) -> Dict[str, Any]:
    """Контекст восприятия, где у лиц в кадре с записанными фактами есть ``notes``. Нет памяти или лиц - как был."""
    faces = context.get("faces")
    if memory is None or not isinstance(faces, list) or not faces:
        return context
    return dict(context, faces=[_with_notes(face, memory) for face in faces])


class DeedChannel:
    """Издатель темы дел. Открывается при первом деле (тема редкая); без ROS (тесты, CI) дела не уходят."""

    def __init__(self, node: Any, publish: Optional[Callable[[str], None]] = None,
                 clock: Callable[[], float] = time.time) -> None:
        self._node = node
        self._publish = publish
        self._clock = clock

    def send(self, face_id: str, text: str) -> bool:
        """Отправить дело владельцу лиц; ``False`` - канала нет или публикация упала (факт в памяти уже лежит)."""
        publish = self._publish or self._open()
        if publish is None:
            return False
        try:
            publish(deed_message(face_id, text, self._clock()))
        except Exception:  # noqa: BLE001 - тема вторична: память уже записана
            return False
        return True

    def _open(self) -> Optional[Callable[[str], None]]:
        try:
            from std_msgs.msg import String  # noqa: PLC0415 - ROS-типы только в рантайме ноды

            publisher = self._node.create_publisher(String, DEED_TOPIC, 10)
        except Exception:  # noqa: BLE001 - нет ROS (тесты, CI) или у ноды нет издателей
            return None

        def publish(data: str) -> None:
            message = String()
            message.data = data
            publisher.publish(message)

        self._publish = publish
        return publish


__all__ = [
    "DEED_TOPIC",
    "DeedChannel",
    "FACE_ID_RE",
    "FACE_NOTES_MAX",
    "FACE_OWNER_PREFIX",
    "FACTS_READ_LIMIT",
    "NOTE_MAX_LEN",
    "deed_message",
    "face_notes",
    "face_owner",
    "face_ref",
    "with_face_notes",
]
