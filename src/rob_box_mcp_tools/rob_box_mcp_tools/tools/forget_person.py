"""«Забудь меня»: человек уходит из памяти у всех владельцев сразу (ADR-0123 §11, #7152).

Что робот помнит о человеке, лежит у четырёх хозяев: голос, имя и счёт разговоров - ``speaker_id_node`` (профиль
голоса), лицо со снимками, кличкой и делами - ``FaceStore`` на Vision Pi, встречи - журнал ``sightings_store``, записи -
память тулов (``VoiceMemory``). Каждый стирает своё сам; здесь - порядок и честный итог: что стёрто и что осталось.

Лицо ищем по голосу: запись лица, связанная с этим голосом (``face_voice_binding``). Лицо без связи с голосом стоящему
рядом не приписываем - чужое не стираем.
"""

from __future__ import annotations

import json
import time
from dataclasses import dataclass
from typing import Any, Callable, Dict, List, Optional, Sequence

from rob_box_dialog_host.fact_forget import forget_facts

from .face_notes import face_owner
from .people import OWNER_UNAVAILABLE, ros_people_call

#: Темы профиля голоса (``rob_box_voice.core.forget_voice``): просьба и ответ, JSON с ``request_id`` и ``speaker_id``.
VOICE_FORGET_TOPIC = "/voice/speaker/forget"
VOICE_FORGOTTEN_TOPIC = "/voice/speaker/forgotten"
#: Сколько ждём ответа биометрии, с: стирание строки базы - миллисекунды.
VOICE_WAIT_S = 3.0
#: Операция владельца лиц (``People.srv`` ``OP_FORGET``) и чьё лицо: ``voice:<speaker_id>`` в поле ``person_id``.
OP_FORGET = 7
VOICE_PREFIX = "voice:"
#: Клиент сервиса лиц заводится при первом вызове и находит владельца не сразу: пауза между попытками и сколько на них
#: времени, с.
FACE_PAUSE_S, FACE_WAIT_S = 0.5, 2.0


@dataclass(frozen=True)
class Owners:
    """Хозяева памяти о человеке, кроме записей. ``None`` в ответе - хозяин не отозвался."""

    #: Стереть профиль голоса: был ли он.
    voice: Callable[[str], Optional[bool]]
    #: Стереть лица, связанные с этим голосом: их полные id.
    faces: Callable[[str], Optional[List[str]]]
    #: Стереть встречи этих лиц: сколько их было.
    meetings: Callable[[Sequence[str]], int]


@dataclass(frozen=True)
class Forgotten:
    """Итог: что стёрто и что осталось, словами для фразы, и сколько записей ушло."""

    erased: List[str]
    left: List[str]
    records: int

    def data(self) -> Dict[str, Any]:
        """Данные исхода для диалога (``knowledge.FORGET_DONE``): фразу строит код по ним."""
        found: Dict[str, Any] = {"event": "forgot", "forgot": self.erased, "me": True, "erased": listed(self.erased),
                                 "count": self.records}
        if self.left:
            found.update(partly=True, left=listed(self.left))
        return found


def listed(words: Sequence[str]) -> str:
    """«имя, голос, лицо и записи»."""
    return " и ".join(part for part in (", ".join(words[:-1]), words[-1]) if part) if words else ""


def forget_person(memory: Any, speaker_id: str, owners: Owners) -> Forgotten:
    """Стереть человека у всех хозяев. Голос - последним и только когда владелец лиц ответил: по голосу находится лицо,
    и недоделанное можно повторить той же просьбой. Стёрли бы голос при молчащей камере - лицо с именем осталось бы
    навсегда: искать его уже не по чему."""
    faces = owners.faces(speaker_id)
    records = len(forget_facts(memory, speaker_id))
    for face_id in faces or ():  # записи о человеке, которого робот видел (``memory_save about=``)
        records += len(forget_facts(memory, face_owner(face_id[:8])))
    owners.meetings(faces or ())
    voice = None if faces is None else owners.voice(speaker_id)
    erased = [*(("имя", "голос") if voice else ()), *(("лицо",) if faces else ()), *(("записи",) if records else ())]
    left = [*(("имя", "голос") if voice is None else ()), *(("лицо",) if faces is None else ())]
    return Forgotten(erased, left, records)


def _key(message: Any) -> str:
    try:
        return str(json.loads(message.data).get("request_id") or "")
    except (ValueError, AttributeError):
        return ""


def ros_voice(node: Any) -> Callable[[str], Optional[bool]]:
    """Профиль голоса у ``speaker_id_node``: просьба темой, ответ - ``ok`` из :data:`VOICE_FORGOTTEN_TOPIC`."""
    from std_msgs.msg import String

    from ..owner_event import OwnerEvents, owner_events  # на роботе; у сухого стенда свой хозяин голоса

    publisher = node.create_publisher(String, VOICE_FORGET_TOPIC, 10)
    events = owner_events(node, "forget_voice", lambda: OwnerEvents(node, String, VOICE_FORGOTTEN_TOPIC, _key))

    def forget(speaker_id: str) -> Optional[bool]:
        def publish(request_id: str) -> None:
            message = String()
            message.data = json.dumps({"request_id": request_id, "speaker_id": speaker_id})
            publisher.publish(message)

        _, answer = events.ask(publish, VOICE_WAIT_S)
        return None if answer is None else bool(json.loads(answer.data).get("ok"))

    return forget


def faces_by(call: Callable[..., Any], clock: Callable[[], float] = time.monotonic,
             sleep: Callable[[float], None] = time.sleep) -> Callable[[str], Optional[List[str]]]:
    """Лица у ``FaceStore`` на Vision Pi; ``call`` - сервис пульта ``/perception/people`` (``people.ros_people_call``)."""

    def forget(speaker_id: str) -> Optional[List[str]]:
        until = clock() + FACE_WAIT_S
        while True:
            ok, reason, data = call(OP_FORGET, "", f"{VOICE_PREFIX}{speaker_id}", "")
            if ok:
                return [str(face_id) for face_id in data.get("ids") or ()]
            if reason != OWNER_UNAVAILABLE or clock() >= until:
                return None
            sleep(FACE_PAUSE_S)

    return forget


def stored_meetings(face_ids: Sequence[str]) -> int:
    """Встречи этих лиц в журнале (база реестра карт и точек)."""
    if not face_ids:
        return 0
    from ..sightings_store import SightingsStore

    return SightingsStore().forget(face_ids)


def ros_owners(node: Any) -> Owners:
    """Хозяева на роботе."""
    return Owners(voice=ros_voice(node), faces=faces_by(ros_people_call(node)), meetings=stored_meetings)


__all__ = ["Forgotten", "OP_FORGET", "Owners", "VOICE_FORGET_TOPIC", "VOICE_FORGOTTEN_TOPIC", "faces_by",
           "forget_person", "listed", "ros_owners"]
