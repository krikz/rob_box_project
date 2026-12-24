"""Обмен кличками с лицом: у голоса и связанного с ним лица кличка одна (#3781, ADR-0164 §4.1, этап 9).

Хозяин клички пары — запись лица: кличка рождается по снимку и по речи голоса, профиль голоса её повторяет. Здесь —
сторона голоса; формат обеих тем описан у лица (``rob_box_perception.epithet_exchange``).

* :data:`FACES_TOPIC` приходит: клички лиц и голоса, с которыми лица связаны. Кличка связанного лица записывается в
  профиль с причиной :data:`REASON` (данную человеком не трогаем), клички остальных лиц заняты (:func:`taken`).
* :data:`VOICES_TOPIC` уходит: все профили, и без клички. Что человек говорит — только у голосов, связанных с лицом, и
  только пока клички пересматриваются по речи (``epithet_review_enabled``): у лица эта строка идёт в облако.

Профили читаются и пишутся на потоке биометрии. Пока активна БД e2e-прогона, обмен стоит: лица у робота одни.
"""

from __future__ import annotations

import functools
import json
import time
from typing import Any, Callable, Dict, List, Mapping, Optional, Tuple

from rob_box_core import epithets, persona
from rob_box_voice.core import registry_feeds
from rob_box_voice.utils import speaker_persona

FACES_TOPIC = "/perception/people/epithets"
VOICES_TOPIC = "/voice/speaker/epithets"
VERSION = 1
#: Не реже этого сообщение повторяется без изменений, с.
PUBLISH_EVERY_S = 60.0
#: Как часто сверяются профили, с.
TICK_S = 15.0
#: Причина смены клички в ``epithet_history``: кличка пары, её даёт лицо.
REASON = "linked_face"


class FaceEpithets:
    """Клички лиц из последнего сообщения темы. Список меняется целиком, одной ссылкой: читает его поток биометрии."""

    def __init__(self) -> None:
        self._people: Tuple[Tuple[str, Optional[str]], ...] = ()

    def feed(self, payload: Any) -> str:
        """Принять сообщение темы. Возвращает причину отказа, пусто — принято; при отказе остаётся прежний список."""
        try:
            data = json.loads(payload)
            if data["version"] != VERSION:
                return f"версия {data['version']!r}, понимаю {VERSION}"
            self._people = tuple((str(row["epithet"]), row.get("speaker_id") or None) for row in data["people"])
        except (AttributeError, KeyError, TypeError, ValueError) as exc:
            return f"{type(exc).__name__}: {exc}"
        return ""

    def taken(self, speaker_id: str) -> List[str]:
        """Клички лиц, не связанных с этим голосом."""
        return [epithet for epithet, linked_to in self._people if linked_to != speaker_id]

    def linked(self) -> Dict[str, str]:
        """Голос → кличка связанного с ним лица; лиц несколько — старшего."""
        links: Dict[str, str] = {}
        for epithet, speaker_id in self._people:
            if speaker_id:
                links.setdefault(speaker_id, epithet)
        return links


def taken(db: Any, faces: Optional[FaceEpithets], speaker_id: str) -> List[str]:
    """Клички, которых этому голосу не дать: других профилей и лиц, с ним не связанных."""
    return [*db.taken_epithets(exclude_speaker_id=speaker_id), *(faces.taken(speaker_id) if faces else ())]


class EpithetExchange:
    """Кличка лица — в профиль связанного голоса, список профилей — лицу."""

    def __init__(
        self,
        db: Callable[[], Optional[Any]],
        faces: FaceEpithets,
        *,
        publish: Callable[[str], None],
        log: Any,
        with_speech: bool,
        clock: Callable[[], float] = time.time,
    ) -> None:
        self._db, self._faces = db, faces
        self._publish, self._log = publish, log
        self._with_speech, self._clock = with_speech, clock
        self._last: Optional[List[Dict[str, Any]]] = None
        self._sent_at = 0.0

    def tick(self) -> None:
        """Сверить профили с лицами и, если что-то изменилось или пора повторить, послать список (поток биометрии)."""
        db = self._db()
        if db is None:
            return
        linked = self._faces.linked()
        for speaker_id, epithet in linked.items():
            self._repeat(db, speaker_id, epithet)
        self._send(db, linked)

    def _repeat(self, db: Any, speaker_id: str, epithet: str) -> None:
        """Кличку лица — в профиль его голоса. Профиля нет или кличку дал человек — ничего."""
        profile = db.get_speaker_profile(speaker_id)
        if profile is None or profile["epithet"] == epithet:
            return
        history = profile["epithet_history"]
        if history and history[-1].get("reason") == epithets.REASON_USER_OVERRIDE:
            return
        db.set_epithet(speaker_id, epithet, REASON)
        decision = persona.EpithetDecision(epithet, REASON, note="общая с лицом", previous=profile["epithet"])
        self._log.info(f"🔤 [голос] {persona.decision_log_line(f'голоса {speaker_id[:8]}', decision)}")

    def _send(self, db: Any, linked: Mapping[str, str]) -> None:
        speakers: List[Dict[str, Any]] = []
        for row in speaker_persona.epithet_rows(db):
            speakers.append({"speaker_id": row.speaker_id, "epithet": row.epithet})
            if self._with_speech and row.speech and row.speaker_id in linked:
                speakers[-1]["speech"] = row.speech
        now = self._clock()
        if speakers == self._last and now - self._sent_at < PUBLISH_EVERY_S:
            return
        if speakers != self._last:
            told = sum("speech" in speaker for speaker in speakers)
            self._log.info(f"🔤 [голос] {VOICES_TOPIC}: профилей {len(speakers)}, лицу рассказано о {told}")
        self._publish(
            json.dumps({"version": VERSION, "stamp": round(now, 3), "speakers": speakers}, ensure_ascii=False)
        )
        self._last, self._sent_at = speakers, now


def _profiles(node: Any) -> Optional[Any]:
    """Боевая БД профилей; ``None`` — активна БД e2e-прогона. Флаг и БД узел меняет вместе, под этим замком."""
    with node._db_lock:
        return None if node._e2e_mode_active else node._db


def install(node: Any, *, submit: Callable[[Callable[[], Any]], Any], with_speech: bool) -> FaceEpithets:
    """Обмен для ``speaker_id_node``: издатель, подписка и таймер; первый список лицу — сразу.

    Возвращает клички лиц: они заняты и для словарной клички новичка, и для пересмотра по речи."""
    from std_msgs.msg import String  # noqa: PLC0415 — модуль без ROS в тестах

    log = node.get_logger()
    qos = registry_feeds.latched_qos()
    publisher = node.create_publisher(String, VOICES_TOPIC, qos)

    def publish(text: str) -> None:
        message = String()
        message.data = text
        publisher.publish(message)

    faces = node._face_epithets = FaceEpithets()
    exchange = EpithetExchange(
        functools.partial(_profiles, node), faces, publish=publish, log=log, with_speech=with_speech
    )

    def hear(message: Any) -> None:
        refusal = faces.feed(message.data)
        if refusal:
            log.warning(f"⚠️ [голос] {FACES_TOPIC}: сообщение не принято ({refusal}), клички лиц прежние")
        submit(exchange.tick)

    node.create_subscription(String, FACES_TOPIC, hear, qos)
    node.create_timer(TICK_S, lambda: submit(exchange.tick))
    submit(exchange.tick)
    return faces
