"""Обмен кличками с голосом: у лица и связанного с ним голоса кличка одна (#3781, ADR-0164 §4.1, этап 9).

Хозяин клички пары - запись лица. Связь появилась, сменилась или голос удалён - кличка рождается заново, по снимку и по
речи голоса, не дожидаясь новой Встречи (:class:`PairEpithets`); профиль голоса её повторяет
(``rob_box_voice.core.epithet_exchange``). Здесь - сторона лица.

Контракт: две темы ``std_msgs/String`` (JSON), RELIABLE + TRANSIENT_LOCAL, depth 1, при изменении и не реже раза в
:data:`PUBLISH_EVERY_S`::

    /perception/people/epithets  {"version": 1, "stamp": <unix, с>,
                                  "people": [{"epithet": "Певец", "speaker_id": "..." | null}]}
    /voice/speaker/epithets      {"version": 1, "stamp": <unix, с>,
                                  "speakers": [{"speaker_id": "...", "epithet": "Певец" | null, "speech": "..."}]}

Лицо шлёт записи с кличкой, старые первыми; имён в сообщении нет. Голос шлёт все профили, и без клички: так видно, что
голоса больше нет. ``speech`` (что человек говорит - из описания профиля) есть только у голосов, связанных с лицом.
"""

from __future__ import annotations

import functools
import json
import time
from typing import Any, Callable, Dict, Iterable, List, NamedTuple, Optional, Tuple

from rob_box_perception.face_store import EpithetRow, epithet_rows

FACES_TOPIC = "/perception/people/epithets"
VOICES_TOPIC = "/voice/speaker/epithets"
VERSION = 1
#: Не реже этого сообщение повторяется без изменений, с.
PUBLISH_EVERY_S = 60.0
#: Как часто сверяются клички и связи записей, с.
CHECK_EVERY_S = 5.0
#: Кличка пары не родилась (облако молчит, кличка отклонена, снимка нет) - столько ждём до новой попытки, с, и столько
#: раз пробуем; дальше её даст следующая Встреча.
PAIR_RETRY_S = 600.0
PAIR_MAX_TRIES = 2


class _Voice(NamedTuple):
    epithet: str
    speech: str


class VoiceRoster:
    """Голоса из последнего сообщения темы. Список меняется целиком, одной ссылкой: его читает и поток модели."""

    def __init__(self) -> None:
        self._voices: Optional[Dict[str, _Voice]] = None  # None - сообщений ещё не было

    def feed(self, payload: Any) -> str:
        """Принять сообщение темы. Возвращает причину отказа, пусто - принято; при отказе остаётся прежний список."""
        try:
            data = json.loads(payload)
            if data["version"] != VERSION:
                return f"версия {data['version']!r}, понимаю {VERSION}"
            self._voices = {
                str(row["speaker_id"]): _Voice(str(row.get("epithet") or ""), str(row.get("speech") or ""))
                for row in data["speakers"]
            }
        except (AttributeError, KeyError, TypeError, ValueError) as exc:
            return f"{type(exc).__name__}: {exc}"
        return ""

    def taken(self, own: Optional[str]) -> List[str]:
        """Клички голосов, кроме ``own`` - связанного с записью: с ним кличка одна."""
        voices = self._voices or {}
        return [voice.epithet for speaker_id, voice in voices.items() if voice.epithet and speaker_id != own]

    def speech(self, speaker_id: Optional[str]) -> str:
        """Что говорит человек с этим голосом; пусто - голос ещё не описан."""
        voice = (self._voices or {}).get(speaker_id or "")
        return voice.speech if voice else ""

    def gone(self, speaker_id: str) -> bool:
        """Голоса больше нет: список пришёл, а его там нет. До первого сообщения о голосах ничего не известно."""
        return self._voices is not None and speaker_id not in self._voices

    def pair(self, row: EpithetRow) -> Optional[str]:
        """Голос, с которым кличка записи должна быть общей; ``None`` - связи нет или голос удалён.

        Голос ещё не описан - остаётся прежний ответ: рождать кличку пары, не зная речи, не из чего."""
        if not row.speaker_id or self.gone(row.speaker_id):
            return None
        return row.speaker_id if self.speech(row.speaker_id) else row.paired_with


class FaceEpithetsTopic:
    """Издатель кличек лиц: при изменении и раз в :data:`PUBLISH_EVERY_S`."""

    def __init__(self, publish: Callable[[str], None], rows: Callable[[], Iterable[EpithetRow]], *,
                 clock: Callable[[], float] = time.time, log: Callable[[str], None] = lambda line: None) -> None:
        self._publish = publish
        self._rows = rows
        self._clock = clock
        self._log = log
        self._last: Optional[List[Dict[str, Optional[str]]]] = None
        self._sent_at = 0.0

    def tick(self) -> bool:
        """Сверить клички и связи; сообщение ушло - ``True``."""
        now = self._clock()
        people = [{"epithet": row.epithet, "speaker_id": row.speaker_id} for row in self._rows() if row.epithet]
        if people == self._last and now - self._sent_at < PUBLISH_EVERY_S:
            return False
        if people != self._last:
            linked = sum(1 for row in people if row["speaker_id"])
            self._log(f"[лицо] {FACES_TOPIC}: кличек {len(people)}, связано с голосом {linked}")
        self._publish(json.dumps({"version": VERSION, "stamp": round(now, 3), "people": people}, ensure_ascii=False))
        self._last, self._sent_at = people, now
        return True


class PairEpithets:
    """Кому пора дать кличку пары: запись связали с голосом, голос сменился или его не стало.

    Снимок - последней Встречи (``namer.describe_kept``): ждать новую незачем, человек только что говорил в кадре."""

    def __init__(self, rows: Callable[[], Iterable[EpithetRow]], namer: Any, *,
                 clock: Callable[[], float] = time.time, log: Callable[[str], None] = lambda line: None) -> None:
        self._rows = rows
        self._namer = namer
        self._clock = clock
        self._log = log
        #: Попытки: ``(person_id, голос) -> (сколько было, когда последняя)``.
        self._tries: Dict[Tuple[str, Optional[str]], Tuple[int, float]] = {}

    def tick(self) -> bool:
        """Попросить кличку одной записи; вызов модели запрошен - ``True``."""
        if not self._namer.can_describe():
            return False
        now = self._clock()
        for row in self._rows():
            pair = self._namer.voices.pair(row)
            if pair != row.paired_with and self._due((row.person_id, pair), now):
                return self._ask(row)
        return False

    def _due(self, key: Tuple[str, Optional[str]], now: float) -> bool:
        """Пора ли; попытка засчитана сразу, чем бы она ни кончилась."""
        tries, tried_at = self._tries.get(key, (0, 0.0))
        if tries >= PAIR_MAX_TRIES or (tries and now - tried_at < PAIR_RETRY_S):
            return False
        self._tries[key] = (tries + 1, now)
        return True

    def _ask(self, row: EpithetRow) -> bool:
        try:
            return self._namer.describe_kept(row)
        except Exception as exc:  # noqa: BLE001 - как у Встречи: сбой клички не роняет узел
            self._log(f"[лицо] кличка {row.person_id[:8]}: {exc!r}")
            return False


def attach(node: Any, store: Any, namer: Any) -> FaceEpithetsTopic:
    """Обмен на узле-владельце галереи: издатель кличек, подписка на голоса и таймер. Первое сообщение - сразу."""
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy  # noqa: PLC0415
    from std_msgs.msg import String  # noqa: PLC0415

    logger = node.get_logger()
    qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST, depth=1)
    publisher = node.create_publisher(String, FACES_TOPIC, qos)

    def publish(text: str) -> None:
        message = String()
        message.data = text
        publisher.publish(message)

    def hear(message: Any) -> None:
        refusal = namer.voices.feed(message.data)
        if refusal:
            logger.warning(f"[лицо] {VOICES_TOPIC}: сообщение не принято ({refusal}), клички голосов прежние")

    rows = functools.partial(epithet_rows, store)
    topic = FaceEpithetsTopic(publish, rows, log=logger.info)
    pairs = PairEpithets(rows, namer, log=logger.error)

    def check() -> None:
        topic.tick()
        pairs.tick()

    node.create_subscription(String, VOICES_TOPIC, hear, qos)
    topic.tick()
    node.create_timer(CHECK_EVERY_S, check)
    return topic
