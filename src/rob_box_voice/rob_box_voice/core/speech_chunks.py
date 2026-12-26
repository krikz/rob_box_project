"""Одна речь — один ход (#6125, шаг 1): куски длинной речи уходят в диалог одной репликой.

Живой робот 17.12 12:41–12:46Z: рядом играла аудио-история про робота, ~2,5 минуты без паузы. ``audio_node`` резал её
на куски по ~15 с, ``stt_node`` распознавал каждый и отдавал диалогу отдельной репликой; в каждом куске было «робот» —
8 ходов за 40 с, каждый про свой кусок, и минута речи в очереди. Шифу: «если речь не прекращалась, надо кидать в
следующий ход всё, что он слышал до того, чтоб он потом не наговаривал чанками».

Теперь ``audio_node`` метит куски одной речи (``speech_split.CHUNK_MARK_TOPIC``: id куска, id речи, номер, последний
ли) и шлёт их по ходу речи. Здесь — чистое правило ``stt_node``: кусок, за которым речь продолжается, распознаётся
сразу, но в диалог не идёт — его текст ждёт (:class:`SpeechChunks`); последний кусок отдаёт всю речь одной репликой.
Кусок без метки (обычная фраза, старый ``audio_node``, метка опоздала) — как раньше, сам по себе. Кусок без текста не
рвёт речь. Метка конца без звука (хвост короче порога длины) или срок :data:`PENDING_TIMEOUT_S` отдают то, что
накопилось: речь не теряется, если последний кусок не придёт.

Каждый кусок проходит те же ворота, что любая фраза (эхо-окно, срез слов робота перед вейком #5522): копится текст,
который ушёл бы в диалог.

Пока речь идёт, после каждого её куска с текстом в :data:`PARTIAL_TOPIC` уходит всё распознанное с её начала (шаг 5):
по нему ``dialog_node`` показывает лицо «слушаю», если рассказ — роботу (``core.long_speech_face``).

Ранний ответ (шаг 4). Кусок с меткой ``pause`` пришёл посреди паузы: речь, может быть, уже закончена. Просьба к роботу
сказана целиком (:func:`rob_box_voice.core.phrase_end.is_finished`) — реплика уходит сразу, не дожидаясь 3 с тишины;
нет — ждём, как раньше. Человек всё-таки продолжил — в конце речи уходит вся она с начала, и диалог отвечает на неё
вместо начатого (``core/early_answer.py``); промолчал — второй раз не уходит ничего.
"""

from __future__ import annotations

import json
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, Tuple

from rob_box_voice.core.phrase_end import is_finished
from rob_box_voice.core.speech_split import CHUNK_MARK_TOPIC

#: Последний кусок речи не пришёл за столько секунд после прошлого куска — отдать накопленное. Кусок идущей речи
#: уходит раз в ``speech_max_duration`` (15 с), распознаётся за ~2–5 с; запас — на паузу ``speech_continuation`` (3 с)
#: и медленное распознавание с запасным провайдером.
PENDING_TIMEOUT_S = 45.0
#: Сколько меток кусков помнит узел (старейшие забываются).
MARKS_KEPT = 128
#: Как часто узел проверяет просроченные речи.
TICK_S = 1.0
#: Текст идущей длинной речи с её начала (``std_msgs/String``, JSON :func:`partial_payload`): после каждого куска,
#: за которым речь продолжается. Читает ``dialog_node`` (``core.long_speech_face``, #6125 шаг 5).
PARTIAL_TOPIC = "/voice/stt/partial"


@dataclass(frozen=True)
class ChunkMark:
    """Метка куска: ``chunk_id`` — id PCM куска (пусто — конец речи без звука), ``phrase`` — id речи (её первого
    куска), ``index`` — номер куска, ``final`` — последний, ``pause`` — ушёл на паузе (речь, может быть, кончилась)."""

    chunk_id: str
    phrase: str
    index: int
    final: bool
    pause: bool = False


def partial_payload(mark: ChunkMark, text: str) -> str:
    """JSON темы :data:`PARTIAL_TOPIC`: id речи, номер куска, текст речи с её начала."""
    return json.dumps({"phrase": mark.phrase, "index": mark.index, "text": text}, ensure_ascii=False)


def parse_mark(data: str) -> Optional[ChunkMark]:
    """Метка из JSON темы меток; битая — ``None`` (кусок пойдёт как обычная фраза)."""
    try:
        payload = json.loads(data or "")
        return ChunkMark(str(payload.get("id") or ""), str(payload["phrase"]), int(payload.get("index", 0)),
                         bool(payload.get("final", False)), bool(payload.get("pause", False)))
    except (ValueError, TypeError, KeyError, AttributeError):
        return None


@dataclass
class _Phrase:
    """Речь, чьи куски ещё идут: тексты по номерам кусков, когда пришёл последний и что из неё уже ушло в диалог
    (``said``). ``source`` — id и провайдер последнего куска, ушедшего на паузе: конец такой речи приходит без звука,
    а у реплики должен остаться её голос."""

    texts: Dict[int, str] = field(default_factory=dict)
    seconds: float = 0.0
    touched: float = 0.0
    ended: bool = False
    said: str = ""
    source: Optional[Tuple[str, str]] = None


#: Решения :meth:`SpeechChunks.take`.
SOLO, HOLD, PAUSE, WHOLE, SAID = "solo", "hold", "pause", "whole", "said"


@dataclass(frozen=True)
class Ended:
    """Речь, которая кончилась без звука: текст, секунды, id и провайдер куска, ушедшего на паузе (``None`` — такого
    не было), и ушла ли она уже в диалог целиком."""

    text: str = ""
    seconds: float = 0.0
    source: Optional[Tuple[str, str]] = None
    said: bool = False


class SpeechChunks:
    """Тексты кусков речи до её конца. Метки приходят из ROS-колбэка, решения — из распознавания: под замком."""

    def __init__(self, clock: Callable[[], float] = time.monotonic, timeout_s: float = PENDING_TIMEOUT_S) -> None:
        self._clock, self.timeout_s = clock, float(timeout_s)
        self._lock = threading.Lock()
        self._marks: Dict[str, ChunkMark] = {}
        self._phrases: Dict[str, _Phrase] = {}

    def on_mark(self, data: str) -> Optional[str]:
        """Метка куска. Конец речи без звука — вернуть id речи: её пора отдать (:meth:`flush`)."""
        mark = parse_mark(data)
        if mark is None:
            return None
        with self._lock:
            phrase = self._phrases.setdefault(mark.phrase, _Phrase(touched=self._clock()))
            if not mark.chunk_id:
                phrase.ended = True
                return mark.phrase
            self._marks[mark.chunk_id] = mark
            while len(self._marks) > MARKS_KEPT:
                self._marks.pop(next(iter(self._marks)))
        return None

    def take(self, chunk_id: str, text: str, seconds: float, provider: str = "") -> Tuple[str, str]:
        """Распознанный кусок ``chunk_id`` с текстом ``text`` (пусто — кусок без слов): (решение, текст реплики).

        * :data:`SOLO` — кусок не из длинной речи: реплика — сам текст, как раньше;
        * :data:`HOLD` — за куском речь продолжается: текст ждёт, в диалог ничего;
        * :data:`PAUSE` — кусок ушёл на паузе: текст — вся речь до неё, отдавать ли сейчас, решает :func:`publish`;
        * :data:`WHOLE` — последний кусок: реплика — вся речь по порядку кусков (пусто — слов не было);
        * :data:`SAID` — последний кусок ничего не добавил к тому, что уже ушло на паузе: молчать.
        """
        with self._lock:
            mark = self._marks.pop(chunk_id, None)
            if mark is None:
                return SOLO, text
            phrase = self._phrases.setdefault(mark.phrase, _Phrase())
            if text:
                phrase.texts[mark.index] = text
            phrase.seconds += float(seconds)
            phrase.touched = self._clock()
            if mark.pause:
                phrase.source = (chunk_id, provider)
                return PAUSE, _joined(phrase)
            if not mark.final:
                return HOLD, ""
            del self._phrases[mark.phrase]
        whole = _joined(phrase)
        return (SAID, "") if phrase.said and phrase.said == whole else (WHOLE, whole)

    def give(self, phrase_id: str, text: str) -> None:
        """Запомнить, что речь ``phrase_id`` с этим текстом уже ушла в диалог (ранний ответ)."""
        with self._lock:
            if phrase_id in self._phrases:
                self._phrases[phrase_id].said = text

    def mark_of(self, chunk_id: str) -> Optional[ChunkMark]:
        """Метка куска ``chunk_id``, не снимая её (снимает :meth:`take`); метки нет — ``None``."""
        with self._lock:
            return self._marks.get(chunk_id)

    def so_far(self, phrase_id: str) -> str:
        """Текст идущей речи ``phrase_id`` с её начала; речи нет или слов ещё не было — пусто."""
        with self._lock:
            phrase = self._phrases.get(phrase_id)
            return _joined(phrase) if phrase is not None else ""

    def flush(self, phrase_id: str) -> Ended:
        """Отдать накопленное речи ``phrase_id`` (конец без звука); речи нет — пустой :class:`Ended`."""
        with self._lock:
            phrase = self._phrases.pop(phrase_id, None)
        if phrase is None:
            return Ended()
        whole = _joined(phrase)
        return Ended(whole, phrase.seconds, phrase.source, said=bool(phrase.said) and phrase.said == whole)

    def expired(self) -> List[Tuple[str, str, float]]:
        """Речи без последнего куска дольше срока: (id, текст, секунды) — их отдают, не дожидаясь. Уже отданная на паузе
        целиком второй раз не уходит."""
        now = self._clock()
        with self._lock:
            due = [pid for pid, p in self._phrases.items() if now - p.touched >= self.timeout_s]
            gone = [(pid, self._phrases.pop(pid)) for pid in due]
        return [(pid, _joined(phrase), phrase.seconds) for pid, phrase in gone if phrase.said != _joined(phrase)]

    def pending(self) -> int:
        """Сколько речей ждут своего конца."""
        with self._lock:
            return len(self._phrases)


def _joined(phrase: _Phrase) -> str:
    return " ".join(phrase.texts[index] for index in sorted(phrase.texts)).strip()


# --- stt_node: исполнение (вынесено из класса ради бюджета, ADR-0145) ----------------------------------------------


def watch(node: Any, string_type: Any) -> SpeechChunks:
    """Подписать ``stt_node`` на метки кусков (``std_msgs/String``) и таймер просроченных речей."""
    chunks = SpeechChunks()
    node._speech_chunks = chunks
    partial_pub = node.create_publisher(string_type, PARTIAL_TOPIC, 10)
    node._speech_partial = lambda data: partial_pub.publish(string_type(data=data))
    node.create_subscription(string_type, CHUNK_MARK_TOPIC, lambda msg: _on_mark(node, msg.data), 50)
    node.create_timer(TICK_S, lambda: _flush_expired(node))
    return chunks


def _chunks_of(node: Any) -> Optional[SpeechChunks]:
    """Склейка кусков узла; у узла из тестов (``__new__``) её нет — каждый кусок сам по себе, как раньше."""
    return getattr(node, "_speech_chunks", None)


def publish(node: Any, text: str, utterance_id: str, duration_s: float, provider: str) -> None:
    """Реплика ReSpeaker в диалог: кусок длинной речи ждёт её конца, последний отдаёт всю речь (#6125)."""
    chunks = _chunks_of(node)
    mark = None if chunks is None else chunks.mark_of(utterance_id)
    verdict, whole = (SOLO, text) if chunks is None else chunks.take(utterance_id, text, duration_s, provider)
    if verdict == SAID or (verdict == PAUSE and not _answer_now(node, mark, whole, chunks)):
        return
    if verdict == HOLD:
        node.get_logger().info(f"🧵 [#6125] кусок речи принят, речь продолжается — жду конец ({len(text)} знаков)")
        _send_partial(node, mark, chunks)
        return
    if verdict == WHOLE:
        node.get_logger().info(f"🧵 [#6125] речь из нескольких кусков — одной репликой ({len(whole)} знаков)")
    node.publish_result(whole, utterance_id=utterance_id, duration_s=duration_s, provider=provider)


def _answer_now(node: Any, mark: ChunkMark, so_far: str, chunks: SpeechChunks) -> bool:
    """Пауза посреди речи: просьба уже сказана целиком — отдать её сейчас; нет — ждать конца."""
    if not is_finished(so_far, node.wake_words):
        node.get_logger().info(f"⏸️ [#6125] пауза, просьбы пока нет — жду конец речи ({len(so_far)} знаков)")
        return False
    chunks.give(mark.phrase, so_far)
    node.get_logger().info(f"⏩ [#6125] просьба сказана целиком — отвечаю на паузе ({len(so_far)} знаков)")
    return True


def _send_partial(node: Any, mark: Optional[ChunkMark], chunks: SpeechChunks) -> None:
    """Текст идущей речи с её начала — в :data:`PARTIAL_TOPIC`; у узла из тестов темы нет — молчим."""
    send = getattr(node, "_speech_partial", None)
    if send is not None and mark is not None:
        send(partial_payload(mark, chunks.so_far(mark.phrase)))


def rejected(node: Any, text: str, source: str, duration: float, admission: Any) -> None:
    """Кусок без текста (пусто, коротко): кусок идущей речи молчит и ждёт её конца; последний кусок отдаёт
    накопленное; фраза не из длинной речи — как раньше (``STTNode._handle_rejected_text``)."""
    chunks = _chunks_of(node)
    uid = getattr(node, "_active_utterance_id", "") or ""
    verdict, whole = (SOLO, "") if chunks is None or source != "respeaker" else chunks.take(uid, "", duration)
    if verdict == SOLO or (verdict == WHOLE and not whole):
        node._handle_rejected_text(text, source, duration, admission)
        return
    if verdict in (PAUSE, SAID):  # пустой кусок на паузе: итог — в конце речи (:func:`_on_mark`)
        return
    if verdict == WHOLE:
        node.get_logger().info(f"🧵 [#6125] последний кусок без слов — отдаю речь ({len(whole)} знаков)")
        node.publish_result(whole, utterance_id=uid, duration_s=duration, provider="")
        return
    node.get_logger().info("🧵 [#6125] кусок речи без слов — речь продолжается, молчу")


def _on_mark(node: Any, data: str) -> None:
    """Метка из ROS: конец речи без звука — отдать накопленное сейчас."""
    phrase_id = node._speech_chunks.on_mark(data)
    ended = node._speech_chunks.flush(phrase_id) if phrase_id else Ended(said=True)
    if ended.said:
        return
    if ended.source is None:
        _release(node, ended.text, ended.seconds, why="конец речи без последнего куска")
    elif ended.text:  # всё сказанное распознано ещё на паузе: реплика — с голосом и провайдером того куска
        uid, provider = ended.source
        node.publish_result(ended.text, utterance_id=uid, duration_s=ended.seconds, provider=provider)
    else:
        node._handle_rejected_text("", "respeaker", ended.seconds, node._admission)


def _flush_expired(node: Any) -> None:
    for _phrase_id, whole, seconds in node._speech_chunks.expired():
        _release(node, whole, seconds, why=f"последнего куска нет {PENDING_TIMEOUT_S:.0f} с")


def _release(node: Any, whole: str, seconds: float, *, why: str) -> None:
    if not whole:
        return
    node.get_logger().info(f"🧵 [#6125] {why} — отдаю речь одной репликой ({len(whole)} знаков)")
    node.publish_result(whole, utterance_id="", duration_s=seconds, provider="")
