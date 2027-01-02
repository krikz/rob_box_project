"""Роботу ли сказано то, что услышало ухо, и не отдала ли это уже плата (#7419).

Фразы приносит ухо (:data:`far_speech.TOPIC`): и обычный голос в двух-трёх шагах, которого плата не замечает, и громкий. Слова разбирает
своё распознавание на этой же плате (``core/own_stt.py``), и если в них зовут робота или разговор с ним уже идёт, речь с этого куска
становится обычной: уходит в ``/audio/speech_audio`` с метками (``core/speech_split.py``), её голос узнают, просьбу отдадут диалогу, как
только она сказана целиком (``core/speech_chunks.py``). Не зовут - рядом говорят не с роботом: забываем, и в журнале ни слова.

Облаку такую речь не отдаём и тогда, когда она роботу (:func:`settled`): Яндекс разбирает её не лучше, а ждать его - лишняя треть секунды.

Что сказано до имени, роботу не отдаём: «а мы вчера… робот, который час» - не просьба про вчера.

**Одну речь слышат двое.** Громкий голос плата замечает ровно, и фраза её, как всегда. Полугромкий - урывками, по десятой доле секунды, и отдаёт
обрывок: полторы секунды до первого такого мига и три после, без имени в начале или без конца. Ухо слышит его целиком, и такая фраза - уха
(:func:`_steady`). Решаем раз: первым приходит кто угодно, а в диалог речь идёт одна.

**Рядом говорят другие** - телевизор, разговор поодаль (:meth:`FarCalls._others`). Плата режет тогда как попало, вместе с чужими словами, а ухо отличает
голоса по громкости (``core/far_speech.py``): фраза - уха, даже громкая. Громкую отдаём и без имени, как отдала бы плата: робота позовут - и он
помнит, о чём говорили рядом. А договаривает за звавшим только тот, кто говорит не намного тише его.
"""

from __future__ import annotations

import array
import threading
import time
from collections import deque
from concurrent.futures import Future
from typing import Any, Callable, Deque, Dict, List, NamedTuple, Optional, Sequence, Tuple

import numpy as np

from rob_box_voice.core import far_speech, own_stt, sound_clean
from rob_box_voice.core.phrase_end import is_called
from rob_box_voice.core.speech_split import CHUNK_MARK_TOPIC, mark_payload, spoken_loudness
from rob_box_voice.core.utterance_id import compute_utterance_id
from rob_box_voice.core.yandex_phases import TALK_S
from rob_box_voice.stt_fallback import STTAttempt

SPEECH_TOPIC = "/audio/speech_audio"
#: Плата слышит ровно: голос горел у неё хотя бы столько секунд и хотя бы эту долю времени от первого всплеска до последнего.
LIT_S, PART = 0.5, 0.6
#: Рядом говорят другие: за столько секунд до фразы ухо слышало речь хотя бы столько.
OTHERS_S, OTHERS_TALK_S = 12.0, 3.0
#: Одно имя («Робот!», «эй, робот») выкрикивают громче просьбы: договаривать можно ещё на столько дБ тише, чем обычно.
NAME_WORDS, SHOUTED_DB = 2, 6.0
#: О речи уха узнаём раз в полсекунды: столько ждём и до всплеска платы, и после.
NEAR_S = 0.8
#: Ничего не пришло столько секунд - слышать некому, узел упал. Ухо напоминает о себе, пока говорят, плата - нет: её слушаем дольше.
EAR_ALIVE_S, BOARD_ALIVE_S = 2.0, 15.0
#: Сколько последних решений помним.
KEPT = 16

Span = Tuple[float, float]


class Piece(NamedTuple):
    """Кусок речи: звук, когда пришёлся его первый отсчёт и насколько громко говорили, дБ."""

    pcm: bytes
    first: float
    loud: float = 0.0

    @property
    def last(self) -> float:
        """Когда пришёлся последний."""
        return self.first + len(self.pcm) / 2 / far_speech.RATE


class Talk:
    """Когда слышали речь: сообщения «говорят» и «замолчали»; после каждого верим ему не дольше ``alive_s``."""

    def __init__(self, clock: Callable[[], float], alive_s: float) -> None:
        self._clock = clock
        self._alive_s = alive_s
        self._spans: Deque[List[float]] = deque(maxlen=100)

    def on(self, speaking: bool) -> None:
        """Сообщение ``std_msgs/Bool``."""
        now = self._clock()
        if self._spans:
            self._spans[-1][1] = min(self._spans[-1][1], now)
        if speaking:
            self._spans.append([now, now + self._alive_s])

    def within(self, began: float, ended: float) -> List[Span]:
        """Когда говорили от ``began`` до ``ended``."""
        spans = [(max(first, began), min(last, ended)) for first, last in list(self._spans)]
        return [(first, last) for first, last in spans if last > first]


def _long(spans: Sequence[Span]) -> float:
    return sum(last - first for first, last in spans)


def _steady(spans: Sequence[Span]) -> bool:
    """Ровно ли слышит плата: громкий голос - да, полугромкий она замечает урывками."""
    lit = _long(spans)
    return lit >= LIT_S and lit >= PART * (spans[-1][1] - spans[0][0])


def _same(one: Span, other: Span) -> bool:
    """Об одной ли речи: середина одного отрезка - внутри другого."""
    return other[0] <= sum(one) / 2 <= other[1] or one[0] <= sum(other) / 2 <= one[1]


class FarCalls:
    """Ворота: пропускают речь, в которой зовут робота. Решает нить своего распознавания, по одному куску и по порядку."""

    def __init__(
        self,
        own: Any,
        called: Callable[[str], bool],
        talking: Callable[[], bool],
        send: Callable[[Piece, str], None],
        log: Callable[[str], None],
        clock: Callable[[], float] = time.time,
    ) -> None:
        self._own = own
        self._called = called
        self._talking = talking
        #: Отдать кусок с его меткой; пустой звук - одну метку конца.
        self._send = send
        self._log = log
        self._clock = clock
        #: Когда речь слышали ухо (:data:`far_speech.SPEAKING_TOPIC`) и плата (``/audio/vad``).
        self.by_ear, self.by_board = Talk(clock, EAR_ALIVE_S), Talk(clock, BOARD_ALIVE_S)
        #: Речь, которую пропустили: её id, номер следующего куска и когда кончился прошлый. Пусто - робота ещё не звали.
        self._speech, self._index, self._until = "", 0, 0.0
        #: Тише этого, дБ, говорит не тот, кто звал робота в последний раз; и когда это было.
        self._aside, self._called_at = -float("inf"), -float("inf")
        #: Слова пропущенных кусков, пока за ними не пришёл узел.
        self._passed: Dict[str, str] = {}
        #: Чьи фразы уха и чьи куски платы: от какого до какого мига и отдаёт ли их плата.
        self._phrases: Deque[Tuple[Span, bool]] = deque(maxlen=KEPT)
        self._chunks: Deque[Tuple[Span, bool]] = deque(maxlen=KEPT)
        self._lock = threading.Lock()

    def on_speech(self, pcm: bytes, first: float) -> None:
        """Кусок речи от уха; пустой звук - речь кончилась."""
        if not pcm:
            self._own.after(self._over)
            return
        loud = spoken_loudness(pcm, far_speech.RATE)
        piece = Piece(_louder(pcm), first, -float("inf") if loud is None else loud)
        words = self._own.hear(piece.pcm, patient=False)
        if words is not None:  # очередь длинная - рядом говорят без умолку, и не с роботом
            words.add_done_callback(lambda done: self._judge(piece, done))

    def _judge(self, piece: Piece, words: Future) -> None:
        text = "" if words.cancelled() or words.exception() is not None else words.result()[0]
        if self._speech and piece.first - self._until > far_speech.PAUSE_S - sum(far_speech.ROOM_S):
            self._over()  # рядом говорят без пауз, и ухо о конце не сказало
        if not text:
            return
        spans = self.by_board.within(piece.first, piece.last)
        ours, to_robot = self._ours(piece, spans), self._to_robot(piece, text)
        if not ours or not (to_robot or _steady(spans)):
            return
        piece_id = compute_utterance_id(piece.pcm)
        self._passed[piece_id] = text
        if not to_robot:
            self._send(piece, mark_payload(piece_id, piece_id, 0, True))
            return
        if not self._speech:
            self._speech = piece_id
            self._log("👂 [far] говорят с роботом: слушаю ухом")
        self._until = piece.last
        self._send(piece, mark_payload(piece_id, self._speech, self._index, False, pause=True))
        self._index += 1

    def _to_robot(self, piece: Piece, text: str) -> bool:
        """Роботу ли: зовут по имени или договаривает тот, кто звал."""
        if self._called(text):
            quieter = far_speech.ASIDE_DB + (SHOUTED_DB if len(text.split()) <= NAME_WORDS else 0.0)
            self._aside = piece.loud - quieter if self._others(piece.first) else -float("inf")
            self._called_at = piece.first
            return True
        if piece.first < self._called_at:  # сказано до зова, хоть и пришло после
            return False
        aside = piece.loud < self._aside and piece.first - self._called_at < 2 * TALK_S
        return not aside and (bool(self._speech) or self._talking())

    def _others(self, began: float) -> bool:
        """Говорили ли рядом и до фразы, которая началась в ``began``."""
        return _long(self.by_ear.within(began - OTHERS_S, began)) >= OTHERS_TALK_S

    def _ours(self, piece: Piece, spans: Sequence[Span]) -> bool:
        """Наша ли фраза; ``spans`` - когда её слышала плата."""
        span = (piece.first, piece.last)
        with self._lock:
            chunks = [board for other, board in self._chunks if _same(span, other)]
            board = any(chunks) if chunks else not self._speech and self._heard_by_board(spans)
            self._phrases.append((span, board))
        return not board

    def _heard_by_board(self, spans: Sequence[Span]) -> bool:
        """Расслышала ли речь плата: всплески ровные, и рядом больше никто не говорит."""
        return _steady(spans) and not self._others(spans[0][0])

    def ours(self, pcm: bytes) -> bool:
        """Этот кусок пропустили мы, а не плата."""
        return compute_utterance_id(pcm) in self._passed

    def words_of(self, pcm: bytes) -> Optional[str]:
        """Слова нашего куска; куски платы - ``None``."""
        return self._passed.pop(compute_utterance_id(pcm), None)

    def from_board(self, seconds: float) -> bool:
        """Плата отдала кусок речи такой длины, последний его отсчёт - сейчас. Брать ли его."""
        until = self._clock()
        spans = self.by_board.within(until - seconds, until)
        if not spans:  # всплесков не видели: узел только что поднялся
            return True
        span = (spans[0][0], spans[-1][1])
        heard = self.by_ear.within(span[0] - NEAR_S, span[1] + NEAR_S)
        with self._lock:
            decided = [board for other, board in self._phrases if _same(span, other)]
            if not heard or decided:
                board = not heard or decided[-1]
            elif self._speech or self._others(span[0]):
                board = False
            else:  # начало этой речи плата уже отдала - отдаст и конец
                board = _steady(spans) or any(b for other, b in self._chunks if span[0] - other[1] < far_speech.PAUSE_S)
            self._chunks.append((span, board))
        if not board:
            self._log("👂 [far] плата слышит урывками или вперемешку с другими: фразу несёт ухо")
        return board

    def _over(self) -> None:
        if self._speech:
            self._send(Piece(b"", 0.0), mark_payload("", self._speech, self._index, True))
        self._speech, self._index = "", 0


def _louder(pcm: bytes) -> bytes:
    """Звук фразы так громко, как привыкло распознавание: от уха он приходит с той громкостью, с какой сказан."""
    sound = np.frombuffer(pcm, "<i2").astype(np.float32) / 32768.0
    return np.round(sound_clean.louder(sound) * 32767.0).astype("<i2").tobytes()


def watch(node: Any, audio_type: Any, string_type: Any, flag_type: Any, qos: Any) -> None:
    """``stt_node``: слушать ухо, если есть чем разобрать услышанное. ``far_speech: false`` - одна плата, как до #7419."""
    node.declare_parameter("far_speech", False)
    own = node._own_stt
    if own is None or node.get_parameter("far_speech").value is not True:
        return
    from audio_common_msgs.msg import AudioDataStamped  # noqa: PLC0415 - модуль читают и там, где ROS нет

    speech = node.create_publisher(audio_type, SPEECH_TOPIC, qos)
    marks = node.create_publisher(string_type, CHUNK_MARK_TOPIC, 50)

    def send(piece: Piece, mark: str) -> None:
        if not piece.pcm:
            marks.publish(string_type(data=mark))
            return
        node._speech_chunks.on_mark(mark)  # сразу, а не темой: звук обогнал бы метку, и кусок ушёл бы в диалог сам по себе
        node._echo.on_far(piece.first, piece.last)
        speech.publish(audio_type(data=array.array("B", piece.pcm)))

    def talking() -> bool:
        return node._echo.reply_open() or node._echo.quiet_s() <= TALK_S

    calls = node._far_calls = FarCalls(own, lambda text: is_called(text, node.wake_words), talking, send, node.get_logger().info)
    node.create_subscription(
        AudioDataStamped,
        far_speech.TOPIC,
        lambda message: calls.on_speech(
            bytes(message.audio.data), message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        ),
        10,
    )
    node.create_subscription(flag_type, far_speech.SPEAKING_TOPIC, lambda message: calls.by_ear.on(bool(message.data)), 10)
    node.create_subscription(flag_type, "/audio/vad", lambda message: calls.by_board.on(bool(message.data)), 10)


def on_speech_audio(node: Any, message: Any) -> None:
    """Кусок темы :data:`SPEECH_TOPIC` - узлу. От платы - только если ухо не слышит ту же речь лучше."""
    calls = getattr(node, "_far_calls", None)
    pcm = bytes(message.data)
    if calls is None or calls.ours(pcm) or calls.from_board(len(pcm) / 2 / far_speech.RATE):
        node.speech_audio_callback(message)
    else:
        node._echo.heard()  # всплески платы были от этого куска: о следующей фразе они не говорят


def settled(node: Any, pcm: bytes) -> Optional[Tuple[str, List[Any]]]:
    """Ответ распознавания на наш кусок: слова и попытка, как у цепочки провайдеров. Кусок платы - ``None``."""
    calls = getattr(node, "_far_calls", None)
    words = None if calls is None else calls.words_of(pcm)
    return None if words is None else (words, [STTAttempt(provider=own_stt.NAME, reason="ok", latency_ms=0, text=words)])


__all__ = ["FarCalls", "Piece", "Talk", "on_speech_audio", "settled", "watch"]
