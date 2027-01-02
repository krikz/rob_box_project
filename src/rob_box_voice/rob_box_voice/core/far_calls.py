"""Роботу ли сказано то, чего не заметила плата (#7419).

Фразы приносит ухо (:data:`far_speech.TOPIC`): обычный голос в двух-трёх шагах. Рядом говорят и не с роботом, поэтому облаку их не отдаём
и в журнал не пишем. Слова разбирает своё распознавание на этой же плате (``core/own_stt.py``), и если в них зовут робота или разговор с
ним уже идёт, речь с этого куска становится обычной: уходит в ``/audio/speech_audio`` с метками (``core/speech_split.py``). Дальше всё как
всегда: голос узнают, облако спросят, просьбу отдадут диалогу, как только она сказана целиком (``core/speech_chunks.py``).

Что сказано до имени, роботу не отдаём: «а мы вчера… робот, который час» - не просьба про вчера.
"""

from __future__ import annotations

import array
from concurrent.futures import Future
from typing import Any, Callable, NamedTuple, Tuple

from rob_box_voice.core import far_speech
from rob_box_voice.core.phrase_end import is_called
from rob_box_voice.core.speech_split import CHUNK_MARK_TOPIC, mark_payload
from rob_box_voice.core.utterance_id import compute_utterance_id
from rob_box_voice.core.yandex_phases import TALK_S

SPEECH_TOPIC = "/audio/speech_audio"


class Piece(NamedTuple):
    """Кусок речи: звук и когда пришёлся его первый отсчёт."""

    pcm: bytes
    first: float


class FarCalls:
    """Ворота: пропускают речь, в которой зовут робота. Решает нить своего распознавания, по одному куску и по порядку."""

    def __init__(
        self,
        own: Any,
        called: Callable[[str], bool],
        talking: Callable[[], bool],
        send: Callable[[Piece, str], None],
        log: Callable[[str], None],
    ) -> None:
        self._own = own
        self._called = called
        self._talking = talking
        #: Отдать кусок с его меткой; пустой звук - одну метку конца.
        self._send = send
        self._log = log
        #: Речь, которую пропустили: её id и номер следующего куска. Пусто - робота ещё не звали.
        self._speech, self._index = "", 0

    def on_speech(self, pcm: bytes, first: float) -> None:
        """Кусок речи от уха; пустой звук - речь кончилась."""
        if not pcm:
            self._own.after(self._over)
            return
        words = self._own.hear(pcm, patient=False)
        if words is not None:  # очередь длинная - рядом говорят без умолку, и не с роботом
            words.add_done_callback(lambda done: self._judge(Piece(pcm, first), done))

    def _judge(self, piece: Piece, words: Future) -> None:
        text = "" if words.cancelled() or words.exception() is not None else words.result()[0]
        if not text or not (self._speech or self._called(text) or self._talking()):
            return
        piece_id = compute_utterance_id(piece.pcm)
        if not self._speech:
            self._speech = piece_id
            self._log("👂 [far] плата не заметила, а ухо слышит: говорят с роботом")
        self._send(piece, mark_payload(piece_id, self._speech, self._index, False, pause=True))
        self._index += 1

    def _over(self) -> None:
        if self._speech:
            self._send(Piece(b"", 0.0), mark_payload("", self._speech, self._index, True))
        self._speech, self._index = "", 0


def watch(node: Any, audio_type: Any, string_type: Any, qos: Any) -> None:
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
        node._echo.on_far(*_sounded(piece))
        speech.publish(audio_type(data=array.array("B", piece.pcm)))

    def talking() -> bool:
        return node._echo.reply_open() or node._echo.quiet_s() <= TALK_S

    calls = FarCalls(own, lambda text: is_called(text, node.wake_words), talking, send, node.get_logger().info)
    node.create_subscription(
        AudioDataStamped,
        far_speech.TOPIC,
        lambda message: calls.on_speech(
            bytes(message.audio.data), message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        ),
        10,
    )


def _sounded(piece: Piece) -> Tuple[float, float]:
    """Когда звучал кусок, часы платы."""
    return piece.first, piece.first + len(piece.pcm) / 2 / far_speech.RATE


__all__ = ["FarCalls", "Piece", "watch"]
