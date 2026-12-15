"""headset_audio - реплика ТАРС в шлем кусками, а не одним сообщением (#5688).

Было: вся реплика одним ``AudioData`` (PCM 16 кГц int16): 5 с речи - 160 кБ, 35 с - 1,1 МБ. Сообщение крупнее одного
пакета zenoh (64 кБ) идёт фрагментами, а класс доставки звука - «при заторе выбросить»: не нашёлся свободный пакет под
очередной фрагмент - сообщение выброшено целиком. В сеансе владельца 13.12.2026 через шлюз площадки до шлема дошёл
один ответ ТАРС из шести (12:36-12:41Z); остальные трекер мостика закрыл по ``synth_timeout`` или вытеснил.

Стало: реплика режется на куски, каждый меньше одного пакета, и куски уходят с темпом, а не залпом.

* Рез - в самом тихом месте окна (:func:`split_at_pauses`). Клиент мостика запускает следующий кусок по концу
  предыдущего (``operator_audio_sink.ts``, ``onended``): стык в несколько миллисекунд на паузе речи не слышен.
* Темп (:data:`PACE`): куски уходят в несколько раз быстрее, чем звучат. Очередь в шлеме не пустеет, а линк не
  получает мегабайт разом.
* Реплики не перемешиваются: вторая ждёт, пока первая отдаст все куски (:data:`_REPLY_LOCK`).
* Отмена (барж-ин, ``SpeechCancel``) обрывает выдачу: оставшиеся куски не уходят.

``SpeechEvent finished`` по-прежнему публикует ``TTSNode._sap_finish_headset`` - теперь после последнего куска.

Поток (#5710). Реплика синтезировалась целиком и только потом резалась: оператор ждал первый звук 10-16 с, из них
синтез - 6-12 с (робот, 13.12.2026). MiniMax умеет отдавать звук потоком (``tts_stream``): первый кусок через секунду,
дальше быстрее звучания. :func:`publish_stream` режет и отдаёт куски по мере прихода (:class:`PieceCutter` - те же
места реза, что у целой реплики), с тем же потолком темпа. Поток оборвался после начала звука - в шлем уходит то, что
пришло, в журнале предупреждение: повторный синтез заставил бы оператора слушать начало дважды.
"""

from __future__ import annotations

import threading
import time
from typing import Any, Callable, List, Optional

import numpy as np

#: Байт на отсчёт в ``/avatar/tts/audio`` (int16 моно, ``TTSNode._publish_headset_audio``).
BYTES_PER_SAMPLE = 2
#: Кусок не больше стольких байт PCM: пакет zenoh - 65 535 байт, остаток - заголовки CDR и zenoh.
#: При 16 кГц это 1,75 с речи.
PIECE_MAX_BYTES = 56_000
#: Окно, по которому ищется самое тихое место для реза, с.
PAUSE_WINDOW_S = 0.02
#: Во сколько раз быстрее звучания уходят куски: реплика в 35 с отдаётся за ~8 с, в 5 с - за ~1 с.
PACE = 4.0

#: Столько ждём следующий звук потока; дольше - поток считается оборванным, с.
STALL_S = 10.0

#: Одна реплика за раз: куски двух реплик в топике не чередуются.
_REPLY_LOCK = threading.Lock()


def split_at_pauses(audio: np.ndarray, sample_rate: int, max_bytes: int = PIECE_MAX_BYTES) -> List[np.ndarray]:
    """Разрезать реплику на куски не больше ``max_bytes`` (в int16); рез - в самом тихом месте.

    Кусок не короче половины предела: место реза ищется во второй половине окна. Куски подряд дают исходный звук
    отсчёт в отсчёт. Реплика, которая и так помещается в пакет, остаётся одним куском.
    """
    samples = np.asarray(audio).reshape(-1)
    longest = max(2, int(max_bytes) // BYTES_PER_SAMPLE)
    shortest = longest // 2
    window = max(1, int(PAUSE_WINDOW_S * sample_rate))
    pieces: List[np.ndarray] = []
    start = 0
    while len(samples) - start > longest:
        cut = start + shortest + _quietest(samples[start + shortest:start + longest], window)
        pieces.append(samples[start:cut])
        start = cut
    pieces.append(samples[start:])
    return pieces


def _quietest(span: np.ndarray, window: int) -> int:
    """Середина самого тихого окна ``span``, в отсчётах от его начала (не ноль: кусок обязан двигаться вперёд)."""
    count = len(span) // window
    if count == 0:
        return len(span)
    loudness = np.abs(span[:count * window].astype(np.float32)).reshape(count, window).mean(axis=1)
    return int(np.argmin(loudness)) * window + max(1, window // 2)


def publish_in_pieces(pieces: List[np.ndarray], sample_rate: int, publish: Callable[[np.ndarray], None], *,
                      cancelled: Callable[[], bool], sleep: Callable[[float], None], pace: float = PACE) -> int:
    """Отдать куски по порядку с темпом; сколько ушло.

    Перед каждым куском, кроме первого, - пауза в ``pace`` раз короче предыдущего куска. Отмена проверяется после
    паузы: кусок, который уже никто не услышит, не уходит.
    """
    sent = 0
    for index, piece in enumerate(pieces):
        if index and sample_rate > 0:
            sleep(len(pieces[index - 1]) / float(sample_rate) / pace)
        if cancelled():
            break
        publish(piece)
        sent += 1
    return sent


def publish_reply(node: Any, audio: Any, sample_rate: int, speech_id: Optional[str]) -> int:
    """Реплика ТАРС в шлем: куски в ``/avatar/tts/audio`` через ``node._publish_headset_audio``; сколько ушло.

    ``audio`` - mono float32 в частоте топика (после ``_prepare_audio_for_topic``). Не массив - отдаётся как есть,
    одним сообщением. Ключ реплики в ``audio_meta`` - её ``speech_id``; без него нода берёт последний запрос шлема.
    """
    request_id = speech_id or None
    if not isinstance(audio, np.ndarray):
        node._publish_headset_audio(audio, sample_rate, request_id=request_id)
        return 1
    pieces = split_at_pauses(audio, sample_rate)
    started = time.monotonic()
    with _REPLY_LOCK:
        sent = publish_in_pieces(
            pieces,
            sample_rate,
            lambda piece: node._publish_headset_audio(piece, sample_rate, request_id=request_id),
            cancelled=lambda: _cancelled(node, speech_id),
            sleep=_sleep,
        )
    _log(node, speech_id, len(pieces), sent, len(audio) / float(sample_rate) if sample_rate > 0 else 0.0,
         time.monotonic() - started)
    return sent


class PieceCutter:
    """Рез реплики по мере прихода звука: куски те же, что :func:`split_at_pauses` даёт для целой реплики."""

    def __init__(self, sample_rate: int, max_bytes: int = PIECE_MAX_BYTES) -> None:
        self._longest = max(2, int(max_bytes) // BYTES_PER_SAMPLE)
        self._shortest = self._longest // 2
        self._window = max(1, int(PAUSE_WINDOW_S * sample_rate))
        self._pending = np.zeros(0, dtype=np.float32)

    def feed(self, pcm: np.ndarray) -> List[np.ndarray]:
        """Добавить звук; вернуть куски, которые уже можно отдать."""
        self._pending = np.concatenate([self._pending, np.asarray(pcm, dtype=np.float32).reshape(-1)])
        pieces: List[np.ndarray] = []
        while len(self._pending) > self._longest:
            cut = self._shortest + _quietest(self._pending[self._shortest:self._longest], self._window)
            pieces.append(self._pending[:cut])
            self._pending = self._pending[cut:]
        return pieces

    def flush(self) -> List[np.ndarray]:
        """Звук кончился: остаток - последним куском."""
        rest, self._pending = self._pending, np.zeros(0, dtype=np.float32)
        return [rest] if len(rest) else []


class _Delivery:
    """Выдача одной потоковой реплики: читает поток, режет, отдаёт куски с темпом, считает ушедшее."""

    def __init__(self, node: Any, stream: Any, speech_id: Optional[str], clock: Callable[[], float],
                 sleep: Callable[[float], None]) -> None:
        self._node, self._stream, self._speech_id = node, stream, speech_id
        self._clock, self._sleep = clock, sleep
        self._cutter = PieceCutter(stream.sample_rate)
        self._read = 0  # сколько кусков потока уже прочитано
        self._next_at = clock()  # раньше этого следующий кусок не уходит
        self.heard: List[np.ndarray] = []
        self.sent = 0
        self.first_at: Optional[float] = None

    def _fresh(self) -> List[np.ndarray]:
        """Новый звук потока -> куски, которые уже можно отдать."""
        fresh, self._read = self._stream.pieces_since(self._read)
        ready: List[np.ndarray] = []
        for _offset_s, pcm in fresh:
            self.heard.append(pcm)
            ready += self._cutter.feed(pcm)
        return ready

    def _give(self, pieces: List[np.ndarray]) -> bool:
        """Отдать куски с темпом; ``False`` - реплику отменили, остаток не нужен."""
        for piece in pieces:
            pause = self._next_at - self._clock()
            if pause > 0:
                self._sleep(pause)
            if self._stream.cancelled or _cancelled(self._node, self._speech_id):
                return False
            self._node._publish_headset_audio(piece, self._stream.sample_rate, request_id=self._speech_id or None)
            self.sent += 1
            now = self._clock()
            self.first_at = now if self.first_at is None else self.first_at
            self._next_at = now + len(piece) / float(self._stream.sample_rate) / PACE
        return True

    def run(self, stall_s: float) -> str:
        """Отдавать, пока поток идёт. Исход: ``done``, ``stalled`` (звук перестал приходить), ``cancelled``."""
        while True:
            ended = self._stream.done  # до чтения кусков: конец, замеченный после чтения, потерял бы последний
            if self._stream.cancelled or not self._give(self._fresh()):
                return "cancelled"
            if ended or not self._stream.wait_more(self._read, stall_s):
                outcome = "done" if ended else "stalled"
                return outcome if self._give(self._cutter.flush()) else "cancelled"


def publish_stream(node: Any, stream: Any, speech_id: Optional[str], *, started: Optional[float] = None,
                   stall_s: float = STALL_S, clock: Callable[[], float] = time.monotonic,
                   sleep: Optional[Callable[[float], None]] = None) -> np.ndarray:
    """Реплика ТАРС в шлем по мере синтеза (#5710); возвращает весь пришедший звук одним массивом.

    ``stream`` - ``tts_stream.PcmStream`` с первым звуком внутри. Куски уходят через ``node._publish_headset_audio``,
    как только набрался очередной, но не чаще темпа :data:`PACE`. Конец выдачи: поток кончился (остаток - последним
    куском), реплику отменили (остаток не уходит) или звук не шёл ``stall_s`` (обрыв: остаток уходит, предупреждение).
    ``started`` - когда начат синтез: от него в журнале считается время до первого куска.
    """
    began = clock()
    delivery = _Delivery(node, stream, speech_id, clock, sleep or _sleep)
    with _REPLY_LOCK:
        outcome = delivery.run(stall_s)
    if outcome != "done":
        stream.cancel()
    audio = np.concatenate(delivery.heard) if delivery.heard else np.zeros(0, dtype=np.float32)
    _log_stream(node, speech_id, delivery, outcome, stream, len(audio), began if started is None else started, clock())
    return audio


def _log_stream(node: Any, speech_id: Optional[str], delivery: _Delivery, outcome: str, stream: Any, frames: int,
                started: float, now: float) -> None:
    """Строка реплики, отданной потоком; обрыв потока - предупреждением (оператор услышал не всё)."""
    logger = getattr(node, "get_logger", None)
    if logger is None:
        return
    name = (speech_id or "")[:8] or "-"
    audio_s = frames / float(stream.sample_rate) if stream.sample_rate else 0.0
    first = "-" if delivery.first_at is None else f"{delivery.first_at - started:.1f} с"
    cut = ", отменена" if outcome == "cancelled" else ""
    logger().info(f"🎧 [headset_audio] реплика {name}: {delivery.sent} кусков потоком{cut}, {audio_s:.1f} с звука, "
                  f"первый кусок через {first}, отдана за {now - started:.1f} с")
    broken = stream.error or ("звук перестал приходить" if outcome == "stalled" else "")
    if broken:
        logger().warning(f"⚠️ [headset_audio] поток синтеза оборвался после {audio_s:.1f} с звука "
                         f"(реплика {name}): {broken}. В шлем ушло то, что пришло")


def _sleep(seconds: float) -> None:
    time.sleep(seconds)


def _cancelled(node: Any, speech_id: Optional[str]) -> bool:
    """Реплику отменили (барж-ин оператора, ``SpeechCancel``) - остаток в шлем не нужен."""
    if not speech_id:
        return False
    from .speech_owner import owner_of  # noqa: PLC0415 - владелец речи тянет сообщения диалога

    try:
        return owner_of(node).is_cancelled(speech_id) is True
    except Exception:  # noqa: BLE001 - нет владельца речи (заглушка теста): отменять некому
        return False


def _log(node: Any, speech_id: Optional[str], total: int, sent: int, audio_s: float, took_s: float) -> None:
    """Одна строка на реплику: сколько кусков ушло из скольких и за какое время."""
    logger = getattr(node, "get_logger", None)
    if logger is None:
        return
    cut = "" if sent == total else f", отменена: ушло {sent}"
    logger().info(f"🎧 [headset_audio] реплика {(speech_id or '')[:8] or '-'}: {total} кусков{cut}, "
                  f"{audio_s:.1f} с звука, отдана за {took_s:.1f} с")
