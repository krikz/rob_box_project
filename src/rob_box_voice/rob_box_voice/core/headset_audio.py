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
