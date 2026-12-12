"""tts_pieces - реплика кусками от движка на роботе: первый кусок звучит, пока готовятся следующие (#5492).

Химера синтезирует 0,6-0,75 от длительности звука и раньше отдавала реплику целиком: первый звук шёл через 2-8 с
(замер 12.12.2026). Теперь адаптер отдаёт предложения по одному (``ChimeraTTSProvider.pieces``), а здесь они кладутся
в тот же буфер и играются тем же плеером, что поток MiniMax (:mod:`.tts_stream`: :class:`PcmStream`, ``play_local``).

Отличие от потока MiniMax - куски приходят реже, чем звучат: следующее предложение может быть не готово, когда
предыдущее доиграло. Плеер в таком случае играет тишину сам, но мимо буфера: огибающая рта и длительность реплики
считаются по буферу и уехали бы вперёд звука на длину каждой такой паузы. Поэтому тишину кладёт продюсер
(:func:`_await_piece`): пока кусок не готов, а буфер кончается, в него идут короткие куски тишины. Время буфера
остаётся временем динамика, пауза между предложениями - не короче ``pause_s`` и не длиннее, чем синтез отстал.

Отказ движка ДО первого звука - исключение из :func:`open_for_playback` (то самое, что бросил движок: по его
``reason`` нода решает, помечать ли провайдера мёртвым), цепочка провайдеров идёт дальше. Отказ ПОСЛЕ - обрыв
реплики (``tts_stream.BROKEN``), как у потока MiniMax: хвост не прозвучал, и об этом говорит код (``tts_cut``).
"""

from __future__ import annotations

import threading
import time
from concurrent.futures import Future, ThreadPoolExecutor
from typing import Any, Iterator, List, Optional

import numpy as np

from .tts_stream import PcmStream

#: Звук идёт в динамик, как только готов первый кусок: предбуфер потока MiniMax (0,5 с) тут ждать нечего.
START_AFTER_S = 0.05
#: В буфере осталось меньше этого (с), а следующий кусок не готов - подкладываем тишину шагами ``FILL_STEP_S``.
FILL_BELOW_S = 0.12
FILL_STEP_S = 0.06
#: Как часто продюсер смотрит на буфер и на готовность куска (с).
POLL_S = 0.02


def open_for_playback(node: Any, pieces: Iterator[np.ndarray], sample_rate: int, *, pause_s: float,
                      timeout_s: float) -> dict:
    """Запустить синтез кусками и дождаться первого звука.

    ``pieces`` - куски mono float32 в ``sample_rate`` по порядку (генератор адаптера); ``pause_s`` - пауза между
    ними. Возвращает результат синтеза для ``ctx`` (``audio_np`` - :class:`PcmStream`). Движок отказал до первого
    куска - его исключение; кусков нет вовсе - ``RuntimeError``; первый не пришёл за ``timeout_s`` - ``TimeoutError``.
    """
    stream = PcmStream(node.audio_output_sample_rate, prebuffer_s=START_AFTER_S)
    failure: List[BaseException] = []
    threading.Thread(target=_produce, args=(node, pieces, sample_rate, stream, pause_s, failure),
                     name="tts-pieces", daemon=True).start()
    stream.wait_ready(timeout_s)
    if len(stream):
        return {"audio_np": stream, "sample_rate": stream.sample_rate, "already_published": True, "stream": stream}
    ended = stream.done
    stream.cancel()
    if failure:
        raise failure[0]
    if ended:
        raise RuntimeError("движок не отдал ни одного куска реплики")
    raise TimeoutError(f"первый кусок реплики не готов за {timeout_s:.1f} с")


def _produce(node: Any, pieces: Iterator[np.ndarray], sample_rate: int, stream: PcmStream, pause_s: float,
             failure: List[BaseException]) -> None:
    """Куски адаптера -> топик речи и буфер реплики; между кусками - пауза (:func:`_await_piece`)."""
    pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="tts-piece")
    source = iter(pieces)
    count = 0
    try:
        while True:
            piece, silent_s = _await_piece(pool.submit(next, source, None), stream, sounded=count > 0)
            if piece is None:
                break
            if count and silent_s < pause_s:
                stream.put(_silence(stream, pause_s - silent_s))
            audio = node._prepare_audio_for_topic(piece, sample_rate)
            node._publish_audio(audio)
            if not stream.put(audio):
                return
            count += 1
            _log_piece(node, count, len(audio) / stream.sample_rate, max(silent_s, pause_s) if count > 1 else 0.0,
                       late=silent_s > pause_s)
        if not stream.cancelled:
            stream.finish()
    except Exception as exc:  # noqa: BLE001 - до первого куска это отказ движка, после - обрыв реплики
        failure.append(exc)
        stream.finish(f"{type(exc).__name__}: {exc}")
    finally:
        pool.shutdown(wait=False)


def _await_piece(pending: "Future[Optional[np.ndarray]]", stream: PcmStream, sounded: bool) -> tuple:
    """Дождаться куска; пока он не готов, а буфер звучащей реплики кончается, класть в него тишину.

    Возвращает (кусок или ``None``, сколько тишины положено, с). ``None`` - куски кончились или реплику отменили
    (движок дочитывает начатое предложение сам, следующих у него не просят). Ошибка движка летит наружу.
    """
    silent_s = 0.0
    while not pending.done():
        if stream.cancelled:
            return None, silent_s
        if sounded and stream.pending_s < FILL_BELOW_S:
            stream.put(_silence(stream, FILL_STEP_S))
            silent_s += FILL_STEP_S
        time.sleep(POLL_S)
    return pending.result(), silent_s


def _silence(stream: PcmStream, seconds: float) -> np.ndarray:
    return np.zeros(int(round(seconds * stream.sample_rate)), dtype=np.float32)


def _log_piece(node: Any, number: int, audio_s: float, pause_s: float, *, late: bool) -> None:
    """Строка лога на кусок: сколько в нём звука и какая пауза была перед ним. Пауза длиннее заданной значит, что
    синтез отстал от динамика, - это видно по строке, а не только на слух."""
    logger = getattr(node, "get_logger", None)
    if logger is None:
        return
    before = f", пауза перед ним {pause_s:.2f} с" + (" - синтез отстал от динамика" if late else "") if number > 1 else ""
    logger().info(f"🧩 [tts_pieces] кусок {number}: {audio_s:.2f} с звука{before}")
