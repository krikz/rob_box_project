"""tts_pieces - реплика кусками: звук идёт в динамик, пока движок или сервис готовят остальное (#5492, #5749).

Химера отдаёт звук по мере счёта (``ChimeraTTSProvider.pieces``), Yandex - по предложениям. Куски кладутся в тот же
буфер и играются тем же плеером, что поток MiniMax (:mod:`.tts_stream`: :class:`PcmStream`, ``play_local``).

Отличие от потока MiniMax - следующий кусок может быть не готов, когда предыдущий доиграл: сервис читает предложение,
плата занята. Плеер в таком случае играет тишину сам, но мимо буфера: огибающая рта и длительность реплики считаются
по буферу и уехали бы вперёд звука на длину каждой такой паузы. Поэтому тишину кладёт продюсер (:func:`_await_piece`):
пока кусок не готов, а буфер кончается, в него идут короткие куски тишины, и время буфера остаётся временем динамика.

Отказ движка ДО первого звука - исключение из :func:`open_for_playback` (то самое, что бросил движок: по его
``reason`` нода решает, помечать ли провайдера мёртвым), цепочка провайдеров идёт дальше. Отказ ПОСЛЕ - обрыв
реплики (``tts_stream.BROKEN``), как у потока MiniMax: хвост не прозвучал, и об этом говорит код (``tts_cut``).
"""

from __future__ import annotations

import threading
from concurrent.futures import Future, ThreadPoolExecutor, wait
from typing import Any, Iterator, List, Optional

import numpy as np

from .tts_stream import PcmStream

#: Звук идёт в динамик, когда его набралось столько (с): меньше предбуфера MiniMax (0,5 с) - источник рядом или уже
#: отдал предложение целиком, - и вдвое больше порога тишины ``FILL_BELOW_S``: он не сработает, пока идёт второй кусок.
START_AFTER_S = 0.25
#: В буфере осталось меньше этого (с), а следующий кусок не готов - подкладываем тишину шагами ``FILL_STEP_S``.
FILL_BELOW_S = 0.12
FILL_STEP_S = 0.06
#: Как часто продюсер смотрит на буфер, пока ждёт кусок (с).
POLL_S = 0.02


def open_for_playback(node: Any, pieces: Iterator[np.ndarray], sample_rate: int, *, timeout_s: float) -> dict:
    """Запустить синтез кусками и дождаться первого звука.

    ``pieces`` - куски mono float32 в ``sample_rate`` по порядку (генератор адаптера). Возвращает результат синтеза для
    ``ctx`` (``audio_np`` - :class:`PcmStream`). Движок отказал до первого куска - его исключение; кусков нет вовсе -
    ``RuntimeError``; первый не пришёл за ``timeout_s`` - ``TimeoutError``.
    """
    stream = PcmStream(node.audio_output_sample_rate, prebuffer_s=START_AFTER_S)
    failure: List[BaseException] = []
    threading.Thread(target=_produce, args=(node, pieces, sample_rate, stream, failure),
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


def _produce(node: Any, pieces: Iterator[np.ndarray], sample_rate: int, stream: PcmStream,
             failure: List[BaseException]) -> None:
    """Куски адаптера -> топик речи и буфер реплики."""
    pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="tts-piece")
    source = iter(pieces)
    count = 0
    late: List[float] = []
    try:
        while True:
            piece, silent_s = _await_piece(pool.submit(next, source, None), stream)
            if piece is None:
                break
            audio = node._prepare_audio_for_topic(piece, sample_rate)
            node._publish_audio(audio)
            if not stream.put(audio):
                break
            count += 1
            late += [silent_s] if silent_s else []
        if not stream.cancelled:
            stream.finish()
    except Exception as exc:  # noqa: BLE001 - до первого куска это отказ движка, после - обрыв реплики
        failure.append(exc)
        stream.finish(f"{type(exc).__name__}: {exc}")
    finally:
        close = getattr(source, "close", None)
        if close is not None:  # реплику перебили: движок останавливается, как только отдаст начатый кусок
            pool.submit(close)
        pool.shutdown(wait=False)
    _log_pieces(node, count, stream.duration_s, late)


def _await_piece(pending: "Future[Optional[np.ndarray]]", stream: PcmStream) -> tuple:
    """Дождаться куска; пока он не готов, а буфер звучащей реплики кончается, класть в него тишину.

    Возвращает (кусок или ``None``, сколько тишины положено, с). ``None`` - куски кончились или реплику отменили.
    Ошибка движка летит наружу. До старта динамика (:data:`START_AFTER_S`) тишине взяться не за чем: звук ещё копится.
    """
    silent_s = 0.0
    sounded = len(stream) >= int(START_AFTER_S * stream.sample_rate)
    while not pending.done():
        if stream.cancelled:
            return None, silent_s
        if sounded and stream.pending_s < FILL_BELOW_S:
            stream.put(np.zeros(int(round(FILL_STEP_S * stream.sample_rate)), dtype=np.float32))
            silent_s += FILL_STEP_S
        wait([pending], timeout=POLL_S)
    return pending.result(), silent_s


def _log_pieces(node: Any, count: int, audio_s: float, late: List[float]) -> None:
    """Одна строка лога на реплику: сколько кусков и звука. Если синтез отставал от динамика, это видно по строке, а не
    только на слух: сколько раз и сколько тишины подложено."""
    logger = getattr(node, "get_logger", None)
    if logger is None or not count:
        return
    behind = f"; синтез отставал от динамика: {len(late)} раз, тишины {sum(late):.2f} с" if late else ""
    logger().info(f"🧩 [tts_pieces] кусков {count}, {audio_s:.2f} с звука{behind}")
