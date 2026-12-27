"""Звук движка Химеры → звук робота (#5492): частота динамика, ровная громкость, без тишины движка по краям.

Движок отдаёт отсчёты по мере счёта (``render speech -``), и всё здесь работает на куске, помня только стык с прошлым:
реплика, которая уже звучит, пока считается, и та же реплика целиком — один и тот же звук.
"""

from __future__ import annotations

from typing import Iterable, Iterator

import numpy as np

#: Частота рендера движка (``FS`` в его CLI): другой он не отдаёт.
SAMPLE_RATE = 48000
#: Частота, в которой Химера отдаёт речь роботу, — частота динамика (ReSpeaker), дальше её никто не пересчитывает.
SPEECH_RATE = 16000
#: Во сколько раз громче сделать голос движка: он заметно тише облачных, а громкость робота (``volume_db``) одна на все.
#: Подобрано по 162 репликам 24-27.12.2026: средняя громкость та же, что была, когда каждая фраза доводилась до пика
#: 0,9. Тогда один взрывной «п» делал тише всю фразу, и громкость гуляла на 5,7 дБ (5-95 %), теперь - на 2,4.
GAIN = {"male": 2.4, "female": 2.4, "child": 3.7}
#: Отсюда звук плавно упирается в 1,0. Громче этого - взрывы согласных: меньше тысячной доли времени.
SOFT_FROM = 0.8
#: Тишина по краям рендера (:func:`in_pieces`): окно (с) и порог RMS после усиления. Каждый рендер движка начинается с
#: ~0,05 с нулей и кончается ~0,45 с нулей (замер 12.12.2026) - реплика молчала бы ими и держала микрофон закрытым.
EDGE_WINDOW_S = 0.01
EDGE_SILENCE_RMS = 0.002
#: Сколько звука копить в кусок (с): вначале помалу - динамик начинает, как только набралось на старт
#: (``core.tts_pieces.START_AFTER_S``), дальше длиннее - не дробить. Следующий кусок готов раньше, чем доиграл прошлый,
#: даже если плата занята и движок считает всего вдвое быстрее, чем звучит (обычно впятеро).
PIECES_S = (0.1, 0.1, 0.1, 0.25, 0.5, 1.0)
#: После стольких секунд тишины накопленный звук отдаётся, сколько есть.
QUIET_S = 0.1


def pcm(data: bytes) -> np.ndarray:
    """Отсчёты движка (16 бит) → float32 в [-1, 1]."""
    return np.frombuffer(data, dtype="<i2").astype(np.float32) / 32768.0


def louder(samples: np.ndarray, body: str) -> np.ndarray:
    """Звук тела ``body`` на громкости робота (:data:`GAIN`); выше :data:`SOFT_FROM` - мягкий потолок."""
    out = samples * np.float32(GAIN[body])
    level = np.abs(out)
    high = level > SOFT_FROM
    if high.any():
        room = 1.0 - SOFT_FROM
        out[high] = np.sign(out[high]) * (SOFT_FROM + room * np.tanh((level[high] - SOFT_FROM) / room))
    return out


def in_pieces(blocks: Iterable[np.ndarray], rate: int = SPEECH_RATE) -> Iterator[np.ndarray]:
    """Звук кусками длиной от :data:`PIECES_S`, без тишины движка до первого и после последнего звука.

    Тишина придерживается и уходит дальше, только когда за ней снова звук: паузы внутри реплики остаются. Вдох перед
    первым словом и затухание последнего - звук: срезаются только нули (окно тише :data:`EDGE_SILENCE_RMS`). Пошла
    тишина - накопленное отдаётся сразу: конец короткой реплики не ждёт, пока движок досчитает нули за ней."""
    window = max(1, int(EDGE_WINDOW_S * rate))
    ready = held = np.zeros(0, dtype=np.float32)
    given = 0
    for block in blocks:
        held = np.concatenate([held, block])
        count = len(held) // window
        rms = np.sqrt(np.mean(np.square(held[:count * window].reshape(count, window)), axis=1))
        heard = np.flatnonzero(rms >= EDGE_SILENCE_RMS)
        if heard.size:
            begin = 0 if given or len(ready) else int(heard[0]) * window
            end = (int(heard[-1]) + 1) * window
            ready, held = np.concatenate([ready, held[begin:end]]), held[end:]
        enough = len(ready) >= PIECES_S[min(given, len(PIECES_S) - 1)] * rate
        if enough or (len(ready) and len(held) >= QUIET_S * rate):
            yield ready
            ready, given = ready[:0], given + 1
    if len(ready):
        yield ready


__all__ = ["EDGE_SILENCE_RMS", "GAIN", "PIECES_S", "SAMPLE_RATE", "SOFT_FROM", "SPEECH_RATE", "in_pieces", "louder",
           "pcm"]
