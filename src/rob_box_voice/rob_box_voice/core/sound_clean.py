"""Чужой звук без шума самого робота: четыре микрофона - в один канал, его слушают модель имён (#7610) и своё распознавание речи (#7419).

Лидар и вентиляторы стоят в ладони от микрофонов, и в одном сыром канале тихий стук или вода из соседней комнаты в них тонут.
Но свой шум робот знает (``core/ear.py``, ``QuietBook``): не только сколько его, а и как он приходит к каждому микрофону. Чужой
звук приходит иначе, поэтому на каждой частоте есть такое сложение четырёх микрофонов, в котором своего меньше всего, а чужого
больше всего, - его и берём. Где чужой звук, знать не нужно. Что осталось и не громче своего - приглушаем.

И ещё: модель имён училась на записях обычной громкости, а с микрофонов робота звук приходит раз в сто тише. Поэтому ей - громче.
Чужого не осталось - отдаём нули: в тишине, сделай её погромче, модели слышится вода.

Сколько это даёт - ``docs/dialog/sound_tags.md`` и ``docs/dialog/far_speech.md``. Чистый модуль: отсчёты и шум - от ``Ear``.
"""

from __future__ import annotations

from functools import lru_cache
from typing import Optional, Tuple

import numpy as np

from rob_box_voice.core import sound_direction
from rob_box_voice.core.sound_direction import OwnNoise

#: Какую громкость (среднее квадратичное от полной шкалы) модель слышала, когда училась.
LOUD = 0.05
#: Осталось тише этой доли своего шума - чужого звука нет. В пустой мастерской такой остаток в 99 отрезках из 100, а звук
#: вровень со своим шумом тише него раз из одиннадцати.
FAINT = 0.42
#: Во сколько раз чужой звук должен быть громче остатка своего, чтобы пройти целиком, и до какой доли приглушаем прочее.
OVER_OWN, HUSHED = 2.0, 0.1
#: То же для распознавания речи: к шуму оно привыкло, а к дырам в звуке - нет. И кадр ему длиннее: частоты видны точнее, ошибок в словах
#: на седьмую часть меньше. Имени звука важнее миг.
SPEECH_OVER, SPEECH_HUSHED, SPEECH_FRAME = 1.0, 0.5, 1024
#: Добавка к шуму каждого микрофона, доля: без неё сложение верит в тишину там, где её нет.
LOAD = 1e-3
_TINY = 1e-12


@lru_cache(maxsize=2)
def _window(frame: int) -> np.ndarray:
    return np.hanning(frame + 1)[:-1].astype(np.float32)


def _frame(own: OwnNoise) -> int:
    """Каким кадром снят свой шум: таким же и вычитаем."""
    return 2 * (own.each.shape[1] - 1)


def _apart(own: OwnNoise) -> Tuple[np.ndarray, np.ndarray]:
    """Свой шум как ``root @ root*`` и обратное к ``root``: после умножения на него свой шум одинаков везде и сам на себя не похож."""
    load = LOAD * own.power + _TINY
    root = np.linalg.cholesky(own.together + load[:, None, None] * np.eye(len(own.each)))
    return root.astype(np.complex64), np.linalg.inv(root).astype(np.complex64)


def _smooth(power: np.ndarray) -> np.ndarray:
    """Среднее с соседями: 3 кадра на 3 частоты."""
    wide = np.pad(power, 1, mode="edge")
    rows = wide[:-2] + wide[1:-1] + wide[2:]
    return (rows[:, :-2] + rows[:, 1:-1] + rows[:, 2:]) / 9.0


def _sound(spectrum: np.ndarray, size: int) -> np.ndarray:
    """``[кадр, частота]`` - обратно в отсчёты: чётные кадры стоят встык, нечётные - тоже, со сдвигом на полкадра."""
    frame = 2 * (spectrum.shape[1] - 1)
    step, window = frame // 2, _window(frame)
    frames = np.fft.irfft(spectrum, frame, axis=1).astype(np.float32) * window
    out = np.zeros(len(frames) * step + frame, np.float32)
    for shift in (0, 1):
        row = frames[shift::2].ravel()
        out[shift * step : shift * step + len(row)] += row
    both = np.square(window).reshape(2, step).sum(axis=0)
    out = (out.reshape(-1, step) / both).ravel()
    return np.pad(out, (0, max(size - len(out), 0)))[:size]


def hushed(clip: np.ndarray, own: OwnNoise, over: float = OVER_OWN, floor: float = HUSHED) -> np.ndarray:
    """Отрезок ``[отсчёты, 4]`` сырых микрофонов - один канал, от -1 до 1: чужой звук так же громко, как его слышит первый микрофон, а
    что не громче остатка своего в ``over`` раз - приглушено, самое большее до ``floor``."""
    frame = _frame(own)
    root, back = _apart(own)
    apart = back @ sound_direction.spectra_of(clip, frame // 2, frame).transpose(2, 0, 1)  # [частота, микрофон, кадр]
    lead = np.linalg.eigh(apart @ apart.conj().transpose(0, 2, 1))[1][:, :, -1:]  # [частота, микрофон, 1]
    heard = root[:, :1] @ lead  # каким чужой звук слышит первый микрофон: его громкость и оставляем
    mixed = (heard * (lead.conj().transpose(0, 2, 1) @ apart))[:, 0].T  # [кадр, частота]
    left = np.square(np.abs(heard[:, 0, 0]))
    share = 1.0 - over * left / (_smooth(np.square(np.abs(mixed))) + _TINY)
    return _sound(mixed * np.sqrt(np.clip(share, floor**2, 1.0)), len(clip))


def loudness(sound: np.ndarray) -> float:
    """Среднее квадратичное."""
    return float(np.sqrt(np.square(sound).mean()))


def own_loudness(own: OwnNoise) -> float:
    """Громкость самого робота у первого микрофона."""
    frame = _frame(own)
    return float(np.sqrt(2.0 * own.each[0].sum() / frame / np.square(_window(frame)).sum()))


def clean(clip: np.ndarray, own: Optional[OwnNoise]) -> np.ndarray:
    """:func:`hushed` для модели имён: громко, как она привыкла; чужого звука нет - нули. Себя робот ещё не узнал (``None``) - первый
    микрофон как есть."""
    if own is None:
        return clip[:, 0].astype(np.float32) / (32768.0 if np.issubdtype(clip.dtype, np.integer) else 1.0)
    sound = hushed(clip, own)
    loud = loudness(sound)
    return sound * (LOUD / loud) if loud >= FAINT * own_loudness(own) else np.zeros_like(sound)


def speech(clip: np.ndarray, own: OwnNoise) -> np.ndarray:
    """:func:`hushed` для распознавания: целая фраза, ``own`` снят кадром :data:`SPEECH_FRAME`. Слушать её - через :func:`louder`."""
    return hushed(clip, own, SPEECH_OVER, SPEECH_HUSHED)


def louder(sound: np.ndarray) -> np.ndarray:
    """Так громко, как привыкли модели, а нигде не срезать."""
    return sound * min(LOUD / (loudness(sound) + _TINY), 1.0 / (float(np.abs(sound).max()) + _TINY))


__all__ = [
    "FAINT", "HUSHED", "LOUD", "OVER_OWN", "SPEECH_FRAME", "clean", "hushed", "louder", "loudness", "own_loudness", "speech",
]
