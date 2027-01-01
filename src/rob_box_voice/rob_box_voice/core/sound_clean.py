"""Чужой звук без шума самого робота: четыре микрофона - в один канал, его и слушает модель имён (#7610).

Лидар и вентиляторы стоят в ладони от микрофонов, и в одном сыром канале тихий стук или вода из соседней комнаты в них тонут.
Но свой шум робот знает (``core/ear.py``, ``QuietBook``): не только сколько его, а и как он приходит к каждому микрофону. Чужой
звук приходит иначе, поэтому на каждой частоте есть такое сложение четырёх микрофонов, в котором своего меньше всего, а чужого
больше всего, - его и берём. Где чужой звук, знать не нужно. Что осталось и не громче своего - приглушаем.

И ещё: модель училась на записях обычной громкости, а с микрофонов робота звук приходит раз в сто тише. Поэтому в конце - громче.
Чужого не осталось - отдаём нули: в тишине, сделай её погромче, модели слышится вода.

Сколько это даёт - ``docs/dialog/sound_tags.md``. Чистый модуль: отсчёты и шум - от ``Ear``.
"""

from __future__ import annotations

from typing import Optional, Tuple

import numpy as np

from rob_box_voice.core import sound_direction
from rob_box_voice.core.sound_direction import FRAME, MICROPHONES, OwnNoise

#: Какую громкость (среднее квадратичное от полной шкалы) модель слышала, когда училась.
LOUD = 0.05
#: Осталось тише этой доли своего шума - чужого звука нет. В пустой мастерской такой остаток в 99 отрезках из 100, а звук
#: вровень со своим шумом тише него раз из одиннадцати.
FAINT = 0.42
#: Во сколько раз чужой звук должен быть громче остатка своего, чтобы пройти целиком, и до какой доли приглушаем прочее.
OVER_OWN, HUSHED = 2.0, 0.1
#: Добавка к шуму каждого микрофона, доля: без неё сложение верит в тишину там, где её нет.
LOAD = 1e-3
#: Кадры - через половину своей длины: вдвое дешевле, чем ради угла, а имени всё равно.
STEP = FRAME // 2
_WINDOW = np.hanning(FRAME + 1)[:-1].astype(np.float32)
_TINY = 1e-12


def _apart(own: OwnNoise) -> Tuple[np.ndarray, np.ndarray]:
    """Свой шум как ``root @ root*`` и обратное к ``root``: после умножения на него свой шум одинаков везде и сам на себя не похож."""
    count = len(MICROPHONES)
    together = np.zeros((own.each.shape[1], count, count), np.complex128)
    for mic in range(count):
        together[:, mic, mic] = own.each[mic]
    for (first, second), pair in zip(sound_direction.PAIRS, own.pairs):
        together[:, first, second] = pair
        together[:, second, first] = pair.conj()
    load = LOAD * own.each.mean(axis=0) + _TINY
    root = np.linalg.cholesky(together + load[:, None, None] * np.eye(count))
    return root.astype(np.complex64), np.linalg.inv(root).astype(np.complex64)


def _smooth(power: np.ndarray) -> np.ndarray:
    """Среднее с соседями: 3 кадра на 3 частоты."""
    wide = np.pad(power, 1, mode="edge")
    rows = wide[:-2] + wide[1:-1] + wide[2:]
    return (rows[:, :-2] + rows[:, 1:-1] + rows[:, 2:]) / 9.0


def _sound(spectrum: np.ndarray, size: int) -> np.ndarray:
    """``[кадр, частота]`` - обратно в отсчёты: чётные кадры стоят встык, нечётные - тоже, со сдвигом на полкадра."""
    frames = np.fft.irfft(spectrum, FRAME, axis=1).astype(np.float32) * _WINDOW
    out = np.zeros(len(frames) * STEP + FRAME, np.float32)
    for shift in (0, 1):
        row = frames[shift::2].ravel()
        out[shift * STEP : shift * STEP + len(row)] += row
    both = np.square(_WINDOW).reshape(2, STEP).sum(axis=0)
    out = (out.reshape(-1, STEP) / both).ravel()
    return np.pad(out, (0, max(size - len(out), 0)))[:size]


def clean(clip: np.ndarray, own: Optional[OwnNoise]) -> np.ndarray:
    """Отрезок ``[отсчёты, 4]`` сырых микрофонов - один канал от -1 до 1; чужого звука нет - нули. Себя робот ещё не узнал (``None``) -
    первый микрофон как есть."""
    if own is None:
        return clip[:, 0].astype(np.float32) / (32768.0 if np.issubdtype(clip.dtype, np.integer) else 1.0)
    root, back = _apart(own)
    apart = back @ sound_direction.spectra_of(clip, STEP).transpose(2, 0, 1)  # [частота, микрофон, кадр]
    lead = np.linalg.eigh(apart @ apart.conj().transpose(0, 2, 1))[1][:, :, -1:]  # [частота, микрофон, 1]
    heard = root[:, :1] @ lead  # каким чужой звук слышит первый микрофон: его громкость и оставляем
    mixed = (heard * (lead.conj().transpose(0, 2, 1) @ apart))[:, 0].T  # [кадр, частота]
    left = np.square(np.abs(heard[:, 0, 0]))
    share = 1.0 - OVER_OWN * left / (_smooth(np.square(np.abs(mixed))) + _TINY)
    sound = _sound(mixed * np.sqrt(np.clip(share, HUSHED**2, 1.0)), len(clip))
    loud = float(np.sqrt(np.square(sound).mean()))
    own_loud = float(np.sqrt(2.0 * own.each[0].sum() / FRAME / np.square(_WINDOW).sum()))
    return sound * (LOUD / loud) if loud >= FAINT * own_loud else np.zeros_like(sound)


__all__ = ["FAINT", "HUSHED", "LOUD", "OVER_OWN", "clean"]
