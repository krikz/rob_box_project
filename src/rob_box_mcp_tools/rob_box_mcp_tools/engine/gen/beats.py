"""Доли записи: где в файле удары, под которые кивают (#3780).

У трека движка сетка известна. У записи — кавера, песни, рока из генерации — нет ни темпа, ни места первой доли, а
играют сети неровно: клубный трек за две с половиной минуты разгоняется со 130 до 136 BPM. Поэтому не темп, а список:
где в файле каждая доля. Прирост энергии по полосам → темп по его спектру → доли динамикой (D. Ellis, «Beat Tracking by
Dynamic Programming», 2007). На хорах робота, где темп записан, сходится до десятой BPM; трек в две с половиной минуты
на Raspberry Pi 5 — 0,4 с (29.12.2026).
"""

import wave
from typing import Tuple

import numpy as np
from rob_box_music import knowledge as kn

#: Кадр, секунды: точность долей.
HOP_S = 0.01
#: Длиннее не слушаем: снимок плеера не резиновый, а кивать дальше лицо умеет само, с последним темпом.
MAX_SECONDS = 300
_HOP, _SIZE = int(kn.SC_SERVER_RATE_HZ * HOP_S), 512
#: Полосы, Гц, и вес удара в них: бочка слышнее тарелок.
_BANDS = ((30, 170, 1.6), (170, 700, 1.0), (700, 2500, 0.8), (2500, 7600, 0.8))
#: Прирост виден на кадр раньше самого удара: окно длиннее кадра (проверено щелчками).
_AHEAD = 1
#: Темп ищем здесь; из «вдвое медленнее» и «вдвое быстрее» ближе обычный.
_TEMPO_BPM, _USUAL_BPM, _OCTAVES = (60.0, 190.0), 118.0, 0.6
#: Насколько дорого доле стоять не на своём месте.
_TIGHT = 400.0
#: Во столько раз энергия на долях растёт сильнее, чем в среднем; меньше — у музыки нет пульса, и кивать не под что.
_SURE = 1.5
_SHORTEST_S = 4.0


def _mono(path: str) -> np.ndarray:
    """Звук файла для scsynth; другой формат или битый файл — пусто."""
    try:
        with wave.open(str(path), "rb") as wav:
            fmt = wav.getframerate(), wav.getnchannels(), wav.getsampwidth()
            if fmt != (kn.SC_SERVER_RATE_HZ, kn.AUDIO_CHANNELS, 2):
                return np.empty(0)
            pcm = np.frombuffer(wav.readframes(MAX_SECONDS * kn.SC_SERVER_RATE_HZ), dtype="<i2")
    except (OSError, EOFError, ValueError, wave.Error):
        return np.empty(0)
    return pcm[: len(pcm) // 2 * 2].reshape(-1, kn.AUDIO_CHANNELS).mean(axis=1, dtype=np.float32) / 32768.0


def _hits(mono: np.ndarray) -> np.ndarray:
    """Как сильно в каждом кадре прирастает звук: сумма полос, у каждой своя мера."""
    frames = np.lib.stride_tricks.sliding_window_view(np.pad(mono, _SIZE // 2), _SIZE)[::_HOP]
    freqs = np.fft.rfftfreq(_SIZE, 1.0 / kn.SC_SERVER_RATE_HZ)
    chosen = [(freqs >= low) & (freqs < high) for low, high, _ in _BANDS]
    taper = np.hanning(_SIZE).astype(np.float32)
    blocks = []
    for at in range(0, len(frames), 1000):
        power = np.abs(np.fft.rfft(frames[at: at + 1000] * taper, axis=1)) ** 2
        blocks.append(np.stack([power[:, band].sum(axis=1) for band in chosen], axis=1))
    energy = np.concatenate(blocks)
    level = np.log(energy + 1e-3 * energy.mean(axis=0) + 1e-12)
    rise = np.zeros_like(level)
    rise[1:-1] = np.maximum(level[2:] - level[:-2], 0.0)
    return (rise / (rise.std(axis=0) + 1e-9)) @ np.array([weight for _, _, weight in _BANDS])


def _tempo(hits: np.ndarray) -> float:
    """BPM: частота, у которой в приросте сильны и она сама, и её кратные."""
    steady = hits - np.convolve(hits, np.ones(101) / 101, "same")
    size = 1 << 18
    spectrum = np.abs(np.fft.rfft(steady * np.hanning(len(steady)), size))
    freqs = np.fft.rfftfreq(size, HOP_S)
    tempos = np.arange(*_TEMPO_BPM, 0.05)
    score = sum(weight * np.interp(tempos * times / 60.0, freqs, spectrum)
                for times, weight in ((1, 1.0), (2, 0.8), (3, 0.3), (4, 0.4)))
    usual = np.exp(-0.5 * (np.log2(tempos / _USUAL_BPM) / _OCTAVES) ** 2)
    return float(tempos[np.argmax(score * usual)])


def _path(hits: np.ndarray, period: float) -> np.ndarray:
    """Кадры долей: там, где звук прирастает, и на равном расстоянии друг от друга."""
    longest = int(round(period * 1.6))
    lags = np.arange(longest, int(round(period * 0.6)) - 1, -1)
    price = -_TIGHT * np.log(lags / period) ** 2
    total = np.concatenate([np.zeros(longest), hits])
    back = np.full(len(total), -1)
    for now in range(longest, len(total)):
        options = total[now - longest: now - lags[-1] + 1] + price
        best = int(np.argmax(options))
        if options[best] > 0.0:
            total[now] += options[best]
            back[now] = now - lags[best]
    tail = len(total) - int(period * 1.5)
    at, beats = tail + int(np.argmax(total[tail:])), []
    while at >= longest:
        beats.append(at - longest)
        at = back[at]
    return np.array(beats[::-1])


def beats_of(path: str) -> Tuple[int, ...]:
    """Доли файла, миллисекунды от его начала; пусто — файл не читается или пульса в нём нет."""
    mono = _mono(path)
    if len(mono) < _SHORTEST_S * kn.SC_SERVER_RATE_HZ:
        return ()
    hits = _hits(mono)
    if not hits.any():
        return ()
    smooth = np.convolve(hits, np.exp(-0.5 * (np.arange(-6, 7) / 2.0) ** 2), "same")
    smooth = smooth / smooth.std()
    beats = _path(smooth, 60.0 / _tempo(hits) / HOP_S)
    if len(beats) < 2 or smooth[beats].mean() < _SURE * smooth.mean():
        return ()
    return tuple(int(at) for at in np.round((beats + _AHEAD) * HOP_S * 1000.0))


__all__ = ["HOP_S", "MAX_SECONDS", "beats_of"]
