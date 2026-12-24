"""Огибающая голосовой полосы готового хора для рта на /voice/music/state."""

import wave

import numpy as np
from rob_box_music import knowledge as kn

LEVELS_HZ = 25  # dj.choir_levels: одна цифра 0..9 за 40 мс от dj.choir_at
MAX_SECONDS = 300  # до 7500 байт на снимок
WINDOW = kn.SC_SERVER_RATE_HZ // LEVELS_HZ


def _voice_band(wav: wave.Wave_read) -> np.ndarray:
    """Моно-сумма, 300–3000 Гц: меньше бочки и тарелок. Считаем блоками по 10 с до запуска деки."""
    taper = np.hanning(WINDOW)
    blocks = []
    while wav.tell() < wav.getnframes():
        pcm = np.frombuffer(wav.readframes(10 * kn.SC_SERVER_RATE_HZ), dtype="<i2")
        if not pcm.size:
            return np.empty(0)  # оборванный файл
        mono = pcm.reshape(-1, kn.AUDIO_CHANNELS).mean(axis=1)
        frames = np.pad(mono, (0, -len(mono) % WINDOW)).reshape(-1, WINDOW)
        spectrum = np.fft.rfft(frames * taper)[:, 300 // LEVELS_HZ : 3000 // LEVELS_HZ]
        blocks.append(np.sqrt((np.abs(spectrum) ** 2).sum(axis=1)))
    return np.concatenate(blocks)


def choir_levels(path: str) -> str:
    """Цифры для всего трека. Если WAV не в формате сервера, остаётся обычное музыкальное лицо."""
    try:
        with wave.open(str(path), "rb") as wav:
            fmt = wav.getframerate(), wav.getnchannels(), wav.getsampwidth()
            if fmt != (kn.SC_SERVER_RATE_HZ, kn.AUDIO_CHANNELS, 2):
                return ""
            if not 0 < wav.getnframes() <= MAX_SECONDS * kn.SC_SERVER_RATE_HZ:
                return ""
            energy = _voice_band(wav)
    except (OSError, EOFError, ValueError, wave.Error):
        return ""
    if not energy.size:
        return ""
    # Медиана вокруг текущего кадра убирает одиночное дрожание без задержки атаки.
    padded = np.pad(energy, 1, mode="edge")
    energy = np.median((padded[:-2], energy, padded[2:]), axis=0)
    # Общий масштаб песни по громким слогам, без пиков одиночных ударов. Тихий хвост реверберации закрывает рот.
    peak = np.percentile(energy, 95)
    if not peak:
        return ""
    levels = np.clip((energy / peak - 0.15) / 0.85, 0, 1)
    return (np.rint(9 * levels).astype(np.uint8) + ord("0")).tobytes().decode("ascii")


def repeated_levels(levels: str, passes: int, pass_s: float) -> str:
    """Огибающая файла, который звучит ``passes`` раз подряд, по ``pass_s`` секунд на проход. Снимок держит первые
    :data:`MAX_SECONDS` секунд: на «пять минут» рот поёт все пять."""
    if passes < 2 or not levels:
        return levels
    starts = [round(number * pass_s * LEVELS_HZ) for number in range(passes + 1)]
    repeats = (levels[:after - start].ljust(after - start, "0") for start, after in zip(starts, starts[1:]))
    return "".join(repeats)[:MAX_SECONDS * LEVELS_HZ]
