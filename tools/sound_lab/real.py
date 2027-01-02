"""Настоящие комнаты: угол на записях RealMAN (CC-BY-4.0), где место колонки снято камерой.

Берём четыре микрофона из 32 - на круге радиусом 3 см, у ReSpeaker он 3,2 см. Архив комнаты (``test_raw/ma_speech/*.rar``
на https://huggingface.co/datasets/AISHELL/RealMAN) распакуйте в папку: нужны файлы ``*_CH1|3|5|7.flac``.

    python tools/sound_lab/real.py --truth test_static_source_location.csv папка_комнаты [папка_комнаты ...]
    python tools/sound_lab/real.py --truth ... --noise папка_с_шумом --snr 5 папка_комнаты
"""

from __future__ import annotations

import argparse
import csv
import math
import re
from pathlib import Path

import numpy as np
import soundfile
from robot_modules import RATE, SOUND_M_S, direction
from scipy.signal import resample_poly

RING_M = 0.03
CHANNELS = (1, 3, 5, 7)
direction.MICROPHONES = ((RING_M, 0.0), (0.0, RING_M), (-RING_M, 0.0), (0.0, -RING_M))
direction._steering.cache_clear()


def read(folder: Path, name: str) -> np.ndarray:
    """Четыре микрофона записи: ``[отсчёты, 4]``, 16 кГц."""
    parts = [soundfile.read(folder / f"{name}_CH{channel}.flac", dtype="float32") for channel in CHANNELS]
    clip, rate = np.stack([sound for sound, _ in parts], 1), parts[0][1]
    if rate != RATE:
        common = math.gcd(rate, RATE)
        clip = resample_poly(clip, RATE // common, rate // common, axis=0).astype(np.float32)
    return clip


def names(folder: Path) -> list:
    return sorted({re.sub(r"_CH\d+$", "", path.stem) for path in folder.glob("*_CH1.flac")})


def by_frames(clip: np.ndarray) -> float:
    """Простой угол для сравнения: лучший в каждом кадре 32 мс, потом среднее по кругу."""
    size = 512
    frames = np.lib.stride_tricks.sliding_window_view(clip.T, size, axis=1)[:, ::128] * np.hanning(size)
    spectra = np.fft.rfft(frames, axis=2)
    freqs = np.fft.rfftfreq(size, 1 / RATE)
    use = (freqs >= 300) & (freqs <= 7000)
    phases = (spectra / (np.abs(spectra) + 1e-12))[..., use]
    turn = np.radians(np.arange(0, 360, 2))
    arrive = -(np.stack([np.cos(turn), np.sin(turn)], 1) @ np.array(direction.MICROPHONES).T) / SOUND_M_S
    beams = np.einsum("mtf,amf->atf", phases, np.exp(2j * np.pi * freqs[use] * arrive[..., None]), optimize=True)
    loud = np.square(np.abs(spectra)).mean((0, 2))
    best = turn[np.square(np.abs(beams)).sum(2).argmax(0)][loud > 4 * np.quantile(loud, 0.2)]
    return math.degrees(math.atan2(np.sin(best).sum(), np.cos(best).sum()))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--truth", required=True, help="таблица углов из набора (*_static_source_location.csv)")
    parser.add_argument("--noise", help="папка с записями шума того же набора")
    parser.add_argument("--snr", type=float, default=5.0, help="насколько речь громче шума, дБ")
    parser.add_argument("rooms", nargs="+")
    asked = parser.parse_args()
    with open(asked.truth, encoding="utf-8-sig") as file:
        truth = {Path(row["filename"]).stem: float(row["angle(°)"]) for row in csv.DictReader(file)}
    chance = np.random.default_rng(1)
    noise = [read(Path(asked.noise), name) for name in names(Path(asked.noise))[:20]] if asked.noise else []
    for room in asked.rooms:
        ours, plain = [], []
        for name in names(Path(room)):
            clip = read(Path(room), name)[: 4 * RATE]
            if name not in truth or len(clip) < RATE:
                continue
            if noise:
                around = noise[int(chance.integers(len(noise)))]
                begin = int(chance.integers(len(around) - len(clip)))
                around = around[begin : begin + len(clip)]
                clip = clip + around / around.std() * clip.std() * 10 ** (-asked.snr / 20)
            ours.append(math.remainder(direction.heard(clip).angle_deg - truth[name], 360))
            plain.append(math.remainder(by_frames(clip) - truth[name], 360))
        print(f"{Path(room).name}: записей {len(ours)}" + (f", шум на {asked.snr:g} дБ тише речи" if noise else ""))
        for way, some in (("первый приход", np.abs(ours)), ("угол по кадрам", np.abs(plain))):
            print(f"  {way:15s} середина {np.median(some):4.1f}°, хуже всего {some.max():5.1f}°, в 15° {np.mean(some < 15):.0%}")


if __name__ == "__main__":
    main()
