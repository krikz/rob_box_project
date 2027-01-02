"""Звуки, которые робот может искать, и шум самого робота."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import soundfile
from robot_modules import MICROPHONES, RATE, SOUND_M_S

SECONDS = 4.0
SAMPLES = int(SECONDS * RATE)
KINDS = ("speech", "chirp", "beep", "drip", "water", "knock", "fridge")


class Speech:
    """Живая речь: папка с записями 16 кГц, один человек у самого микрофона (мы брали Golos)."""

    def __init__(self, folder: str) -> None:
        self.files = sorted(Path(folder).glob("*.wav"))
        if not self.files:
            raise ValueError(f"в {folder} нет записей wav")

    def take(self, chance: np.random.Generator) -> np.ndarray:
        parts = [np.zeros(0, np.float32)]
        while sum(map(len, parts)) < SAMPLES:
            sound, rate = soundfile.read(self.files[int(chance.integers(len(self.files)))], dtype="float32")
            if rate != RATE or np.abs(sound).max() < 0.01:
                continue
            parts += [sound / np.abs(sound).max(), np.zeros(int(chance.uniform(0.1, 0.5) * RATE), np.float32)]
        whole = np.concatenate(parts)
        begin = int(chance.integers(len(whole) - SAMPLES + 1))
        return whole[begin : begin + SAMPLES]


def band(noise: np.ndarray, low: float, high: float) -> np.ndarray:
    """Шум, у которого остались частоты от ``low`` до ``high``."""
    freqs = np.fft.rfftfreq(len(noise), 1 / RATE)
    shape = 1 / (1 + (low / np.maximum(freqs, 1)) ** 4) / (1 + (freqs / high) ** 4)
    return np.fft.irfft(np.fft.rfft(noise) * np.sqrt(shape), len(noise))


def _soft(size: int, edge_s: float) -> np.ndarray:
    """Огибающая писка: мягкие края."""
    shape = np.ones(size)
    edge = min(int(edge_s * RATE), size // 2)
    if edge:
        ramp = 0.5 - 0.5 * np.cos(np.pi * np.arange(edge) / edge)
        shape[:edge], shape[-edge:] = ramp, ramp[::-1]
    return shape


def tone(chance: np.random.Generator, pitch: tuple, length: tuple, every: tuple) -> np.ndarray:
    """Писк: одна нота с обертонами, повторяется."""
    out = np.zeros(SAMPLES)
    note, long_s, step = chance.uniform(*pitch), chance.uniform(*length), chance.uniform(*every)
    overtones = chance.uniform(0.0, 0.5, 3)
    at = chance.uniform(0.05, 0.6)
    while at < SECONDS - 0.05:
        begin = int(at * RATE)
        size = min(int(long_s * RATE), SAMPLES - begin)
        when = np.arange(size) / RATE
        wave = np.sin(2 * np.pi * note * when)
        for number, share in enumerate(overtones, 2):
            if note * number < 7600:
                wave += share * np.sin(2 * np.pi * note * number * when + chance.uniform(0, 6.28))
        out[begin : begin + size] += wave * _soft(size, chance.uniform(0.001, 0.006))
        at += long_s + step
    return out


def drip(chance: np.random.Generator) -> np.ndarray:
    """Капли: щелчок и булькнувший пузырёк."""
    out = np.zeros(SAMPLES)
    size = int(0.11 * RATE)
    when = np.arange(size) / RATE
    step, pitch, decay = chance.uniform(0.35, 1.3), chance.uniform(700, 4500), chance.uniform(0.004, 0.022)
    at = chance.uniform(0.05, 0.6)
    while at < SECONDS - 0.12:
        rising = pitch * chance.uniform(0.9, 1.1) * (1 + chance.uniform(0, 3) * when)
        bubble = np.sin(2 * np.pi * np.cumsum(rising) / RATE) * np.exp(-when / decay)
        click = chance.normal(0, 1, size) * np.exp(-when / chance.uniform(0.0004, 0.002))
        begin = int(at * RATE)
        out[begin : begin + size] += chance.uniform(0.5, 1.0) * (bubble + chance.uniform(0.2, 1.0) * click)
        at += step * chance.uniform(0.9, 1.1)
    return out


def knock(chance: np.random.Generator) -> np.ndarray:
    """Стук: удары по дереву, по одному-четыре подряд."""
    out = np.zeros(SAMPLES)
    size = int(0.15 * RATE)
    when = np.arange(size) / RATE
    pitch = chance.uniform(180, 900)
    at = chance.uniform(0.05, 0.6)
    while at < SECONDS - 0.2:
        for _ in range(int(chance.integers(1, 5))):
            begin = int(at * RATE)
            if begin + size > SAMPLES:
                break
            wave = np.sin(2 * np.pi * pitch * when) * np.exp(-when / 0.02)
            wave += chance.normal(0, 1, size) * np.exp(-when / 0.003)
            out[begin : begin + size] += wave * chance.uniform(0.6, 1.0)
            at += chance.uniform(0.13, 0.3)
        at += chance.uniform(0.5, 1.2)
    return out


def water(chance: np.random.Generator) -> np.ndarray:
    """Вода из крана: шипение, которое слегка гуляет."""
    noise = band(chance.normal(0, 1, SAMPLES), chance.uniform(150, 900), chance.uniform(2500, 7500))
    wobble = band(chance.normal(0, 1, SAMPLES), 0.5, 8)
    return noise * (1 + 0.4 * wobble / np.abs(wobble).max())


def fridge(chance: np.random.Generator) -> np.ndarray:
    """Холодильник: гул 100 Гц с обертонами и шорох."""
    when = np.arange(SAMPLES) / RATE
    noise = band(chance.normal(0, 1, SAMPLES), 60, chance.uniform(500, 1500))
    noise /= noise.std()
    for overtone in range(1, 16):
        share = chance.uniform(0.2, 1.0) / math.sqrt(overtone)
        noise += share * np.sin(2 * np.pi * 100 * overtone * when + chance.uniform(0, 6.28))
    return noise


def sound_of(kind: str, chance: np.random.Generator, speech: Speech) -> np.ndarray:
    """Четыре секунды такого звука, без комнаты."""
    makers = {
        "speech": speech.take,
        "chirp": lambda chance: tone(chance, (2800, 3500), (0.03, 0.5), (0.5, 1.5)),  # датчик дыма
        "beep": lambda chance: tone(chance, (900, 4200), (0.06, 0.6), (0.15, 1.0)),  # стиралка, микроволновка
        "drip": drip,
        "water": water,
        "knock": knock,
        "fridge": fridge,
    }
    return np.asarray(makers[kind](chance), np.float32)


def robot_itself(samples: int, chance: np.random.Generator, loud: float) -> np.ndarray:
    """Шум робота у четырёх микрофонов: лидар в 17 см на той же высоте и вентиляторы снизу, с тонами оборотов."""
    out = np.zeros((4, samples))
    when = np.arange(samples) / RATE
    freqs = np.fft.rfftfreq(samples, 1 / RATE)
    for place, share, turns in (((0.17, -0.02, 0.0), 1.0, (8, 12)), ((0.05, 0.05, -0.3), 0.7, (60, 110))):
        noise = band(chance.normal(0, 1, samples), chance.uniform(80, 300), chance.uniform(1500, 5000))
        noise /= noise.std()
        turn = chance.uniform(*turns)
        for overtone in range(1, 30):
            if turn * overtone * 7 < 5000:
                noise += chance.uniform(0, 0.25) * np.sin(2 * np.pi * turn * overtone * 7 * when + chance.uniform(0, 6.28))
        spectrum = np.fft.rfft(noise)
        for number, (x, y) in enumerate(MICROPHONES):
            path = math.dist(place, (x, y, 0.0))
            out[number] += share * np.fft.irfft(spectrum * np.exp(-2j * np.pi * freqs * path / SOUND_M_S) / path, samples)
    return (out / out.std() * loud).astype(np.float32)
