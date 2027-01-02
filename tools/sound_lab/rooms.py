"""Комната с эхом вокруг ReSpeaker: что услышат его четыре микрофона, если известно, где источник.

Ранние отражения (до 60 мс) считаются по мнимым источникам, дальше - рассеянный хвост с тем же временем затухания.
Мебели нет, но отражения чуть сдвинуты и ослаблены, как от неё. Нужны ``torch`` и видеокарта.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
import torch
from robot_modules import MICROPHONES, RATE, SOUND_M_S
from scipy.fft import next_fast_len

MICS = np.array([[x, y, 0.0] for x, y in MICROPHONES])
MIC_HEIGHT = 0.55
EARLY_S = 0.060
FADE_S = 0.015


@dataclass
class Scene:
    """Одна комната, один источник, несколько остановок робота."""

    size: np.ndarray
    t60: float
    source: np.ndarray
    stops: np.ndarray  # [остановка, (x, y, z)] - середина платы
    yaws: np.ndarray  # куда смотрит плата, рад
    direct_db: float = 0.0  # насколько ослаблен прямой звук: источник за диваном
    facing: np.ndarray | None = None  # куда говорит человек
    snr_db: float = 15.0
    scatter: float = 0.3  # какую долю отражения рассеивает мебель
    extra: dict = field(default_factory=dict)

    @property
    def azimuths(self) -> np.ndarray:
        """Верный ответ: угол на источник в осях платы, рад."""
        away = self.source[None, :2] - self.stops[:, :2]
        return np.angle(np.exp(1j * (np.arctan2(away[:, 1], away[:, 0]) - self.yaws)))


def coherence_root(count: int, device) -> torch.Tensor:
    """Корень матрицы связности рассеянного поля между микрофонами: ``[частота, 4, 4]``."""
    freqs = torch.linspace(0, RATE / 2, count, device=device)
    mics = torch.tensor(MICS, dtype=torch.float32, device=device)
    matrix = torch.sinc(2 * freqs[:, None, None] * torch.cdist(mics, mics)[None] / SOUND_M_S)
    return torch.linalg.cholesky(matrix + 1e-4 * torch.eye(4, device=device)).to(torch.complex64)


_ROOTS: dict = {}


def diffuse(batch: int, samples: int, device, generator) -> torch.Tensor:
    """Белый шум со всех сторон сразу: ``[набор, 4, отсчёты]``."""
    count = samples // 2 + 1
    if count not in _ROOTS:
        if len(_ROOTS) > 12:
            _ROOTS.clear()
        _ROOTS[count] = coherence_root(count, device)
    noise = torch.view_as_complex(torch.randn(batch, count, 4, 2, device=device, generator=generator))
    mixed = torch.einsum("fmn,bfn->bfm", _ROOTS[count], noise)
    return torch.fft.irfft(mixed.transpose(1, 2), n=samples) * math.sqrt(samples / 2)


def _images(scene: Scene, chance: np.random.Generator):
    """Мнимые источники не дальше 75 мс: где, во сколько раз тише, сколько отражений, как отражён."""
    length, width, height = scene.size
    volume = length * width * height
    surface = 2 * (length * width + length * height + width * height)
    absorb = min(0.161 * volume / (surface * scene.t60), 0.95)
    keeps = np.sqrt(1 - np.clip(absorb * chance.uniform(0.5, 1.6, 6), 0.02, 0.97))  # ковёр, окно, шторы - стены разные
    reach = SOUND_M_S * (EARLY_S + FADE_S)
    counts = [int(np.ceil(reach / (2 * side))) + 1 for side in scene.size]
    grids = np.meshgrid(*[np.arange(-n, n + 1) for n in counts], [0, 1], [0, 1], [0, 1], indexing="ij")
    whole = np.stack(grids, -1).reshape(-1, 6)
    orders, flips = whole[:, :3], whole[:, 3:]
    places = (1 - 2 * flips) * scene.source + 2 * orders * scene.size
    low, high = np.abs(orders - flips), np.abs(orders)
    gains = np.prod(keeps[0::2] ** low * keeps[1::2] ** high, axis=1)
    bounces = low.sum(1) + high.sum(1)
    near = np.linalg.norm(places[:, None] - scene.stops[None], axis=2).min(1) < reach
    places, gains, bounces, flips = places[near], gains[near], bounces[near], flips[near]
    places = places + chance.normal(0, 0.04, places.shape) * (bounces > 0)[:, None]
    gains = gains * np.where(bounces > 0, (1 - scene.scatter) ** (0.5 * bounces), 1.0)
    return places, gains, bounces, flips


def _microphones(scene: Scene) -> np.ndarray:
    """Где стоят микрофоны на каждой остановке: ``[остановка * 4, 3]``."""
    cos, sin = np.cos(scene.yaws)[:, None], np.sin(scene.yaws)[:, None]
    x = scene.stops[:, 0:1] + cos * MICS[None, :, 0] - sin * MICS[None, :, 1]
    y = scene.stops[:, 1:2] + sin * MICS[None, :, 0] + cos * MICS[None, :, 1]
    return np.stack([x, y, np.repeat(scene.stops[:, 2:3], 4, axis=1)], -1).reshape(-1, 3)


def responses(scene: Scene, device, generator, chance: np.random.Generator) -> torch.Tensor:
    """Отклик комнаты у каждого микрофона каждой остановки: ``[остановка, 4, отсчёты]``."""
    places, gains, bounces, flips = _images(scene, chance)

    def on_card(values):
        return torch.tensor(values, dtype=torch.float32, device=device)

    away = on_card(_microphones(scene)[:, None] - places[None])
    path = away.norm(dim=2).clamp_min(0.05)
    strength = on_card(gains)[None] / (4 * math.pi * path)
    if scene.facing is not None:
        toward = (away / path[..., None] * on_card((1 - 2 * flips) * scene.facing)[None]).sum(2)
        strength = strength * (0.62 + 0.38 * toward)  # назад человек говорит на 12 дБ тише, чем вперёд
    direct = torch.tensor(bounces == 0, device=device)
    strength = torch.where(direct[None], strength * 10 ** (scene.direct_db / 20), strength)
    arrive = path / SOUND_M_S
    strength = strength * (0.5 + 0.5 * torch.cos(math.pi * ((arrive - EARLY_S) / FADE_S).clamp(0, 1)))

    size = 2048
    freqs = torch.fft.rfftfreq(size, 1 / RATE, device=device)
    dull = torch.exp(-on_card(bounces)[:, None] * 0.05 * (freqs[None] / 4000) ** 1.5).to(torch.complex64)
    spectrum = torch.zeros(len(strength), len(freqs), dtype=torch.complex64, device=device)
    for begin in range(0, len(strength), 8):
        part = slice(begin, begin + 8)
        turns = torch.exp(arrive[part][..., None] * (-2j * math.pi * freqs))
        spectrum[part] = torch.einsum("mi,mif,if->mf", strength[part].to(torch.complex64), turns, dull)

    stops = len(scene.stops)
    samples = math.ceil(max(scene.t60 * 0.9, 0.12) * RATE / 1024) * 1024
    when = torch.arange(samples, device=device) / RATE
    energy = SOUND_M_S / (4 * math.pi * np.prod(scene.size)) * torch.exp(-13.8 * when / scene.t60) / RATE
    late = 0.5 - 0.5 * torch.cos(math.pi * ((when - EARLY_S) / FADE_S).clamp(0, 1))
    haze = scene.scatter * (when > float(arrive[:, direct].min()) + 0.004)
    tail = diffuse(stops, samples, device, generator) * torch.sqrt(energy * (haze * (1 - late) + late))
    out = torch.zeros(stops, 4, max(size, samples), device=device)
    out[..., :size] += torch.fft.irfft(spectrum, n=size).view(stops, 4, size)
    out[..., :samples] += tail
    return out


def hear(scene: Scene, sounds: np.ndarray, device, generator, chance: np.random.Generator) -> np.ndarray:
    """Что записали микрофоны, если на остановке ``n`` звучало ``sounds[n]``: ``[остановка, 4, отсчёты]``."""
    room = responses(scene, device, generator, chance)
    dry = torch.tensor(sounds, dtype=torch.float32, device=device)
    samples = dry.shape[1]
    size = next_fast_len(samples + room.shape[2], real=True)
    size += size % 2
    wet = torch.fft.irfft(torch.fft.rfft(dry, n=size)[:, None] * torch.fft.rfft(room, n=size), n=size)[..., :samples]
    loud = wet.unfold(2, 512, 512).square().mean(3).mean(1).flatten().sort(descending=True).values
    level = loud[: max(len(loud) // 10, 1)].mean().sqrt()
    freqs = torch.fft.rfftfreq(samples, 1 / RATE, device=device)
    around = torch.fft.rfft(diffuse(len(scene.stops), samples, device, generator))
    around = torch.fft.irfft(around * (1 + freqs / 120.0) ** -float(chance.uniform(0.4, 1.0)), n=samples)
    around = around / around.std() * level * 10 ** (-scene.snr_db / 20)
    itself = torch.randn(wet.shape, device=device, generator=generator) * level * 10 ** (-(scene.snr_db + 12) / 20)
    uneven = torch.tensor(10 ** (chance.normal(0, 0.5, 4) / 20), dtype=torch.float32, device=device)
    mixed = (wet + around + itself) * uneven[None, :, None]
    return (0.5 * mixed / mixed.abs().max().clamp_min(1e-9)).cpu().numpy()


def _place_of(kind: str, size: np.ndarray, chance: np.random.Generator) -> np.ndarray:
    """Где бывает такой звук: человек - на своих ногах, датчик дыма - на потолке, остальное - у стен и на полу."""
    if kind in ("speech", "chirp"):
        x, y = chance.uniform(0.25, size[0] - 0.25), chance.uniform(0.25, size[1] - 0.25)
        return np.array([x, y, chance.uniform(0.9, 1.75) if kind == "speech" else size[2] - 0.05])
    source = np.array([chance.uniform(0.08, size[0] - 0.08), chance.uniform(0.08, size[1] - 0.08), chance.uniform(0.05, 1.1)])
    if chance.random() < 0.6:
        axis = int(chance.integers(2))
        source[axis] = chance.choice([0.12, size[axis] - 0.12])
    return source


def scene_of(kind: str, chance: np.random.Generator, hidden: float = 0.2) -> Scene:
    """Случайная комната квартиры, место звука и сетка мест через 75 см, где робот может встать."""
    size = np.array([chance.uniform(2.6, 6.5), chance.uniform(2.4, 5.0), chance.uniform(2.45, 2.9)])
    source = _place_of(kind, size, chance)
    stops = [
        [x + chance.normal(0, 0.05), y + chance.normal(0, 0.05), MIC_HEIGHT]
        for x in np.arange(0.4, size[0] - 0.35, 0.75)
        for y in np.arange(0.4, size[1] - 0.35, 0.75)
        if math.dist((x, y), source[:2]) > 0.45
    ]
    chance.shuffle(stops)
    facing = None
    if kind == "speech":
        look = np.array(stops[0]) - source if chance.random() < 0.6 else chance.normal(0, 1, 3)
        look[2] *= 0.3
        facing = look / np.linalg.norm(look)
    return Scene(
        size=size,
        t60=float(np.clip(chance.lognormal(math.log(0.45), 0.35), 0.2, 1.1)),
        source=source,
        stops=np.array(stops[:14]),
        yaws=np.zeros(min(len(stops), 14)),
        direct_db=float(-chance.uniform(4, 14)) if chance.random() < hidden else 0.0,
        facing=facing,
        snr_db=float(chance.uniform(3, 25)),
        scatter=float(chance.uniform(0.15, 0.5)),
    )
