"""Откуда звук и сколько его: направление и громкость по четырём сырым микрофонам ReSpeaker.

Свой угол у ReSpeaker есть (``/audio/direction``), но в комнате он гуляет: к микрофонам приходит и звук, и его
отражения от стен. Здесь угол считается по-другому, для двух родов звука отдельно:

* **отрывистый** - речь, писк, капля, стук. Верим только первому приходу: мгновениям, когда звук громче и фона, и
  собственного эха. Отражения приходят позже и не считаются. Лидар тоже щёлкает, и громко, но приходит к микрофонам всегда
  одинаково: его из громкости вычитаем, иначе в пустой комнате робот показывает сам на себя;
* **ровный** - вода, вентилятор, холодильник. Первого прихода у него нет, зато есть постоянство: из среднего за отрезок
  вычитаем шум самого робота (лидар и вентиляторы рядом с микрофонами громче чужого холодильника).

Ответ - не угол, а вероятность каждого угла. Такие ответы с разных мест складываются в точку на карте
(``rob_box_mcp_tools.core.sound_place``): отражения с разных мест показывают кто куда, а источник - всегда на себя.

Наружу уходят только числа. Звук здесь не пишется и не передаётся.

Числа :data:`BURST` и :data:`STEADY` подобраны на смоделированных комнатах и проверены на записях RealMAN
(``docs/research/2026-12-31-where-is-the-sound.md``).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache
from typing import Optional, Tuple

import numpy as np

RATE = 16000
SOUND_M_S = 343.0
#: Где на плате ReSpeaker Mic Array v2.0 стоят микрофоны каналов 1-4 шестиканальной прошивки, метры от середины.
MICROPHONES = ((-0.032, 0.0), (0.0, -0.032), (0.032, 0.0), (0.0, 0.032))
#: Сырые микрофоны в захвате шестиканальной прошивки (0 - обработанный голос, 5 - то, что играет сам робот).
RAW_CHANNELS = (1, 2, 3, 4)
#: На сколько частей делится круг: шаг два градуса.
ANGLES = 180

#: Кадр 16 мс, шаг 4 мс: короткий кадр ловит первый приход раньше отражений.
FRAME = 256
HOP = 64
#: Через сколько шагов уже отзвучавшее считается эхом (8 мс) и во сколько раз надо быть громче него.
ECHO_AFTER = 2
ECHO_TIMES = 4.0
#: За сколько секунд эхо в комнате стихает на 60 дБ. Точное число не важно: проверено на комнатах от 0,2 до 1,1 с.
ECHO_FADE_S = 0.45
#: Во сколько раз звук должен быть громче фона, чтобы отсчёту верить: шум сам по себе изредка вспыхивает вшестеро. Второе
#: число - когда своё уже вычтено: остаток вспыхивает чаще, и слабый намёк на лидар увёл бы поиск звука.
OVER_FLOOR, OVER_REST = 8.0, 16.0
#: Остаток своего шума не тише этой доли всего: без дна деление на почти ноль кричало бы о любом шорохе.
LEAST_OWN = 1e-2
#: У ровного шума пятая часть отсчётов тише этой доли среднего: по ней фон виден и сквозь речь.
QUIET_FIFTH = 0.223
BURST_HZ = (300.0, 7000.0)
STEADY_HZ = (200.0, 6000.0)
#: Свой шум со временем плывёт: ровный звук должен быть громче этой доли собственного, иначе это он сам.
OWN_DRIFT = 0.5
#: Источник выше или ниже микрофонов: сдвиги меньше в косинус наклона. Берём лучший из этих, градусы.
TILTS = (0.0, 25.0, 50.0)

_PAIRS = ((0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3))
_FIRST = [first for first, _ in _PAIRS]
_SECOND = [second for _, second in _PAIRS]
_TINY = 1e-12


@dataclass(frozen=True)
class Belief:
    """Как согласие сдвигов фаз превращается в вероятность угла."""

    sharp: float  # насколько крут горб
    enough: float  # сколько отсчётов нужно, чтобы верить в полную силу
    doubt: float  # доля «ничего не понял», поровну на все углы


BURST = Belief(sharp=60.0, enough=50.0, doubt=0.04)
STEADY = Belief(sharp=40.0, enough=80.0, doubt=0.05)


@dataclass(frozen=True)
class OwnNoise:
    """Шум самого робота, снятый в тишине: мощность у каждого микрофона и взаимные спектры пар."""

    each: np.ndarray  # [микрофон, частота]
    pairs: np.ndarray  # [пара, частота]

    @property
    def power(self) -> np.ndarray:
        """Мощность в среднем по микрофонам, [частота]."""
        return self.each.mean(axis=0)

    @property
    def together(self) -> np.ndarray:
        """Как он приходит ко всем микрофонам сразу: [частота, микрофон, микрофон]."""
        count, size = self.each.shape
        out = np.zeros((size, count, count), np.complex128)
        out[:, range(count), range(count)] = self.each.T
        out[:, _FIRST, _SECOND] = self.pairs.T
        out[:, _SECOND, _FIRST] = self.pairs.conj().T
        return out


@dataclass(frozen=True)
class Heard:
    """Что услышано за отрезок."""

    angles: np.ndarray  # вероятность каждого угла в осях платы, сумма 1
    level_dba: float  # громкость относительно полной шкалы микрофона, дБА (меньше нуля)

    @property
    def angle_deg(self) -> float:
        """Самый вероятный угол в осях платы, 0..360."""
        return float(self.angles.argmax()) * 360.0 / len(self.angles)

    @property
    def sure(self) -> float:
        """Вероятность, что источник в пределах 10 градусов от :attr:`angle_deg`."""
        near = np.arange(-5, 6) + int(self.angles.argmax())
        return float(self.angles[near % len(self.angles)].sum())


def _frequencies() -> np.ndarray:
    return np.fft.rfftfreq(FRAME, 1.0 / RATE)


@lru_cache(maxsize=1)
def _steering() -> np.ndarray:
    """Какими были бы сдвиги фаз пар, приди звук отсюда: [наклон, угол, пара, частота]."""
    turn = np.arange(ANGLES) * 2 * math.pi / ANGLES
    toward = np.stack([np.cos(turn), np.sin(turn)], axis=1)
    arrive = -(toward @ np.array(MICROPHONES).T) / SOUND_M_S  # кто ближе к источнику, тот слышит раньше
    apart = arrive[:, _FIRST] - arrive[:, _SECOND]
    tilted = np.cos(np.radians(TILTS))[:, None, None] * apart[None]
    return np.exp(2j * math.pi * _frequencies() * tilted[..., None]).astype(np.complex64)


def spectra_of(clip: np.ndarray, hop: int = HOP, frame: int = FRAME) -> np.ndarray:
    """Спектры кадров по ``frame`` отсчётов через ``hop``: [микрофон, кадр, частота]."""
    if clip.ndim != 2 or clip.shape[1] != len(MICROPHONES):
        raise ValueError(f"нужны отсчёты четырёх микрофонов, пришло {clip.shape}")
    if len(clip) < frame * 4:
        raise ValueError(f"отрезок короче {frame * 4} отсчётов")
    sound = clip.T.astype(np.float32)
    if np.issubdtype(clip.dtype, np.integer):
        sound = sound / 32768.0
    frames = np.lib.stride_tricks.sliding_window_view(sound, frame, axis=1)[:, ::hop]
    return np.fft.rfft(frames * np.hanning(frame + 1)[:-1].astype(np.float32), axis=2)


def _agreement(pairs: np.ndarray, weight: np.ndarray) -> np.ndarray:
    """Насколько сдвиги фаз согласны с каждым углом, -1..1."""
    score = np.einsum("pf,tapf->ta", pairs, _steering(), optimize=True).real
    return score.max(axis=0) / (max(float(weight.sum()), _TINY) * len(_PAIRS))


def _believe(agreement: np.ndarray, evidence: float, belief: Belief) -> np.ndarray:
    """Согласие и число отсчётов за ним - в вероятность каждого угла."""
    sharp = belief.sharp * min(evidence / belief.enough, 1.0)
    share = np.exp(sharp * (agreement - agreement.max()))
    return (1.0 - belief.doubt) * share / share.sum() + belief.doubt / len(share)


def _band(limits: Tuple[float, float]) -> np.ndarray:
    freqs = _frequencies()
    return (freqs >= limits[0]) & (freqs <= limits[1])


def _beside(spectra: np.ndarray, own: OwnNoise) -> np.ndarray:
    """Громкость каждого отсчёта без главного, что шумит на самом роботе: [кадр, частота]; остаток своего шума - единица."""
    loud, ways = np.linalg.eigh(own.together)
    rest = ways[:, :, :-1].conj().transpose(0, 2, 1) @ spectra.transpose(2, 0, 1)  # [частота, чем ещё приходит, кадр]
    usual = np.maximum(loud[:, :-1], LEAST_OWN * loud.mean(axis=1, keepdims=True)) + _TINY
    return (np.square(np.abs(rest)) / usual[:, :, None]).mean(axis=1).T


def _burst(spectra: np.ndarray, own: Optional[OwnNoise]) -> np.ndarray:
    """Отрывистый звук: сдвиги фаз только в мгновения первого прихода."""
    power = (np.square(np.abs(spectra)).mean(axis=0) if own is None else _beside(spectra, own)) + _TINY
    floor = np.quantile(power[::4], 0.2, axis=0) / QUIET_FIFTH
    if own is not None:
        floor = np.maximum(floor, 1.0)
    # эхо: самое громкое из прошлого, стихающее по прямой в децибелах; считается одним проходом
    fade = 13.8 * HOP / RATE / ECHO_FADE_S * np.arange(len(power))[:, None]
    past = np.maximum.accumulate(np.log(power) + fade, axis=0)
    echo = np.zeros_like(power)
    echo[ECHO_AFTER:] = np.exp(past[:-ECHO_AFTER] - fade[ECHO_AFTER:])
    over = OVER_FLOOR if own is None else OVER_REST
    fresh = np.clip(1.0 - ECHO_TIMES * echo / power, 0.0, None) * np.clip(1.0 - over * floor / power, 0.0, None)
    fresh = fresh * _band(BURST_HZ)
    phases = spectra / (np.abs(spectra) + _TINY)
    pairs = np.einsum("ptf,ptf,tf->pf", phases[_FIRST], phases[_SECOND].conj(), fresh, optimize=True)
    return _believe(_agreement(pairs, fresh), float(fresh.sum()), BURST)


def own_noise(clip: np.ndarray, frame: int = FRAME) -> OwnNoise:
    """Шум самого робота: отрезок (от десятка секунд), снятый стоя в тишине. ``frame`` - каким кадром его потом вычитать."""
    spectra = spectra_of(clip, frame // 4, frame)
    return OwnNoise(
        each=np.square(np.abs(spectra)).mean(axis=1),
        pairs=np.einsum("ptf,ptf->pf", spectra[_FIRST], spectra[_SECOND].conj()) / spectra.shape[1],
    )


def _steady(spectra: np.ndarray, own: OwnNoise) -> np.ndarray:
    """Ровный звук: среднее за отрезок без шума самого робота."""
    power = np.square(np.abs(spectra)).mean(axis=(0, 1))
    rest = np.einsum("ptf,ptf->pf", spectra[_FIRST], spectra[_SECOND].conj()) / spectra.shape[1] - own.pairs
    left = power - own.power
    weight = (
        np.clip(left - OWN_DRIFT * own.power, 0.0, None) / (np.abs(left) + 2.0 * own.power + _TINY) * _band(STEADY_HZ)
    )
    pairs = rest / (np.abs(rest) + _TINY) * weight
    return _believe(_agreement(pairs, weight), float(weight.sum()), STEADY)


def _a_weighting(freqs: np.ndarray) -> np.ndarray:
    """Множитель мощности шкалы А: низкие ухо слышит хуже."""
    squared = np.square(np.maximum(freqs, 1.0))
    gain = (12194.0**2 * squared**2) / (
        (squared + 20.6**2) * np.sqrt((squared + 107.7**2) * (squared + 737.9**2)) * (squared + 12194.0**2)
    )
    return np.square(gain * 1.2589)


def _level_dba(clip: np.ndarray) -> float:
    """Громкость отрезка по шкале А относительно полной шкалы микрофона."""
    sound = clip.astype(np.float32)
    if np.issubdtype(clip.dtype, np.integer):
        sound = sound / 32768.0
    size = 4096 if len(sound) >= 4096 else len(sound)
    usable = len(sound) // size * size
    frames = sound[:usable].T.reshape(sound.shape[1], -1, size)
    frames = frames - frames.mean(axis=2, keepdims=True)
    window = np.hanning(size).astype(np.float32)
    power = np.square(np.abs(np.fft.rfft(frames * window, axis=2))).mean(axis=(0, 1))
    power[1:] *= 2.0
    weighted = (power * _a_weighting(np.fft.rfftfreq(size, 1.0 / RATE))).sum() / size / np.square(window).sum()
    return 10.0 * math.log10(max(float(weighted), 1e-12))


def heard(clip: np.ndarray, own: Optional[OwnNoise] = None) -> Heard:
    """Откуда и насколько громко звучало за отрезок ``[отсчёты, 4]`` (:data:`RATE`, лучше четыре секунды).

    ``own`` - шум самого робота (:func:`own_noise`). Без него ровный звук не ищется: ближе всех к микрофонам стоит
    лидар, и робот нашёл бы сам себя.
    """
    spectra = spectra_of(clip)
    angles = _burst(spectra, own)
    if own is not None:
        angles = angles * _steady(spectra, own)
        angles = angles / angles.sum()
    return Heard(angles=angles, level_dba=_level_dba(clip))
