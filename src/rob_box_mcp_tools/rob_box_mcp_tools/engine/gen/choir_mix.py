"""Сведение хора (#5542): записи голосов Химеры → готовый звук. Только числа: без ROS, процессов и файлов.

План хора (``rob_box_music.arrange.choir``) говорит, где, насколько громко и с какой стороны звучит каждая партия;
здесь — уровни по слышимой громкости, низ баса и бочки, перегруз «гитар», комната или зал, общий уровень.
"""

from __future__ import annotations

from fractions import Fraction
from typing import Callable, Dict, List, Mapping, Tuple

import numpy as np
from scipy.signal import butter, fftconvolve, resample_poly, sosfilt

from rob_box_music.arrange.choir import ChoirPlan
from rob_box_music.arrange.choir_beat import bar_seconds
from rob_box_music.render.chimera import BEAT_LEAD_S, VOICE_LEAD_S, VoiceJob, beat_job, clip_job

RATE = 48000
START_S = 0.35  # тишина до первой доли
TAIL_S = 2.2  # после последнего такта
FADE_S = 1.2
LEVEL = 0.1  # громкость партии при 0 дБ
PEAK = 0.89
#: Солист «поёт», когда он громче этой доли своей громкости; окно, по которому это видно, и плавность, секунды.
SINGS, SINGS_WINDOW_S, SINGS_GLIDE_S = 0.25, 0.04, 0.1
#: Ниже этой частоты под солистом ничего не тише: слов там нет, а бас и бочка держат песню.
UNDER_LOW_HZ = 150
#: Подъём низа баса (до 170 Гц) и бочки (до 110 Гц), разгон усилителя «гитар», дБ — раскладка, принятая хозяином 23.12.
BASS_SHELF_DB, KICK_SHELF_DB, DRIVE_DB = 9.0, 7.0, 19.0
GAINS_DB = {"guitar_voice": -8.0, "amp": -2.0, "bass": 0.0, "lead": 3.0, "voices": 0.5, "kit": 6.0, "hats": 5.0}
#: Слог вступает позже ноты: насколько раньше ставить запись, секунды.
NUDGE_S = {"amp": -0.020, "amp_left": -0.020, "amp_right": -0.020, "bass": -0.010, "voices": -0.015, "lead": -0.003}
#: Партия «гитар» → панорама чистого голоса, доля в левом и правом усилителе.
AMPS = {"amp": (0.0, 1.0, 1.0), "amp_left": (-0.7, 1.0, 0.35), "amp_right": (0.7, 0.35, 1.0)}

Sound = np.ndarray


def band_pass(signal: Sound, low: float, high: float, order: int = 2) -> Sound:
    return sosfilt(butter(order, [low, high], "bandpass", fs=RATE, output="sos"), signal, axis=0)


def shelf_low(signal: Sound, corner: float, gain_db: float) -> Sound:
    """Подъём низа: полоса до ``corner`` добавляется к сигналу."""
    low = sosfilt(butter(1, corner, "lowpass", fs=RATE, output="sos"), signal, axis=0)
    return signal + low * (10 ** (gain_db / 20) - 1)


def running_mean(signal: Sound, width: int) -> Sound:
    """Среднее по окну ``width`` отсчётов вокруг каждого."""
    total = np.cumsum(np.concatenate([np.zeros(1), signal]))
    edges = np.arange(len(signal))
    first, last = np.maximum(edges - width // 2, 0), np.minimum(edges + width - width // 2, len(signal))
    return (total[last] - total[first]) / width


def loudness(signal: Sound) -> float:
    """RMS по звучащим окнам в 50 мс: паузы партии громкость не занижают."""
    size = RATE // 20
    frames = signal[: len(signal) // size * size].reshape(-1, size)
    power = (frames ** 2).mean(axis=1) if len(frames) else np.zeros(1)
    active = power[power > power.max() * 0.02]
    return float(np.sqrt(active.mean())) if len(active) else 0.0


def untint(signal: Sound, tint: float) -> Sound:
    """Вернуть высоту и темп «другого певца»: растянуть запись в ``2^(tint/12)`` раз."""
    if not tint:
        return signal
    ratio = Fraction(2 ** (tint / 12)).limit_denominator(1000)  # промах — до 3 мс на минуту записи
    return resample_poly(signal, ratio.numerator, ratio.denominator)


def amplifier(signal: Sound, drive_db: float) -> Sound:
    """Гитарный усилитель: срез низа, перегруз, кабинет с подъёмом 2–4 кГц; уровень — единица."""
    pushed = band_pass(signal / max(loudness(signal), 1e-9), 120, 8000) * 10 ** (drive_db / 20)
    crushed = band_pass(np.tanh(pushed + 0.18) - np.tanh(0.18), 95, 5600)
    cabinet = crushed + 1.3 * band_pass(crushed, 1900, 4200, 1)
    return cabinet / max(loudness(cabinet), 1e-9)


def space(seconds: float, decay: float, band: Tuple[float, float], early: Tuple[Tuple[float, float], ...],
          seed: int) -> Sound:
    """Импульс помещения: ранние отражения и шумовой хвост, спад 60 дБ за ``decay`` секунд."""
    rng = np.random.default_rng(seed)
    size = int(seconds * RATE)
    axis = np.arange(size) / RATE
    impulse = np.zeros((size, 2))
    for channel in range(2):
        noise = rng.standard_normal(size) * 10 ** (-3 * axis / decay)
        noise[: int((early[0][0] - 0.001) * RATE)] = 0
        for delay, gain in early:
            noise[int((delay + 0.0017 * channel) * RATE)] += gain
        impulse[:, channel] = noise
    impulse = sosfilt(butter(2, band, "bandpass", fs=RATE, output="sos"), impulse, axis=0)
    return impulse / np.sqrt((impulse ** 2).sum(axis=0))


def room() -> Sound:
    return space(1.0, 0.75, (180, 6500), ((0.013, 7.0), (0.021, 6.0), (0.034, 5.0), (0.052, 3.5)), 1991)


def hall() -> Sound:
    return space(2.6, 2.4, (150, 5200), ((0.029, 8.0), (0.047, 6.5), (0.071, 5.0), (0.103, 4.0)), 1791)


class Desk:
    """Микшер: дорожки складываются в шины, у каждой шины сухой звук и посыл в помещение."""

    def __init__(self, seconds: float) -> None:
        self.size = int(seconds * RATE)
        self.buses: Dict[str, Tuple[Sound, Sound]] = {}

    def spot(self, signal: Sound, at_s: float) -> Tuple[int, Sound]:
        """Отсчёт, с которого ложится запись, и то, что от неё помещается."""
        first = int(round(at_s * RATE))
        if first < 0:
            signal, first = signal[-first:], 0
        return first, signal[: max(0, self.size - first)]

    def add(self, bus: str, signal: Sound, at_s: float, pan: float, wet: float) -> None:
        first, signal = self.spot(signal, at_s)
        angle = (pan + 1) * np.pi / 4
        stereo = np.stack([signal * np.cos(angle), signal * np.sin(angle)], axis=1)
        dry, send = self.buses.setdefault(bus, (np.zeros((self.size, 2)), np.zeros((self.size, 2))))
        dry[first: first + len(signal)] += stereo
        send[first: first + len(signal)] += stereo * wet

    def under_lead(self, quieter: Mapping[str, float], until_s: float) -> None:
        """Пока поёт солист, шины ``quieter`` выше низа тише на столько дБ; в паузах — полный голос."""
        lead = self.buses["lead"][0].sum(axis=1)
        level = np.sqrt(np.maximum(running_mean(lead ** 2, int(SINGS_WINDOW_S * RATE)), 0)) / max(loudness(lead), 1e-9)
        sings = np.clip(level / SINGS, 0, 1)
        sings[int(until_s * RATE):] = 0
        sings = running_mean(sings, int(SINGS_GLIDE_S * RATE))
        for bus in quieter.keys() & self.buses.keys():
            gain = (10 ** (-quieter[bus] * sings / 20))[:, None]
            lows = [sosfilt(butter(2, UNDER_LOW_HZ, "lowpass", fs=RATE, output="sos"), lane, axis=0)
                    for lane in self.buses[bus]]
            self.buses[bus] = tuple(low + (lane - low) * gain for low, lane in zip(lows, self.buses[bus]))

    def master(self, impulse: Sound, wet_gain: float, push: float) -> Sound:
        """Шины с их уровнями, помещение, мягкий потолок и спад в конце."""
        dry, send = np.zeros((self.size, 2)), np.zeros((self.size, 2))
        for bus, (bus_dry, bus_send) in self.buses.items():
            gain = 10 ** (GAINS_DB[bus] / 20)
            dry += bus_dry * gain
            send += bus_send * gain
        for side in range(2):
            dry[:, side] += wet_gain * fftconvolve(send[:, side], impulse[:, side])[: self.size]
        out = sosfilt(butter(2, 38, "highpass", fs=RATE, output="sos"), dry, axis=0)
        out = np.tanh(out / max(np.percentile(np.abs(out), 99.6), 1e-9) * push)
        tail = int(FADE_S * RATE)
        out[-tail:] *= np.linspace(1, 0, tail)[:, None] ** 2
        return out * (PEAK / max(np.abs(out).max(), 1e-9))


def first_bar_s(plan: ChoirPlan) -> float:
    """Секунда записи, с которой начинается первый такт: до него — тишина и затакт."""
    return START_S + plan.lead_in * 60.0 / plan.song.bpm


def _voices(desk: Desk, plan: ChoirPlan, take: Callable[[VoiceJob], Sound]) -> None:
    beat_s, start_s = 60.0 / plan.song.bpm, first_bar_s(plan)
    amps = {-0.75: np.zeros(desk.size), 0.75: np.zeros(desk.size)}
    ready: Dict[str, Sound] = {}
    for voice in plan.voices:
        job = clip_job(voice.clip, plan.song.bpm)
        if job.key not in ready:
            sound = untint(take(job), voice.clip.tint)
            ready[job.key] = sound / max(loudness(sound), 1e-9) * LEVEL
        signal = ready[job.key] * 10 ** (voice.level_db / 20)
        at_s = start_s + voice.at * beat_s - VOICE_LEAD_S + NUDGE_S[voice.group]
        if voice.group in AMPS:
            pan, *shares = AMPS[voice.group]
            first, piece = desk.spot(signal, at_s)
            for lane, share in zip(amps.values(), shares):
                lane[first: first + len(piece)] += piece * share
            desk.add("guitar_voice", signal, at_s, pan, 0.1)
        elif voice.group == "bass":
            desk.add("bass", shelf_low(signal, 170, BASS_SHELF_DB), at_s, voice.pan, voice.wet)
        elif voice.group == "lead":
            desk.add("lead", band_pass(signal, 120, 16000, 1), at_s, voice.pan, voice.wet)
        else:
            desk.add("voices", signal, at_s, voice.pan, voice.wet)
    for pan, lane in amps.items():
        reference = loudness(lane)
        if not reference:
            continue
        gate = np.clip(np.sqrt(np.maximum(running_mean(lane ** 2, 1440), 0)) / (reference * 0.12), 0, 1)
        desk.add("amp", amplifier(lane, DRIVE_DB) * reference * gate, 0.0, pan, 0.1)


def _beats(desk: Desk, plan: ChoirPlan, take: Callable[[VoiceJob], Sound]) -> None:
    bar_s, start_s = bar_seconds(plan.song), first_bar_s(plan)
    for kind, column, pan in (("kit", 1, 0.0), ("hats", 2, 0.25)):
        lane = np.zeros(desk.size)
        for beat in plan.beats:
            if beat.kind == kind:
                first, piece = desk.spot(take(beat_job(beat, plan.song)), start_s + beat.bar * bar_s - BEAT_LEAD_S)
                lane[first: first + len(piece)] += piece
        if kind == "kit":
            lane = shelf_low(lane, 110, KICK_SHELF_DB)
        level = loudness(lane)
        if level:
            gain = LEVEL / level * _beat_gain(plan, column, desk.size, bar_s)
            desk.add(kind, lane * gain, 0.0, pan, 0.09)


def _beat_gain(plan: ChoirPlan, column: int, size: int, bar_s: float) -> Sound:
    """Громкость битбокса ступенями по кускам, переходы — 15 мс."""
    gain = np.zeros(size)
    for point in plan.beat_levels:
        first = int((first_bar_s(plan) + point[0] * bar_s - 0.06) * RATE)
        gain[max(first, 0):] = 10 ** (point[column] / 20)
    return running_mean(gain, int(0.015 * RATE))


def seconds_of(plan: ChoirPlan) -> float:
    return START_S + plan.beats_total * 60.0 / plan.song.bpm + TAIL_S


def mix_choir(plan: ChoirPlan, take: Callable[[VoiceJob], Sound]) -> Sound:
    """План и записи движка (``take`` отдаёт моно 48 кГц) → стерео, пик :data:`PEAK`. Без битбокса — зал."""
    desk = Desk(seconds_of(plan))
    _voices(desk, plan, take)
    _beats(desk, plan, take)
    if plan.under_lead:
        desk.under_lead(dict(plan.under_lead), first_bar_s(plan) + plan.bars * bar_seconds(plan.song))
    if plan.beats:
        return desk.master(room(), 1.0, 0.95)
    return desk.master(hall(), 2.2, 0.8)


__all__: List[str] = ["RATE", "Desk", "loudness", "mix_choir", "seconds_of", "untint"]
