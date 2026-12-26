"""Сведение хора и битбокса (#5542): записи голосов Химеры → готовый звук. Только числа: без ROS, процессов и файлов.

План хора (``rob_box_music.arrange.choir``) говорит, где, насколько громко и с какой стороны звучит каждая партия;
здесь — уровни по слышимой громкости, низ баса и бочки, перегруз «гитар», комната или зал, общий уровень.
"""

from __future__ import annotations

from fractions import Fraction
from typing import Callable, Dict, List, Mapping, Tuple

import numpy as np
from scipy.signal import butter, fftconvolve, resample_poly, sosfilt, sosfiltfilt

from rob_box_music.arrange.choir import Beat, ChoirPlan, HitGain
from rob_box_music.arrange.choir_beat import bar_seconds
from rob_box_music.render.chimera import BEAT_LEAD_S, VOICE_LEAD_S, VoiceJob, beat_job, clip_job
from rob_box_music.render.creatures import Speed

RATE = 48000
START_S = 0.35  # тишина до первой доли
TAIL_S = 2.2  # после последнего такта
FADE_S = 1.2
LEVEL = 0.1  # громкость партии при 0 дБ
PEAK = 0.89
#: То же у битбокса: щелчки языком острые, и при смене частоты их пики вырастают на 3 дБ.
HITS_PEAK = 0.7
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
#: Громкость отдельных ударов (``Beat.gains``): граница низа и верха, насколько раньше удара она меняется — у губ и
#: языка есть замах, — и как плавно.
HIT_LOW_HZ, HIT_AHEAD_S, HIT_GLIDE_S = 150, 0.02, 0.004
#: Петля начинается чуть раньше первой доли: край повтора приходится на замах, а не на сам удар бочки.
LOOP_LEAD_S = 0.01
#: Зал и сколько от обычного достаётся солисту. Замер 26.12 на пяти народных песнях: с сухим солистом слова слышно на
#: 0,26–0,47 лучше (правдоподобие whisper turbo на знак) — как если бы зал убрали больше чем вдвое, а хору он оставлен.
HALL_WET, HALL_LEAD = 2.2, 0.35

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


def at_speed(signal: Sound, speed: Speed) -> Sound:
    """Запись, которую играют с переменной скоростью: ``(с какой секунды песни, во сколько раз)``; пусто — как есть.
    Скорости меньше единицы, поэтому выше слышимого ничего не заворачивается."""
    if not speed:
        return signal
    begins, rates = (np.array(column) for column in zip(*speed))
    heard = begins[0] + (np.diff(begins) * rates[:-1]).sum()  # секунд записи до последней смены скорости
    size = int((begins[-1] + max(0.0, len(signal) / RATE - heard) / rates[-1]) * RATE)
    pace = np.concatenate([[1.0], rates])[np.searchsorted(begins, np.arange(size) / RATE, side="right")]
    places = np.cumsum(pace) - pace
    return np.interp(places[places < len(signal)], np.arange(len(signal)), signal)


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

    def summed(self, impulse: Sound, wet_gain: float) -> Sound:
        """Шины с их уровнями и помещение."""
        dry, send = np.zeros((self.size, 2)), np.zeros((self.size, 2))
        for bus, (bus_dry, bus_send) in self.buses.items():
            gain = 10 ** (GAINS_DB[bus] / 20)
            dry += bus_dry * gain
            send += bus_send * gain
        for side in range(2):
            dry[:, side] += wet_gain * fftconvolve(send[:, side], impulse[:, side])[: self.size]
        return sosfilt(butter(2, 38, "highpass", fs=RATE, output="sos"), dry, axis=0)

    def master(self, impulse: Sound, wet_gain: float, push: float, peak: float = PEAK) -> Sound:
        """Песня целиком: мягкий потолок и спад в конце."""
        return levelled(self.summed(impulse, wet_gain), push, peak, FADE_S)

    def drier(self, bus: str, share: float) -> None:
        """Шине ``bus`` помещения достаётся только ``share`` от её посыла."""
        if bus in self.buses:
            dry, send = self.buses[bus]
            self.buses[bus] = (dry, send * share)


def levelled(sound: Sound, push: float, peak: float, fade_s: float = 0.0) -> Sound:
    """Мягкий потолок, спад последних ``fade_s`` секунд и общий уровень: пик — ``peak``."""
    out = np.tanh(sound / max(np.percentile(np.abs(sound), 99.6), 1e-9) * push)
    tail = int(fade_s * RATE)
    if tail:
        out[-tail:] *= np.linspace(1, 0, tail)[:, None] ** 2
    return out * (peak / max(np.abs(out).max(), 1e-9))


def ring(sound: Sound, first: int, size: int) -> Sound:
    """``size`` отсчётов с ``first`` по кругу: хвост после них звучит в начале, замах перед ними — в конце."""
    out = np.zeros((size, *sound.shape[1:]))
    for start in range(first % size - size if first % size else 0, len(sound), size):
        piece = sound[max(start, 0): start + size]
        at = max(-start, 0)
        out[at: at + len(piece)] += piece
    return out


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
            sound = untint(at_speed(take(job), job.speed), voice.clip.tint)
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


def hit_by_hit(record: Sound, beat: Beat, bar_s: float) -> Sound:
    """Такт битбокса, где у каждого удара своя громкость низа и верха (``Beat.gains``)."""
    lows, rest = np.ones(len(record)), np.ones(len(record))
    for step, gains in enumerate(beat.gains):
        begin = max(0, int((BEAT_LEAD_S + step * bar_s / beat.steps - HIT_AHEAD_S) * RATE))
        lows[begin:], rest[begin:] = (10 ** (gain / 20) for gain in gains)
    lows, rest = (running_mean(curve, int(HIT_GLIDE_S * RATE)) for curve in (lows, rest))
    low = sosfiltfilt(butter(2, HIT_LOW_HZ, "lowpass", fs=RATE, output="sos"), record)  # без сдвига фазы: делит начисто
    return low * lows + (record - low) * rest


def hits_apart(plan: ChoirPlan) -> bool:
    """У каждого удара своя громкость — это номер битбокса, а не хор под битбокс."""
    return any(beat.gains for beat in plan.beats)


def _beats(desk: Desk, plan: ChoirPlan, take: Callable[[VoiceJob], Sound]) -> None:
    bar_s, start_s = bar_seconds(plan.song), first_bar_s(plan)
    ready: Dict[Tuple[str, Tuple[HitGain, ...]], Sound] = {}
    for kind, column, pan in (("kit", 1, 0.0), ("hats", 2, 0.25)):
        lane = np.zeros(desk.size)
        for beat in plan.beats:
            if beat.kind != kind:
                continue
            job = beat_job(beat, plan.song)
            if (job.key, beat.gains) not in ready:
                ready[job.key, beat.gains] = hit_by_hit(take(job), beat, bar_s) if beat.gains else take(job)
            first, piece = desk.spot(ready[job.key, beat.gains], start_s + beat.bar * bar_s - BEAT_LEAD_S)
            lane[first: first + len(piece)] += piece
        if kind == "kit" and not hits_apart(plan):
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


def _sung(plan: ChoirPlan, take: Callable[[VoiceJob], Sound]) -> Desk:
    """Все партии плана на своих местах."""
    desk = Desk(seconds_of(plan))
    _voices(desk, plan, take)
    _beats(desk, plan, take)
    if plan.under_lead:
        desk.under_lead(dict(plan.under_lead), first_bar_s(plan) + plan.bars * bar_seconds(plan.song))
    return desk


def mix_loop(plan: ChoirPlan, take: Callable[[VoiceJob], Sound]) -> Sound:
    """Петля: ровно такты плана, повтор без шва — конец звучит в начале."""
    size = int(round(plan.bars * bar_seconds(plan.song) * RATE))
    whole = _sung(plan, take).summed(room(), 1.0)
    return levelled(ring(whole, int(round((first_bar_s(plan) - LOOP_LEAD_S) * RATE)), size), 0.95, HITS_PEAK)


def mix_choir(plan: ChoirPlan, take: Callable[[VoiceJob], Sound]) -> Sound:
    """План и записи движка (``take`` отдаёт моно 48 кГц) → стерео, пик :data:`PEAK`. Без битбокса — зал, а солист в
    нём ближе: в общем эхе тонут слова."""
    desk = _sung(plan, take)
    if plan.beats:
        return desk.master(room(), 1.0, 0.95, HITS_PEAK if hits_apart(plan) else PEAK)
    desk.drier("lead", HALL_LEAD)
    return desk.master(hall(), HALL_WET, 0.8)


__all__: List[str] = ["RATE", "Desk", "at_speed", "hit_by_hit", "loudness", "mix_choir", "mix_loop", "ring",
                      "seconds_of", "untint"]
