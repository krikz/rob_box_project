#!/usr/bin/env python3
"""Крики зверей режима «отвечай звуками» (ADR-0175 §1.2): пять коротких ответов голосом Химеры.

    python3 sound_pack/make_animal_answers.py /opt/chimera      # пишет sound_pack/sound_answer/*.wav

``/opt/chimera`` — движок в образе голоса; на своей машине подойдёт сборка той же версии (``CHIMERA_SHA`` в
``docker/sound/voice_assistant/Dockerfile``). Крик — это партитура: какую ручку тела крутить и когда. Нужны numpy и
scipy. Случайности нет: повторный запуск даёт те же файлы.
"""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import wave
from pathlib import Path

import numpy as np
from scipy.io import wavfile
from scipy.signal import resample_poly

RATE = 48000  # движок пишет 48 кГц
PLAYED = 16000  # sound_node играет 16 кГц
LOUD = 0.17  # громкость для уха: вровень с громкими звуками набора
OUT = Path(__file__).with_name("sound_answer")


def glide(knob, start, stop, low, high, bend=1.0, steps=12):
    """Ручка ``knob`` плавно идёт от ``low`` к ``high``; ``bend`` больше единицы — сперва медленно."""
    shares = [step / steps for step in range(steps + 1)]
    return [(start + share * (stop - start), {knob: low * (high / low) ** share**bend}) for share in shares]


def score(creature, seconds, body, breaths, *moves):
    """Партитура крика: ``body`` — как стоят ручки, ``breaths`` — когда зверь подаёт голос, ``moves`` — ходы ручек."""
    voice = [event for start, stop in breaths for event in ((start, {"gate": 1.0}), (stop, {"gate": 0.0}))]
    events = {0.0: {**body, "gate": 0.0}}
    for moment, knobs in sorted([*voice, *(event for move in moves for event in move)], key=lambda event: event[0]):
        events.setdefault(round(moment, 4), {}).update(knobs)
    return {"creature": creature, "seconds": seconds, "events": [{"t": t, "set": events[t]} for t in events]}


def bird():
    """Привет: два свиста вверх, второй с трелью."""
    trill = [(0.38 + 0.034 * turn, {"pitch": 3500 * (1.0 if turn % 2 else 1.12)}) for turn in range(9)]
    body = {"voices": 0.0, "drive": 0.24, "purity": 0.85, "gape": 0.6}
    up, higher = glide("pitch", 0.04, 0.15, 1700, 2900), glide("pitch", 0.22, 0.34, 2300, 3500)
    return score("songbird", 0.95, body, [(0.04, 0.16), (0.22, 0.68)], up, higher, trill, [(0.68, {"pitch": 2975})])


def seal():
    """Ого: пасть открывается, голос взлетает."""
    body = {"bright": 0.6, "rough": 0.04, "mouth": 0.35, "duty": 0.75, "pulse": 0.05, "pulseRate": 12.0}
    up, down = glide("pitch", 0.04, 0.26, 330, 880, bend=1.6), glide("pitch", 0.42, 0.58, 880, 792)
    return score("seal", 0.95, body, [(0.04, 0.6)], up, glide("mouth", 0.04, 0.26, 0.35, 0.8), down)


def elephant():
    """Да: два гудка хоботом, второй выше."""
    body = {"mode": 1.0, "lipPitch": 760.0, "pressure": 26.0, "chaos": 0.0}
    return score("elephant", 0.712, body, [(0.0364, 0.1046), (0.133, 0.4396)])


def alligator():
    """Вопрос: рык ползёт вверх."""
    body = {"pressure": 25.0, "mouth": 0.25, "chaos": 0.03}
    moves = (
        glide("pitch", 0.04, 0.62, 48, 120, bend=1.4),
        glide("chaos", 0.06, 0.62, 0.03, 0.08),
        glide("mouth", 0.06, 0.496, 0.25, 0.6),
    )
    return score("alligator", 1.02, body, [(0.04, 0.63)], *moves)


def growl():
    """Нет: рык падает и хрипнет, пасть закрывается."""
    body = {"pressure": 25.0, "mouth": 0.6, "chaos": 0.1}
    moves = (
        glide("pitch", 0.04, 0.75, 100, 42, bend=1.4),
        glide("chaos", 0.06, 0.75, 0.1, 0.9),
        glide("mouth", 0.06, 0.6, 0.6, 0.3),
    )
    return score("alligator", 1.15, body, [(0.04, 0.76)], *moves)


#: С какой секунды во сколько раз быстрее играть запись. Быстрее — выше: так аллигатор звучит мельче, а слон берёт
#: ноты — сам он гудит на одной, как бы ни складывал губы.
PACES = {
    "elephant": ((0.0, 1.0), (0.025, 0.4548), (0.225, 0.6814)),
    "alligator": ((0.0, 1.6),),
    "growl": ((0.0, 1.2),),
}


def sung(engine, spec):
    with tempfile.TemporaryDirectory(prefix="cry_") as folder:
        Path(folder, "cry.json").write_text(json.dumps(spec), encoding="utf-8")
        subprocess.run([engine, "render", "creature-score", "cry.json", "cry", "--float"], cwd=folder, check=True,
                       capture_output=True)
        return wavfile.read(str(Path(folder, "cry.wav")))[1].astype(np.float64)


def paced(sound, paces):
    begins, rates = zip(*paces)
    moments = np.arange(int(len(sound) / min(rates))) / RATE
    pace = np.array(rates)[np.searchsorted(begins, moments, side="right") - 1]
    places = np.cumsum(pace) - pace
    return np.interp(places[places < len(sound) - 1], np.arange(len(sound)), sound)


def heard(sound):
    """Громкость для уха из маленького динамика: кривая А и срез ниже 180 Гц, по громким местам."""
    freq = np.fft.rfftfreq(len(sound), 1 / PLAYED)
    square = freq**2
    curve = 1.2589 * 12194**2 * square**2 / (
        (square + 20.6**2) * np.sqrt((square + 107.7**2) * (square + 737.9**2)) * (square + 12194**2) + 1e-9
    )
    curve /= np.sqrt(1 + (180 / np.maximum(freq, 1)) ** 6)
    power = np.convolve(np.fft.irfft(np.fft.rfft(sound) * curve, len(sound)) ** 2, np.ones(400) / 400, "same")
    return float(np.sqrt(power[power > power.max() * 0.05].mean()))


def finished(sound):
    """16 кГц, без тишины по краям; все крики на слух одинаково громкие, пики сжаты мягко."""
    small = resample_poly(sound, 1, RATE // PLAYED)
    level = np.sqrt(np.convolve(small**2, np.ones(160) / 160, "same"))
    loud = np.flatnonzero(level > level.max() * 0.02)
    small = small[max(0, loud[0] - 80) : loud[-1] + 320]
    edge = np.linspace(0, 1, 80)
    small[:80] *= edge
    small[-80:] *= edge[::-1]
    for _pass in range(6):  # сжатие отнимает немного громкости — вернуть
        small = small * (LOUD / heard(small))
        over = np.abs(small) > 0.6
        small[over] = np.sign(small[over]) * (0.6 + 0.32 * np.tanh((np.abs(small[over]) - 0.6) / 0.32))
    return small


def write_wav(path, sound):
    with wave.open(str(path), "wb") as handle:
        handle.setnchannels(1)
        handle.setsampwidth(2)
        handle.setframerate(PLAYED)
        handle.writeframes(np.round(sound * 32767).astype("<i2").tobytes())


def main(engine):
    for cry in (bird, seal, elephant, alligator, growl):
        name = cry.__name__
        sound = finished(paced(sung(engine, cry()), PACES.get(name, ((0.0, 1.0),))))
        write_wav(OUT / f"{name}.wav", sound)
        print(f"{name}.wav: {len(sound) / PLAYED:.2f} с, {cry.__doc__.splitlines()[0]}")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "/opt/chimera")
