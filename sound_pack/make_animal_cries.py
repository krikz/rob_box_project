#!/usr/bin/env python3
"""Крики зверей голосом Химеры (ADR-0175): ответы режима «отвечай звуками» и «изобрази слона».

    python3 sound_pack/make_animal_cries.py /opt/chimera      # пишет sound_pack/sound_answer и sound_pack/chimera

``/opt/chimera`` — движок в образе голоса; на своей машине подойдёт сборка той же версии (``CHIMERA_SHA`` в
``docker/sound/voice_assistant/Dockerfile``). Крик — это партитура: какую ручку тела крутить и когда. Нужны numpy и
scipy. Случайности нет: повторный запуск даёт те же файлы.

Ручки подобраны перебором: движок кричал тысячи раз, распознаватель звуков YAMNet говорил, кого он слышит, а слона и
аллигатора ещё сравнивали с настоящей записью. Рык хаотичен: третий знак ручки меняет его до неузнаваемости, поэтому
после правки слушай заново.
"""

from __future__ import annotations

import hashlib
import json
import subprocess
import sys
import tempfile
import wave
from pathlib import Path
from typing import NamedTuple

import numpy as np
from scipy.io import wavfile
from scipy.signal import resample_poly

RATE = 48000  # движок пишет 48 кГц
PLAYED = 16000  # sound_node играет 16 кГц
LOUD = 0.17  # громкость для уха: вровень с громкими звуками набора
ANSWERS = Path(__file__).with_name("sound_answer")
CRIES = Path(__file__).with_name("chimera")


class Cry(NamedTuple):
    """Крик: партитура тела и что сделать с записью.

    ``pace`` — во сколько раз быстрее играть, точками «секунда, скорость». Быстрее — выше: так аллигатор звучит мельче,
    а слон берёт ноты — сам он гудит на одной, как бы ни складывал губы. ``shake`` — дрожь этой скорости: доля и сколько
    раз в секунду. ``throats`` голосов звучат сразу, каждый следующий быстрее на ``apart``: отсюда хрип. ``dull`` —
    срез, Гц, и сколько раз по 6 дБ на октаву: рык из закрытой пасти глухой.
    """

    score: dict
    pace: tuple = ((0.0, 1.0),)
    shake: tuple = (0.0, 0.0)
    throats: int = 1
    apart: float = 0.0
    dull: tuple = (0, 0)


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


# --- ответы режима «отвечай звуками» ---------------------------------------------------------------------------------


def bird():
    """Привет: два свиста вверх, второй с трелью."""
    trill = [(0.38 + 0.034 * turn, {"pitch": 3500 * (1.0 if turn % 2 else 1.12)}) for turn in range(9)]
    body = {"voices": 0.0, "drive": 0.24, "purity": 0.85, "gape": 0.6}
    up, higher = glide("pitch", 0.04, 0.15, 1700, 2900), glide("pitch", 0.22, 0.34, 2300, 3500)
    down = [(0.68, {"pitch": 2975})]
    return Cry(score("songbird", 0.95, body, [(0.04, 0.16), (0.22, 0.68)], up, higher, trill, down))


def seal():
    """Ого: пасть распахивается, голос взлетает."""
    body = {"bright": 0.62, "rough": 0.32, "duty": 0.767, "pulse": 0.24, "pulseRate": 45.7, "pressure": 14.1}
    moves = (
        glide("pitch", 0.04, 0.367, 266, 918, bend=1.72),
        glide("mouth", 0.04, 0.367, 0.08, 0.627),
        glide("pitch", 0.377, 0.648, 918, 808),
    )
    return Cry(score("seal", 0.958, body, [(0.04, 0.648)], *moves))


def elephant():
    """Да: два гудка хоботом, второй выше."""
    body = {"mode": 1.0, "lipPitch": 765.0, "pressure": 37.0, "chaos": 0.0, "trunk": 1.0}
    two_notes = ((0.0, 0.66), (0.2, 0.66), (0.25, 0.86), (0.72, 0.8), (1.4, 0.69))
    return Cry(score("elephant", 0.87, body, [(0.04, 0.13), (0.21, 0.61)]), two_notes, shake=(0.02, 42.0), throats=2,
               apart=0.03, dull=(3700, 1))


def alligator():
    """Вопрос: рык ползёт вверх, втрое."""
    body = {"pressure": 38.0, "mouth": 0.11, "chaos": 0.24, "nostrils": 0.5, "hiss": 0.05}
    spec = score("alligator", 1.28, body, [(0.04, 0.88)], glide("pitch", 0.04, 0.87, 34, 153))
    return Cry(spec, ((0.0, 1.34),), throats=2, apart=0.05, dull=(1190, 1))


def growl():
    """Нет: рык падает, вдвое."""
    body = {"pressure": 21.0, "mouth": 0.08, "chaos": 0.56, "nostrils": 0.4, "hiss": 0.03}
    spec = score("alligator", 1.14, body, [(0.04, 0.74)], glide("pitch", 0.04, 0.73, 111, 38))
    return Cry(spec, ((0.0, 1.25),), throats=2, apart=0.04, dull=(730, 1))


# --- «изобрази зверя» -------------------------------------------------------------------------------------------------


def notes(count, period, up, down, low, top, end, each):
    """Ноты птицы: взлёт от ``low`` до ``top`` за ``up`` секунд и спуск к ``end`` за ``down``; каждая следующая — выше в
    ``each`` раз."""
    breaths, moves = [], []
    for note in range(count):
        start, height = 0.04 + note * period, each**note
        moves.append(glide("pitch", start, start + up, low * height, top * height))
        moves.append(glide("pitch", start + up, start + up + down, top * height, end * height))
        breaths.append((start, start + up + down))
    return 0.2 + count * period, breaths, moves


def bird_chirp():
    """Четыре коротких «чив»."""
    body = {"voices": 0.0, "drive": 0.38, "purity": 0.93, "gape": 0.44, "pressure": 1.27}
    seconds, breaths, moves = notes(4, 0.357, 0.051, 0.045, 2350, 4690, 3065, 0.98)
    return Cry(score("songbird", seconds, body, breaths, *moves))


def bird_whistle():
    """Два свиста, каждый загибается вверх."""
    body = {"voices": 0.0, "drive": 0.31, "purity": 0.96, "gape": 0.62, "pressure": 0.76}
    seconds, breaths, moves = notes(2, 0.281, 0.069, 0.083, 3100, 3015, 3980, 0.976)
    return Cry(score("songbird", seconds, body, breaths, *moves))


def bird_trill():
    """Восемь нот подряд, всё выше."""
    body = {"voices": 0.0, "drive": 0.53, "purity": 0.64, "gape": 0.77, "pressure": 0.93}
    seconds, breaths, moves = notes(8, 0.117, 0.059, 0.034, 3355, 5815, 4080, 1.038)
    return Cry(score("songbird", seconds, body, breaths, *moves))


def seal_bark():
    """Четыре «ав»: пасть распахивается и захлопывается."""
    body = {"bright": 0.25, "rough": 0.68, "duty": 0.87, "pulse": 0.21, "pulseRate": 34.8, "pressure": 20.4}
    breaths, moves = [], []
    for bark in range(4):
        start = 0.04 + bark * 0.424
        moves.append(glide("pitch", start, start + 0.039, 297, 759))
        moves.append(glide("pitch", start + 0.045, start + 0.112, 759, 240))
        moves.append([(start, {"mouth": 0.36}), (start + 0.034, {"mouth": 0.795}), (start + 0.09, {"mouth": 0.36})])
        breaths.append((start, start + 0.112))
    return Cry(score("seal", 2.0, body, breaths, *moves))


def seal_howl():
    """Долгий вой: вверх и обратно."""
    body = {"bright": 0.06, "rough": 0.35, "duty": 1.0, "pulse": 0.14, "pulseRate": 35.0, "pressure": 18.0}
    moves = (
        glide("pitch", 0.04, 1.0, 245, 643),
        glide("pitch", 1.01, 1.71, 643, 391),
        glide("mouth", 0.04, 1.0, 0.207, 0.734),
        glide("mouth", 1.01, 1.71, 0.734, 0.207),
    )
    return Cry(score("seal", 2.07, body, [(0.04, 1.71)], *moves))


def seal_grunt():
    """Два хрюка вниз."""
    body = {"bright": 0.41, "rough": 0.57, "duty": 0.46, "pulse": 0.98, "pulseRate": 34.2, "pressure": 17.0}
    body["mouth"] = 0.13
    starts = (0.04, 0.488)
    moves = [glide("pitch", start, start + 0.214, 177, 74) for start in starts]
    return Cry(score("seal", 1.2, body, [(start, start + 0.214) for start in starts], *moves))


def elephant_trumpet():
    """Трубный клич: нота взлетает и дрожит."""
    body = {"mode": 1.0, "lipPitch": 725.0, "pressure": 43.0, "chaos": 0.0, "trunk": 0.98}
    arch = ((0.0, 0.455), (0.405, 0.902), (0.588, 0.839), (0.874, 0.721))
    return Cry(score("elephant", 0.863, body, [(0.04, 0.603)]), arch, shake=(0.044, 22.3))


def elephant_toot():
    """Два гудка: короткий и длинный."""
    body = {"mode": 1.0, "lipPitch": 758.0, "pressure": 42.3, "chaos": 0.0, "trunk": 0.964}
    arch = ((0.0, 0.462), (0.345, 0.861), (0.659, 0.801), (1.0, 0.625))
    return Cry(score("elephant", 0.946, body, [(0.04, 0.198), (0.251, 0.686)]), arch, shake=(0.018, 16.8), throats=3,
               apart=0.021)


def elephant_squeal():
    """Визг: в полтора раза выше трубы."""
    body = {"mode": 1.0, "lipPitch": 746.0, "pressure": 45.3, "chaos": 0.0, "trunk": 0.988}
    arch = ((0.0, 1.089), (0.278, 1.308), (0.497, 1.216), (0.704, 0.856))
    return Cry(score("elephant", 0.894, body, [(0.04, 0.634)]), arch, shake=(0.021, 61.6), dull=(3900, 1))


def throat(rise, hold, low, high, body):
    """Голос аллигатора: от ``low`` к ``high`` и обратно, пасть приоткрывается в начале."""
    moves = (
        glide("pitch", 0.04, 0.04 + rise, low, high),
        glide("pitch", 0.1 + rise, 0.1 + rise + hold, high, low),
        glide("mouth", 0.04, 0.3, body["mouth"] * 0.4 + 0.01, body["mouth"]),
    )
    return score("alligator", hold + rise + 0.6, body, [(0.04, 0.1 + rise + hold)], *moves)


def alligator_growl():
    """Глухой рык из закрытой пасти."""
    body = {"pressure": 30.8, "mouth": 0.09, "chaos": 0.34, "nostrils": 0.21, "hiss": 0.007}
    return Cry(throat(0.206, 0.874, 39.0, 35.4, body), ((0.0, 1.264),), throats=3, apart=0.031, dull=(570, 1))


def alligator_roar():
    """Рёв: громче рыка и дольше."""
    body = {"pressure": 32.1, "mouth": 0.228, "chaos": 0.666, "nostrils": 0.536, "hiss": 0.068}
    return Cry(throat(0.17, 1.273, 46.1, 53.0, body), ((0.0, 1.216),), throats=2, apart=0.035, dull=(613, 1))


def alligator_hiss():
    """Шипение: воздух сквозь почти закрытую пасть."""
    body = {"hiss": 0.94, "mouth": 0.12, "nostrils": 0.1, "chaos": 0.19, "pitch": 26.5}
    moves = glide("pressure", 0.04, 0.354, 4, 38), glide("pressure", 0.414, 1.513, 38, 23)
    return Cry(score("alligator", 1.913, body, [(0.04, 1.513)], *moves), ((0.0, 0.958),))


#: Крики по просьбе: кто, как называется крик и началами каких слов просят именно его («порычи» — рык).
ON_REQUEST = (
    (bird_chirp, "птица", "щебет", ("щебе", "чирик")),
    (bird_whistle, "птица", "свист", ("свист",)),
    (bird_trill, "птица", "трель", ("трел",)),
    (seal_bark, "тюлень", "лай", ("полай", "полая", "лает", "лаят", "гавк")),
    (seal_howl, "тюлень", "вой", ("повой", "завой", "воет", "выть")),
    (seal_grunt, "тюлень", "хрюк", ("хрюк",)),
    (elephant_trumpet, "слон", "труба", ("труб",)),
    (elephant_toot, "слон", "гудок", ("гуд",)),
    (elephant_squeal, "слон", "визг", ("визг", "визж")),
    (alligator_growl, "аллигатор", "рык", ("рыч", "рык")),
    (alligator_hiss, "аллигатор", "шипение", ("шип",)),
    (alligator_roar, "аллигатор", "рёв", ("рев",)),
)


# --- запись ----------------------------------------------------------------------------------------------------------


def sung(engine, spec):
    with tempfile.TemporaryDirectory(prefix="cry_") as folder:
        Path(folder, "cry.json").write_text(json.dumps(spec), encoding="utf-8")
        subprocess.run([engine, "render", "creature-score", "cry.json", "cry", "--float"], cwd=folder, check=True,
                       capture_output=True)
        return wavfile.read(str(Path(folder, "cry.wav")))[1].astype(np.float64)


def paced(sound, points, shake):
    begins, rates = zip(*points)
    moments = np.arange(int(len(sound) / min(rates))) / RATE
    pace = np.interp(moments, begins, rates) * (1 + shake[0] * np.sin(2 * np.pi * shake[1] * moments))
    places = np.cumsum(pace) - pace
    return np.interp(places[places < len(sound) - 1], np.arange(len(sound)), sound)


def dulled(sound, cut, times):
    spectrum, freq = np.fft.rfft(sound), np.fft.rfftfreq(len(sound), 1 / RATE)
    return np.fft.irfft(spectrum / np.sqrt(1 + (freq / cut) ** 2) ** times, len(sound))


def recorded(engine, cry):
    """Крик целиком: одна запись, сыгранная столькими голосами, сколько просят."""
    raw = sung(engine, cry.score)
    takes = [paced(raw, [(moment, rate * (1 + cry.apart * throat)) for moment, rate in cry.pace], cry.shake)
             for throat in range(cry.throats)]
    longest = max(map(len, takes))
    sound = sum(np.pad(take, (0, longest - len(take))) for take in takes)
    return finished(dulled(sound, *cry.dull) if cry.dull[1] else sound)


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
    for make in (bird, seal, elephant, alligator, growl):
        sound = recorded(engine, make())
        write_wav(ANSWERS / f"{make.__name__}.wav", sound)
        print(f"sound_answer/{make.__name__}.wav: {len(sound) / PLAYED:.2f} с, {make.__doc__.splitlines()[0]}")
    calls = []
    for make, creature, call, words in ON_REQUEST:
        path, sound = CRIES / f"{make.__name__}.wav", recorded(engine, make())
        write_wav(path, sound)
        calls.append({"creature": creature, "call": call, "words": words, "file": path.name,
                      "sha256": hashlib.sha256(path.read_bytes()).hexdigest(), "frames": len(sound),
                      "duration_s": round(len(sound) / PLAYED, 3)})
        print(f"chimera/{path.name}: {len(sound) / PLAYED:.2f} с, {make.__doc__.splitlines()[0]}")
    profile = {"package": "chimera-calls", "version": "0.3.0", "rate_hz": PLAYED, "channels": 1, "sample_width": 2,
               "calls": calls}
    (CRIES / "profile.json").write_text(json.dumps(profile, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "/opt/chimera")
