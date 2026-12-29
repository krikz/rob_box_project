#!/usr/bin/env python3
"""Крики зверей голосом Химеры (ADR-0175): ответы режима «отвечай звуками» и «изобрази слона».

    python3 sound_pack/make_animal_cries.py /opt/chimera      # пишет sound_pack/sound_answer и sound_pack/chimera

``/opt/chimera`` — движок в образе голоса; на своей машине подойдёт сборка той же версии (``CHIMERA_SHA`` в
``docker/sound/voice_assistant/Dockerfile``). Нужны numpy и scipy. Случайности нет: повторный запуск даёт те же файлы.

Рецепты — ``cry_recipes.json``. Найдены перебором: движок кричит, распознаватели звуков YAMNet и EfficientAT говорят,
кого слышат, третий, AST, проверяет готовое. Слона и тюленя в их списке нет: этих сверяла со словами CLAP. Рык
хаотичен — третий знак ручки меняет его до неузнаваемости, поэтому после правки слушай заново.

Что в рецепте:

- ``creature`` — чьё тело кричит: у волка и кошки это тюлень с другой глоткой, у медведя — аллигатор; ``body`` — как
  стоят его ручки;
- ``ways`` — ручки, которые идут, пока длится звук: три точки и доля времени, на которой средняя;
- ``count`` звуков по ``long`` секунд через ``gap``, каждый следующий выше в ``each`` раз (или по мелодии ``tune``),
  последний длиннее в ``last`` раз;
- ``pace`` — во сколько раз быстрее играть, числом или точками «секунда, скорость». Быстрее — выше: так аллигатор звучит
  мельче, а слон берёт ноты — сам он гудит на одной. ``shake`` — дрожь этой скорости: доля и сколько раз в секунду;
- ``throats`` голосов звучат сразу, каждый следующий быстрее на ``apart``: отсюда хрип;
- ``dull`` — срез, Гц, и сколько раз по 6 дБ на октаву: рык из закрытой пасти глухой. ``echo`` — отзвук леса: доля и за
  сколько секунд гаснет.
"""

from __future__ import annotations

import hashlib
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
ANSWERS = Path(__file__).with_name("sound_answer")
CRIES = Path(__file__).with_name("chimera")
RECIPES = Path(__file__).with_name("cry_recipes.json")
VERSION = "0.6.0"  # набора криков: стоит в profile.json


# --- партитура -------------------------------------------------------------------------------------------------------


def way(knob, start, long, points, bend):
    """Ручка идёт по трём точкам за ``long`` секунд: начало, вершина на доле ``bend``, конец."""
    first, top, last = points
    for step in range(13):
        share = step / 12
        if share <= bend:
            value = first * (top / first) ** (share / bend)
        else:
            value = top * (last / top) ** ((share - bend) / (1 - bend))
        yield round(start + share * long, 4), {knob: round(value, 4)}


def score(recipe):
    """Партитура для движка: какую ручку тела крутить и когда."""
    events, at = {0.0: {**recipe["body"], "gate": 0.0}}, 0.04

    def put(moment, knobs):
        events.setdefault(round(moment, 4), {}).update(knobs)

    for number in range(recipe["count"]):
        long = recipe["long"] * (recipe["last"] if number == recipe["count"] - 1 else 1.0)
        height = recipe["each"] ** number * [*recipe.get("tune", ()), *[1.0] * recipe["count"]][number]
        for knob, (points, bend) in recipe["ways"].items():
            scale = height if knob in ("pitch", "lipPitch") else 1.0
            for moment, knobs in way(knob, at, long, [value * scale for value in points], bend):
                put(moment, knobs)
        put(at, {"gate": 1.0})
        put(at + long, {"gate": 0.0})
        at += long + recipe["gap"]
    return {"creature": recipe["creature"], "seconds": round(at - recipe["gap"] + 0.35, 3),
            "events": [{"t": t, "set": events[t]} for t in sorted(events)]}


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


def echoed(sound, wet, tail):
    """Отзвук: шум, который гаснет на 60 дБ за ``tail`` секунд. Зерно постоянное — файл выходит тот же."""
    count = int(tail * RATE)
    room = np.random.default_rng(7).normal(0, 1, count) * 10 ** (-3 * np.arange(count) / count)
    room = dulled(room, 2500, 1)
    room[: int(0.012 * RATE)] = 0
    room /= np.sqrt(np.sum(room**2))
    size = len(sound) + count
    return np.pad(sound, (0, count)) + wet * np.fft.irfft(np.fft.rfft(sound, size) * np.fft.rfft(room, size), size)


def recorded(engine, recipe):
    """Крик целиком: одна запись, сыгранная столькими голосами, сколько просят."""
    raw = sung(engine, score(recipe))
    pace = recipe["pace"] if isinstance(recipe["pace"], list) else [[0.0, recipe["pace"]]]
    takes = [paced(raw, [(moment, rate * (1 + recipe["apart"] * throat)) for moment, rate in pace], recipe["shake"])
             for throat in range(recipe["throats"])]
    longest = max(map(len, takes))
    sound = sum(np.pad(take, (0, longest - len(take))) for take in takes)
    sound = dulled(sound, *recipe["dull"]) if recipe["dull"][1] else sound
    return finished(echoed(sound, *recipe["echo"]) if recipe["echo"][0] >= 0.02 else sound)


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
    recipes = json.loads(RECIPES.read_text(encoding="utf-8"))
    for row in recipes["answers"]:
        sound = recorded(engine, row["recipe"])
        write_wav(ANSWERS / f"{row['file']}.wav", sound)
        print(f"sound_answer/{row['file']}.wav: {len(sound) / PLAYED:.2f} с, {row['heard']}")
    calls = []
    for row in recipes["calls"]:
        path, sound = CRIES / f"{row['file']}.wav", recorded(engine, row["recipe"])
        write_wav(path, sound)
        calls.append({"creature": row["creature"], "call": row["call"], "words": row["words"], "file": path.name,
                      "sha256": hashlib.sha256(path.read_bytes()).hexdigest(), "frames": len(sound),
                      "duration_s": round(len(sound) / PLAYED, 3)})
        print(f"chimera/{path.name}: {len(sound) / PLAYED:.2f} с, {row['creature']}: {row['call']}")
    profile = {"package": "chimera-calls", "version": VERSION, "rate_hz": PLAYED, "channels": 1, "sample_width": 2,
               "calls": calls}
    (CRIES / "profile.json").write_text(json.dumps(profile, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "/opt/chimera")
