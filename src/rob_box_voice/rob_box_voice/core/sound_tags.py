"""Что звучит вокруг робота: стекло, плач, лай, писк датчика дыма (#7610).

Слушает ``ced-tiny`` (Xiaomi, Apache-2.0) через ``sherpa_onnx``, который уже стоит ради узнавания голоса. Модель знает
527 звуков AudioSet; здесь - те, на которые роботу есть что ответить. Ей верим не на слово: у каждого звука свой порог,
тому, что тянется, - только со второго раза подряд, а похожему - если рядом нет того, на что он похож. Слова об одном и том
же складываем: «кран», «журчит» и «жидкость», каждое вполголоса, - это вода. Откуда пороги и сколько звуков находит -
``docs/dialog/sound_tags.md``.

Ни тем, ни узла здесь нет: на входе звук, на выходе - что слышно. Зовёт ``ear_node`` (#7608), раз в секунду, последними
тремя секундами сырых микрофонов, из которых вычтен шум самого робота (``core/sound_clean.py``): в обработанном канале
прошивки вместе с ним вычтены и вода, и вентилятор.
"""

from __future__ import annotations

import csv
import math
from pathlib import Path
from typing import Any, Callable, Mapping, NamedTuple, Sequence

import numpy as np

#: Модель кладёт на плату ресурсный пак: ``sound-tags-ced-tiny`` и ``sound-tags-ced-tiny-labels``.
FOLDER = Path("/models/ced-tiny")
WEIGHTS, LABELS = "model.int8.onnx", "class_labels_indices.csv"
RATE = 16000
#: Сколько секунд слушать за раз и как часто звать.
SECONDS, EVERY_S = 3.0, 1.0
NUM_THREADS = 1


class Kind(NamedTuple):
    """Звук, который нам нужен: какими словами его зовёт модель, с какой уверенности в них вместе верим, сколько раз подряд и с чем
    путаем."""

    labels: Sequence[str]
    border: float
    times: int = 1
    #: Слышно и это - не верим.
    unless: str = ""


class Sound(NamedTuple):
    name: str
    sure: float


SOUNDS: Mapping[str, Kind] = {
    # Льющаяся вода звенит, как битое стекло.
    "glass": Kind(("Glass", "Shatter", "Breaking", "Smash, crash"), 0.20, unless="water"),
    "cry": Kind(("Baby cry, infant cry", "Crying, sobbing"), 0.20),
    "scream": Kind(("Screaming",), 0.20),
    "bark": Kind(("Bark", "Dog", "Bow-wow", "Yip"), 0.50, unless="snore"),
    "meow": Kind(("Meow", "Cat", "Caterwaul"), 0.20),
    "knock": Kind(("Knock",), 0.25),
    "doorbell": Kind(("Doorbell", "Ding-dong"), 0.15),
    "phone": Kind(("Telephone bell ringing", "Ringtone"), 0.30),
    # Датчик дыма пищит, пока не выключат, а микроволновка - раз.
    "alarm": Kind(
        ("Smoke detector, smoke alarm", "Fire alarm", "Alarm", "Alarm clock", "Beep, bleep", "Buzzer"), 0.15, times=2
    ),
    "siren": Kind(
        ("Siren", "Civil defense siren", "Ambulance (siren)", "Police car (siren)", "Fire engine, fire truck (siren)"),
        0.35,
    ),
    "water": Kind(
        (
            "Water tap, faucet",
            "Sink (filling or washing)",
            "Bathtub (filling or washing)",
            "Pour",
            "Fill (with liquid)",
            "Water",
            "Trickle, dribble",
            "Toilet flush",
            "Liquid",
            "Gush",
            "Gurgling",
            "Stream",
            "Drip",
        ),
        0.45,
        times=2,
    ),
    "cough": Kind(("Cough",), 0.25),
    "snore": Kind(("Snoring",), 0.15, times=2),
    "vacuum": Kind(("Vacuum cleaner",), 0.08, times=2),
    "clap": Kind(("Clapping", "Applause"), 0.10),
    "firework": Kind(("Fireworks", "Firecracker"), 0.12),
    # Об этих робот сам не заговорит: они для «что ты слышишь?», поиска и карты шума.
    "speech": Kind(
        (
            "Speech",
            "Male speech, man speaking",
            "Female speech, woman speaking",
            "Child speech, kid speaking",
            "Conversation",
            "Narration, monologue",
        ),
        0.70,
        times=2,
    ),
    # Музыкой модель зовёт и стук, и каплю, но ненадолго.
    "music": Kind(("Music",), 0.50, times=4),
    "laugh": Kind(("Laughter", "Giggle", "Belly laugh", "Chuckle, chortle", "Snicker"), 0.20, times=2),
    "sneeze": Kind(("Sneeze",), 0.40),
    "typing": Kind(("Typing", "Computer keyboard", "Typewriter"), 0.50, times=2),
    "tool": Kind(
        ("Sawing", "Chainsaw", "Power tool", "Drill", "Jackhammer", "Sanding", "Filing (rasp)", "Tools"), 0.40, times=2
    ),
    "bird": Kind(("Bird", "Bird vocalization, bird call, bird song", "Chirp, tweet"), 0.40, times=2),
    "crow": Kind(("Crow", "Caw"), 0.30, times=2),
    "horn": Kind(
        ("Vehicle horn, car horn, honking", "Toot", "Air horn, truck horn", "Train horn", "Honk", "Foghorn"),
        0.20,
        times=2,
    ),
    "bell": Kind(("Church bell", "Change ringing (campanology)"), 0.10),
}


def _open(folder: Path) -> Any:
    """Модель в память. Нет файла или пакета - исключение: робот просто не различает звуков, остальное слышит."""
    for name in (WEIGHTS, LABELS):
        if not (folder / name).is_file():
            raise FileNotFoundError(f"нет файла {folder / name}")
    import sherpa_onnx  # noqa: PLC0415 - есть только в образе голоса

    model = sherpa_onnx.AudioTaggingModelConfig(ced=str(folder / WEIGHTS), num_threads=NUM_THREADS, provider="cpu")
    labels = str(folder / LABELS)
    return sherpa_onnx.AudioTagging(sherpa_onnx.AudioTaggingConfig(model=model, labels=labels, top_k=1))


def _numbers(folder: Path) -> dict[str, int]:
    """Имя звука - его номер у модели."""
    with open(folder / LABELS, encoding="utf-8", newline="") as table:
        return {row["display_name"]: int(row["index"]) for row in csv.DictReader(table)}


class SoundTags:
    """Что звучит. Помнит, что слышала в прошлый раз: тому, что тянется, верит со второго."""

    def __init__(self, folder: Path = FOLDER, open_model: Callable[[Path], Any] = _open) -> None:
        self._model, numbers = open_model(folder), _numbers(folder)
        self._count = len(numbers)
        #: Нет такого имени у модели - ``KeyError`` при запуске, а не глухота потом.
        self._places = {name: [numbers[label] for label in kind.labels] for name, kind in SOUNDS.items()}
        self._row = dict.fromkeys(SOUNDS, 0)

    def __call__(self, samples: np.ndarray) -> list[Sound]:
        """Последние :data:`SECONDS` секунды, моно, 16 кГц, от -1 до 1 - что в них слышно, самое верное первым. Одни нули - тишина:
        модель не зовём, и «подряд» начинается заново."""
        if not np.any(samples):
            self._row = dict.fromkeys(SOUNDS, 0)
            return []
        stream = self._model.create_stream()
        stream.accept_waveform(RATE, np.asarray(samples, dtype=np.float32))
        sure = {event.index: event.prob for event in self._model.compute(stream, self._count)}
        best = {
            name: 1.0 - math.prod(1.0 - sure.get(place, 0.0) for place in places)
            for name, places in self._places.items()
        }
        heard = {name for name, kind in SOUNDS.items() if best[name] >= kind.border}
        found = []
        for name, kind in SOUNDS.items():
            self._row[name] = self._row[name] + 1 if name in heard and kind.unless not in heard else 0
            if self._row[name] >= kind.times:
                found.append(Sound(name, round(float(best[name]), 3)))
        return sorted(found, key=lambda sound: -sound.sure)


__all__ = ["EVERY_S", "FOLDER", "Kind", "RATE", "SECONDS", "SOUNDS", "Sound", "SoundTags"]
