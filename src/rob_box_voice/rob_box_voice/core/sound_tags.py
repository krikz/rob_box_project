"""Что звучит вокруг робота: стекло, плач, лай, писк датчика дыма (#7610).

Слушает ``ced-tiny`` (Xiaomi, Apache-2.0) через ``sherpa_onnx``, который уже стоит ради узнавания голоса. Модель знает
527 звуков AudioSet; здесь - те, на которые роботу есть что ответить. Ей верим не на слово: у каждого звука свой порог,
а тому, что тянется, - только со второго раза подряд. Откуда пороги и сколько звуков находит -
``docs/dialog/sound_tags.md``.

Ни тем, ни узла здесь нет: на входе звук, на выходе - что слышно. Зовёт ``ear_node`` (#7608), раз в секунду, последними
тремя секундами сырого микрофона: в обработанном канале вода и вентилятор уже вычтены.
"""

from __future__ import annotations

import csv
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
    """Звук, который нам нужен: как его зовёт модель, с какой уверенности верим, сколько раз подряд и где суть, Гц."""

    labels: Sequence[str]
    border: float
    times: int
    band: tuple[int, int]


class Sound(NamedTuple):
    name: str
    sure: float
    band: tuple[int, int]


SOUNDS: Mapping[str, Kind] = {
    "glass": Kind(("Glass", "Shatter", "Breaking", "Smash, crash"), 0.10, 1, (1100, 6600)),
    "cry": Kind(("Baby cry, infant cry", "Crying, sobbing"), 0.10, 1, (800, 2800)),
    "scream": Kind(("Screaming",), 0.20, 1, (800, 4000)),
    "bark": Kind(("Bark", "Dog", "Bow-wow", "Yip"), 0.30, 1, (550, 1300)),
    "meow": Kind(("Meow", "Cat", "Caterwaul"), 0.30, 1, (1100, 2300)),
    "knock": Kind(("Knock",), 0.30, 1, (40, 650)),
    "doorbell": Kind(("Doorbell", "Ding-dong"), 0.10, 1, (400, 2000)),
    "phone": Kind(("Telephone bell ringing", "Ringtone"), 0.20, 1, (400, 3000)),
    # Датчик дыма пищит, пока не выключат, а микроволновка - раз.
    "alarm": Kind(
        ("Smoke detector, smoke alarm", "Fire alarm", "Alarm", "Alarm clock", "Beep, bleep", "Buzzer"),
        0.15,
        2,
        (2600, 4300),
    ),
    "siren": Kind(
        ("Siren", "Civil defense siren", "Ambulance (siren)", "Police car (siren)", "Fire engine, fire truck (siren)"),
        0.30,
        1,
        (600, 1250),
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
        ),
        0.15,
        2,
        (500, 2700),
    ),
    "cough": Kind(("Cough",), 0.20, 1, (250, 1900)),
    "snore": Kind(("Snoring",), 0.30, 2, (80, 360)),
    "vacuum": Kind(("Vacuum cleaner",), 0.10, 2, (350, 3700)),
    "clap": Kind(("Clapping", "Applause"), 0.10, 1, (600, 2600)),
    "firework": Kind(("Fireworks", "Firecracker"), 0.10, 1, (150, 1200)),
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
        """Последние :data:`SECONDS` секунды, моно, 16 кГц, от -1 до 1 - что в них слышно, самое верное первым."""
        stream = self._model.create_stream()
        stream.accept_waveform(RATE, np.asarray(samples, dtype=np.float32))
        sure = {event.index: event.prob for event in self._model.compute(stream, self._count)}
        found = []
        for name, kind in SOUNDS.items():
            best = max(sure.get(place, 0.0) for place in self._places[name])
            self._row[name] = self._row[name] + 1 if best >= kind.border else 0
            if self._row[name] >= kind.times:
                found.append(Sound(name, round(float(best), 3), kind.band))
        return sorted(found, key=lambda sound: -sound.sure)


__all__ = ["EVERY_S", "FOLDER", "Kind", "RATE", "SECONDS", "SOUNDS", "Sound", "SoundTags"]
