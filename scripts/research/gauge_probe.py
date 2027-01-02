#!/usr/bin/env python3
"""gauge_probe.py — в зелёном ли стрелка огнетушителя на фото: найти шкалу, увеличить, спросить модель дважды.

Чем проверено и где врёт — ``docs/research/2026-12-30-can-the-robot-read-a-gauge.md``. Модель и ключ те же, что читают
таблички, поэтому запускать в контейнере ``vision-hailo``; ключ не печатается::

    ssh <Vision Pi> "docker exec -i vision-hailo bash -c \
        'source /ws/install/setup.bash && python3 - /tmp/photo.jpg --crops /tmp/gauges'" < scripts/research/gauge_probe.py

На фото четыре вопроса, около 0,15 ¢. Верим, только если оба чтения сказали одно; разошлись или не разобрали — «посмотри
сам».
"""

from __future__ import annotations

import argparse
import os
import re
import sys
import time
from pathlib import Path
from typing import Callable, Dict, Optional, Tuple

import cv2
import numpy as np

Ask = Callable[[np.ndarray, str, Dict[str, object]], str]
Box = Tuple[float, float, float, float]

#: Зелёный сектор у огнетушителей сверху; половина его ширины и полоса у края, где решает человек, градусы.
GREEN_HALF, BORDER = 14.0, 8.0
WORDS = {"green": "ok", "red_left": "low", "red_right": "high"}
BOX = {"box": ["x1", "y1", "x2", "y2"]}
BOX_WORDS = "x1, y1, x2, y2 - левый верхний и правый нижний угол в долях снимка от 0 до 1000. "

FIND = (
    "На фото огнетушитель. Найди у его вентиля маленький круглый указатель давления со стрелкой. Верни его рамку: "
    + BOX_WORDS
    + "Нет указателя - пустой список. Ответ - только JSON."
)
TIGHTEN = (
    "Крупно: место у вентиля огнетушителя. Найди круглый циферблат указателя давления: стекло, дуга или кольцо с "
    "зелёным и красным, стрелка. Верни рамку самого циферблата: "
    + BOX_WORDS
    + "Циферблата нет или он повёрнут боком - пустой список. Ответ - только JSON."
)
COLOUR = (
    "Крупно: круглый указатель давления огнетушителя. Сверху зелёный сектор, слева и справа красные. Чёрная стрелка "
    "начинается у чёрного кружка в середине. На какой сектор показывает её длинный конец? green - зелёный, red_left - "
    "красный слева, red_right - красный справа, unreadable - не разобрать. Ответ - только JSON."
)
CLOCK = (
    "Крупно: циферблат указателя давления огнетушителя. Представь его часами: 12 - вверх, 3 - вправо, 9 - влево. Найди "
    "ось стрелки и её остриё. Стрелка - тонкая чёрная от оси внизу или в середине либо короткий жёлтый клин у круглой "
    "пружины. needle_clock - куда от оси показывает остриё, например 10.5. Стрелку не видно, она смазана или закрыта - "
    "null. Ответ - только JSON."
)


def box_of(said: str) -> Optional[Box]:
    """Рамка из ответа, доли 0..1; ``None`` — шкалы нет. Кавычки у чисел модель ставит через раз."""
    found = [float(number) / 1000 for number in re.findall(r"-?\d+(?:\.\d+)?", said.split("[", 1)[-1])]
    if len(found) != 4 or found[2] <= found[0] or found[3] <= found[1]:
        return None
    return found[0], found[1], found[2], found[3]


def square(box: Box, left: float, top: float, width: float, height: float) -> Tuple[float, float, float]:
    """Рамка в долях куска снимка → её середина и большая сторона в точках всего снимка."""
    x = left + (box[0] + box[2]) / 2 * width
    y = top + (box[1] + box[3]) / 2 * height
    return x, y, max((box[2] - box[0]) * width, (box[3] - box[1]) * height)


def close_up(picture: np.ndarray, x: float, y: float, side: float, size: int = 640) -> np.ndarray:
    """Квадрат со стороной ``side`` вокруг точки, увеличенный до ``size``; за краем снимка — чёрное."""
    left, top, side = round(x - side / 2), round(y - side / 2), max(1, round(side))
    part = picture[max(0, top) : max(0, top + side), max(0, left) : max(0, left + side)]
    canvas = np.zeros((side, side, 3), np.uint8)
    row, column = max(0, -top), max(0, -left)
    canvas[row : row + part.shape[0], column : column + part.shape[1]] = part
    return cv2.resize(canvas, (size, size), interpolation=cv2.INTER_AREA if side > size else cv2.INTER_CUBIC)


def by_colour(said: str) -> str:
    """``ok``, ``low``, ``high`` или ``?`` из ответа о секторе."""
    found = re.search("|".join(WORDS), said)
    return WORDS[found.group(0)] if found else "?"


def by_clock(said: str) -> str:
    """То же из направления стрелки «часами». О зелёном секторе модель не спрашиваем: его края она называет наугад."""
    found = re.search(r'"needle_clock"\s*:\s*"?(-?\d+(?:\.\d+)?)', said)
    if not found:
        return "?"
    side = (float(found.group(1)) * 30 + 180) % 360 - 180
    if abs(abs(side) - GREEN_HALF) < BORDER:
        return "?"
    return "ok" if abs(side) < GREEN_HALF else ("low" if side < 0 else "high")


def verdict(colour: str, clock: str) -> str:
    """Оба чтения сказали одно — ответ; иначе смотрит человек."""
    if colour != clock or colour == "?":
        return "посмотри сам"
    return {"ok": "в норме", "low": "мало давления", "high": "много давления"}[colour]


def read_gauge(picture: np.ndarray, ask: Ask) -> Tuple[str, str, Optional[np.ndarray]]:
    """Вердикт, что ответили оба чтения, и вырезка шкалы."""
    where = box_of(ask(picture, FIND, BOX))
    if where is None:
        return "шкалы не видно", "", None
    x, y, side = square(where, 0, 0, picture.shape[1], picture.shape[0])
    near = close_up(picture, x, y, 2 * side)
    # Второй взгляд отсекает придуманные шкалы и сажает рамку точно; режем снова из снимка, там больше точек.
    dial = box_of(ask(near, TIGHTEN, BOX))
    if dial is None:
        return "шкалы не видно", "", near
    x, y, side = square(dial, x - side, y - side, 2 * side, 2 * side)
    face = close_up(picture, x, y, 1.12 * side)
    colour = by_colour(ask(face, COLOUR, {"needle": " | ".join((*WORDS, "unreadable"))}))
    clock = by_clock(ask(face, CLOCK, {"needle_clock": "число или null"}))
    return verdict(colour, clock), f"цвет {colour}, часы {clock}", face


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("photos", type=Path, nargs="+")
    parser.add_argument("--crops", type=Path, help="куда сложить вырезки шкал")
    parser.add_argument("--pause", type=float, default=3.0, help="секунд между вопросами: ключ общий с роботом")
    options = parser.parse_args()

    from rob_box_perception import vision_llm

    describe, about = vision_llm.describer_from_env(os.environ, reading=True)
    if describe is None:
        sys.exit(about)

    def ask(picture: np.ndarray, prompt: str, schema: Dict[str, object]) -> str:
        shrink = 1280 / max(picture.shape[:2])
        if shrink < 1:
            picture = cv2.resize(picture, None, fx=shrink, fy=shrink, interpolation=cv2.INTER_AREA)
        jpeg = cv2.imencode(".jpg", picture, [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes()
        time.sleep(options.pause)
        try:
            return describe(jpeg, prompt, schema)
        except OSError:  # срок или отказ облака: второй раз отвечает почти всегда
            time.sleep(5 * options.pause)
            return describe(jpeg, prompt, schema)

    for path in options.photos:
        try:
            result, details, crop = read_gauge(cv2.imread(str(path)), ask)
        except Exception as error:  # noqa: BLE001 — сбой сети на одном фото не губит остальные
            result, details, crop = "сбой", type(error).__name__, None
        print(f"{path.name}: {result}" + (f" ({details})" if details else ""), flush=True)
        if options.crops and crop is not None:
            options.crops.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(options.crops / path.name), crop)
    return 0


if __name__ == "__main__":
    sys.exit(main())
