#!/usr/bin/env python3
"""patrol_probe.py — что робот заметит на снимке комнаты: открытое окно, горящий свет, вода на полу.

Чем проверено и где врёт — ``docs/research/2026-12-30-what-a-patrol-notices.md``. Модель и ключ те же, которыми робот
смотрит на вещи, поэтому запускать в контейнере ``vision-hailo``; ключ не печатается::

    ssh <Vision Pi> "docker exec -i vision-hailo bash -c \
        'source /ws/install/setup.bash && python3 - /tmp/room.jpg'" < scripts/research/patrol_probe.py

На снимок один вопрос, около 0,2 ¢ и шести секунд. Тёмный снимок сначала осветляется: без этого модель не видит ни
лампы, ни половины окон.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import sys
from pathlib import Path

import cv2
import numpy as np

SEEN = ("yes", "no", "not_visible")
QUESTIONS = {
    "window": "Открыто ли хоть одно окно: створка распахнута или приоткрыта. Окна закрыты - no, окон не видно - not_visible.",
    "water": "Есть ли на полу вода: лужа, потоп, мокрая грязь. Блеск чистого сухого пола и отражения ламп в нём - не вода. "
    "Пола не видно - not_visible.",
    "light": "Горит ли в помещении хоть одна лампа. Светло только из окон - no.",
}
PROMPT = "Ты робот, ночью обходишь здание. На снимке помещение. Ответь на вопросы честно, не угадывай.\n" + "\n".join(
    f"{name}: {words}" for name, words in QUESTIONS.items()
)
REPORT = {
    "window": {"yes": "окно открыто", "no": "окна закрыты", "not_visible": "окон не видно"},
    "light": {"yes": "свет горит", "no": "свет не горит", "not_visible": "про свет не понял"},
    "water": {"yes": "НА ПОЛУ ВОДА", "no": "на полу сухо", "not_visible": "пола не видно"},
}
#: Ярче этого самые светлые точки снимка (из 255) — осветлять незачем.
BRIGHT_ENOUGH = 100.0


def brighten(picture: np.ndarray) -> np.ndarray:
    """Тёмный снимок светлее и без зерна; светлый — как был. На Raspberry Pi 5 кадр 1280×720 — 0,15 с."""
    smooth = cv2.bilateralFilter(cv2.GaussianBlur(picture, (3, 3), 0), 5, 14, 3).astype(np.float32)
    top = float(np.percentile(smooth.max(axis=2), 99.0))
    if top >= BRIGHT_ENOUGH:
        return picture
    return (255.0 * (smooth / max(8.0, top)).clip(0.0, 1.0) ** 0.8).astype(np.uint8)


def reading(said: str) -> dict:
    """Ответы модели по каждому вопросу; чего нет или не разобрать — ``not_visible``."""
    found = re.search(r"\{.*\}", said, re.S)
    try:
        answers = json.loads(found.group(0)) if found else {}
    except ValueError:
        answers = {}
    return {name: answers.get(name) if answers.get(name) in SEEN else "not_visible" for name in QUESTIONS}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("photos", type=Path, nargs="+")
    options = parser.parse_args()

    from rob_box_perception import vision_llm

    describe, about = vision_llm.describer_from_env(os.environ)
    if describe is None:
        sys.exit(about)
    for path in options.photos:
        picture = cv2.imread(str(path))
        if picture is None:
            print(f"{path.name}: не читается")
            continue
        shrink = 1280 / max(picture.shape[:2])
        if shrink < 1:
            picture = cv2.resize(picture, None, fx=shrink, fy=shrink, interpolation=cv2.INTER_AREA)
        jpeg = cv2.imencode(".jpg", brighten(picture), [cv2.IMWRITE_JPEG_QUALITY, 88])[1].tobytes()
        answers = reading(describe(jpeg, PROMPT, {name: " | ".join(SEEN) for name in QUESTIONS}))
        print(f"{path.name}: " + ", ".join(REPORT[name][answers[name]] for name in REPORT), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
