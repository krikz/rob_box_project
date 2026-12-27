"""Галерея лиц для главного README: двенадцать сцен сразу, кадры рисует тот же код, что и на роботе.

    python tools/led_face_lab/readme_faces.py docs/assets/readme/faces.webp

Поменялось лицо - запустить заново. Нужны numpy, Pillow и сабмодуль ``src/ros2leds``.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "src" / "rob_box_animations"), str(ROOT / "src" / "ros2leds" / "led_matrix_effects")]

from rob_box_animations.face import states  # noqa: E402
from rob_box_animations.face.scene import FaceContext, Scene  # noqa: E402

FPS, SECONDS = 12.5, 6.0
#: Полная яркость кадра сцены: байт светодиода ``v`` на роботе светит как ``v * 25 // 255``.
FULL = 25.0
COLUMNS, CELL, PAD = 4, (300, 128), 18
PITCH, PANEL_GAP = 6, 14
#: Сцена, подпись, с какой секунды сцены начать.
FACES = (
    ("idle_stare", "осматривается", 2.0), ("surprised", "удивился", 0.0), ("wink", "подмигнул", 0.0),
    ("angry", "злится", 0.0), ("crying", "плачет", 0.0), ("blooming", "расцвёл", 0.0),
    ("hypnotoad", "гипножаба", 0.0), ("music_shades", "диджей", 0.0), ("police_lights", "патруль", 0.0),
    ("low_battery", "садится батарея", 0.0), ("taped_mouth", "просили помолчать", 0.0),
    ("new_year_eve", "полночь 31 декабря", 1.6),
)


def context(name: str, number: int) -> FaceContext:
    """Что лицо слышит: диджею нужны доли и полосы звука, остальным - ничего."""
    if name != "music_shades":
        return FaceContext()
    bands = [abs(math.sin(number * 0.9 + band * 1.7)) * (1 - band / 20) for band in range(13)]
    return FaceContext(bpm=120.0, beat_phase=(number / FPS * 2) % 1.0, bands=bands)


def dot() -> np.ndarray:
    """Светодиод: круглая точка в клетке ``PITCH``."""
    middle = (PITCH - 1) / 2
    y, x = np.mgrid[0:PITCH, 0:PITCH]
    return np.clip(2.75 - np.hypot(x - middle, y - middle), 0.0, 1.0)


def panels(frame, left: int, top: int):
    """Панели лица и где они лежат: глаз, рот двумя рядами ниже, глаз."""
    x = left
    for panel, drop in ((frame.eye_l, 0), (frame.mouth, 2), (frame.eye_r, 0)):
        pixels = np.asarray(panel, dtype=float) / FULL
        yield pixels, x, top + drop * PITCH
        x += pixels.shape[1] * PITCH + PANEL_GAP


def corner(index: int) -> tuple[int, int]:
    return PAD + index % COLUMNS * (CELL[0] + PAD), PAD + index // COLUMNS * (CELL[1] + PAD)


def rounded(size: tuple[int, int], radius: int) -> Image.Image:
    mask = Image.new("L", (size[0] * 2, size[1] * 2), 0)
    ImageDraw.Draw(mask).rounded_rectangle((0, 0, size[0] * 2 - 1, size[1] * 2 - 1), radius * 2, fill=255)
    return mask.resize(size, Image.LANCZOS)


def backdrop(size: tuple[int, int]) -> Image.Image:
    """Фон, карточки и подписи - одинаковые во всех кадрах."""
    y, x = np.mgrid[0:size[1], 0:size[0]]
    slant = ((x / size[0] + y / size[1]) / 2)[..., None]
    picture = Image.fromarray((np.array([18, 15, 36]) + slant * np.array([16, 11, 37])).astype(np.uint8)).convert("RGB")
    draw = ImageDraw.Draw(picture)
    font = ImageFont.truetype(str(ROOT / "assets" / "fonts" / "PTSans-Bold.ttf"), 18)
    for index, (_scene, title, _begin) in enumerate(FACES):
        left, top = corner(index)
        right, bottom = left + CELL[0], top + CELL[1]
        draw.rounded_rectangle((left, top, right, bottom), 16, fill=(10, 8, 22), outline=(64, 54, 111), width=2)
        draw.text((left + CELL[0] / 2, bottom - 22), title, font=font, fill=(196, 189, 227), anchor="mm")
    return picture


def render() -> list[Image.Image]:
    rows = math.ceil(len(FACES) / COLUMNS)
    size = COLUMNS * (CELL[0] + PAD) + PAD, rows * (CELL[1] + PAD) + PAD
    back, mask, led = np.asarray(backdrop(size), dtype=float) / 255.0, rounded(size, 28), dot()
    scenes = [Scene(states.SCENES[name]) for name, _title, _begin in FACES]
    wide = (8 + 25 + 8) * PITCH + 2 * PANEL_GAP
    frames = []
    for number in range(round(FPS * SECONDS)):
        light = np.zeros((size[1], size[0], 3))
        off = np.zeros((size[1], size[0], 1))
        for index, (name, _title, begin) in enumerate(FACES):
            left, top = corner(index)
            frame = scenes[index].frame(begin + number / FPS, context(name, number))
            for pixels, x, y in panels(frame, left + (CELL[0] - wide) // 2, top + 22):
                high, across = pixels.shape[0] * PITCH, pixels.shape[1] * PITCH
                dots = np.tile(led, pixels.shape[:2])[..., None]
                light[y:y + high, x:x + across] = pixels.repeat(PITCH, 0).repeat(PITCH, 1) * dots
                off[y:y + high, x:x + across] = dots
        shine = Image.fromarray((np.clip(light, 0, 1) * 255).astype(np.uint8))
        near, far = (np.asarray(shine.filter(ImageFilter.GaussianBlur(r)), dtype=float) / 255.0 for r in (5, 13))
        picture = back + off * np.array([0.045, 0.042, 0.06]) + np.sqrt(np.clip(light, 0, 1)) * 0.96
        picture += near * 0.85 + far * 0.55
        image = Image.fromarray((np.clip(picture, 0, 1) * 255).astype(np.uint8)).convert("RGBA")
        image.putalpha(mask)
        frames.append(image)
    return frames


def main() -> None:
    target = Path(sys.argv[1] if len(sys.argv) > 1 else ROOT / "docs" / "assets" / "readme" / "faces.webp")
    frames = render()
    animation = {"save_all": True, "append_images": frames[1:], "duration": round(1000 / FPS), "loop": 0}
    frames[0].save(target, quality=72, method=4, **animation)
    print(f"{target}: кадров {len(frames)}, {target.stat().st_size // 1024} КБ")


if __name__ == "__main__":
    main()
