#!/usr/bin/env python3
"""Облако точек (PLY) от Шифу → ролик-пролёт движком feed-studio → обычный пост по файлу (21.12: скан мастерской).

Шифу переслал студии PLY-скан мастерской с камеры глубины робота и попросил «пролёт изнутри». Студия отвечала «пост
с ним не соберу: только фото, GIF, видео». Теперь пролёт рисует код движка (`feedstudio.cli cloud`, без модели),
дальше — тот же путь поста по файлу: слова Шифу, справка из проекта, одна попытка писателя, черновик с кнопками.

Кадры нарисованы по точкам скана — это не съёмка камерой: так сказано и в факте для писателя, и строкой в посте (код).
"""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path
from typing import Callable, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parent))

import studio_feed_reel as feed_reel  # noqa: E402

CLOUD_EXT = (".ply",)
SECONDS = 12.0  # длина пролёта: круг изнутри, подъём, облёт сверху
TIMEOUT = 600  # с на рисование: 360 кадров 1080×1920 на хосте студии — 78 с в 4 процесса (feed-studio#34)
TITLE, SUBTITLE = "3D-скан", "нарисовано по точкам скана робота"
NOTE = "Ролик нарисован по точкам скана, это не съёмка камерой."


def is_cloud(path: Path) -> bool:
    return Path(path).suffix.lower() in CLOUD_EXT


def render(path: Path, run: Callable = subprocess.run) -> Tuple[object, dict, str]:
    """(MP4 рядом с PLY или None, числа скана, причина неудачи). Движок — на версии из feed-studio.json."""
    config = feed_reel.load_config()
    if not config.get("dir"):
        return None, {}, "движок роликов не настроен (docker/studio/feed-studio.json)"
    reason = feed_reel.ensure_ref(config, run)
    if reason:
        return None, {}, reason
    path = Path(path)
    out = path.with_name(path.stem + ".flight.mp4")
    stats_path = path.with_name(path.stem + ".flight.json")
    args = ["cloud", str(path), str(out), "--seconds", str(SECONDS), "--title", TITLE, "--subtitle", SUBTITLE,
            "--json", str(stats_path)]  # fmt: skip
    if config.get("brand"):
        args += ["--brand", str(config["brand"])]
    try:
        done = feed_reel._engine(config, run)(args, TIMEOUT)
    except subprocess.TimeoutExpired:
        return None, {}, f"движок рисовал пролёт дольше {TIMEOUT // 60} мин"
    except OSError as exc:
        return None, {}, f"движок не запустился: {type(exc).__name__}"
    if done.returncode != 0 or not out.is_file():
        return None, {}, f"движок не нарисовал пролёт: {feed_reel._tail(done)}"
    try:
        stats = json.loads(stats_path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        stats = {}
    return out, stats, ""


def evidence(stats: dict) -> list:
    """Строки факта для писателя: что это за файл и что ролик нарисован, а не снят."""
    lines = []
    if stats.get("points"):
        size = stats.get("size_m") or []
        span = f", размах примерно {size[0]:.1f} × {size[1]:.1f} м".replace(".", ",") if len(size) >= 2 else ""
        points = f"{int(stats['points']):,}".replace(",", " ")
        lines.append(f"Файл — облако точек (3D-скан): {points} цветных точек{span}.")
    lines.append("Ролик к посту студия нарисовала по точкам скана: круг изнутри с точки съёмки и облёт сверху; "
                 "это не съёмка камерой.")  # fmt: skip
    return lines


def with_note(body: str) -> str:
    """Строка «нарисовано по точкам» — в пост кодом, перед хэштегами: писатель может её и не сказать."""
    if NOTE in body:
        return body
    lines = body.rstrip().split("\n")
    tail = []
    while lines and (lines[-1].strip().startswith("#") or not lines[-1].strip()):
        tail.insert(0, lines.pop())
    tags = "\n".join(line for line in tail if line.strip())
    return "\n".join(lines).rstrip() + f"\n\n<i>{NOTE}</i>" + (f"\n\n{tags}" if tags else "")
