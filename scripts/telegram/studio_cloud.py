#!/usr/bin/env python3
"""Облако точек (PLY) от Шифу → ролик-пролёт движком feed-studio → обычный пост по файлу (21.12: скан мастерской).

Шифу переслал студии PLY-скан мастерской с камеры глубины робота и попросил «пролёт изнутри». Студия отвечала «пост
с ним не соберу: только фото, GIF, видео». Теперь пролёт рисует код движка (`feedstudio.cli cloud`, без модели),
дальше — тот же путь поста по файлу: слова Шифу, справка из проекта, одна попытка писателя, черновик с кнопками.

Кадры нарисованы по точкам скана — это не съёмка камерой: так сказано и в факте для писателя, и строкой в посте (код).

22.12 Шифу написал в чат к черновику со сканом «сделай прикольный пролёт по мастерской, будто мы шмель или муха», а
студия собрала карточку поста: про скан просьба «Видео» не знала. Теперь просьба о пролёте к черновику про скан
рисует пролёт по последнему облаку из папки входящих (``flight_request``): «муха», «шмель», «полёт» — путь мухи
(feed-studio ``--style fly``), иначе прежний круг и облёт сверху; «другой» — другой маршрут той же мухи.
"""

from __future__ import annotations

import json
import re
import subprocess
import sys
import time
from pathlib import Path
from typing import Callable, Optional, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parent))

import studio_feed_reel as feed_reel  # noqa: E402

CLOUD_EXT = (".ply",)
SECONDS = 12.0  # длина пролёта: круг изнутри, подъём, облёт сверху
TIMEOUT = 600  # с на рисование: 360 кадров 1080×1920 на хосте студии — 78 с в 4 процесса (feed-studio#34)
TITLE, SUBTITLE = "3D-скан", "нарисовано по точкам скана робота"
FLY_TITLE, FLY_SUBTITLE = "Глазами мухи", "по 3D-скану, нарисовано по точкам"
NOTE = "Ролик нарисован по точкам скана, это не съёмка камерой."
FLY_WORDS = ("мух", "шмел", "пчел", "полёт", "полет", "летит", "летать", "лётом")
FLIGHT_WORDS = FLY_WORDS + ("пролёт", "пролет", "облёт", "облет", "пролети", "облети")
SCAN_WORDS = ("скан", "облак", "3d", "3д")
NEW_ROUTE_WORDS = ("друг", "нов", "иначе", "ещё вариант", "еще вариант", "заново", "пересобер")
SCAN_MAX_AGE_DAYS = 14


def is_cloud(path: Path) -> bool:
    return Path(path).suffix.lower() in CLOUD_EXT


def point_cloud(path: Path) -> bool:
    """PLY с одними точками, без граней: «кубики» того же скана (меш) движок нарисовал бы как углы кубов."""
    try:
        with Path(path).open("rb") as handle:
            head = handle.read(4096).decode("latin-1")
    except OSError:
        return False
    if not head.startswith("ply"):
        return False
    faces = re.search(r"element\s+face\s+(\d+)", head)
    return not faces or int(faces.group(1)) == 0


def latest_scan(inbox: Path, now: Optional[float] = None, max_age_days: int = SCAN_MAX_AGE_DAYS) -> Optional[Path]:
    """Самое свежее облако точек из входящих Шифу (не старше ``max_age_days``)."""
    now = time.time() if now is None else now
    found = []
    for path in Path(inbox).glob("*"):
        if not is_cloud(path) or not path.is_file() or now - path.stat().st_mtime > max_age_days * 86400:
            continue
        if point_cloud(path):
            found.append((path.stat().st_mtime, path))
    return max(found)[1] if found else None


def flight_request(record: dict, request: str) -> bool:
    """Просьба о пролёте к черновику про скан: слова полёта в просьбе и скан в черновике (текст или прошлый пролёт)."""
    low = (request or "").lower()
    if not any(word in low for word in FLIGHT_WORDS):
        return False
    about = f"{record.get('title') or ''} {record.get('body_html') or ''} {record.get('media_choice') or ''}".lower()
    return any(word in about for word in SCAN_WORDS) or any(word in low for word in SCAN_WORDS)


def flight_style(request: str) -> str:
    low = (request or "").lower()
    return "fly" if any(word in low for word in FLY_WORDS) else "orbit"


def flight_seed(record: dict, request: str) -> int:
    """Тот же маршрут, пока не попросили другой: «другой», «ещё вариант» — следующий seed."""
    last = record.get("last_motion") or {}
    seed = int(last.get("seed") or 0) if last.get("template") == "cloud" else 0
    low = (request or "").lower()
    return seed + 1 if last.get("template") == "cloud" and any(word in low for word in NEW_ROUTE_WORDS) else seed


def render(path: Path, run: Callable = subprocess.run, style: str = "orbit", seed: int = 0) -> Tuple[object, dict, str]:
    """(MP4 рядом с PLY или None, числа скана, причина неудачи). Движок — на версии из feed-studio.json."""
    config = feed_reel.load_config()
    if not config.get("dir"):
        return None, {}, "движок роликов не настроен (docker/studio/feed-studio.json)"
    reason = feed_reel.ensure_ref(config, run)
    if reason:
        return None, {}, reason
    path = Path(path)
    suffix = ".flight" if style == "orbit" else f".fly-{seed}"
    out = path.with_name(path.stem + suffix + ".mp4")
    stats_path = path.with_name(path.stem + suffix + ".json")
    title, subtitle = (TITLE, SUBTITLE) if style == "orbit" else (FLY_TITLE, FLY_SUBTITLE)
    args = ["cloud", str(path), str(out), "--seconds", str(SECONDS), "--title", title, "--subtitle", subtitle,
            "--json", str(stats_path)]  # fmt: skip
    if style != "orbit":
        args += ["--style", style, "--seed", str(seed)]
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
