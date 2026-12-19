#!/usr/bin/env python3
"""Медиатека сюжетов студии: новые записи -> клипы на проверку владельцу -> «Показывать» / «Не показывать».

Клипы режет движок feed-studio (`library-scan`: окна по главам из субтитров `<видео>.srt` или по склейкам,
`privacy: check`) в медиатеке на хосте студии (`media` в docker/studio/feed-studio.json, папка `incoming/`).
В сюжетный пост клип идёт только после кнопки «Показывать» (`library-set --privacy ok`): лица и имена
в кадре решает человек, студия за него не решает (правило канала). Звук не берётся никогда. Эпик #6310.

    python3 scripts/telegram/studio_library.py scan      # крон «studio: медиатека»: лист кадров с кнопками Шифу
"""

from __future__ import annotations

import argparse
import html
import json
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Callable, List, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent))

REPO = Path(__file__).resolve().parents[2]
CONFIG = REPO / "docker" / "studio" / "feed-studio.json"
STATE = REPO / "docker" / "studio" / "state.json"
PRIVACY = {"ok": "ok", "no": "no"}  # кнопка -> приватность клипа
ANSWERS = {"ok": "показываем в сюжетах", "no": "не показываем"}

Runner = Callable[..., subprocess.CompletedProcess]


def load_config(path: Path = CONFIG) -> dict:
    return json.loads(Path(path).read_text(encoding="utf-8"))


def engine(cfg: dict, args: List[str], run: Runner = subprocess.run) -> subprocess.CompletedProcess:
    """Команда движка ровно закреплённой версии (`ref`), как у роликов студии."""
    fs_dir = cfg["dir"]
    head = run(["git", "-C", fs_dir, "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    if head != cfg["ref"]:
        run(["git", "-C", fs_dir, "fetch", "-q", "origin"], check=True)
        run(["git", "-C", fs_dir, "checkout", "-q", "--detach", cfg["ref"]], check=True)
    return run([sys.executable, "-m", "feedstudio.cli", *args], cwd=fs_dir, capture_output=True, text=True)


def register(state: dict, clips: List[dict]) -> List[str]:
    """Новые клипы — в state["clips"] под короткими номерами: callback_data Telegram — не длиннее 64 байт."""
    registry = state.setdefault("clips", {})
    first = max((int(key) for key in registry if key.isdigit()), default=0) + 1
    keys = []
    for offset, clip in enumerate(clips):
        key = str(first + offset)
        registry[key] = {
            "id": clip["id"],
            "privacy": "check",
            "title": clip.get("title", ""),
            "file": clip.get("file", ""),
        }
        keys.append(key)
    return keys


def offer_keyboard(keys: List[str]) -> dict:
    rows = [
        [
            {"text": f"{number}: показывать", "callback_data": f"studio:clip:{key}:ok"},
            {"text": f"{number}: нет", "callback_data": f"studio:clip:{key}:no"},
        ]
        for number, key in enumerate(keys, 1)
    ]
    return {"inline_keyboard": rows}


def offer_caption(clips: List[dict]) -> str:
    """Подпись к листу кадров (HTML, ≤ 1024): что за клипы и что решает кнопка."""
    lines = [
        "<b>Медиатека: новые клипы на проверку</b>",
        "Строка на клип: начало, середина, конец. Звук в посты не идёт.",
        "",
    ]
    for number, clip in enumerate(clips, 1):
        title = clip.get("title") or "без подписи"
        title = title if len(title) <= 60 else title[:59].rstrip() + "…"
        lines.append(f"{number}) {clip['date'][5:]}, {clip['len']:.0f} с — {html.escape(title)}")
    lines += ["", "«показывать» — клип может уйти в сюжетный пост; «нет» — не показываем никогда."]
    text = "\n".join(lines)
    return text if len(text) <= 1000 else text[:997] + "…"


def scan(bot, cfg: dict, state_path: Path, chat_id: int, run: Runner = subprocess.run, out=print) -> int:
    """Новые видео медиатеки -> клипы `check` -> лист кадров Шифу с кнопками. Возвращает число клипов."""
    import studio_state as st

    sheet = Path(tempfile.mkdtemp(prefix="studio_library_")) / "sheet.jpg"
    proc = engine(
        cfg,
        ["library-scan", "--profile", cfg["profile"], "--media", cfg["media"], "--sheet", str(sheet), "--json"],
        run=run,
    )
    if proc.returncode != 0:
        out(f"[studio-library] library-scan: код {proc.returncode}: {(proc.stderr or '').strip()[-300:]}")
        return -1
    found = json.loads((proc.stdout or "").strip().splitlines()[-1] or "{}")
    clips = found.get("clips") or []
    if not clips:
        out("[studio-library] новых видео нет")
        return 0
    with st.state_transaction(state_path) as state:
        keys = register(state, clips)
    result = bot.send_media(chat_id, Path(found["sheet"]), caption=offer_caption(clips), keyboard=offer_keyboard(keys))
    if not result.get("ok"):
        out(f"[studio-library] лист не отправлен: {result.get('description')}")
        return -1
    out(f"[studio-library] на проверку Шифу: {len(clips)} клипов ({', '.join(clip['id'] for clip in clips)})")
    return len(clips)


def apply_clip_action(
    state: dict, key: str, action: str, cfg: Optional[dict] = None, run: Runner = subprocess.run
) -> str:
    """Кнопка Шифу по клипу: приватность в медиатеке движка и отметка в состоянии. Текст ответа."""
    record = (state.get("clips") or {}).get(key)
    if record is None:
        return "Этого клипа уже нет в списке на проверку."
    privacy = PRIVACY.get(action)
    if privacy is None:
        return "Непонятное действие."
    cfg = cfg or load_config()
    proc = engine(cfg, ["library-set", "--media", cfg["media"], "--id", record["id"], "--privacy", privacy], run=run)
    if proc.returncode != 0:
        return f"Не записал решение по клипу {key}: {(proc.stderr or '').strip()[-200:]}"
    record["privacy"] = privacy
    return f"Клип {key}: {ANSWERS[action]}."


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("command", choices=["scan"])
    ap.add_argument("--state", type=Path, default=STATE)
    args = ap.parse_args(argv)
    import channel_studio as cs

    found = scan(cs.StudioBot(), load_config(), args.state, cs.SHIFU_CHAT_ID)
    return 0 if found >= 0 else 1


if __name__ == "__main__":
    sys.exit(main())
