#!/usr/bin/env python3
"""Ролик feed-studio (дайджест недели или сюжетный пост) → черновик студии (post.json) для `channel_studio.py post`.

Раскадровку, ролик и подпись делает движок feed-studio (отдельный репозиторий, слово Шифу 19.12,
эпик #6310). Здесь — только перевод в формат студии и проверка тем же валидатором, что у
публикатора (`channel_lib.validate`): черновик, который нельзя выпустить в канал, Шифу не уходит.

    python3 scripts/telegram/studio_digest_post.py board.json digest.mp4 --out post.json
    python3 scripts/telegram/studio_digest_post.py board.json story.mp4 --out post.json
"""

from __future__ import annotations

import argparse
import html
import json
import re
import sys
from datetime import datetime, timezone
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import channel_lib as lib  # noqa: E402
import studio_feed_ledger as feed_ledger  # noqa: E402

REPO = Path(__file__).resolve().parents[2]


NOTES = {"digest": "дайджест недели", "story": "сюжетный пост"}


def post_id(board: dict) -> str:
    """robbox-week-2026-51 → d2026w51 (дайджест на неделю); robbox-story-2026-12-22 → s20261222 (сюжет на день)."""
    board_id = str(board.get("id", ""))
    week = re.search(r"-week-(\d{4})-(\d{1,2})$", board_id)
    if week:
        return f"d{week.group(1)}w{int(week.group(2)):02d}"
    story = re.search(r"-story-(\d{4})-(\d{2})-(\d{2})$", board_id)
    if story:
        return f"s{story.group(1)}{story.group(2)}{story.group(3)}"
    raise ValueError(
        f"id раскадровки {board_id!r} не похож на «<канал>-week-<год>-<неделя>» или «<канал>-story-<дата>»"
    )


def build_post(board: dict, video: Path) -> dict:
    caption = (board.get("caption") or "").strip()
    if not caption:
        raise ValueError("в раскадровке нет подписи (caption)")
    first = caption.splitlines()[0]
    title = html.unescape(re.sub(r"<[^>]+>", "", first)).strip()
    manifest = feed_ledger.from_board(board, str(video))
    return {
        "id": post_id(board),
        "title": title,
        "body_html": caption,
        "tags": lib.extract_tags(caption),
        "media_path": str(video),
        "note": NOTES.get(board.get("kind", "digest"), "ролик студии"),
        **({"feed_studio": manifest} if manifest else {}),
    }


def problems(post: dict, repo_root: Path = REPO) -> list:
    """Проблемы черновика глазами публикатора; пусто — его можно выпустить в канал."""
    draft = lib.Post(
        path=Path(f"{post['id']}.md"),
        status="approved",
        media=post["media_path"],
        not_before=datetime.now(timezone.utc),
        message_id=None,
        posted_at=None,
        hashtags=list(post["tags"]),
        body=post["body_html"],
    )
    return lib.validate(draft, repo_root)


def write_problems(out: Path, items: list) -> Path:
    """Причины рядом с черновиком (problems.txt): их пересказывает Шифу обёртка слота, когда черновика нет."""
    path = Path(out).with_name("problems.txt")
    lines = [f"• {item}" for item in list(dict.fromkeys(items))[:6]] or ["• причина не названа"]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return path


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("board", type=Path, help="раскадровка feed-studio (board.json)")
    ap.add_argument("video", type=Path, help="ролик (MP4)")
    ap.add_argument("--out", type=Path, required=True, help="куда записать post.json")
    args = ap.parse_args(argv)
    board = json.loads(args.board.read_text(encoding="utf-8"))
    review = board.get("copy_review") or {}
    if review.get("state") == "needs_edit":
        print("[studio-digest] текст требует редактуры — черновик с кнопкой не отправляю:")
        for item in review.get("problems", []):
            print(f"  - {item}")
        write_problems(args.out, review.get("problems", []))
        return 1
    post = build_post(board, args.video.resolve())
    found = problems(post)
    if found:
        print("[studio-digest] черновик не годится в канал — Шифу не отправляю:")
        for item in found:
            print(f"  - {item}")
        write_problems(args.out, found)
        return 1
    args.out.write_text(json.dumps(post, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"[studio-digest] черновик {post['id']} ({board.get('theme', '')}): {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
