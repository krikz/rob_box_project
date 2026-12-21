#!/usr/bin/env python3
"""Проверка черновика агента студии теми же правилами, что у публикатора (#6765). Пусто — годится."""
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import channel_lib as lib  # noqa: E402


def problems(post_path: Path) -> list:
    data = json.loads(post_path.read_text(encoding="utf-8"))
    body = str(data.get("body_html") or "")
    media = str(data.get("media") or "")
    media_path = None
    if media:
        media_path = Path(media) if media.startswith("/") else post_path.parent.parent / media
    draft = lib.Post(
        path=Path("agent.md"), status="approved", media=str(media_path) if media_path else "",
        not_before=datetime.now(timezone.utc), message_id=None, posted_at=None,
        hashtags=lib.extract_tags(body), body=body,
    )
    found = lib.validate(draft, post_path.parent.parent)
    if not str(data.get("title") or "").strip():
        found.append("нет title")
    return found


if __name__ == "__main__":
    items = problems(Path(sys.argv[1]))
    print("\n".join(items))
    sys.exit(1 if items else 0)
