#!/usr/bin/env python3
"""Проверка черновика агента студии теми же правилами, что у публикатора (#6765). Пусто — годится."""
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import channel_lib as lib  # noqa: E402

NO_MEDIA = "none"  # «убери картинку»: словом, а не пустым полем — пустое значит «медиа не менял»


def media_name(data: dict, root: Path) -> str:
    """Медиа поста от каталога задачи ``root``. Не названо — остаётся медиа черновика, который пост заменяет."""
    name = str(data.get("media") or "").strip()
    if name:
        return "" if name == NO_MEDIA else name
    replaces = str(data.get("replaces") or "").strip()
    copies = sorted((root / "in" / "drafts").glob("*"))
    return next((f"in/drafts/{copy.name}" for copy in copies if replaces and copy.stem == replaces), "")


def problems(post_path: Path) -> list:
    data = json.loads(post_path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        return ["post.json — не объект {…}"]
    body = str(data.get("body_html") or "")
    media = media_name(data, post_path.parent.parent)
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
