"""Файлы от Шифу: фото, видео, GIF и документы в личке студии (#4513).

Шифу 06.11: «материал он может присылать студии и сам». Правила:
  * принимаем только из чата Шифу (``SHIFU_CHAT_ID``) — чужие файлы студия не трогает;
  * подпись медиа-сообщения лежит в ``message.caption``, а не в ``text`` (Bot API) — раньше студия читала
    только ``text`` и видео с подписью молча пропускала;
  * файл скачивается через ``getFile``: ботам доступны файлы до 20 МБ. Больше — честный ответ, не тишина;
  * файл кладётся в ``run/media/inbox/``; индикатор пишет «Получил файл X, использую в черновике Y»;
  * черновика для файла нет — файл становится заявкой на пост: студия собирает его сама (``studio_file_post``);
  * перед публикацией людей на присланном материале проверяют по правилу приватности канала
    (``docs/process/telegram-channel.md``): запись черновика получает ``privacy_check``.

Сообщения, которые студия принять не может (стикер, голосовое, кружок, контакт…), получают честный
ответ «такое пока не умею» — молча не пропускаем ничего.
"""

from __future__ import annotations

import re
import time
from pathlib import Path
from typing import Optional

BOT_FILE_LIMIT = 20 * 1024 * 1024  # Bot API getFile: «bots can download files of up to 20MB»
MEDIA_FIELDS = ("video", "animation", "audio", "document", "photo")
UNSUPPORTED = {
    "sticker": "стикер",
    "voice": "голосовое",
    "video_note": "кружок",
    "contact": "контакт",
    "location": "место",
    "venue": "место",
    "poll": "опрос",
    "dice": "кубик",
}
DEFAULT_EXT = {"video": ".mp4", "animation": ".mp4", "photo": ".jpg", "document": ".bin", "audio": ".mp3"}
SAFE_RE = re.compile(r"[^A-Za-z0-9А-Яа-яЁё_.-]+")
PRIVACY_NOTE = "материал от Шифу: перед публикацией проверить людей на кадре (лица мастерской — только с согласия)"
LIMIT_WORDS = "лимит Bot API"  # есть в причине — файл тяжелее предела бота, а не сбой скачивания
KIND_LABELS = {"photo": "фото", "video": "видео", "animation": "GIF", "audio": "трек"}


def media_of(message: dict) -> Optional[dict]:
    """Файл сообщения: {"kind", "file_id", "size", "name", "mime", "seconds"} или None. Фото — самый большой размер."""
    for field in MEDIA_FIELDS:
        item = message.get(field)
        if not item:
            continue
        if field == "photo":
            item = max(item, key=lambda p: (p.get("file_size") or 0, p.get("width") or 0))
        name = item.get("file_name") or ""
        return {
            "kind": field,
            "file_id": item.get("file_id") or "",
            "size": int(item.get("file_size") or 0),
            "name": name,
            "mime": item.get("mime_type") or "",
            "seconds": int(item.get("duration") or 0),
        }
    return None


def unsupported_kind(message: dict) -> str:
    """Что прислано, если это не текст и не файл: «стикер», «голосовое»… Пусто — не из таких."""
    for field, label in UNSUPPORTED.items():
        if message.get(field):
            return label
    return ""


def local_name(media: dict, message_id: int, file_path: str = "") -> str:
    """Имя файла в inbox: из имени документа или пути Telegram, с номером сообщения — без коллизий."""
    base = media.get("name") or Path(file_path or "").name
    suffix = Path(base).suffix.lower() or Path(file_path or "").suffix.lower() or DEFAULT_EXT.get(media["kind"], "")
    stem = SAFE_RE.sub("_", Path(base).stem)[:40].strip("_") or media["kind"]
    return f"{message_id}-{stem}{suffix}"


def mb(size: int) -> str:
    return f"{size / 1024 / 1024:.1f} МБ"


def too_big(media: dict) -> str:
    """Причина отказа, если файл больше лимита бота. Пустая строка — влезает."""
    if media.get("size", 0) > BOT_FILE_LIMIT:
        return (
            f"файл {mb(media['size'])}, а бот может скачать только до {mb(BOT_FILE_LIMIT)} ({LIMIT_WORDS}) — "
            "пришли ссылкой или положи в репо"
        )
    return ""


def over_limit(reason: str) -> bool:
    """Файл не скачался, потому что тяжелее предела бота: повторять бесполезно, нужен файл легче."""
    return LIMIT_WORDS in (reason or "")


def short_name(media: dict) -> str:
    """Как назвать файл в сообщении Шифу: запись — длительностью («1:39»), иначе именем, иначе словом вида."""
    seconds = int(media.get("seconds") or 0)
    if seconds:
        return f"{seconds // 60}:{seconds % 60:02d}"
    return media.get("name") or KIND_LABELS.get(media.get("kind") or "", "файл")


def download(bot, media: dict, inbox: Path, message_id: int) -> tuple:
    """getFile → файл в inbox. (путь или None, причина)."""
    reason = too_big(media)
    if reason:
        return None, reason
    info = bot.get_file(media["file_id"])
    if not info.get("ok"):
        description = info.get("description") or "Telegram не дал файл"
        if "too big" in description.lower():
            return None, too_big({"size": BOT_FILE_LIMIT + 1}) or description
        return None, f"getFile: {description}"
    result = info.get("result") or {}
    reason = too_big({"size": result.get("file_size") or 0})
    if reason:
        return None, reason
    file_path = result.get("file_path") or ""
    if not file_path:
        return None, "getFile не вернул путь файла"
    inbox.mkdir(parents=True, exist_ok=True)
    dest = inbox / local_name(media, message_id, file_path)
    reason = bot.download_file(file_path, dest)
    if reason:
        return None, f"скачивание: {reason}"
    return dest, ""


def attach_job(
    bot, state_path: Path, post_id: str, media: dict, caption: str, message_id: int, out=print,
    path: Optional[Path] = None,
) -> bool:
    """Скачать файл Шифу и поставить его медиа черновика (или честно сказать, почему нет).

    ``path`` — файл уже скачан (``studio_pack``): второй раз его не качаем."""
    import channel_studio as cs
    import studio_jobs as jobs
    import studio_media as smedia
    import studio_progress as sp

    label = media.get("name") or KIND_LABELS.get(media["kind"], "файл")
    progress = sp.Progress(bot, cs.SHIFU_CHAT_ID, f"Файл от Шифу: {label}", reply_to=message_id)
    started = time.monotonic()
    reason = ""
    if path is None:
        size = f", {mb(media['size'])}" if media.get("size") else ""
        progress.step(f"Получил файл {label}{size}: скачиваю (getFile)", "upload_document")
        path, reason = download(bot, media, jobs.run_dir() / "media" / "inbox", message_id)
    if path is None:
        if not post_id:
            import studio_file_post

            with cs.st.state_transaction(state_path) as current:
                studio_file_post.drop(current, message_id)  # файла нет — заявки на пост с ним тоже нет
        progress.fail(reason)
        return _done(state_path, post_id, "file", progress, started, out)
    progress.note(f"Получил файл {path.name} ({mb(path.stat().st_size)}): лежит в run/media/inbox/")
    if caption:
        progress.note(f"Подпись: «{caption[:120]}»")
    # Трек (MP3) — не медиа поста, а звук под ролик. Запоминаем его, чтобы
    # монтаж положил его на видео, а бот больше не просил прислать заново
    # (Шифу: «нуб музычку надо наложить на водосик», 07.11).
    if media.get("kind") == "audio":
        with cs.st.state_transaction(state_path) as current:
            current["music"] = {"path": str(path), "name": path.name, "size": path.stat().st_size}
        progress.finish(
            f"Приняли трек {path.name} ({mb(path.stat().st_size)}). Накладываю на ролик — "
            f"скажи «наложи трек», если не так"
        )
        return _done(state_path, post_id, "file", progress, started, out, ok=True)
    if not post_id:
        # Черновика для файла нет — файл сам становится заявкой на пост. До 20.12 он ложился в ящик со словами
        # «возьму в следующий», и никто его оттуда не брал.
        import studio_file_post

        return studio_file_post.accept(bot, state_path, path, media, caption, message_id, progress, started, out)
    if smedia.kind_of(path) is None:
        progress.finish(
            f"Получил файл {path.name}, сохранил. В черновик {post_id} такой тип не ставлю: только фото, GIF, видео"
        )
        return _done(state_path, post_id, "file", progress, started, out, ok=True)
    record = (cs.st.load_state(state_path).get("posts") or {}).get(post_id) or {}
    import studio_file_look as look

    # Что на файле — студия смотрит сама (studio_file_look): Шифу видит итог, люди в кадре — предупреждение.
    seen = look.watch(path, progress, jobs.run_dir() / "media" / "look")
    progress.step(f"Получил файл {path.name}, использую в черновике {post_id}", "upload_video")
    # media_ref — готовый файл из репозитория, публикатор берёт его раньше media_path: с прежним media_ref в канал
    # ушла бы старая картинка, а не файл Шифу, который стоит в черновике. shifu_file — чтобы «Медиа» к нему вернулась.
    choice = {"media_path": str(path), "media_choice": f"inbox:{path.name}", "media_ref": "", "shifu_file": str(path)}
    updated = dict(record, id=post_id, **choice)
    ok, reason = jobs.update_draft(bot, updated, cs.SHIFU_CHAT_ID, new_media=path)
    if not ok:
        progress.fail(reason)
        return _done(state_path, post_id, "file", progress, started, out)
    fields = dict(choice, message_kind="media")
    fields |= jobs.message_fields(updated)
    if seen:
        fields["file_look"] = look.kept(seen)
    jobs.save_fields(state_path, post_id, dict(fields, privacy_check=look.privacy_note(seen) or PRIVACY_NOTE))
    progress.finish(
        f"Готово: файл {path.name} — медиа черновика {post_id}, черновик с ним — следующим сообщением. "
        + look.people_line(seen, "Отметил: людей на кадре проверить до публикации")
    )
    return _done(state_path, post_id, "file", progress, started, out, ok=True)


def _done(state_path, post_id, action, progress, started, out, ok=False) -> bool:
    import studio_jobs as jobs

    jobs.report(state_path, post_id, action, progress, started, out, ok)
    return ok
