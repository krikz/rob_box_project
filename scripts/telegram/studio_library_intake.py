"""Явный приём видео в медиатеку из личного чата. Решения о показе не принимает."""

from __future__ import annotations

import fcntl
import json
import math
import re
import subprocess
import tempfile
from datetime import datetime, timezone
from pathlib import Path

import studio_inbox as inbox

COMMAND = re.compile(r"\s*в\s+медиатеку(?:\s*[:—–-]\s*(.*?))?\s*", re.IGNORECASE | re.DOTALL)
VIDEO_EXT = (".mp4", ".mov", ".m4v", ".mkv", ".webm")
HOW = "Пришли видео до 20 МБ с подписью «В медиатеку: что на записи». Обычное вложение — для черновика."


def caption_of(text: str):
    match = COMMAND.fullmatch(text or "")
    return " ".join((match.group(1) or "").split())[:320] if match else None


def extension(media: dict) -> str:
    extension = Path(media.get("name") or "").suffix.lower()
    if media.get("kind") == "video":
        return extension if extension in VIDEO_EXT else ".mp4"
    mime = media.get("mime", "").lower()
    if media.get("kind") == "document" and extension in VIDEO_EXT:
        if not mime or mime == "application/octet-stream" or mime.startswith("video/"):
            return extension
    return ""


def _probe_video(path: Path, run=subprocess.run) -> bool:
    result = run(
        [
            "ffprobe", "-v", "error", "-protocol_whitelist", "file", "-format_whitelist", "mov,matroska,webm",
            "-select_streams", "V:0", "-show_entries", "stream=width,height:format=duration",
            "-of", "json", str(path),
        ],
        capture_output=True,
        text=True,
        timeout=20,
    )
    if result.returncode:
        return False
    try:
        data = json.loads(result.stdout)
        duration = float(data["format"]["duration"])
        video = data["streams"][0]
        return math.isfinite(duration) and duration > 0 and video["width"] > 0 and video["height"] > 0
    except (KeyError, IndexError, TypeError, ValueError):
        return False


def _existing(incoming: Path, stem: str):
    return next((path for suffix in VIDEO_EXT if (path := incoming / f"{stem}{suffix}").is_file()), None)


def store(bot, root: Path, media: dict, caption: str, message_id: int, probe=_probe_video) -> tuple:
    """Загрузка вне incoming; там появляется только готовое проверенное видео с подписью.

    Возвращает (путь, статус). Повтор одного апдейта не создаёт второй исходник.
    """
    suffix = extension(media)
    if not suffix or not isinstance(message_id, int) or message_id <= 0 or not media.get("file_id"):
        return None, HOW
    if inbox.too_big(media):
        return None, "Видео больше 20 МБ. Пришли короткий отрывок или положи полный исходник в папку входящих медиатеки."
    incoming = root / "incoming"
    stem = f"telegram-{message_id}"
    previous = _existing(incoming, stem)
    if previous is not None:
        return previous, "duplicate"
    incoming.mkdir(parents=True, exist_ok=True)
    final = incoming / (stem + suffix)
    with tempfile.TemporaryDirectory(dir=incoming, prefix=".upload-") as pending:
        pending = Path(pending)
        path, reason = inbox.download(bot, media, pending, message_id)
        if path is None:
            return None, reason
        if not 0 < path.stat().st_size <= inbox.BOT_FILE_LIMIT or not probe(path):
            return None, "Не получилось прочитать видео. Пришли MP4, MOV или WebM до 20 МБ."
        sidecar = final.with_name(final.name + ".clip.json")
        metadata = {
            "caption": " ".join(caption.split())[:320],
            "date_basis": "received",
            "received_on": datetime.now(timezone.utc).date().isoformat(),
        }
        staged_metadata = pending / "source.clip.json"
        staged_metadata.write_text(json.dumps(metadata, ensure_ascii=False) + "\n", encoding="utf-8")
        with (root / ".studio-library.lock").open("a") as lock:
            fcntl.flock(lock.fileno(), fcntl.LOCK_EX)
            previous = _existing(incoming, stem)
            if previous is not None:
                return previous, "duplicate"
            staged_metadata.replace(sidecar)
            try:
                path.replace(final)
            except OSError:
                sidecar.unlink(missing_ok=True)
                raise
    return final, "received"


def job(bot, chat_id: int, media: dict, caption: str, message_id: int, out=print) -> bool:
    import studio_library

    try:
        root = Path(studio_library.load_config()["media"])
        if not root.is_absolute():
            raise ValueError("absolute media root required")
        path, result = store(bot, root, media, caption, message_id)
    except (OSError, ValueError, KeyError, subprocess.SubprocessError) as exc:
        out(f"[studio-library] не принял видео: {type(exc).__name__}")
        path, result = None, "Не удалось подготовить видео для проверки. Можно прислать его ещё раз."
    if path is None:
        answer = f"В медиатеку не добавил: {result}"
    elif result == "duplicate":
        answer = "Это видео уже в медиатеке по тому же сообщению. Заново его не добавляю."
    else:
        answer = "Видео принято на проверку. Крон пришлёт лист кадров; «Смотреть» покажет полный отрезок без звука. Пока его не разрешили, в сюжеты он не попадёт."
    bot.send_message(chat_id, answer, parse_mode=None)
    return path is not None
