"""Вложения больше 20 МБ: Bot API их боту не отдаёт, а сам Telegram, по MTProto, - тому же боту до 2 ГБ.

Нужны два числа приложения Telegram, ``TELEGRAM_API_ID`` и ``TELEGRAM_API_HASH``: владелец берёт их один раз на
my.telegram.org, «API development tools», лежат они в ``docker/sound/.env.secrets``. Нет их - всё как раньше: бот просит
прислать файл поменьше. 30.12.2026, 31.12.2026 и 01.01.2027 видео владельца так и не дошли, последнее он час слал через
Tailscale.
"""

from __future__ import annotations

import asyncio
import logging
import os
from typing import Any, Optional, Tuple

from .inbox import INBOX_DIR, MAX_FILE_BYTES, SAVE_ATTACHMENTS_FOR, attachment_of, inbox_path, prune

_LOG = logging.getLogger(__name__)

#: Больше не берём: две минуты с телефона - триста мегабайт, а карта памяти у платы одна на всех.
MAX_BIG_BYTES = 1024 ** 3
#: Полгигабайта и на слабой сети приходят раньше; дольше - что-то повисло, с.
TIMEOUT_S = 1800.0

#: Вход бота, чтобы не входить заново на каждый файл: за частые входы Telegram просит подождать.
_session = ""


def app_keys() -> Optional[Tuple[int, str]]:
    """``(api_id, api_hash)`` или ``None`` - владелец их ещё не дал."""
    number, word = os.getenv("TELEGRAM_API_ID", "").strip(), os.getenv("TELEGRAM_API_HASH", "").strip()
    return (int(number), word) if number.isdigit() and word else None


def size_mb(message: Any) -> int:
    """Сколько мегабайт во вложении."""
    found = attachment_of(message)
    size = getattr(found[0], "file_size", None) if found else None
    return round(size / 1e6) if isinstance(size, int) else 0


def wanted(message: Any, chat_id: int) -> bool:
    """Вложение владельца, которое Bot API не отдаст, а мы возьмём."""
    found = attachment_of(message)
    size = getattr(found[0], "file_size", None) if found else None
    return (int(chat_id) in SAVE_ATTACHMENTS_FOR and isinstance(size, int) and MAX_FILE_BYTES < size <= MAX_BIG_BYTES
            and app_keys() is not None)


async def _fetch(token: str, message_id: int, path: str) -> None:
    """Файл сообщения - в ``path``. Номер сообщения в личном чате у Bot API и у MTProto один и тот же."""
    global _session
    from telethon import TelegramClient  # noqa: PLC0415 - без чисел владельца библиотека не нужна
    from telethon.sessions import StringSession  # noqa: PLC0415

    client = TelegramClient(StringSession(_session), *app_keys(), receive_updates=False)
    await client.connect()
    try:
        if not await client.is_user_authorized():
            await client.sign_in(bot_token=token)
        _session = client.session.save()
        message = await client.get_messages(None, ids=message_id)
        if message is None or not await client.download_media(message, file=path):
            raise LookupError("в сообщении нет файла")
    finally:
        await client.disconnect()


async def stash(token: str, message: Any, root: str = INBOX_DIR) -> str:
    """Скачать и сохранить; путь или ``""``. Недокачанное не остаётся."""
    _, ext = attachment_of(message)
    path = inbox_path(root, message.message_id, ext)
    try:
        os.makedirs(root, exist_ok=True)
        await asyncio.wait_for(_fetch(token, int(message.message_id), path), TIMEOUT_S)
    except Exception as exc:  # noqa: BLE001 - в тексте ошибки может быть токен: хватает типа
        _LOG.warning("большое вложение не скачалось: %s", type(exc).__name__)
        try:
            os.remove(path)
        except OSError:
            pass
        return ""
    prune(root)
    return path
