"""song_file.py - песня робота файлом в чат («спой хором … и пришли сюда файл», #5542).

Песню сочиняет и считает владелец музыки (``mcp_server``) на том же Sound Pi и кладёт в кэш музыки. Когда она готова, он
шлёт ``DialogOutput(kind=song)`` с текстом JSON ``{"id", "title"}``. Кэш смонтирован боту на чтение
(``docker/sound/docker-compose.yaml``), поэтому байты берём с диска, а не гоняем по zenoh.
"""

from __future__ import annotations

import asyncio
import json
from pathlib import Path
from typing import Any, Optional, Tuple

#: ``DialogOutput.kind`` готовой песни. Шлёт её ``rob_box_mcp_tools`` (``engine/choir_order.py``: ``SONG_FILE``).
SONG_KIND = "song"
#: Кэш музыки робота: ``<id>/track.mp3``. Тот же каталог, что у ``voice-assistant``.
LIBRARY = Path("/data/music_library")
#: Id записи кэша - uuid4 без дефисов.
ID_CHARS = frozenset("0123456789abcdef")
ID_LENGTH = 32
#: Название в Telegram - короткая строка плеера.
TITLE_MAX = 100
TITLE_DEFAULT = "Песня"
PERFORMER = "Хор робота"
#: Песня - 2-3 МБ, а библиотека ждёт ответа Telegram 5 с: на медленной сети выгрузка ещё идёт, срок выходит, повтор
#: шлёт ту же песню второй раз.
SEND_TIMEOUT_S = 60.0
NO_FILE = "Файл песни не нашёлся."
SEND_FAILED = "Песню файлом отправить не вышло: Telegram не принял."


def parse_payload(text: str) -> Optional[Tuple[str, str]]:
    """``(id, название)`` из текста ``DialogOutput(kind=song)`` или ``None``: не наш JSON или id не запись кэша."""
    try:
        data = json.loads(text)
    except (TypeError, ValueError):
        return None
    track_id = data.get("id") if isinstance(data, dict) else None
    if not isinstance(track_id, str) or len(track_id) != ID_LENGTH or not ID_CHARS.issuperset(track_id):
        return None
    return track_id, (str(data.get("title") or "").strip() or TITLE_DEFAULT)[:TITLE_MAX]


def _audio(track_id: str) -> bytes:
    """Байты записи кэша; записи нет или она не читается - пусто."""
    try:
        return (LIBRARY / track_id / "track.mp3").read_bytes()
    except OSError:
        return b""


async def deliver(sender: Any, chat_id: int, payload: str) -> None:
    """Песня аудиофайлом в чат через отправщик чата (``ChatSender``). Файла нет или Telegram отказал - честная строка.

    Индикатор хода не трогаем: песня готова через минуту после своей просьбы, и «печатает» уже про другой вопрос.
    Отдельной функцией, а не методом ``ChatSender``: класс у предела размера (ADR-0145).
    """
    parsed = parse_payload(payload)
    data = await asyncio.to_thread(_audio, parsed[0]) if parsed is not None else b""
    if parsed is None or not data:
        sender._log.warning("песня не отправлена chat=%s: нет файла записи %.80r", chat_id, payload)
        await sender._say_plain(chat_id, NO_FILE)
        return
    title = parsed[1]

    def send() -> Any:
        return sender.bot.send_audio(
            chat_id=chat_id, audio=data, filename=f"{title}.mp3", title=title, performer=PERFORMER,
            read_timeout=SEND_TIMEOUT_S, write_timeout=SEND_TIMEOUT_S,
        )

    try:
        await sender._retry("send_audio", send)
    except Exception as exc:  # noqa: BLE001 - отказ Bot API не «отправил»
        sender._log.warning("send_audio chat=%s не ушёл: %r", chat_id, exc)
        await sender._say_plain(chat_id, SEND_FAILED)
        return
    sender._log.info("песня отправлена chat=%s id=%s «%s»", chat_id, parsed[0], title)
