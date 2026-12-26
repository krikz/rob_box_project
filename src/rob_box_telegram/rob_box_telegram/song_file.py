"""song_file.py - песня робота файлом в чат («спой хором … и пришли сюда файл», «пришли мне эту песню», #5542).

Песню сочиняет и считает владелец музыки (``mcp_server``) на том же Sound Pi и кладёт в кэш музыки. Когда она готова или
её просят прислать, он шлёт ``DialogOutput(kind=song)`` с текстом JSON ``{"id", "title", "performer"}``. Кэш смонтирован
боту на чтение (``docker/sound/docker-compose.yaml``), поэтому байты берём с диска, а не гоняем по zenoh. Там же,
в ``meta.json`` записи, слова песни: они едут подписью к файлу - в пении слова на слух разобрать трудно.
"""

from __future__ import annotations

import asyncio
import json
import re
from pathlib import Path
from typing import Any, Optional, Tuple

from .chat_render import split

#: ``DialogOutput.kind`` готовой песни. Шлёт её ``rob_box_mcp_tools`` (``engine/gen/song_post.py``: ``SONG_FILE``).
SONG_KIND = "song"
#: Кэш музыки робота: ``<id>/track.mp3``. Тот же каталог, что у ``voice-assistant``.
LIBRARY = Path("/data/music_library")
#: Id записи кэша - uuid4 без дефисов.
ID_CHARS = frozenset("0123456789abcdef")
ID_LENGTH = 32
#: Название в Telegram - короткая строка плеера.
TITLE_MAX = 100
TITLE_DEFAULT = "Песня"
#: Исполнителя называет владелец музыки (хор - «Хор робота»); не назван - сам робот.
PERFORMER_DEFAULT = "Роббокс"
#: Песня - 2-3 МБ, а библиотека ждёт ответа Telegram 5 с: на медленной сети выгрузка ещё идёт, срок выходит, повтор
#: шлёт ту же песню второй раз.
SEND_TIMEOUT_S = 60.0
#: Подпись к файлу в Telegram - до 1024 знаков (Bot API, sendAudio); слова длиннее едут сообщением следом.
CAPTION_MAX = 1024
#: Строка из одной скобки - «[Припев]» - пометка для певца, а не слова песни.
_FOR_THE_SINGER = re.compile(r"^[ \t]*\[[^\]\n]*\][ \t]*(\n|$)", re.MULTILINE)
_STRESS_MARK = "\u0301"
NO_FILE = "Файл песни не нашёлся."
SEND_FAILED = "Песню файлом отправить не вышло: Telegram не принял."


def _line(value: Any, default: str) -> str:
    """Короткая строка плеера Telegram; пусто - ``default``."""
    return (str(value or "").strip() or default)[:TITLE_MAX]


def parse_payload(text: str) -> Optional[Tuple[str, str, str]]:
    """``(id, название, исполнитель)`` из текста ``DialogOutput(kind=song)`` или ``None``: не наш JSON или id не запись
    кэша."""
    try:
        data = json.loads(text)
    except (TypeError, ValueError):
        return None
    track_id = data.get("id") if isinstance(data, dict) else None
    if not isinstance(track_id, str) or len(track_id) != ID_LENGTH or not ID_CHARS.issuperset(track_id):
        return None
    return track_id, _line(data.get("title"), TITLE_DEFAULT), _line(data.get("performer"), PERFORMER_DEFAULT)


def _audio(track_id: str) -> bytes:
    """Байты записи кэша; записи нет или она не читается - пусто."""
    try:
        return (LIBRARY / track_id / "track.mp3").read_bytes()
    except OSError:
        return b""


def song_words(track_id: str) -> str:
    """Слова песни из записи кэша, как их пишут: без знаков ударения и пометок для певца. Слов нет - пусто."""
    try:
        meta = json.loads((LIBRARY / track_id / "meta.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return ""
    words = meta.get("lyrics") if isinstance(meta, dict) else None
    if not isinstance(words, str):
        return ""
    plain = _FOR_THE_SINGER.sub("", words.replace(_STRESS_MARK, ""))
    return re.sub(r"\n{3,}", "\n\n", plain).strip()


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
    track_id, title, performer = parsed
    words = await asyncio.to_thread(song_words, track_id)
    beside = len(words.encode("utf-16-le")) // 2 <= CAPTION_MAX  # Telegram считает знаки в UTF-16

    def send() -> Any:
        return sender.bot.send_audio(
            chat_id=chat_id, audio=data, filename=f"{title}.mp3", title=title, performer=performer,
            caption=words if words and beside else None,
            read_timeout=SEND_TIMEOUT_S, write_timeout=SEND_TIMEOUT_S,
        )

    try:
        await sender._retry("send_audio", send)
    except Exception as exc:  # noqa: BLE001 - отказ Bot API не «отправил»
        sender._log.warning("send_audio chat=%s не ушёл: %r", chat_id, exc)
        await sender._say_plain(chat_id, SEND_FAILED)
        return
    sender._log.info("песня отправлена chat=%s id=%s «%s»", chat_id, track_id, title)
    for piece in () if beside else split(words):
        await sender._say_plain(chat_id, piece)
