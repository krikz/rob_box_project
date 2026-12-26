"""Запись робота файлом в чат (#5542): какую песню слать и сообщение, по которому файл шлёт бот.

Просят её вместе с хором («спой хором … и пришли сюда файл», ``engine.choir_order``) или отдельно («пришли мне эту
песню», ``music_library(action=send)``, :class:`SongPost`). Боту уходит ``DialogOutput(kind=song)`` с id записи: байты по
сети не идут, кэш музыки смонтирован ему на чтение (``rob_box_telegram.song_file``).
"""

from __future__ import annotations

import json
from typing import Any, Callable, Mapping, Optional, Tuple

from .choir import KIND as CHOIR

#: Вид сообщения чату с записью.
SONG_FILE = "song"
#: Чьё имя стоит в плеере Телеграма.
PERFORMER = "Роббокс"
CHOIR_PERFORMER = "Хор робота"
#: Почему записи не будет: просят голосом; играет синт, записи у него нет; ничего ещё не играло; файл пропал.
NO_CHAT = "no_chat"
NO_FILE = "no_file"
NO_TRACK = "no_track"
FILE_LOST = "file_lost"


def song_message(track_id: str, title: str, kind: str = "") -> str:
    """Текст сообщения: id записи кэша, название и исполнитель (``kind`` — вид трека библиотеки)."""
    performer = CHOIR_PERFORMER if kind == CHOIR else PERFORMER
    return json.dumps({"id": track_id, "title": title, "performer": performer}, ensure_ascii=False)


class SongPost:
    """«Пришли мне файл этой песни». ``library`` — кэш музыки, ``deck`` — что играет (``PlayerOwner.now_playing``),
    ``post`` — сообщение в чат: ``(чат, текст, вид)``."""

    def __init__(self, library: Any, deck: Callable[[], Mapping[str, Any]], post: Optional[Callable[..., Any]]) -> None:
        self._library, self._deck, self._post = library, deck, post

    def pick(self, track_id: str = "", this: bool = False) -> str:
        """Id песни: названный ``track_id``, а «этой» (``this``) или без имени — играющей записи. Играет синт — записи
        нет, остаётся ``track_id``; тихо — только что сочинённая, затем последняя игравшая. Пусто — слать нечего."""
        if track_id and not this:
            return track_id
        deck = self._deck()
        if deck.get("playing"):
            return str(deck.get("library_id") or track_id)
        last = self._library.meta.last_played() or {}
        return self._library.generated.fresh() or track_id or str(last.get("id") or "")

    def send(self, track_id: str, chat: str) -> Tuple[str, str]:
        """Послать запись ``track_id`` в чат; ``(почему нет, название)``, ушла — причина пуста."""
        if not chat or self._post is None:
            return NO_CHAT, ""
        if not track_id:
            return (NO_FILE if self._deck().get("playing") else NO_TRACK), ""
        info = self._library.get_track_info(track_id)
        title = str(info.get("title") or "")
        if not info.get("exists_on_disk"):
            return FILE_LOST, title
        self._post(chat, song_message(track_id, title, str(info.get("kind") or "")), SONG_FILE)
        return "", title


__all__ = ["CHOIR_PERFORMER", "FILE_LOST", "NO_CHAT", "NO_FILE", "NO_TRACK", "PERFORMER", "SONG_FILE", "SongPost",
           "song_message"]
