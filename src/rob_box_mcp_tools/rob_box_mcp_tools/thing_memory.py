"""Где робот видел вещь на обходе - словами и снимком: «где мой рюкзак?», «покажи мою куртку» (#7610).

Журнал вещей пишет обход (:mod:`.things_store`), слова по нему строит ``core.seen_things``. Спросили из чата - туда же уходят
снимки, на которых вещь попалась: их по номеру берёт бот в архиве наблюдений (``rob_box_telegram.observe_video``).
"""

from __future__ import annotations

import json
import sqlite3
import time
from typing import Any, Callable, Dict, List, NamedTuple, Tuple

from .core import patrol, seen_things
from .things_store import ThingsStore


#: На «где мой рюкзак? пришли фото» модель зовёт и ``map_items``, и ``map_item_photo``: тот же снимок тому же чату второй раз за
#: столько секунд не нужен.
AGAIN_S = 60.0


class Recalled(NamedTuple):
    """Что вспомнилось: места, где вещь видели, фраза о них и снимки ``(id, подпись)``. Не попадалась - всё пусто."""

    rows: List[Dict[str, Any]]
    said: str
    photos: List[Tuple[str, str]]


class ThingMemory:
    """Память о вещах для тулов. ``post(чат, текст, вид)`` - в чат."""

    def __init__(
        self, store: ThingsStore, post: Callable[..., None], warn: Callable[[str], Any], clock: Callable[[], float] = time.monotonic
    ) -> None:
        self._store, self._post, self._warn, self._clock = store, post, warn, clock
        self._shown: Dict[Tuple[str, str], float] = {}  # (чат, снимок): когда отправлен

    def recall(self, target: str, now: float) -> Recalled:
        try:
            seen = self._store.seen()
        except sqlite3.Error as error:
            self._warn(f"журнал вещей не читается: {error}")
            return Recalled([], "", [])
        found = seen_things.find(target, seen)
        said = seen_things.told(found, seen, now) if found else ""
        return Recalled(found, said, seen_things.photos(found, now))

    def show(self, chat: str, photos: List[Tuple[str, str]]) -> None:
        """Снимки - в чат; только что отправленный второй раз не шлёт."""
        now = self._clock()
        self._shown = {key: sent for key, sent in self._shown.items() if now - sent < AGAIN_S}
        for photo, caption in photos:
            if (chat, photo) not in self._shown:
                self._shown[(chat, photo)] = now
                self._post(chat, json.dumps({"id": photo, "caption": caption}, ensure_ascii=False), patrol.PHOTO_KIND)
