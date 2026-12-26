"""Ответы LLM о заказах, которые робот помнит и после перезапуска (#3609).

Вопрос модели стоит 0,6–5 с (``engine.slot_answers``), а просят чаще всего одно и то же: «лунную сонату», «полёт шмеля».

1. **Готовые** (:meth:`SlotMemory.ready`, ``data/slot_answers.json``) — на частые заказы: проверены архивом и глазами,
   поэтому важнее и модели, и догадок кода («гладиатор» — фильм, а не цирковой марш). Ничего не названо — такой музыки в
   архиве нет, а есть похожее название («халф-лайф» — «Half A Life»).
2. **Свои** (:meth:`SlotMemory.recall`, таблица ``slot_answers`` базы инструментов — файл архива RTTTL, где и связи тем)
   — то, о чём робот уже спрашивал. Забываются через :data:`TTL_DAYS` и с новой редакцией вопроса (:func:`_edition`).

Хранится ответ модели, а не находка: архив меняется с набором, и подтверждает ответ каталог каждый раз заново. Фразы
сверяются по основам слов (:func:`_root`): «лунная соната» — тот же заказ, а «из сумерек» — те же «Сумерки».
"""

from __future__ import annotations

import hashlib
import json
import logging
import re
import sqlite3
from contextlib import closing
from datetime import datetime, timedelta, timezone
from functools import lru_cache
from importlib.resources import files
from typing import Any, Callable, Dict, Mapping, Optional, Tuple

from rob_box_music import request_slots as rs
from rob_box_music.works import LOOKUP_TTL_DAYS as TTL_DAYS
from rob_box_music.works import theme_phrase

from ..core.title_kind import bare_title
from ..core.translit_ru import stem

_LOG = logging.getLogger(__name__)
READY_FILE = "slot_answers.json"
#: Сколько ждать базу, занятую другой записью: заказ важнее памяти.
BUSY_S = 0.5
#: Предлог перед названием фильма: «из шрека», «саундтрек к амели».
_FROM = ("из", "к", "от")
#: Что просят — в конце фразы: «нфс андеграунд трек», «марио музыку».
_TAILS = ("трек", "песня", "песню", "музыка", "музыку", "тема", "тему", "мелодия", "мелодию")
#: Гласная, которая в других падежах выпадает, и мягкий знак на её месте: «сумерек» — «сумерки», «отец» — «отца», «лев» —
#: «льва».
_FLEETING = re.compile(r"(?<=[бвгджзклмнпрстфхцчшщ])[еоь](?=[бвгджзклмнпрстфхцчшщ]$)")
#: Окончания прилагательных, которых поиск не срезает: «грязные танцы» — «из грязных танцев».
_MANY = re.compile(r"(?<=\w{3})(?:ыми|ые|ых|ым)$")
_SCHEMA = ("CREATE TABLE IF NOT EXISTS slot_answers (phrase TEXT PRIMARY KEY, fields TEXT NOT NULL, "
           "thought INTEGER NOT NULL, edition TEXT NOT NULL, created_at TEXT NOT NULL)")

#: Ответ модели: поля по схеме ``request_slots`` и был ли он с рассуждением.
Kept = Tuple[Dict[str, str], bool]


def _root(word: str) -> str:
    """Основа слова, одна на все падежи: «черепашек» и «черепашки», «воробья» и «воробей»."""
    return _FLEETING.sub("", stem(_MANY.sub("", word)).rstrip("ь"))


def phrase_key(work: str) -> str:
    """Название заказа по основам слов: «лунную сонату» и «Лунная соната» — одно и то же."""
    return " ".join(map(_root, theme_phrase(work).split()))


def _title(work: str) -> str:
    """Само название: без слов о том, откуда музыка («из фильма матрица», «из матрицы»), без слова рода в конце («нфс
    андеграунд трек») и без глагола — с ним заказ приходит, когда грамматика названия не узнала («сыграй мы
    чемпионы»)."""
    from rob_box_voice.core.media_command_grammar import order_verb

    words = theme_phrase(bare_title(work)).split()
    if len(words) > 1 and (words[0] in _FROM or order_verb(words[0])):
        words = words[1:]
    if len(words) > 1 and words[-1] in _TAILS:
        words = words[:-1]
    return " ".join(words)


@lru_cache(maxsize=1)
def ready_answers() -> Mapping[str, Dict[str, str]]:
    """Готовые ответы пакета: ``основы фразы → поля``."""
    told = json.loads((files("rob_box_mcp_tools.data") / READY_FILE).read_text(encoding="utf-8"))["answers"]
    return {phrase_key(phrase): rs.validate(fields) for section in told.values() for phrase, fields in section.items()}


@lru_cache(maxsize=1)
def _edition() -> str:
    """Редакция вопроса: текст промпта и схема ответа. Сменилась — прежние ответы не годятся."""
    asked = json.dumps([rs.prompt("", ()), rs.tool()], ensure_ascii=False, sort_keys=True)
    return hashlib.sha1(asked.encode("utf-8")).hexdigest()[:12]


class SlotMemory:
    """Память ответов. ``path`` — файл базы инструментов (нет — своих ответов не помнит), ``ready`` — готовые ответы."""

    def __init__(self, path: Callable[[], Optional[str]] = lambda: None, *,
                 ready: Callable[[], Mapping[str, Dict[str, str]]] = ready_answers,
                 log: Callable[[], Any] = lambda: _LOG,
                 now: Callable[[], datetime] = lambda: datetime.now(timezone.utc).replace(tzinfo=None)) -> None:
        self._path = path
        self._ready = ready
        self._log = log
        self._now = now

    def ready(self, work: str) -> Optional[Kept]:
        """Готовый ответ на заказ ``work``: он обдуман."""
        told = self._ready()
        fields = told.get(phrase_key(work)) or told.get(phrase_key(_title(work)))
        return (fields, True) if fields is not None else None

    def recall(self, work: str, think: bool = False) -> Optional[Kept]:
        """Что модель ответила о заказе ``work`` раньше; ``think`` — нужен ответ с рассуждением."""
        row = self._in_base(lambda conn: conn.execute(
            "SELECT fields, thought FROM slot_answers WHERE phrase=? AND thought>=? AND edition=? AND created_at>=?",
            (phrase_key(work), int(think), _edition(), self._oldest())).fetchone())
        return (json.loads(row[0]), bool(row[1])) if row else None

    def keep(self, work: str, fields: Mapping[str, str], thought: bool) -> None:
        """Запомнить ответ; ответ без рассуждения обдуманного не заменяет. Устаревшие уходят здесь же."""
        row = (phrase_key(work), json.dumps(dict(fields), ensure_ascii=False), int(thought), _edition(),
               self._now().isoformat())

        def write(conn: sqlite3.Connection) -> None:
            conn.execute("DELETE FROM slot_answers WHERE edition<>? OR created_at<?", (_edition(), self._oldest()))
            conn.execute("INSERT INTO slot_answers VALUES (?,?,?,?,?) ON CONFLICT(phrase) DO UPDATE SET "
                         "fields=excluded.fields, thought=excluded.thought, created_at=excluded.created_at "
                         "WHERE excluded.thought>=thought", row)

        self._in_base(write)

    def _oldest(self) -> str:
        return (self._now() - timedelta(days=TTL_DAYS)).isoformat()

    def _in_base(self, run: Callable[[sqlite3.Connection], Any]) -> Any:
        """Обратиться к базе; её нет или она не отвечает — ``None``, а в лог — строка: заказ от памяти не зависит."""
        path = self._path()
        if not path:
            return None
        try:
            with closing(sqlite3.connect(path, timeout=BUSY_S)) as conn, conn:
                conn.execute(_SCHEMA)
                return run(conn)
        except sqlite3.Error as exc:
            self._log().warning(f"⚠️ [request-slots] память ответов: {exc}")
            return None


__all__ = ["Kept", "READY_FILE", "SlotMemory", "TTL_DAYS", "phrase_key", "ready_answers"]
