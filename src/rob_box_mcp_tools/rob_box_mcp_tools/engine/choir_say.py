"""Кому поёт хор и что ему сказать (#5542): обещания, готовое, отказы.

Фразы пишет код, а не модель: в обещании — что будет и когда, в отказе — причина. Свои слова есть у зверя-солиста
(:mod:`.gen.beasts`) и у рэпа хором: его читают, а не поют.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Mapping, Optional, Sequence

from .choir_find import Tune, said_title
from .gen import beasts
from .gen.choir import KIND, RAP, performer

#: Сколько готовых песен назвать, когда названную не нашли.
OFFERED = 3


@dataclass(frozen=True)
class Listener:
    """Кому поют: ``chat`` — чат Телеграма, откуда просят (голосом — пусто); ``file`` — прислать запись; ``seconds`` —
    сколько петь (не названо — один раз)."""

    chat: str = ""
    file: bool = False
    seconds: Optional[float] = None

    @property
    def sent(self) -> bool:
        """Запись уйдёт в чат: она нужна и тогда, когда на деке её уже не ждут."""
        return bool(self.file and self.chat)


def ready_text(title: str, by: str = "") -> str:
    """Запись готова; ``by`` — кто её исполняет (``gen.choir.performer``)."""
    if by and by != RAP:
        return beasts.ready_text(by, title)
    lead = "Читаем хором" if by else "Пою хором"
    return f"{lead} «{title}»." if title else f"{lead}."


def row_text(row: Mapping[str, Any]) -> str:
    """Готовая запись библиотеки: как назвать её и кто поёт."""
    names = [str(tag) for tag in row.get("tags") or () if tag != KIND]
    return ready_text(said_title(str(row.get("prompt") or ""), names), performer(row))


def soon_text(lead: str, melody: bool, rap: bool = False) -> str:
    """Обещание хора; ``melody`` — пока он готовится, ноты песни играет синт; ``rap`` — будет читать."""
    return (f"{lead} — через минуту-другую {'зачитаем' if rap else 'спою'} хором"
            + (", а пока послушай мелодию." if melody else "."))


def wait_text(title: str, melody: bool = True) -> str:
    return soon_text(f"Раскладываю «{title}» на голоса", melody)


def compose_text(tune: Tune, searched: bool = False) -> str:
    """Обещание новой песни: ``tune`` — на какую мелодию, ``searched`` — сначала искали готовую."""
    lead = "Готовой песни такой нет: сочиняю свою" if searched else "Сочиняю новую песню"
    if tune.piece is not None and tune.piece.title:
        lead += f" на мелодию «{tune.piece.title}»"
    return soon_text(lead, bool(tune.found and tune.found[0].found)) + tune.why


def recited_text(rap: bool = False) -> str:
    """Обещание спеть или прочитать хором то, что робот только что читал."""
    return soon_text("Раздаю строчки" if rap else "Перекладываю это на голоса", False, rap)


def rap_text(topic: str) -> str:
    """Обещание нового рэпа."""
    return soon_text(f"Сочиняю рэп {topic}".strip(), False, rap=True)


def new_text(topic: str, tune: Tune, given: bool, rap: bool, searched: bool = False) -> str:
    """Обещание песни на новые слова; ``given`` — слова прочитанного, ``rap`` — читать, а не петь."""
    if given:
        return recited_text(rap)
    return rap_text(topic) if rap else compose_text(tune, searched)


def written_text(title: str, given: bool, rap: bool) -> str:
    """Слова готовы, дело за голосами."""
    return f"{'Назвал' if given else 'Придумал'}: «{title}». {'Раздаём строчки.' if rap else 'Распеваемся.'}"


def file_text(to: Listener) -> str:
    """Что будет с записью, которую просят прислать."""
    if not to.file:
        return ""
    return " Файл пришлю сюда." if to.chat else " Файл присылаю только в Телеграм — попроси меня там."


def missing_text(names: Sequence[str], shelf: Sequence[Mapping[str, Any]]) -> str:
    """Нот названного нет: что искали и что хором уже готово."""
    offered = ", ".join(f"«{row['prompt']}»" for row in list(shelf)[:OFFERED])
    return f"Не нашёл ноты «{names[0]}»." + (f" Хором готово: {offered}." if offered else "")


def refusal_text(reason: str) -> str:
    """Новую песню не спеть: причина (``ChoirMaker.refusal`` или провал заказа) словами."""
    known = {"no_library": "библиотека песен недоступна", "no_track": "запись не сохранилась",
             "render": "голоса не собрались", "words": "слова не придумались", "internal": "внутренний сбой"}
    return f"Хором не вышло: {known.get(reason, 'голосовой движок не работает')}."


__all__ = ["Listener", "OFFERED", "compose_text", "file_text", "missing_text", "new_text", "rap_text", "ready_text",
           "recited_text", "refusal_text", "row_text", "soon_text", "wait_text", "written_text"]
