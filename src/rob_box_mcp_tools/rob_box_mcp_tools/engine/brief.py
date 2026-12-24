"""Подробный промт диджею: просьба и спецификация — разные части (#3845, ADR-0148).

Шифу 22.10 прислал в Telegram промт на 3 тысячи знаков: первая строка просит сет («Ты диджей Пауль Оакенфольд и у нас
вечеринка на тему Очень странные дела»), дальше — роль, BPM, тональность, ноты RTTTL, таблица MIDI. ``dj_set`` брал темой
ВСЕ слова промта (2154 знака), а «83/4 … 124.5 BPM» читал как длину сета (3 трека, 240 с).

Решает структура, а не регекс по ответу LLM: :func:`split_brief` делит реплику человека на ``head`` (просьба: первый
абзац до пустой строки / строки разметки, не длиннее :data:`HEAD_MAX_CHARS`) и ``spec`` (остальное). Тема, длина, стиль и
громкость берутся из ``head`` — как у обычной короткой просьбы. Из ``spec`` берётся то, что движок умеет: стили
(``set_genres``), темп и тональность (:attr:`Brief.sound`), описание звука — модели, придумывающей сет
(:attr:`Brief.about`). Ноты и MIDI движок не играет, темп — только в ``knowledge.BPM_RANGE``: об этом человеку говорит
фраза кода (:func:`brief_note`), без молчаливой подмены.
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from typing import List, Optional, Tuple

from rob_box_music import knowledge as kn
from rob_box_music.sound_ask import SoundAsk, named_bpm, sound_ask

#: Просьба не длиннее: обычная фраза («Ты диджей X и у нас вечеринка … замути сэт на 30 минут») — ~150 знаков.
HEAD_MAX_CHARS = 300
#: Строка с этим началом — разметка спецификации (заголовок, таблица, комментарий кода, список, ограда кода): просьба
#: кончилась. Первую строку реплики это не касается («[TG] Ты диджей …» — просьба).
_STRUCTURE_STARTS = ("#", "|", ";", "`", "- ", "* ", "> ", "---", "===")
_SENTENCE_END = (".", "!", "?", "…")

#: Столько знаков описания звука уходит модели: роль, настроение и приёмы промта — без нот и таблиц — короче.
ABOUT_MAX_CHARS = 2000
_NOTATION = re.compile(r"(?:\brtttl\b|\bmidi\b|^\s*[\w ]+:d=\d+,o=\d+,b=\d+:|^\s*\|.*\|\s*$)", re.IGNORECASE | re.MULTILINE)


@dataclass(frozen=True)
class Brief:
    """Реплика человека: ``head`` — просьба, ``spec`` — спецификация (пусто у обычной короткой просьбы)."""

    head: str
    spec: str = ""

    @property
    def sound(self) -> SoundAsk:
        """Темп и тональность словами человека; названное в просьбе важнее названного в спецификации."""
        head, spec = sound_ask(self.head), sound_ask(self.spec)
        return SoundAsk(head.bpm or spec.bpm, head.keys or spec.keys)

    @property
    def about(self) -> str:
        """Описание звука и настроения для модели: спецификация без нот, таблиц и кода."""
        lines: List[str] = []
        fenced = False
        for line in self.spec.splitlines():
            start = line.lstrip()
            if start.startswith("```"):
                fenced = not fenced
            elif start and not fenced and not start.startswith(("|", ";")) and not _NOTATION.search(line):
                lines.append(line)
        return "\n".join(lines)[:ABOUT_MAX_CHARS]


def _is_structure(line: str) -> bool:
    return line.lstrip().startswith(_STRUCTURE_STARTS)


def _clip(text: str) -> Tuple[str, str]:
    """``(начало, остаток)``: текст длиннее :data:`HEAD_MAX_CHARS` режется по последнему концу предложения в пределе,
    иначе по границе слова."""
    if len(text) <= HEAD_MAX_CHARS:
        return text, ""
    window = text[:HEAD_MAX_CHARS]
    ends = [window.rfind(mark) for mark in _SENTENCE_END]
    cut = max(ends) + 1 if max(ends) > 0 else (window.rfind(" ") if " " in window else HEAD_MAX_CHARS)
    return text[:cut].strip(), text[cut:].strip()


def split_brief(text: Optional[str]) -> Brief:
    """Просьба и спецификация реплики: просьба — первая строка и следующие за ней до пустой строки или строки разметки
    (склеены пробелом), но не длиннее :data:`HEAD_MAX_CHARS`; остальное — ``spec``. Короткая реплика в одну строку —
    ``Brief(text)`` без изменений (поведение коротких просьб то же, что было)."""
    lines = (text or "").strip().splitlines()
    if not lines:
        return Brief("")
    head: List[str] = [lines[0].strip()]
    used = 1
    for line in lines[1:]:
        if not line.strip() or _is_structure(line):
            break
        head.append(line.strip())
        used += 1
    spec = "\n".join(lines[used:]).strip()
    first, over = _clip(" ".join(head))
    return Brief(first, "\n".join(p for p in (over, spec) if p))


def brief_note(brief: Brief) -> str:
    """Фраза кода о звуке промта: темп вне пределов движка, что взято из спецификации и что из неё не сыграет. Короткой
    просьбе, которую робот выполняет целиком, говорить нечего — ``""``."""
    sound, (low, high) = brief.sound, kn.BPM_RANGE
    told = None if sound.bpm else named_bpm(brief.head) or named_bpm(brief.spec)
    notes = bool(_NOTATION.search(brief.spec))
    said = []
    if told:
        said.append(f"Темп {told:g} не умею — от {low} до {high}.")
    if brief.spec and sound:
        said.append(f"Из промта беру {sound.words}" + ("; ноты и MIDI не использую." if notes else "."))
    elif notes:
        said.append("Ноты и MIDI из промта не использую.")
    return " ".join(said)


__all__ = ["ABOUT_MAX_CHARS", "HEAD_MAX_CHARS", "Brief", "brief_note", "split_brief"]
