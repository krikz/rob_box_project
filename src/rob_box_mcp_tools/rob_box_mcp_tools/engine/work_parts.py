"""Какую часть играть, когда произведение назвали целиком (#3609).

«Сороковая симфония Моцарта» — это партитуры четырёх частей. Штраф за длину (``works.long_form``) отдавал заказ
второй: она втрое короче первой. А ждут первую — её и открывали в каталоге в двенадцать раз чаще (16 099 раз против
1 358). Часть выбирает известность: у Девятой Бетховена это финал, а не начало.
"""

from __future__ import annotations

import re
from dataclasses import replace
from typing import Dict, Mapping, Optional

from rob_box_music.knowledge import TITLE_EXACT
from rob_box_music.works import WorkCandidate

_NUMBERS = {"I": 1, "II": 2, "III": 3, "IV": 4, "V": 5, "VI": 6,
            "first": 1, "second": 2, "third": 3, "fourth": 4, "fifth": 5, "sixth": 6}
_NUMBER = r"(?:[1-6]|I{1,3}|IV|VI?)"
_WORD = r"(?:movement|movt|mvmt|mvnt|mvt|mov)\b\.?"
#: Номер части в названии, от верного признака к слабому: «Movement 2», «2nd mvt» и «First Movement», «- II - Andante».
_PART_RES = (
    re.compile(rf"(?i:{_WORD})\s*(?:[Nn]o\.?\s*)?({_NUMBER})\b"),
    re.compile(rf"\b({_NUMBER}|(?i:first|second|third|fourth|fifth|sixth))(?:st|nd|rd|th)?\.?\s*(?i:{_WORD})"),
    re.compile(r"(?:^|[-–—:,(]\s*)(I{1,3}|IV|VI?)(?=\s*(?:[-–—:.)]|$))"),
)


def part_of(title: str) -> Optional[int]:
    """Номер части в названии партитуры; части в нём нет — ``None``."""
    found = next(filter(None, (pattern.search(title) for pattern in _PART_RES)), None)
    if found is None:
        return None
    number = found.group(1)
    return _NUMBERS.get(number) or _NUMBERS.get(number.lower()) or int(number)


def by_fame(candidates: Mapping[int, WorkCandidate]) -> Dict[int, WorkCandidate]:
    """Кандидаты заказа; нашлись разные части названного произведения — у частей штрафа за длину нет, и первой
    становится та, которую чаще открывают. Часть одна или названия с заказом не сошлись — как были."""
    parts = {i: part_of(c.title) for i, c in candidates.items() if c.title_match >= TITLE_EXACT}
    if len(set(parts.values()) - {None}) < 2:
        return dict(candidates)
    return {i: replace(c, long=0.0) if parts.get(i) else c for i, c in candidates.items()}


__all__ = ["by_fame", "part_of"]
