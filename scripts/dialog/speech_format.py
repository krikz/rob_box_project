"""Реплика на экране консоли: у героя - тире прямой речи, длинное - колонкой (ADR-0160 §2.4).

Модель пишет голый текст, тире ставит код - по голосу роли, который он же и дал. Разметку под голос (числа словами,
ударения, паузы такта) делают адаптеры провайдеров на роботе - ``rob_box_voice/tts_providers/``.
"""

from __future__ import annotations

import textwrap

DASH = "—"


def screen(text: str, voice: str, width: int = 0) -> str:
    """Реплика на экран: у героя (голос роли) - тире прямой речи; модель тире не пишет, его ставит код по голосу.
    ``width`` > 0 - перенос строк по ширине терминала (#4243): абзацы и строки стиха сохраняются, продолжение героя
    сдвинуто под текст после тире (чтобы длинная реплика читалась колонкой, а не лентой)."""
    lead = f"{DASH} " if voice else ""
    if width <= 0:
        return f"{lead}{text}"
    wrapped = []
    for number, line in enumerate(text.split("\n")):
        first = lead if number == 0 else " " * len(lead)
        wrapped.append(textwrap.fill(line, width=width, initial_indent=first, subsequent_indent=" " * len(lead),
                                     break_long_words=False, break_on_hyphens=False) if line.strip() else "")
    return "\n".join(wrapped)


__all__ = ["DASH", "screen"]
