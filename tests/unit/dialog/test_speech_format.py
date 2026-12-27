"""Реплика на экране консоли (``scripts/dialog/speech_format.py``): тире прямой речи и перенос строк."""

from __future__ import annotations

import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
# Не через dry_stand: он тянет мост команд и клиент openai, которого нет в job Offline Unit Tests.
if str(REPO / "scripts" / "dialog") not in sys.path:
    sys.path.insert(0, str(REPO / "scripts" / "dialog"))

import speech_format as sf  # noqa: E402


def test_screen_puts_the_dash_by_the_role_voice_not_by_the_text():
    assert sf.screen("Ты делал бэкап?", "Russian_ReliableMan") == "— Ты делал бэкап?"
    assert sf.screen("Приходит кодер к тимлиду.", "") == "Приходит кодер к тимлиду."


def test_screen_wraps_by_width_keeping_verse_lines_and_hanging_the_hero_dash():
    """#4243: длинная реплика героя - колонкой под текст после тире; строки стиха и пустые строки остаются."""
    hero = sf.screen("Раз два три четыре пять шесть семь восемь девять десять", "role", width=24)
    assert hero.split("\n") == ["— Раз два три четыре", "  пять шесть семь восемь", "  девять десять"]
    assert sf.screen("строка один\n\nстрока два", "", width=40) == "строка один\n\nстрока два"
    assert sf.screen("не слипается", "role", width=0) == "— не слипается"
