"""Файл произношений архива (#3609): собирается из CMUdict, словам — звуки ``core.title_sound``."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

import english_sounds as tool  # noqa: E402

CMUDICT = """\
night N AY1 T
running R AH1 N IH0 NG
think TH IH1 NG K
the DH AH0
the(2) DH IY0
record R AH0 K AO1 R D
record(2) R EH1 K ER0 D # noun
""".splitlines()


@pytest.mark.parametrize("word, sounds", [
    ("night", "nait"), ("running", "raning"), ("think", "sink"),
    ("the", "ze"),  # как читают по-русски, а не как в словаре
    ("record", "rakord"),  # первое произношение
])
def test_a_word_is_written_as_it_is_heard(word, sounds):
    assert tool.pronounced(CMUDICT)[word] == sounds


def test_the_file_of_the_package():
    """В заголовке — лицензия словаря (её условие), ниже — по слову на строку, по алфавиту."""
    lines = tool.OUT.read_text(encoding="utf-8").splitlines()
    words = [line.split() for line in lines if not line.startswith("#")]
    assert any("Carnegie Mellon University" in line for line in lines[:10])
    assert all(len(row) == 2 for row in words) and [row[0] for row in words] == sorted(row[0] for row in words)
    assert dict(words)["stairway"] and len(words) > 5000
