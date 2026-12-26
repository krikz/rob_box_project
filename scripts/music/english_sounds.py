#!/usr/bin/env python3
"""Как звучат английские слова архива — ``rob_box_mcp_tools/data/english_sounds.txt`` (#3609).

    python scripts/music/english_sounds.py --cmudict cmudict.dict [--scores score_index.db]

Словарь произношений — CMUdict (https://github.com/cmusphinx/cmudict, лицензия BSD: её текст стоит в заголовке файла).
Берутся только слова из названий и имён рингтонов пакета и, если дан ``--scores``, партитур, которые кто-то открывал:
``score_index.db`` лежит в библиотеке партитур робота (``/opt/rob_box/scores``). Прогонять, когда архив пополнился:
слово, которого в файле нет, робот читает по буквам.
"""

from __future__ import annotations

import argparse
import gzip
import json
import re
import sqlite3
import sys
from pathlib import Path
from typing import Dict, Iterable, Iterator, List, Sequence, Set

REPO = Path(__file__).resolve().parents[2]
DATA = REPO / "src/rob_box_mcp_tools/rob_box_mcp_tools/data"
OUT = DATA / "english_sounds.txt"
#: Звук CMUdict → знак ``core.title_sound``: так, как слово по-русски произносят и пишут («think» — «синк»).
SOUNDS = {"AA": "o", "AE": "e", "AH": "a", "AO": "o", "AW": "au", "AY": "ai", "EH": "e", "ER": "er", "EY": "ei",
          "IH": "i", "IY": "i", "OW": "ou", "OY": "oi", "UH": "u", "UW": "u", "B": "b", "CH": "C", "D": "d", "DH": "z",
          "F": "f", "G": "g", "HH": "h", "JH": "J", "K": "k", "L": "l", "M": "m", "N": "n", "NG": "n", "P": "p",
          "R": "r", "S": "s", "SH": "S", "T": "t", "TH": "s", "V": "v", "W": "v", "Y": "i", "Z": "z", "ZH": "Z"}
WORD_RE = re.compile(r"[a-z']+")
#: Служебные слова по-русски читают не так, как стоит в словаре: «Fear **of the** Dark» — «фир **оф зе** дарк».
READ_AS = {"a": "e", "an": "en", "and": "end", "of": "of", "the": "ze"}
#: Партитуру открывали столько раз — её название могут назвать.
VIEWS_MIN = 300
HEADER = """# Как звучат английские слова из названий архива: слово и его звуки (знаки - core/title_sound.py).
# Собирает scripts/music/english_sounds.py из CMUdict. Руками не править.
#
"""


def sounds_of(phones: Sequence[str]) -> str:
    """Звуки CMUdict — знаками архива. «Running» по-русски — «раннинг», а «think» — «синк»: «г» слышно, если дальше нет
    «к» или «г»."""
    plain = [phone.rstrip("012") for phone in phones]
    after = [*plain[1:], ""]
    return "".join("ng" if phone == "NG" and then not in ("K", "G") else SOUNDS[phone]
                   for phone, then in zip(plain, after))


def pronounced(lines: Iterable[str]) -> Dict[str, str]:
    """``слово → звуки`` из строк CMUdict; у слова с несколькими произношениями берётся первое."""
    out = dict(READ_AS)
    for line in lines:
        word, *phones = line.split("#")[0].split() or [""]
        if phones and "(" not in word:
            out.setdefault(word, sounds_of(phones))
    return out


def ringtone_names(archive: Path) -> Iterator[str]:
    """Названия и исполнители рингтонов пакета."""
    with gzip.open(archive, "rt", encoding="utf-8") as source:
        for row in map(json.loads, source):
            yield f"{row.get('title') or ''} {row.get('artist') or ''}"


def score_names(index: Path) -> Iterator[str]:
    """Названия партитур, которые открывали не меньше :data:`VIEWS_MIN` раз."""
    with sqlite3.connect(index) as conn:
        for (title,) in conn.execute("SELECT title FROM score_index WHERE n_views >= ?", (VIEWS_MIN,)):
            yield title


def words_of(names: Iterable[str]) -> Set[str]:
    return {word for name in names for word in WORD_RE.findall(name.lower())}


def main(argv: List[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--cmudict", type=Path, required=True, help="cmudict.dict; рядом лежит LICENSE")
    parser.add_argument("--scores", type=Path, help="score_index.db библиотеки партитур")
    parser.add_argument("--out", type=Path, default=OUT)
    args = parser.parse_args(argv)
    words = words_of(ringtone_names(DATA / "rtttl_melodies.jsonl.gz"))
    if args.scores:
        words |= words_of(score_names(args.scores))
    sounds = pronounced(args.cmudict.read_text(encoding="utf-8").splitlines())
    known = sorted(words & sounds.keys())
    licence = (args.cmudict.parent / "LICENSE").read_text(encoding="utf-8").strip().splitlines()
    lines = [*(f"# {line}".rstrip() for line in licence), *(f"{word} {sounds[word]}" for word in known)]
    args.out.write_text(HEADER + "\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    print(f"слов в архиве {len(words)}, с произношением {len(known)} → {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
