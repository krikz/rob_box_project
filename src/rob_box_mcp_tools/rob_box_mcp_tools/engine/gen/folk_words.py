"""Слова народных песен для хора (rob_box_project#5542): слог на ноту мелодии, которую робот уже знает.

Под нотами русских песен слов почти никогда нет, и «Калинку» хор пел на «на-на». Здесь слова песен, на которые прав ни у
кого нет: народных и тех, чьи авторы умерли до 1931 года. Таблица — ``data/folk_words.json``, поля записи — у
:class:`FolkSong`; раскладывает песню на голоса :mod:`.folk_form`.

Куплет записан так: ``-`` делит слово на слоги, слог — на ноту; ``_`` — слог тянется ещё на ноту; ``=`` — следующий
слог на той же ноте, её вторая половина; ``|`` — вступает хор, следующий ``|`` — снова один солист. Предлог без гласной
поётся со следующим словом.
"""

from __future__ import annotations

import json
import re
from dataclasses import dataclass, field, replace
from functools import lru_cache
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

from rob_box_music.arrange.choir import ChoirSong, Note

from .choir import name_key

TABLE = Path(__file__).resolve().parents[2] / "data" / "folk_words.json"
#: Пауза внутри слова не длиннее стольких долей — отрывистая запись, а не вдох.
GAP_BEATS = 0.5
_VOWEL = re.compile("[аеёиоуыэюя]", re.IGNORECASE)
_NOT_WRITTEN = re.compile(r"[^\w=-]")
_CHOIR = "|"
#: Знаки таблицы, которых в словах нет; дефис самих слов они съедают вместе с делением на слоги.
_SYLLABLE_MARKS = str.maketrans("", "", "-_=")
_OWN_HYPHENS = {"Изза": "Из-за", "изза": "из-за"}
_SENTENCE_END = re.compile(r"(?<=[.!?]) +(?=[А-ЯЁ«])")


@dataclass(frozen=True)
class FolkSong:
    """Песня таблицы. ``names`` — как её просят, ``by`` — чьи слова. Мелодия — ``record`` из ``data/rtttl_ru.jsonl`` или
    партитура ``score``, где у солиста ``notes`` нот: партитуру поменяли — слова на неё уже не лягут. ``from_note`` — с
    какой ноты петь, ``again`` — в конце ещё раз первый припев. ``chords`` («Dm4 A2») — аккорды и сколько долей каждый,
    ``key`` — тональность: без них — те, что подобрал код. ``style`` — ``band`` с битбоксом или ``hall`` без него,
    ``bell`` — бас вместо «дум» бьёт в колокол: «бом»."""

    names: Tuple[str, ...]
    verses: Tuple[str, ...]
    by: str
    record: str = ""
    score: str = ""
    title: str = ""
    notes: int = 0
    from_note: int = 0
    again: bool = False
    bpm: float = 0.0
    key: str = ""
    chords: str = ""
    style: str = "band"
    bell: bool = False

    @property
    def source(self) -> str:
        return self.record or self.score

    @property
    def text(self) -> str:
        """Слова, как их пишут: без слогов и нот, предложение и вступление хора — с новой строки."""
        plain = "\n\n".join(re.sub(rf"\s*\{_CHOIR}\s*", "\n", verse.translate(_SYLLABLE_MARKS)).strip()
                            for verse in self.verses)
        for joined, written in _OWN_HYPHENS.items():
            plain = plain.replace(joined, written)
        return _SENTENCE_END.sub("\n", plain)


@dataclass
class Slot:
    """Нота куплета: слоги, которые на ней начинаются, — (текст, конец ли слова); пусто — тянется прежний. ``turn`` —
    с неё поёт хор (``True``) или солист (``False``), ``None`` — тот же, кто пел."""

    turn: Optional[bool] = None
    syllables: List[Tuple[str, bool]] = field(default_factory=list)


@lru_cache(maxsize=1)
def folk_songs() -> Tuple[FolkSong, ...]:
    rows = json.loads(TABLE.read_text(encoding="utf-8"))
    return tuple(FolkSong(**{**row, "names": tuple(row["names"]), "verses": tuple(row["verses"])}) for row in rows)


@lru_cache(maxsize=1)
def _by_name() -> Dict[Tuple[str, ...], FolkSong]:
    return {name_key(name): song for song in folk_songs() for name in song.names}


def _named(name: str) -> Optional[FolkSong]:
    return _by_name().get(name_key(name.replace("-", " ")))


def folk_song(names: Iterable[str], source: str = "") -> Optional[FolkSong]:
    """Песня таблицы под одним из названий, в любом падеже, или та, чью мелодию ``source`` нашёл поиск."""
    named = next(filter(None, map(_named, names)), None)
    return named or next((song for song in folk_songs() if source and song.source == source), None)


def slots(verse: str) -> List[Slot]:
    """Куплет → ноты подряд и слоги на каждой."""
    out: List[Slot] = []
    lead, choir, turn = "", False, None  # предлог без гласной ждёт следующего слова
    for word in verse.split():
        if word == _CHOIR:
            choir = not choir
            turn = choir
            continue
        written = _NOT_WRITTEN.sub("", word)
        if not _VOWEL.search(written):
            lead += written + ("." if written.strip("=-") else "")
            continue
        out, turn = _with_word(out, lead + written, turn), None
        lead = ""
    return out


def _with_word(before: List[Slot], word: str, turn: Optional[bool]) -> List[Slot]:
    """Те же ноты и слоги слова: ``=`` — на ноте прошлого слога."""
    out = list(before)
    pieces = re.findall("(=?)([^=-]+)", word)
    for number, (same_note, piece) in enumerate(pieces, 1):
        if not same_note or not out:
            out.append(Slot(turn))
            turn = None
        syllable = piece.rstrip("_")
        out[-1].syllables.append((syllable, number == len(pieces)))
        out += [Slot() for _ in range(len(piece) - len(syllable))]
    return out


@dataclass(frozen=True)
class Laid:
    """Мелодия со словами: ``song.lyrics`` — слоги по куплетам, ``turns`` — там же, с какой доли поёт солист (``False``)
    или хор (``True``)."""

    song: ChoirSong
    turns: Tuple[Tuple[Tuple[float, bool], ...], ...]


def laid(tune: ChoirSong, song: FolkSong) -> Optional[Laid]:
    """Слова ``song`` на нотах ``tune``. Нот и слогов не поровну — ``None``: мелодия уже не та."""
    lead = (tune.lead or tune.melody)[song.from_note:]
    verses = [slots(verse) for verse in song.verses]
    if not lead or any(len(verse) != len(lead) for verse in verses):
        return None
    lead = _legato(lead, verses)
    parts = [max(1, *(len(verse[index].syllables) for verse in verses)) for index in range(len(lead))]
    lyrics = tuple(tuple((at + part * beats / count, text, last)
                         for (_midi, at, beats), count, slot in zip(lead, parts, verse)
                         for part, (text, last) in enumerate(slot.syllables)) for verse in verses)
    turns = tuple(tuple((note[1], bool(slot.turn)) for index, (note, slot) in enumerate(zip(lead, verse))
                        if slot.turn is not None or not index) for verse in verses)
    return Laid(replace(tune, lead=_split(lead, parts), lyrics=lyrics), turns)


def _legato(lead: Sequence[Note], verses: Sequence[Sequence[Slot]]) -> List[Note]:
    """Мелодия без щелей посреди слова: рингтон записан отрывисто, а слог тянется до следующего."""
    out = list(lead)
    for index, ((midi, at, beats), following) in enumerate(zip(lead, lead[1:])):
        gap = following[1] - at - beats
        if 0 < gap <= GAP_BEATS and any(_inside_word(verse, index) for verse in verses):
            out[index] = (midi, at, beats + gap)
    return out


def _inside_word(verse: Sequence[Slot], index: int) -> bool:
    """Слово, которое поётся на ноте ``index``, продолжается на следующей."""
    said = next(slot for slot in reversed(verse[:index + 1]) if slot.syllables)
    return not verse[index + 1].syllables or not said.syllables[-1][1]


def _split(lead: Sequence[Note], parts: Sequence[int]) -> Tuple[Note, ...]:
    """Ноты, на которых где-нибудь поётся два слога, — двумя."""
    return tuple((midi, at + part * beats / count, beats / count)
                 for (midi, at, beats), count in zip(lead, parts) for part in range(count))


__all__ = ["FolkSong", "Laid", "Slot", "TABLE", "folk_song", "folk_songs", "laid", "slots"]
