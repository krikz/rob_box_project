"""Песня со словами (#5542): по какой из партитур пьесы её поёт хор.

Одну и ту же песню в каталоге набирали десятки людей, и слова под нотами есть у немногих: первой на «Silent Night» стоит
версия для гитары без них. Хор берёт ту же песню по партитуре со словами, если она есть. Какие слова он споёт, знает ядро
(``rob_box_music.lyrics``): английские и русские.

Та же ли это песня, решают ноты: рингтоны заказа или начало песни, слышное в другой партитуре. Чем дальше название от
заказа, тем больше нот должно совпасть. Замер 26.12 на 234 заказах: слова нашлись у 101 песни, чужая одна —
«The Yankee Doodle Boy» на «yankee doodle».
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Any, Iterable, List, Optional, Sequence

from rob_box_music.arrange.choir import ChoirSong, song_of_score
from rob_box_music.arrange.hook import voices
from rob_box_music.arrange.theme_align import best_match
from rob_box_music.knowledge import CLASSIC_REF_MATCH_MIN, THEME_REF_NOTES
from rob_box_music.lyrics import verses_language, words_of
from rob_box_music.material import ScoreMaterial
from rob_box_music.works import SCORE, WorkCandidate, WorkRef, title_head

from .classic import ClassicPick
from .piece_tune import STRANGER_MATCH_MIN, PieceTune
from .search import title_key

#: Столько партитур со словами смотреть: ноты каждой читаются с диска.
SUNG_TRIES = 6
#: Какая доля начала должна совпасть, если партитура зовётся как заказ и своё название поёт: рингтон «House Of The Rising
#: Sun» — гитарный перебор, и нот от него в песне мало. Чужие с таким же названием — 0,5 («A Happy New Year» и ABBA).
SUNG_TITLE_MATCH_MIN = 0.6
#: Их в названии и в словах то пишут, то нет.
_LOOSE = frozenset({"the", "a", "an", "o", "oh"})


@dataclass(frozen=True)
class _Notes:
    """Партитура и песня хора по ней."""

    material: ScoreMaterial
    song: ChoirSong

    @property
    def opening(self) -> List[int]:
        return [round(note[0]) for note in (self.song.lead or self.song.melody)][:THEME_REF_NOTES]


def sung_candidates(scores: Any, ref: WorkRef) -> List[WorkCandidate]:
    """Партитуры заказа, у которых хор споёт слова."""
    return scores.work_candidates(ref, SUNG_TRIES, sung=True)


def with_words(pick: ClassicPick, candidates: Iterable[WorkCandidate], tune: PieceTune) -> ClassicPick:
    """Находка ``pick`` и партитура той же песни со словами — первая из ``candidates``; такой нет — одна находка."""
    found = _read(tune, str(pick.melody_id), pick.theme) if pick.source == SCORE else None
    for candidate in candidates:
        references = tune.references(candidate)
        sung = _read(tune, candidate.id, references)
        if sung is None or not verses_language(sung.song.lyrics):
            continue
        if max(tune.heard(candidate) or 0.0, _alike(found, sung)) >= _enough(candidate, sung.song, tune):
            return replace(pick, sung=candidate.id, theme=references)
    return pick


def _read(tune: PieceTune, material_id: str, references: Sequence[str]) -> Optional[_Notes]:
    try:
        material = tune.materials[material_id]
        return _Notes(material, song_of_score(material, references))
    except (KeyError, ValueError):  # нот нет или они битые
        return None


def _enough(candidate: WorkCandidate, song: ChoirSong, tune: PieceTune) -> float:
    """Какая доля нот должна совпасть, чтобы партитура была той же песней."""
    if candidate.id not in tune.named:
        return STRANGER_MATCH_MIN
    return SUNG_TITLE_MATCH_MIN if _sings_title(song, candidate.title) else CLASSIC_REF_MATCH_MIN


def _sings_title(song: ChoirSong, title: str) -> bool:
    """Название стоит в словах песни; из одного слова — не примета."""
    name = [word for word in title_key(title_head(title)).split() if word not in _LOOSE]
    verses = ("".join(word for word, _places in words_of(verse) if word not in _LOOSE) for verse in song.lyrics)
    return len(name) > 1 and any("".join(name) in verse for verse in verses)


def _alike(one: Optional[_Notes], other: _Notes) -> float:
    """Начало песни одной партитуры в голосах другой — в обе стороны: вступление бывает только у одной."""
    return max(_heard(one.opening, other.material), _heard(other.opening, one.material)) if one else 0.0


def _heard(notes: Sequence[int], material: ScoreMaterial) -> float:
    lines = {name: [event.midi for event in events] for name, events in voices(material).items()}
    found = best_match(lines, [notes]) if len(notes) == THEME_REF_NOTES else None
    return found[0] if found else 0.0


__all__ = ["SUNG_TITLE_MATCH_MIN", "SUNG_TRIES", "sung_candidates", "with_words"]
