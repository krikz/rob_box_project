"""Народная песня хором (rob_box_project#5542): запев ведёт солист, припев подхватывают все.

Рингтон и партитуру без слов хор раскладывает сам, по высоте и плотности нот (``choir_parts.arrange_choir``), и
солисты меняются на полуслове. Здесь известно, где запев, а где припев (:mod:`.folk_words`), и песня собирается из тех
же кусков, что новая, которую робот сочинил: запев — солист и бас, припев — весь хор. Куплеты — подряд, каждый со своими
словами.
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass, replace
from typing import List, Mapping, Sequence, Tuple

from rob_box_music import knowledge as kn
from rob_box_music.arrange.choir import AAH, HEY, LA, ChoirPlan, ChoirSong, Note, Sound, moved, within
from rob_box_music.arrange.choir_form import Chord, Form, Part

from .folk_words import FolkSong, Laid

#: Самая высокая нота женского голоса и середина песни, миди: выше слов не разобрать.
TOP, MIDDLE = 74, 68
#: Кто запевает: вид куска и голос по куплетам.
SOLOS: Tuple[Tuple[str, str], ...] = (("quiet", "male"), ("build", "female"))
#: Вступление — последняя фраза песни без слов: два такта, а если они короче стольких секунд — четыре.
INTRO_SECONDS = 3.5
#: Удар колокола у баса и сколько он звучит, долей.
BOM, TOLL = Sound("бом", "b", "o", "m"), 2.0
_CHORD = re.compile(r"([A-G][#b]?)(m?)(\d+)")
_FLATS: Mapping[str, str] = {"Db": "C#", "Eb": "D#", "Gb": "F#", "Ab": "G#", "Bb": "A#"}


@dataclass(frozen=True)
class _Turn:
    """Кусок куплета: такты ``[first, last)`` мелодии, доля его первой ноты и кто поёт."""

    first: int
    last: int
    entry: float
    choir: bool


def folk_form(told: Laid, song: FolkSong) -> Form:
    """Песня целиком. ``told.song`` уже со звуками слов (``score_words.worded``)."""
    tune = _harmonized(told.song, song)
    lead = tune.lead
    step = _lift(lead)
    end = math.ceil(max(at + beats for _midi, at, beats in lead) / tune.per_bar - 1e-6)
    parts: List[Part] = []
    for verse, words in enumerate(tune.words):
        kind, solo = SOLOS[verse % len(SOLOS)]
        said = {round(at, 4): sound for at, sound in words}
        turns = _turns(told.turns[verse], tune.per_bar, end)
        for turn, following in zip(turns, [*turns[1:], None]):
            until = following.entry if following else math.inf
            parts.append(_part(tune, turn, until, said, "loud" if turn.choir else kind, solo))
    if song.again:
        parts.append(parts[0])
    whole = tuple(_moved(part, step) for part in (_intro(tune, end), *parts))
    return Form(tune.bpm, tune.per_bar, (tune.tonic + step) % 12, tune.mode, whole, tune.pulse,
                AAH if song.style == "hall" else HEY, lyric=True)


def tolled(plan: ChoirPlan) -> ChoirPlan:
    """Тот же хор, где бас поёт «бом»."""
    voices = tuple(replace(voice, clip=replace(voice.clip, notes=tuple((*note[:3], BOM) for note in voice.clip.notes)))
                   if voice.group == "bass" else voice for voice in plan.voices)
    return replace(plan, voices=voices)


def chords_of(text: str) -> Tuple[Chord, ...]:
    """«Dm4 A2» → аккорды подряд: (доля, длина, звуки)."""
    out: List[Chord] = []
    clock = 0.0
    for root, minor, beats in _CHORD.findall(text):
        tone = kn.ROOTS.index(_FLATS.get(root, root))
        out.append((clock, float(beats), (tone, (tone + (3 if minor else 4)) % 12, (tone + 7) % 12)))
        clock += float(beats)
    return tuple(out)


def _harmonized(tune: ChoirSong, song: FolkSong) -> ChoirSong:
    """Мелодия в темпе, с аккордами и в тональности таблицы, где они записаны; бас тогда — по аккордам."""
    tune = replace(tune, bpm=song.bpm or tune.bpm)
    if song.chords:
        tune = replace(tune, chords=chords_of(song.chords), bass=())
    if song.key:
        minor = song.key.endswith("m")
        root = song.key.rstrip("m")
        tune = replace(tune, tonic=kn.ROOTS.index(_FLATS.get(root, root)), mode="minor" if minor else "major")
    return replace(tune, bass=_tolls(tune.chords)) if song.bell else tune


def _tolls(chords: Sequence[Chord]) -> Tuple[Note, ...]:
    """Удары под аккордами: основной тон и квинта по очереди."""
    return tuple((36 + tones[2 * (number % 2)], at + number * TOLL, TOLL)
                 for at, beats, tones in chords for number in range(int(beats // TOLL)))


def _lift(lead: Sequence[Note]) -> int:
    """На сколько полутонов сдвинуть песню, чтобы припев лёг в женский голос."""
    middle = sum(midi * beats for midi, _at, beats in lead) / sum(beats for _midi, _at, beats in lead)
    return round(min(TOP - max(midi for midi, _at, _beats in lead), MIDDLE - middle))


def _turns(marks: Sequence[Tuple[float, bool]], per_bar: float, end: int) -> List[_Turn]:
    """Куски куплета с целых тактов: первая нота раньше такта — затакт. Тактов в куплете чётное число."""
    bars = [math.ceil(at / per_bar - 1e-6) for at, _choir in marks]
    last = end + (end - bars[0]) % 2
    return [_Turn(first, following, at, choir)
            for (at, choir), first, following in zip(marks, bars, [*bars[1:], last])]


def _part(tune: ChoirSong, turn: _Turn, until: float, said: Mapping[float, Sound], kind: str, solo: str) -> Part:
    """Кусок с мелодией от своей первой ноты до первой ноты следующего."""
    start, end = turn.first * tune.per_bar, turn.last * tune.per_bar
    notes = within(tune.lead, turn.entry, until)
    words = tuple(said.get(round(at, 4), LA) for _midi, at, _beats in notes)
    return Part(kind, turn.last - turn.first, _chords_in(tune.chords, start, end), _from(notes, start), words, solo,
                bass=_from(within(tune.bass, start, end), start))


def _intro(tune: ChoirSong, end: int) -> Part:
    bars = 2 if 2 * tune.per_bar * 60 / tune.bpm >= INTRO_SECONDS else 4
    start, last = (end - bars) * tune.per_bar, end * tune.per_bar
    return Part("intro", bars, _chords_in(tune.chords, start, last), _from(within(tune.lead, start, last), start))


def _from(notes: Sequence[Note], start: float) -> Tuple[Note, ...]:
    return tuple((midi, at - start, beats) for midi, at, beats in notes)


def _chords_in(chords: Sequence[Chord], start: float, end: float) -> Tuple[Chord, ...]:
    """Аккорды долей ``[start, end)``, счёт — от ``start``; кончились раньше — тянется последний."""
    out = [(max(at, start) - start, min(at + beats, end) - max(at, start), tones)
           for at, beats, tones in chords if at < end and at + beats > start]
    if out and out[-1][0] + out[-1][1] < end - start - 1e-6:
        at, beats, tones = out[-1]
        out.append((at + beats, end - start - at - beats, tones))
    return tuple(out)


def _moved(part: Part, step: int) -> Part:
    chords = tuple((at, beats, tuple((tone + step) % 12 for tone in tones)) for at, beats, tones in part.chords)
    return replace(part, chords=chords, melody=tuple(moved(part.melody, step)), bass=tuple(moved(part.bass, step)))


__all__ = ["BOM", "MIDDLE", "SOLOS", "TOP", "chords_of", "folk_form", "tolled"]
