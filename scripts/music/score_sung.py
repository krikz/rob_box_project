#!/usr/bin/env python3
"""Поющие линии партитуры music21 → ``material.SungPart`` (#5542): партии хора и песня со словами, как записал автор.

Часть импортёра ``score_import.py`` (зовёт его ``build_material``), отдельно от мелодии и голосов партий: там ищется
тема, здесь — кому и что петь. Линия — одна нота в один миг: голос на стане (``Voice``) и место в его аккорде сверху
вниз. Поёт партитура, в которой есть слова или не меньше двух линий хора (:func:`sung_parts`); иначе — пусто.
"""

from __future__ import annotations

import collections
import html
import re
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, Iterable, List, Optional, Sequence, Tuple

from music21 import dynamics as m21dynamics, expressions, note as m21note, percussion as m21percussion, sites

from rob_box_music import material as mt
from rob_box_music.model import PitchEvent

#: Программы General MIDI (с 0), которыми в партитурах записан хор: Choir Aahs, Voice Oohs, Synth Voice.
CHOIR_PROGRAMS = (52, 53, 54)
#: Клавишные программы (фортепиано, орган) и «не указана»: ими бывают озвучены и голоса — решают имя партии и ритм.
KEYBOARD_PROGRAMS = (None, *range(0, 8), *range(16, 24))
#: Имя партии-голоса целиком, без номера: «Soprano 1», «Altos», «Хор». «Alto Sax» и «Bass Guitar» — не голоса.
VOICE_NAME = re.compile(
    r"(mezzo[- ]?)?sopranos?|sopran|alto?s?|contraltos?|countertenors?|tenor[se]?|ténors?|baritones?|bariton|"
    r"bass(es|o|e)?|choir|chorus|chor|choeur|coro|satb|voices?|vocals?|vox|singers?|voix|voz|voce|stimme|gesang|"
    r"canto|cantus|"
    r"(меццо-?)?сопрано|альты?|тенора?|баритон|басы?|хор|голос|вокал", re.IGNORECASE)
#: Линия короче — не партия, а отдельные ноты (дивизи в последнем аккорде).
MIN_LINE_NOTES = 8
#: Слов меньше — это подпись под нотой, а не текст песни.
MIN_WORDS = 4
#: Линий в материале не больше (двойной хор).
SUNG_MAX = 8
#: Клавишная партия без слов поёт (гимн на двух станах), если столько её нот берётся вместе с линией со словами…
TOGETHER_SHARE = 0.8
#: …и их не меньше такой доли от нот той линии; столько же общих нот — это та же линия второй раз.
ENOUGH_SHARE = 0.5
SAME_SHARE = 0.9
#: Столько поющих линий уже есть — хор записан целиком, и клавиши под ним — сопровождение.
WHOLE_CHOIR = 3

#: Знаки громкости, которых нет в ``material.DYNAMICS``; акценты на одной ноте (sf, rfz) — не громкость партии.
_LOUDNESS = {"pppp": "ppp", "ppppp": "ppp", "n": "ppp", "ffff": "fff", "fffff": "fff", "fp": "p", "pf": "f"}
_GROWING = re.compile(r"\bcresc", re.IGNORECASE)
_FADING = re.compile(r"\b(decresc|dim)", re.IGNORECASE)
_VERSE_NUMBER = re.compile(r"^\s*\d+\s*[.)°º]\s*")
_LETTER = re.compile(r"[^\W\d_]")
#: Подпись автора слогом под нотой («By Genevan Psalter, 1551»); слог с элизией — не больше двух слов («ra il»).
_CREDIT = re.compile(r"by\s|\S+\s+\S+\s+\S", re.IGNORECASE)
#: Перенос и черта распева, набранные вручную: «cor-», «Ho\xad», «ah__».
_JOINT = "-\xad\u2010\u2011\u2013\u2014_ "
_PART_NUMBER = re.compile(r"[\s.,]*(\d+|[ivx]+)?[\s.,]*$", re.IGNORECASE)
_NEAR = 1e-6


Word = Tuple[str, bool]  # (слог, конец слова)


@dataclass
class _Line:
    """Одна линия: ноты ``[начало, длина, midi]`` и слова каждого куплета, ``номер ноты → слог``."""

    part: int
    verses: List[Dict[int, Word]]
    notes: List[List[Any]] = field(default_factory=list)

    def add(self, start: float, length: float, one, words: Sequence[Optional[Word]]) -> None:
        """Нота ``one`` и её слог в каждом куплете; под лигой к той же высоте — продолжение прежней ноты. Одно место —
        одна нота."""
        midi, last = int(one.pitch.midi), self.notes[-1] if self.notes else None
        tied = one.tie is not None and one.tie.type in ("stop", "continue")
        if last is not None and tied and last[2] == midi and abs(last[0] + last[1] - start) < _NEAR:
            last[1] += length
            return
        if last is not None and start < last[0] + _NEAR:
            return
        if last is not None:
            last[1] = min(last[1], start - last[0])
        self.notes.append([start, length, midi])
        for verse, word in zip(self.verses, words):
            if word is not None:
                verse[len(self.notes) - 1] = word

    def cut(self, start: float, end: float, pickup: float) -> "_Line":
        """Линия на участке ``start…end`` и в затакте ``pickup`` перед ним; доли — от ``start``, слова — при нотах."""
        kept = [i for i, note in enumerate(self.notes) if start - pickup - _NEAR <= note[0] < end - _NEAR]
        notes = [[at - start, min(length, end - at), midi] for at, length, midi in (self.notes[i] for i in kept)]
        verses = [{new: verse[old] for new, old in enumerate(kept) if old in verse} for verse in self.verses]
        return _Line(self.part, verses, notes)

    def worded(self) -> bool:
        return len(self.verses[0]) >= MIN_WORDS

    def starts(self) -> set:
        return {round(start, 3) for start, _length, _midi in self.notes}

    def tones(self) -> set:
        return {(round(start, 3), midi % 12) for start, _length, midi in self.notes}


def _sung_text(lyric) -> str:
    """Слог без номера куплета, как записан; подпись автора и знаки без букв — «»."""
    text = _VERSE_NUMBER.sub("", " ".join((lyric.text or "").split()))
    return text if _LETTER.search(text) and not _CREDIT.match(text) else ""


def _syllable(element, verse: Optional[int]) -> Optional[Tuple[str, bool]]:
    """Слог куплета ``verse`` под нотой и кончается ли на нём слово (перенос бывает набран вручную: «cor-»)."""
    for lyric in element.lyrics:
        text = _sung_text(lyric)
        if lyric.number == verse and text:
            last = lyric.components[-1] if lyric.isComposite else lyric
            return text.strip(_JOINT), last.syllabic not in ("begin", "middle") and text[-1] not in "-\xad\u2010\u2011"
    return None


def _verse_numbers(part) -> List[int]:
    """Номера куплетов, записанных под нотами партии; где слогов меньше :data:`MIN_WORDS` — не куплет."""
    syllables = collections.Counter(
        lyric.number for el in part.recurse().notes for lyric in el.lyrics if _sung_text(lyric))
    return sorted(number for number, count in syllables.items() if count >= MIN_WORDS) or [1]


def _read_part(index: int, part) -> List[_Line]:
    """Линии партии сверху вниз. Чего у куплета в такте нет (припев), то поётся на первые записанные там слова."""
    numbers = _verse_numbers(part)
    lines: Dict[Tuple[int, int], _Line] = {}
    for measure in part.getElementsByClass("Measure"):
        for slot, voice in enumerate(list(measure.voices) or [measure]):
            begin = float(measure.offset) + (0.0 if voice is measure else float(voice.offset))
            elements = [el for el in voice.notes if el.duration.quarterLength > 0
                        and not isinstance(el, (m21note.Unpitched, m21percussion.PercussionChord))]
            written = {lyric.number for el in elements for lyric in el.lyrics if _sung_text(lyric)}
            verses = [number if number in written else min(written, default=None) for number in numbers]
            for el in elements:
                words = [_syllable(el, verse) for verse in verses]
                tones = sorted(el.notes if el.isChord else (el,), key=lambda one: -one.pitch.midi)
                for level, one in enumerate(tones):
                    line = lines.setdefault((slot, level), _Line(index, [{} for _number in numbers]))
                    line.add(begin + float(el.offset), float(el.duration.quarterLength), one, words)
    return [lines[key] for key in sorted(lines)]


def part_title(part) -> str:
    """Имя партии, как его видно в нотах; нет — имя инструмента, нет и его — «»."""
    instrument = part.getInstrument()
    name = part.partName or (instrument.instrumentName if instrument is not None else "") or ""
    return " ".join(html.unescape(str(name)).split())[:40]


def _program(part) -> Optional[int]:
    """Программа General MIDI партии (с 0); не указана — None."""
    instrument = part.getInstrument()
    return instrument.midiProgram if instrument is not None else None


def is_voice_part(part) -> bool:
    """Партия записана как голос: программа хора, а у клавишной программы — имя голоса (:data:`VOICE_NAME`)."""
    program = _program(part)
    if program in CHOIR_PROGRAMS:
        return True
    return program in KEYBOARD_PROGRAMS and bool(VOICE_NAME.fullmatch(_PART_NUMBER.sub("", part_title(part))))


def _sings_along(line: _Line, lead: _Line) -> bool:
    """Линия идёт в ритме линии ``lead``: голос гимна на двух станах, а не проигрыш и не фигурация."""
    starts = line.starts()
    together = len(starts & lead.starts())
    return together >= TOGETHER_SHARE * len(starts) and together >= ENOUGH_SHARE * len(lead.notes)


def _repeats(line: _Line, others: Iterable[_Line]) -> bool:
    """Линия — одна из ``others`` второй раз (в другой октаве тоже)."""
    tones = line.tones()
    return any(len(tones & other.tones()) >= SAME_SHARE * len(tones) for other in others)


def _keyboard_lines(parts: Sequence[Any], lines: Sequence[_Line], sung: Sequence[_Line]) -> List[_Line]:
    """Что поёт из партий, не записанных голосом, кроме голосов ``sung``: линии со словами (у инструмента — верхняя,
    у клавиш — и голоса аккорда), а если хор ими записан не целиком — и клавишные линии в их ритме."""
    keyboards = {index for index, part in enumerate(parts) if _program(part) in KEYBOARD_PROGRAMS}
    out: List[_Line] = []
    for line in lines:
        first = line.part in keyboards or all(line.part != other.part for other in out)
        if line.worded() and first and not _repeats(line, [*sung, *out]):
            out.append(line)
    if len(sung) + len(out) >= WHOLE_CHOIR:
        return out
    leads = [*sung, *out]
    for line in lines:
        if (line.part in keyboards and all(line is not lead for lead in leads)
                and any(_sings_along(line, lead) for lead in leads) and not _repeats(line, [*sung, *out])):
            out.append(line)
    return out


def _chosen(parts: Sequence[Any], lines: Sequence[_Line]) -> List[_Line]:
    """Линии, которые поют: голоса целиком, затем клавишные по :func:`_keyboard_lines`; не больше :data:`SUNG_MAX`,
    где нот больше, в порядке партитуры."""
    voices = {index for index, part in enumerate(parts) if is_voice_part(part)}
    long_enough = [line for line in lines if len(line.notes) >= MIN_LINE_NOTES]
    sung = [line for line in long_enough if line.part in voices]
    sung += _keyboard_lines(parts, [line for line in long_enough if line.part not in voices], sung)
    if len(sung) < 2 and not any(line.worded() for line in sung):
        return []
    kept = sorted(sung, key=lambda line: -len(line.notes))[:SUNG_MAX]
    return [line for line in lines if any(line is one for one in kept)]


def _wedge(wedge, part) -> List[Tuple[float, str]]:
    """Начало и конец вилки; её крайняя нота бывает из другой партии (вилка через станы) — такой вилки в партии нет."""
    first, last = wedge.getFirst(), wedge.getLast()
    if first is None or last is None:
        return []
    try:
        begin, end = (float(el.getOffsetInHierarchy(part)) for el in (first, last))
    except sites.SitesException:
        return []
    return [(begin, "<" if isinstance(wedge, m21dynamics.Crescendo) else ">"),
            (end + float(last.duration.quarterLength), "|")]


def _marks(part) -> List[Tuple[float, str]]:
    """Громкость партии: ``(начало, знак)`` из ``material.SUNG_MARKS`` — буквы, вилки и слова cresc./dim."""
    out: List[Tuple[float, str]] = []
    for sign in part.recurse().getElementsByClass(m21dynamics.Dynamic):
        value = _LOUDNESS.get(sign.value, sign.value)
        if value in mt.DYNAMICS:
            out.append((float(sign.getOffsetInHierarchy(part)), value))
    for wedge in part.recurse().getElementsByClass(m21dynamics.DynamicWedge):
        out += _wedge(wedge, part)
    for text in part.recurse().getElementsByClass(expressions.TextExpression):
        words = str(text.content or "")
        if len(words) <= 24 and (_GROWING.search(words) or _FADING.search(words)):
            out.append((float(text.getOffsetInHierarchy(part)), "<" if _GROWING.search(words) else ">"))
    return sorted(set(out), key=lambda mark: (mark[0], mt.SUNG_MARKS.index(mark[1])))


def _verses(line: _Line) -> Tuple[Tuple[Tuple[int, str, bool], ...], ...]:
    """Слова линии для ``material.SungPart``: куплеты, а если на участке все они одинаковы — один."""
    verses = tuple(tuple((note, *word) for note, word in sorted(verse.items())) for verse in line.verses)
    if len(set(verses)) == 1:
        verses = verses[:1]
    return verses if all(verses) else ()


def sung_parts(score, start: float, end: float, pickup: float,
               events: Callable[[Iterable[Tuple[float, float, int]]], Tuple[PitchEvent, ...]]
               ) -> Tuple[mt.SungPart, ...]:
    """Поющие линии партитуры на участке ``start…end`` (четверти) и в затакте ``pickup`` перед ним: доли — от
    ``start``, у затакта меньше нуля. ``events`` — ноты ``(доля, длина, midi)`` → ``PitchEvent``, как у остального
    материала. Ноты вне участка отбрасываются вместе со своими слогами."""
    parts = list(score.parts)
    lines = [line.cut(start, end, pickup) for index, part in enumerate(parts) for line in _read_part(index, part)]
    chosen = _chosen(parts, lines)
    out = []
    for order, line in enumerate(chosen):
        marks = tuple((round(max(-pickup, at - start), 4), mark) for at, mark in _marks(parts[line.part]) if at < end)
        above, same_part = (sum(one.part == line.part for one in some) for some in (chosen[:order], chosen))
        name = f"part:{line.part}" + (f".{above}" if same_part > 1 else "")
        out.append(mt.SungPart(name, part_title(parts[line.part]), events(line.notes), _verses(line), marks))
    return tuple(out)
