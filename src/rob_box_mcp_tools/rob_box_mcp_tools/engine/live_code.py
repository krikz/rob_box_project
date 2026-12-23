"""Код живого сета для показа (rob_box_project#6949 Ж4): что робот «переписал» на смене вариации — как у DJ_Dave.

Программа Renardo трека — сотни килобайт списков нот; показывать её нельзя. Здесь — короткая «карточка кода» трека:
строка на плеер деки в виде лайвкод-строки FoxDot (``p1 >> jbass(rolling8)``): ударные — рисунок такта первого дропа
(``x`` удар, ``X`` акцент, ``.`` пауза), бас и пэд — синт и рисунок, лид — синт и хук, слои — файл. На смене вариации
показывается только то, что изменилось (:func:`changed_lines`): это и есть «правка кода» на ходу. Строка слоя, который
человек убрал («убери бас»), закомментирована — так его глушит и лайвкодер.
"""

from __future__ import annotations

from typing import Any, FrozenSet, Mapping, Optional, Sequence, Tuple

from rob_box_music import knowledge as kn
from rob_box_music.arrange.mix import level_amp
from rob_box_music.model import BEATS_PER_BAR, sounding

#: Порядок строк карточки: ударные, низ, гармония, мелодия, слои.
ROLE_ORDER: Tuple[str, ...] = ("kick", "hats", "clap", "bass", "pad", "lead", "sample", "loop", "fx")
_DRUMS = frozenset({"kick", "hats", "clap"})
_STEPS_PER_BAR = 16


def _first_drop_bar(track: Any) -> int:
    """Первый такт первого дропа (вид секции ``drop*``); дропа нет — 0."""
    bar = 0
    for sec in track.form.sections:
        if kn.section_kind(sec.name).startswith("drop"):
            return bar
        bar += sec.bars
    return 0


def bar_at(track: Any, beat: float, start_beat: float) -> int:
    """Такт формы трека (0 — первый), который звучит на доле клока ``beat``: форма встала на долю ``start_beat`` и идёт
    по кругу."""
    return int((beat - start_beat + 1e-6) // BEATS_PER_BAR) % track.form.bars_total


def section_at(track: Any, bar: int) -> Optional[str]:
    """Имя секции формы трека, в которой такт ``bar`` (от начала формы); вне формы — ``None``."""
    start = 0
    for sec in track.form.sections:
        if start <= bar < start + sec.bars:
            return sec.name
        start += sec.bars
    return None


def drum_bar(part: Any, bar: int) -> str:
    """Рисунок такта ``bar`` ударной партии: ``x`` удар, ``X`` акцент (≥ 2), ``.`` пауза — 16 шестнадцатых."""
    steps = part.grid.steps
    start = (bar * _STEPS_PER_BAR) % len(steps)
    cells = [steps[(start + i) % len(steps)] for i in range(_STEPS_PER_BAR)]
    return "".join(("X" if st.accent >= 2 else "x") if st.on else "." for st in cells)


def _body(track: Any, role: str, part: Any, drop: int) -> str:
    key = track.history_key
    if role in _DRUMS:
        kit = f"  # кит {key.kit}" if role == "hats" and key.kit else ""
        return f'play("{drum_bar(part, drop)}"){kit}'
    if role == "bass":
        return f"{part.synth_or_sample}({key.bass_figure}, amp={level_amp('bass', part):.2f})"
    if role == "pad":
        return f"{part.synth_or_sample}({key.pad_figure})"
    if role == "lead":
        hook = getattr(track.hook, "source", None) or "мотив"
        return f'{part.synth_or_sample}(hook="{hook}")'
    return f"loop('{part.synth_or_sample}')"


def _heard(track: Any) -> FrozenSet[str]:
    """Роли, которые слышно хоть в одной секции: убранный человеком слой не слышно нигде (``layers.with_layers``)."""
    return frozenset().union(*(sounding(track, i) for i in range(len(track.form.sections))))


def code_lines(track: Any, slots: Optional[Mapping[str, str]] = None) -> Tuple[str, ...]:
    """Карточка кода трека: ``Clock.bpm`` и строка на каждую роль (:data:`ROLE_ORDER`), убранный слой — комментарием;
    имя плеера — слот деки из ``slots`` (``Program.slots``: роль → плеер), без него — имя роли."""
    drop, heard = _first_drop_bar(track), _heard(track)
    lines = [f"Clock.bpm = {track.bpm}"]
    for role in ROLE_ORDER:
        part = track.parts.get(role)
        if part is not None:
            mute = "" if role in heard else "# "
            lines.append(f"{mute}{(slots or {}).get(role, role)} >> {_body(track, role, part, drop)}")
    return tuple(lines)


def changed_lines(before: Sequence[str], after: Sequence[str]) -> Tuple[str, ...]:
    """Строки ``after``, которых не было в ``before`` — что «переписано» на смене вариации."""
    old = set(before)
    return tuple(line for line in after if line not in old)


__all__ = ["ROLE_ORDER", "bar_at", "changed_lines", "code_lines", "drum_bar", "section_at"]
