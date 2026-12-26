"""Вход следующего трека посреди прохода играющего: на какой доле он встаёт и как уходит прежний.

Обычный стык сета — граница формы (``session.SetSession``). Раньше неё входят двое: результат генерации поверх моста
ожидания (``gen.gen_session.BridgeHold``) и следующий трек сета, когда человек просит его сейчас (:class:`NextNow`,
rob_box_project#6949).
"""

from __future__ import annotations

import math
from typing import Any, Mapping, Optional, Tuple

from rob_box_music.model import AudioTrack
from rob_box_music.render.audio import xfade_beats

from .renardo_adapter import ALIGN_LEAD_BEATS

#: Запас до доли входа: cue исполняет программу за ``ALIGN_LEAD_BEATS`` до неё, плюс доля на поток клока.
CUT_IN_CUE_BEATS = ALIGN_LEAD_BEATS + 1.0
#: По скольку тактов меняются рисунки синт-трека (шаг его секций): на этой границе с него и уходят.
PHRASE_BARS = 4
_BAR = 4.0  # доли такта (``model.BEATS_PER_BAR``)

#: Где играет трек: ``(доля клока, доля старта, форма)`` — ``PlayerOwner.position``.
Position = Tuple[float, float, float]


def cut_in_beat(position: Optional[Position], cue: float = CUT_IN_CUE_BEATS) -> Optional[float]:
    """Доля входа готового результата поверх моста: ближайший такт, до которого успевает cue, — а не граница прохода
    формы моста (13.10: песня после клуба вставала до ~2 мин после готовности; 14.10: после моста-файла — 52 с).
    ``position`` — ``PlayerOwner.position`` моста: ``(доля клока, доля старта, форма)``; ``None`` — мост не играет.
    Штатный ``nearly_finished`` моста, попавший между постановкой и входом, видит поставленный результат и ничего не
    продлевает (``SetSession._on_nearly_finished``)."""
    if position is None:
        return None
    now = position[0]
    return (math.floor((now + cue) / _BAR) + 1) * _BAR


def phrase_beat(position: Position, cue: float = CUT_IN_CUE_BEATS) -> float:
    """Доля ближайшей границы фразы играющего синт-трека (:data:`PHRASE_BARS` тактов от старта формы), до которой
    успевает cue."""
    now, start, _form = position
    phrase = PHRASE_BARS * _BAR
    return start + math.ceil((now + cue - start) / phrase) * phrase


def cut_in_leave(position: Position, at: float, file: bool, bpm: int, late: float = 0.0) -> Tuple[float, float]:
    """``(leave_at, fade)`` входа на доле ``at``: играющий уходит через кроссфейд. Играющий файл: его нота звучит всю
    ``sus`` и после снятия плеера — её гасит огибающая деки (``fade`` долей, ``render.audio.deck_fade_args``), а плеер
    снимается до начала следующего прохода (новая нота прохода звучала бы полностью поверх входящего); вход ровно на
    границе прохода — нота уже гаснет своим хвостом, огибающая деки не нужна. ``late`` — на сколько долей позже своего
    такта звучит входящий файл (``session.Seams.lead``): столько же играющий держится дольше."""
    xfade = xfade_beats(bpm) + late
    if not file:
        return at + xfade, 0.0
    _, start, form = position
    boundary = start + math.ceil((at - start) / form) * form
    return min(at + xfade, boundary), (xfade if boundary > at else 0.0)


class NextNow:
    """«Следующий трек» под сетом (#6949): трек N+1 сета ``session`` (:class:`session.SetSession`) входит по просьбе
    человека, не дожидаясь конца формы N; прерванный считается сыгранным. Собран — на ближайшей границе
    (:meth:`_enter`), ещё собирается — как соберётся (:meth:`built`)."""

    def __init__(self, session: Any) -> None:
        self._set = session
        self._leaving = ""  # трек, с которого просят уйти

    def ask(self) -> str:
        """Просьба человека. Исход: ``now`` — следующий входит; ``coming`` — уже ждал своей доли; ``building`` — ещё
        собирается и войдёт, как соберётся; ``last`` — играет последний трек."""
        session = self._set
        with session._lock:  # noqa: SLF001 — состояние того же сета
            playing = session._current if session._active else None  # noqa: SLF001
        if playing is None:  # первый трек ещё не встал
            return "coming"
        if playing["no"] >= session.tracks:
            return "last"
        self._leaving = playing["track_id"]
        if session._owner.now_playing().get("pending"):  # noqa: SLF001
            return "coming"
        if self._enter(playing):
            return "now"
        session._next.ensure()  # noqa: SLF001
        return "building"

    def built(self, playing: Mapping[str, Any]) -> None:
        """Фон: следующий за ``playing`` собран и стоит в очереди; с играющего просили уйти — входит сейчас."""
        if self._leaving == playing["track_id"]:
            self._enter(playing)

    def _enter(self, playing: Mapping[str, Any]) -> bool:
        """Трек из очереди входит посреди прохода играющего: у синта — на границе фразы, встык; у записи такта на клоке
        нет — на ближайшем такте, и она гаснет, пока он нарастает (:func:`cut_in_leave`). ``False`` — ставить нечего
        (ещё собирается) или следующий уже ждёт своей доли."""
        session, track_id, no = self._set, playing["track_id"], playing["no"] + 1
        owner, seams = session._owner, session._seams  # noqa: SLF001
        position = owner.position(track_id)
        if position is None or owner.now_playing().get("pending"):
            return False
        with session._lock:  # noqa: SLF001
            incoming_id = session._next_id  # noqa: SLF001
            leaving, incoming = session._models.get(track_id), session._models.get(incoming_id)  # noqa: SLF001
        record = isinstance(leaving, AudioTrack)
        at = cut_in_beat(position) if record else phrase_beat(position)
        leave, fade = None, 0.0
        if record or isinstance(incoming, AudioTrack):
            late = session._entry_lead(incoming)  # noqa: SLF001
            leave, fade = cut_in_leave(position, at, record, session.bpm, late)
        entered = owner.advance(at, dj=session.dj_fields(no), leave_at=leave, once=no >= session.tracks,
                                fade_beats=fade, tempo=seams.tempo(track_id, incoming_id))
        if entered:
            session._log.info(  # noqa: SLF001
                f"⏭️ [set] {session.set_id} по просьбе: трек {no}/{session.tracks} входит на доле {at:g} (сейчас "
                f"{position[0]:.1f}), трек {playing['no']} не доигрывает")
        return entered


__all__ = ["CUT_IN_CUE_BEATS", "NextNow", "PHRASE_BARS", "Position", "cut_in_beat", "cut_in_leave", "phrase_beat"]
