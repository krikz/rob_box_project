"""Короткая фраза человека, которого робот только что узнал (#4156).

Имя звучит при сходстве от 0,80 (``name_confidence_band_high``). Фраза в секунду-полторы столько часто не набирает и у
своего: 28.12.2026 гость представился, сказал «запомни, я люблю чай» — и услышал «голос знакомый, но не уверен чей».
Человек при этом тот же, что минуту назад, и это известно.

Правило: профиль узнан уверенно или только что представился — в следующие ``recent_voice_window_sec`` секунд его
короткой фразе (речи меньше ``MIN_REGISTER_AUDIO_DURATION_SEC``) хватает меньшего сходства: до двух секунд речи —
``growth_owner_min_score``, дальше — порога «узнан». Ближайший другой человек, в том числе безымянный, должен отстать на
``name_confidence_min_gap``. Новых порогов нет: по ним же робот дописывает фразы в голос того, кто представился (#2829).

* Окно открывает только уверенное узнавание и знакомство: фраза, подтверждённая этим правилом, его не продлевает.
* Регистрации правило не видно (``_voice_owner``): двое, которые представляются подряд, в один профиль не сольются.
* Безымянному профилю подтверждать нечего.

Что даёт и чего стоит — docs/dialog/voice_models_2026-12-24.md, «Короткая фраза только что узнанного».
"""

from __future__ import annotations

import math
import time
from dataclasses import replace
from typing import Any, NamedTuple, Optional, Sequence

from rob_box_voice.utils import speaker_embeddings as _se

#: Сколько секунд после уверенного узнавания короткой фразе хватает меньшего сходства; 0 — правила нет.
WINDOW_SEC: float = 120.0
#: Речи меньше — счёт и у своего шаткий, хватает ``growth_owner_min_score``. Дальше свои почти всегда «узнаны», а
#: посторонний с 0,65 проходит вдвое чаще, чем с 0,72.
SNIPPET_SEC: float = 2.0


class _Recent(NamedTuple):
    """Кого и когда робот узнал уверенно в последний раз."""

    speaker_id: str
    name: str
    at: float


def remember(node: Any, match: _se.SpeakerMatch) -> None:
    """Профиль узнан уверенно или только что представился."""
    node._recent_voice = _Recent(match.speaker_id, match.name, time.monotonic())


def rival_score(best: _se.SpeakerMatch, candidates: Sequence[_se.SpeakerMatch]) -> float:
    """Сходство с ближайшим ДРУГИМ человеком: безымянный считается — кто он, неизвестно; тёзка — нет."""
    name = (best.name or "").strip().casefold()
    return max(
        (
            other.confidence
            for other in candidates
            if other.speaker_id != best.speaker_id and (other.name or "").strip().casefold() != name
        ),
        default=-math.inf,
    )


def _seconds_since(node: Any, best: _se.SpeakerMatch) -> Optional[float]:
    """Сколько секунд назад уверенно узнан этот же человек; ``None`` — не он или давно."""
    recent = getattr(node, "_recent_voice", None)
    if recent is None:
        return None
    if best.speaker_id != recent.speaker_id and not _se._same_speaker_name(best.name, recent.name):
        return None
    ago = time.monotonic() - recent.at
    return ago if ago < getattr(node, "_recent_voice_window_sec", WINDOW_SEC) else None


def confirmed(
    node: Any, embedding: Any, best: Optional[_se.SpeakerMatch], voiced_sec: float
) -> Optional[_se.SpeakerMatch]:
    """Короткая фраза того, кого узнали только что, — его профиль: имя назвать можно. Иначе ``None``.

    ``best`` — ближайший профиль без порога, посчитанный до того, как фраза попала в чью-то галерею.
    """
    if best is None or voiced_sec >= _se.MIN_REGISTER_AUDIO_DURATION_SEC:
        return None
    ago = _seconds_since(node, best)
    enough = node._growth_owner_min_score if voiced_sec < SNIPPET_SEC else _se.IDENTIFY_THRESHOLD
    if ago is None or best.confidence < enough:
        return None
    rival = rival_score(best, node._db.identify_candidates(embedding, top_n=5))
    if best.confidence - rival < node._name_confidence_min_gap:
        return None
    node.get_logger().info(
        f"👥 [#4156] короткая фраза ({voiced_sec:.1f} с): {best.name!r} узнан {ago:.0f} с назад, "
        f"сходства {best.confidence:.3f} хватает"
    )
    return replace(best, epithet=node._db.get_epithet(best.speaker_id))
