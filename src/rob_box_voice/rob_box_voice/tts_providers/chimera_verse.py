"""Рэп голосом Химеры в такт (#5542, шаг 4): спетые строки куплета → одна запись на сетке тактов.

На какую долю лечь каждому слогу, решает ядро (``rob_box_music.arrange.rap``), строки поёт движок, здесь они ставятся на
свои места. Начало записи — начало такта, конец оставляет владельцу речи тишину: без неё следующий куплет опоздал бы на
такт (``SPEECH_RELEASE_TAIL_S``).
"""

from __future__ import annotations

import zlib
from typing import List, Sequence

import numpy as np

from rob_box_dialog.knowledge import SPEECH_RELEASE_TAIL_S
from rob_box_dialog.plan.rap_pauses import split_lines
from rob_box_music.arrange.rap import Flow
from rob_box_music.render.chimera import VOICE_LEAD_S

#: Тишины перед следующим тактом, секунд: хвост владельца речи и запас на разброс старта (A19: единицы мс).
TAIL_S = SPEECH_RELEASE_TAIL_S + 0.05
#: Голос после последней ноты ещё затихает столько, секунд; спад у края записи.
RING_S = 0.12
FADE_S = 0.04
#: Строк поётся разом: ядер у платы четыре, одно остаётся звуку.
THREADS = 3


def verse_lines(text: str) -> List[str]:
    """Строки куплета; меньше двух — это не куплет, и читается он обычной речью."""
    lines = split_lines(text) if "\n" in (text or "").strip() else []
    return lines if len(lines) > 1 else []


def verse_seed(text: str) -> int:
    """Тот же куплет — тот же флоу: пред-синтез и повтор звучат одинаково."""
    return zlib.crc32(text.encode("utf-8"))


def on_the_grid(flow: Flow, takes: Sequence[np.ndarray], rate: int) -> np.ndarray:
    """Спетые строки ``takes`` на своих долях. Запись кончается за :data:`TAIL_S` до такта, а если последний слог туда
    не влез — после него: обрывать слово хуже, чем начать следующий куплет тактом позже."""
    beat_s = 60.0 / flow.bpm
    limit = flow.seconds - TAIL_S
    end = limit if flow.ends_s <= limit + 1e-6 else flow.ends_s + RING_S
    out = np.zeros(int(round(end * rate)), dtype=np.float32)
    for (at, _clip), take in zip(flow.lines, takes):
        start = int(round((at * beat_s - VOICE_LEAD_S) * rate))
        sound = take[max(0, -start):]
        start = max(0, start)
        sound = sound[:max(0, len(out) - start)]
        out[start:start + len(sound)] += sound
    fade = min(len(out), int(FADE_S * rate))
    out[len(out) - fade:] *= np.linspace(1.0, 0.0, fade, dtype=np.float32)
    return out


__all__ = ["FADE_S", "RING_S", "TAIL_S", "THREADS", "on_the_grid", "verse_lines", "verse_seed"]
