"""Такт рэпа в адаптере голоса (ADR-0160 §2.5 шаги 1–3, #4241).

Диалог провайдера не знает: сегмент выступления приходит голыми строками и тактом подложки ``beat_s`` (данные, не
метка). Паузы по ним ставит адаптер того сервиса, который реплику синтезирует:

* MiniMax (``pause_markup``) — :func:`minimax_text`: числа словами (длина строки считается по гласным, в «2024» их
  нет), затем паузы ``<#x#>`` по сетке строк ``rap_pauses.markup`` с темпом MiniMax (спайк PR-S1). Держит он их неточно,
  поэтому готовая запись раскладывается по тактам ещё раз, по звуку: :func:`minimax_sound`;
* Yandex и Silero — :func:`without_beat`: текст как есть, одна строка лога «рэп без такта» (решение Шифу 30.10, В3:
  темп запасных не мерим, такта у них нет);
* Химера — :mod:`.chimera_verse`: паузы ей не нужны, строки куплета она поёт по нотам, слоги на долях (#5542).

Синтез MiniMax — ``rob_box_llm.providers.minimax_tts.MiniMaxTTSProvider``; текст для него готовится здесь: раскладка
пауз и нормализатор — пакеты робота, которые ``rob_box_llm`` не импортирует.
"""

from __future__ import annotations

import re
from typing import Any, Callable, Dict

import numpy as np

from rob_box_dialog.plan import rap_pauses

from ..core.on_bars import on_bars
from ..tts_normalizer import spell_out

Log = Callable[[str], None]
LOG_MARK = "🎤 [beat]"
_PAUSE_RE = re.compile(r"<#[\d.]+#>")


def minimax_text(text: str, beat_s: float, log: Log) -> str:
    """Текст для MiniMax: такт есть и строк больше одной — числа словами и паузы ``<#x#>`` по сетке; иначе как есть
    (MiniMax цифры читает сам)."""
    if beat_s <= 0:
        return text
    mark = rap_pauses.markup(spell_out(text), beat_s)
    if mark is None:
        log(f"{LOG_MARK} minimax: такт {beat_s:.2f} с, одна строка — пауз нет, встаёт на такт целиком")
        return text
    log(f"{LOG_MARK} minimax: такт {beat_s:.2f} с, тактов на строку {mark.bars_per_line}, паузы {mark.pauses}")
    return mark.text


def minimax_sound(result: Dict[str, Any], text: str, beat_s: float, log: Log) -> Any:
    """Звук ответа MiniMax на ``text``. Куплет (``beat_s``) — строками ровно на тактах, и в ``result["downbeat_s"]`` —
    на какой секунде записи её такт: владелец речи включит её на столько раньше. Не разложилось — запись как есть."""
    audio = result["audio_np"]
    if beat_s <= 0 or not isinstance(audio, np.ndarray):  # поток (#3930) звучит с первых кусков — раскладывать нечего
        return audio
    lines = [count for count in map(rap_pauses.syllables, _PAUSE_RE.split(text)) if count]
    try:
        laid = on_bars(audio, result["sample_rate"], lines, beat_s)
    except Exception as exc:  # noqa: BLE001 - рэп мимо такта лучше, чем чужой голос запасного сервиса
        log(f"{LOG_MARK} minimax: куплет не разложился по тактам: {type(exc).__name__}: {exc}")
        return audio
    if laid is None:
        log(f"{LOG_MARK} minimax: строк {len(lines)}, а пауз между ними в записи не хватило — остаётся как есть")
        return audio
    log(f"{LOG_MARK} minimax: строки встали на такты {laid.bars}, запись {len(audio) / result['sample_rate']:.1f} → "
        f"{len(laid.sound) / result['sample_rate']:.1f} с")
    result["downbeat_s"] = laid.downbeat_s
    return laid.sound


def without_beat(provider: str, text: str, beat_s: float, log: Log) -> str:
    """Сервис без пауз такта: текст как есть; был такт — честная строка лога (решение Шифу 30.10, В3)."""
    if beat_s > 0:
        log(f"{LOG_MARK} {provider}: рэп без такта (такт {beat_s:.2f} с) — паузы такта ставит только MiniMax, "
            f"темп {provider} не мерен")
    return text


__all__ = ["LOG_MARK", "minimax_sound", "minimax_text", "without_beat"]
