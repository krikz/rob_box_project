"""Губы под пение (#5542): какая гласная звучит в каждые 40 мс записи хора — по нотам и слогам раскладки.

Лицо рисует по ней рот (``dj.choir_vowels`` рядом с ``dj.choir_levels``), а где долго никто не поёт, показывает
эквалайзер. Коды — как у речи (``SpeechEnvelope.vowel_hint``): 0 — никто не поёт, 1 — А, 2 — О, 3 — Э, 4 — У, 5 — И и Ы,
6 — губы сомкнуты. Рот ведёт солист; пока он молчит — голоса, пока молчат они — бас. Лежат губы файлом рядом с записью.
"""

from __future__ import annotations

import json
from pathlib import Path
from types import MappingProxyType
from typing import Any, Dict, List, Mapping, Sequence

from rob_box_music.arrange.choir import ChoirPlan, Sound, Voice

from .choir_levels import LEVELS_HZ, MAX_SECONDS

LIPS_FILE = "vowels.txt"
SHUT = "6"
#: Первый знак МФА гласной → код; дифтонг — по началу.
CODES: Mapping[str, str] = MappingProxyType({
    sign: code for signs, code in (("aɑɐʌæ", "1"), ("oɔɒɵ", "2"), ("eɛəɜɝɚ", "3"), ("uʊʉ", "4"), ("iɪɨy", "5"))
    for sign in signs})
#: Согласные, на которых губы смыкаются.
CLOSED = frozenset("mbp")
#: Кто ведёт рот: группа раскладки → старшинство. Перегруженные голоса-гитары — подклад, рот их не поёт.
RANKS: Mapping[str, int] = MappingProxyType({"bass": 0, "voices": 1, "lead": 2})
#: Сомкнутые губы видно с двух окон; пауза короче стольких окон — вдох, а не конец пения.
SHUT_WINDOWS, BREATH_WINDOWS = 2, 12


def _syllable(sound: Sound) -> Dict[str, Any]:
    """``{"onset": знаки, "nucleus": знак, "coda": знаки}`` слога."""
    if not sound.raw:
        return {"onset": [sound.onset], "nucleus": sound.nucleus, "coda": [sound.coda]}
    raw = json.loads(sound.raw)
    return {"onset": [phone["ipa"] for phone in raw["onset"]], "nucleus": raw["nucleus"]["ipa"],
            "coda": [phone["ipa"] for phone in raw["coda"]]}


def _shuts(phones: Sequence[str]) -> bool:
    return any(phone[:1] in CLOSED for phone in phones)


def _layer(voices: Sequence[Voice], start_s: float, beat_s: float, count: int) -> List[str]:
    """Губы голосов одного старшинства. Губы смыкаются перед гласной, а на конце слога — под занавес ноты."""
    out = ["0"] * count

    def paint(first: int, last: int, code: str) -> None:
        for window in range(max(0, first), min(count, last)):
            out[window] = code

    notes = [(start_s + (voice.at + at) * beat_s, beats * beat_s, sound)
             for voice in voices for _midi, at, beats, sound in voice.clip.notes]
    for at_s, lasts_s, sound in sorted(notes, key=lambda note: note[:2]):
        first, last = round(at_s * LEVELS_HZ), round((at_s + lasts_s) * LEVELS_HZ)
        syllable = _syllable(sound)
        paint(first, last, CODES.get(syllable["nucleus"][:1], "1"))
        if _shuts(syllable["onset"]):
            paint(first - SHUT_WINDOWS, first, SHUT)
        if _shuts(syllable["coda"]) and last - first > SHUT_WINDOWS:
            paint(last - SHUT_WINDOWS, last, SHUT)
    return _breathed(out)


def _breathed(codes: List[str]) -> List[str]:
    """Вдох между слогами держит прежнюю гласную: рот на нём прикрывает громкость."""
    out, sung = list(codes), [at for at, code in enumerate(codes) if code != "0"]
    for before, after in zip(sung, sung[1:]):
        if 1 < after - before <= BREATH_WINDOWS:
            vowels = [code for code in out[max(0, before - SHUT_WINDOWS): before + 1] if code != SHUT]
            out[before + 1: after] = [vowels[-1] if vowels else "0"] * (after - before - 1)
    return out


def choir_vowels(plan: ChoirPlan, start_s: float, seconds: float) -> str:
    """Код каждого окна записи в ``seconds`` секунд, первый такт которой начинается на ``start_s``."""
    count = min(MAX_SECONDS * LEVELS_HZ, -int(-seconds * LEVELS_HZ // 1))
    out = ["0"] * count
    for rank in range(max(RANKS.values()) + 1):
        voices = [voice for voice in plan.voices if RANKS.get(voice.group) == rank]
        out = [upper if upper != "0" else lower
               for upper, lower in zip(_layer(voices, start_s, 60.0 / plan.song.bpm, count), out)]
    return "".join(out)


def kept_vowels(mp3: str) -> str:
    """Губы записи библиотеки; у старых их нет — пусто: рот поёт одной «а»."""
    try:
        codes = Path(mp3).with_name(LIPS_FILE).read_text(encoding="ascii").strip()
    except (OSError, ValueError):
        return ""
    return codes if codes and set(codes) <= set("0123456") else ""


__all__ = ["CODES", "LIPS_FILE", "SHUT", "choir_vowels", "kept_vowels"]
