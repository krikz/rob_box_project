#!/usr/bin/env python3
"""Модель губ под речь: ``core/data/lip_model.json`` пакета ``rob_box_voice`` из размеченных записей (#5542).

    python3 scripts/voice_bench/lip_model.py разметка.jsonl src/rob_box_voice/rob_box_voice/core/data/lip_model.json

Строка разметки — ``{"audio": "a.wav", "voice": "voices", "sounds": [["m", 0.10, 0.16], ["A", 0.16, 0.31]]}``; голос
Химеры — ``chimera``. Классы звуков — ``core.lips.CLASSES``, время — секунды, неразмеченное — тишина. Путь к записи —
от файла разметки.

Модель 26.12.2026: ``voices`` — 56 фраз и 41 список слов из одного слога, восемь голосов MiniMax и Яндекса; границы
слов дал распознаватель речи, внутри слова буквы идут поровну, гласной вдвое больше места. ``chimera`` — 72 строки рэпа
тремя телами; гласные размечены по губам, которые отдаёт сам движок (``--artic``).
"""

from __future__ import annotations

import json
import sys
import wave
from pathlib import Path
from typing import Any, Dict, List

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src/rob_box_voice"))
from rob_box_voice.core.lips import CLASSES, HOP_S, SILENCE, features  # noqa: E402

BANDS = 16
LEAST_LEVEL_SPREAD_DB = 2.5


def _spread(rows: np.ndarray) -> np.ndarray:
    """Разброс без выбросов: разметка местами ошибается."""
    low, high = np.percentile(rows, [25, 75], axis=0)
    return (high - low) / 1.35


def frames(folder: Path, record: Dict[str, Any]) -> tuple:
    """``(форма, громкость от громкого места, класс)`` каждого кадра записи."""
    with wave.open(str(folder / record["audio"])) as take:
        rate = take.getframerate()
        sound = np.frombuffer(take.readframes(take.getnframes()), dtype="<i2").astype(np.float32) / 32768
    shape, level = features(sound, rate, BANDS)
    kinds = np.full(len(level), SILENCE, dtype=object)
    for kind, start, end in record["sounds"]:
        kinds[round(start / HOP_S): round(end / HOP_S)] = kind
    return shape, level - np.percentile(level, 95), kinds


def model(parts: List[tuple]) -> Dict[str, Any]:
    """Средние классов: медианы формы и громкости и их разброс."""
    shapes, levels, kinds = (np.concatenate(column) for column in zip(*parts))
    centres = {kind: np.median(shapes[kinds == kind], axis=0) for kind in CLASSES}
    heard = kinds != SILENCE
    return {
        "shapes": {kind: np.round(centre, 2).tolist() for kind, centre in centres.items()},
        "spread": np.round(_spread(shapes[heard] - np.array([centres[kind] for kind in kinds[heard]])), 2).tolist(),
        "levels": {kind: round(float(np.median(levels[kinds == kind])), 1) for kind in CLASSES},
        "level_spread": {kind: round(max(LEAST_LEVEL_SPREAD_DB, float(_spread(levels[kinds == kind]))), 1)
                         for kind in CLASSES}}


def as_text(models: Dict[str, Dict[str, Any]]) -> str:
    """JSON строкой на класс: разницу видно в git."""
    blocks = []
    for name, rows in models.items():
        shapes = ",\n".join(f"      {json.dumps(kind)}: {json.dumps(row)}" for kind, row in rows["shapes"].items())
        rest = ",\n".join(f"    {json.dumps(key)}: {json.dumps(row)}" for key, row in rows.items() if key != "shapes")
        blocks.append(f"  {json.dumps(name)}: {{\n    \"shapes\": {{\n{shapes}\n    }},\n{rest}\n  }}")
    return "{\n" + ",\n".join(blocks) + "\n}\n"


def main() -> None:
    source, target = Path(sys.argv[1]), Path(sys.argv[2])
    voices: Dict[str, List[tuple]] = {}
    for line in source.read_text(encoding="utf-8").splitlines():
        record = json.loads(line)
        voices.setdefault(record["voice"], []).append(frames(source.parent, record))
    target.write_text(as_text({name: model(parts) for name, parts in voices.items()}), encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
