"""Те же два модуля, что едут в робота, без установки его пакетов."""

import sys
from pathlib import Path

SRC = Path(__file__).resolve().parents[2] / "src"
sys.path[:0] = [
    str(SRC / "rob_box_voice" / "rob_box_voice" / "core"),
    str(SRC / "rob_box_perception" / "rob_box_perception"),
]

import sound_direction as direction  # noqa: E402
import sound_place as place  # noqa: E402

RATE = direction.RATE
SOUND_M_S = direction.SOUND_M_S
MICROPHONES = direction.MICROPHONES

__all__ = ["MICROPHONES", "RATE", "SOUND_M_S", "direction", "place"]
