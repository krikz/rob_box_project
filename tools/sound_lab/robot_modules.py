"""Те же модули, что едут в робота, без установки его пакетов."""

import sys
from pathlib import Path

SRC = Path(__file__).resolve().parents[2] / "src"
sys.path[:0] = [str(SRC / "rob_box_voice" / "rob_box_voice" / "core"), str(SRC / "rob_box_mcp_tools")]

import sound_direction as direction  # noqa: E402
from rob_box_mcp_tools.core import sound_place as place  # noqa: E402
from rob_box_mcp_tools.core.map_item_approach import Body  # noqa: E402
from rob_box_mcp_tools.core.sound_floor import CELL_M, CostGrid, Floor  # noqa: E402

RATE = direction.RATE
SOUND_M_S = direction.SOUND_M_S
MICROPHONES = direction.MICROPHONES

__all__ = ["Body", "CELL_M", "CostGrid", "Floor", "MICROPHONES", "RATE", "SOUND_M_S", "direction", "place"]
