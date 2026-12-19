"""Копия ``waypoint_names`` в ядре диалога - тот же файл байт в байт (rob_box_project#6159; договорённость vector и
vector3 18.12.2026 01:13Z).

Ядро сверяет точки поездок до вопроса «Поехать: …?» и до выезда (``rob_box_dialog.command._check_waypoints``, 0.7.138)
тем же сопоставлением падежей, что и ``navigate_to_waypoint`` («в столовую» - «столовая», #5705). Разойдутся копии -
ядро станет браковать точки, которые тул принял бы, или пропускать те, что тул отвергнет. Правишь оригинал - правь и
копию ядра (krikz/rob_box_dialog_core, ``src/rob_box_dialog/rob_box_dialog/waypoint_names.py``): выпуск ядра и пин.
"""

from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
ORIGINAL = ROOT / "src" / "rob_box_mcp_tools" / "rob_box_mcp_tools" / "waypoint_names.py"
CORE_COPY = ROOT / "src" / "rob_box_dialog" / "rob_box_dialog" / "waypoint_names.py"


def test_the_core_copy_is_the_same_bytes():
    assert CORE_COPY.read_bytes() == ORIGINAL.read_bytes(), "копия ядра разошлась с оригиналом тула"
