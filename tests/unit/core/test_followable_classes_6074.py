"""#6074: предметы слежения - один список у детектора и у тула.

vision-hailo публикует наблюдения (точку по глубине) только классам ``observation_geometry.OBSERVATION_CLASSES``, а тул
``follow_object`` ищет в наблюдениях классы своей таблицы ``core/objects.py``. Предмет, который есть в таблице тула, но
не получает точку у детектора, тул никогда не увидит; обратное - лишний поток наблюдений. Пакеты не импортируются (им
нужны ROS и пакет ядра): списки читаются из исходников.
"""

from __future__ import annotations

import ast
import re
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
GEOMETRY = REPO / "src" / "rob_box_perception" / "rob_box_perception" / "observation_geometry.py"
OBJECTS = REPO / "src" / "rob_box_mcp_tools" / "rob_box_mcp_tools" / "core" / "objects.py"
LOADER = REPO / "src" / "rob_box_perception" / "rob_box_perception" / "vision_hailo_loader.py"


def _tuple_constant(path: Path, name: str) -> tuple:
    for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
        if isinstance(node, ast.Assign):
            targets = node.targets
        elif isinstance(node, ast.AnnAssign):
            targets = [node.target]
        else:
            continue
        if any(isinstance(target, ast.Name) and target.id == name for target in targets):
            return tuple(ast.literal_eval(node.value))
    raise AssertionError(f"{name} нет в {path}")


def _tool_classes() -> tuple:
    return tuple(re.findall(r'FollowObject\("([a-z ]+)"', OBJECTS.read_text(encoding="utf-8")))


def test_tool_follows_exactly_the_classes_the_detector_gives_a_point():
    assert _tool_classes() == _tuple_constant(GEOMETRY, "FOLLOWABLE_CLASSES")


def test_followable_classes_are_detector_classes():
    coco = set(_tuple_constant(LOADER, "COCO_CLASS_NAMES"))
    assert set(_tuple_constant(GEOMETRY, "FOLLOWABLE_CLASSES")) <= coco
