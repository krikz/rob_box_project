"""Слой карты в compose Main Pi: куда узел ``map_layer`` пишет предметы (ADR-0169 §5, #4369).

Каталог стенда HIL проверяет ``test_hil_compose.py``.
"""

import re
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
MAIN = REPO / "docker" / "main" / "docker-compose.yaml"
NODE = REPO / "src" / "rob_box_perception" / "rob_box_perception" / "map_layer_node.py"


def test_layers_live_next_to_the_maps_and_survive_the_container():
    """Каталог узла смонтирован на запись. Лежит он в ``maps``: снимок данных платы берёт слои вместе с картами."""
    root = re.search(r'^LAYER_ROOT = "([^"]+)"$', NODE.read_text(encoding="utf-8"), re.M).group(1)
    volumes = yaml.safe_load(MAIN.read_text(encoding="utf-8"))["services"]["perception"]["volumes"]
    assert [volume for volume in volumes if volume.split(":")[1] == root] == [f"./maps/layer:{root}"]
