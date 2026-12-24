"""Слой карты в compose и образах: каталог предметов, доступ детектора к облаку, пакеты узлов (ADR-0169 §3, §5, #4369).

Каталог стенда HIL проверяет ``test_hil_compose.py``.
"""

import re
import xml.etree.ElementTree as ElementTree
from pathlib import Path
from typing import Dict, List, Set

import pytest
import yaml

from tests.unit.core_source import CORE_PACKAGES

REPO = Path(__file__).resolve().parents[3]
MAIN = REPO / "docker" / "main" / "docker-compose.yaml"
VISION = REPO / "docker" / "vision" / "docker-compose.yaml"
MANIFEST = REPO / "docker" / "build-manifest.yaml"
PERCEPTION = REPO / "src" / "rob_box_perception"
NODE = PERCEPTION / "rob_box_perception" / "map_layer_node.py"

# Потолки вызовов облака в час: у предметов карты и у лиц они раздельные.
ITEMS_LIMIT = "MAP_LAYER_VLM_MAX_PER_HOUR"
FACES_LIMIT = "FACE_PERSONA_VLM_MAX_PER_HOUR"


def _services(compose: Path) -> Dict[str, dict]:
    return yaml.safe_load(compose.read_text(encoding="utf-8"))["services"]


def _env_read_by(module: str) -> Set[str]:
    """Переменные окружения, которые читает модуль: его константы ``ENV_*``."""
    text = (PERCEPTION / "rob_box_perception" / module).read_text(encoding="utf-8")
    return set(re.findall(r"""^ENV_[A-Z_]+ = ["']([A-Z_]+)["']$""", text, re.M))


def _packages_to_build() -> Set[str]:
    """Пакеты проекта, без которых узлы ``rob_box_perception`` не стартуют и которые собирает сам образ.

    Сообщения приходят из общего образа msgs, ядро диалога — pip'ом по пину.
    """
    depends = ElementTree.parse(PERCEPTION / "package.xml").getroot()
    names = {tag.text for tag in depends if tag.tag in ("depend", "exec_depend")} - CORE_PACKAGES
    return {name for name in names if (REPO / "src" / name / "setup.py").is_file()}


def _built_by(dockerfile: str) -> Set[str]:
    """Пакеты из ``colcon build --packages-select``."""
    joined = dockerfile.replace("\\\n", " ")
    return {name for row in re.findall(r"--packages-select((?:\s+[a-z0-9_]+)+)", joined) for name in row.split()}


def _hashed_paths(service: str) -> List[str]:
    """Каталоги, правка которых пересобирает образ. Пусто — у сервиса нет ``source_hash``."""
    for pi in yaml.safe_load(MANIFEST.read_text(encoding="utf-8"))["pis"].values():
        if service in pi["services"]:
            groups = pi["services"][service].get("source_hash", {}).get("groups", [])
            return [path for group in groups for path in group["paths"]]
    raise KeyError(service)


def test_layers_live_next_to_the_maps_and_survive_the_container():
    """Каталог узла смонтирован на запись. Лежит он в ``maps``: снимок данных платы берёт слои вместе с картами."""
    root = re.search(r'^LAYER_ROOT = "([^"]+)"$', NODE.read_text(encoding="utf-8"), re.M).group(1)
    volumes = _services(MAIN)["perception"]["volumes"]
    assert [volume for volume in volumes if volume.split(":")[1] == root] == [f"./maps/layer:{root}"]


def test_the_detector_asks_the_same_model_as_faces_and_obeys_the_same_privacy_mode():
    """Вырезку предмета показывает облаку ``vision-hailo``. Потолок вызовов у него свой: диван не съест квоту лиц."""
    services = _services(VISION)
    detector, faces = (
        dict(row.split("=", 1) for row in services[name]["environment"]) for name in ("vision-hailo", "vision-face")
    )
    shared = (_env_read_by("vision_llm.py") | _env_read_by("item_portrait.py")) - {ITEMS_LIMIT, FACES_LIMIT}
    assert {"FACE_PRIVACY_MODE", "FACE_PERSONA_VLM_PROVIDER", "FACE_PERSONA_VLM_API_KEY"} <= shared
    assert {name: detector.get(name) for name in shared} == {name: faces[name] for name in shared}
    assert ITEMS_LIMIT in _env_read_by("item_portrait.py") and ITEMS_LIMIT in detector
    assert FACES_LIMIT not in detector
    assert services["vision-hailo"]["env_file"] == services["vision-face"]["env_file"]  # ключ - в .env.secrets


@pytest.mark.parametrize(
    "service, dockerfile",
    [("perception", "docker/main/perception/Dockerfile"), ("vision-hailo", "docker/vision/vision-hailo/Dockerfile")],
)
def test_both_images_carry_the_packages_perception_needs(service, dockerfile):
    """Один пакет - два образа. Зависимость, добавленная ради Main Pi, роняла бы узлы Vision Pi на старте."""
    text = (REPO / dockerfile).read_text(encoding="utf-8")
    needed = _packages_to_build()
    assert "rob_box_nav_common" in needed
    assert needed <= _built_by(text)
    hashed = _hashed_paths(service)
    for name in sorted(needed):
        assert re.search(rf"^COPY src/{name}(/{name})? /ws/src/{name}", text, re.M), f"{dockerfile}: нет COPY {name}"
        assert not hashed or f"src/{name}/{name}" in hashed, f"{service}: правка {name} не пересоберёт образ"
