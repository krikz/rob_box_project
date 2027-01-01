"""Своя читалка надписей доезжает до observe_node целиком: модели, словарь и onnxruntime (#7610).

Звенья лежат в разных файлах и разошлись бы молча: без модели узел не падает, а читает через облако. Саму читалку
проверяет ``src/rob_box_perception/test/unit/test_local_read_7610.py``.
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
VISION = REPO / "docker" / "vision"
MANIFEST = VISION / "scripts" / "resource_pack" / "manifest.yaml"
SOURCE = (REPO / "src/rob_box_perception/rob_box_perception/local_read.py").read_text(encoding="utf-8")


def _files() -> list[str]:
    [folder] = re.findall(r'^MODELS = "([^"]+)"', SOURCE, flags=re.MULTILINE)
    [names] = re.findall(r"^FIND_MODEL, READ_MODEL, WORDS_FILE = (.+)$", SOURCE, flags=re.MULTILINE)
    return [f"{folder}/{name}" for name in re.findall(r'"([^"]+)"', names)]


@pytest.mark.parametrize("target", _files(), ids=lambda path: path.rsplit("/", 1)[-1])
def test_the_pack_puts_the_file_where_the_reader_looks(target):
    resources = yaml.safe_load(MANIFEST.read_text(encoding="utf-8"))["resources"]
    [entry] = [entry for entry in resources if entry.get("target") == target]
    assert (entry["type"], entry["kind"], entry["unpack"]) == ("open", "model-file", "none")
    assert re.fullmatch(r"[0-9a-f]{64}", entry["sha256"]), "без sha256 подмену или обрыв закачки не заметить"
    assert (entry["required"], entry["on_missing"]) == ("soft", "degrade"), "без читалки робот видит, как прежде"


def test_the_container_sees_the_models():
    compose = yaml.safe_load((VISION / "docker-compose.yaml").read_text(encoding="utf-8"))
    assert "/opt/rob_box/models:/opt/rob_box/models:ro" in compose["services"]["vision-face"]["volumes"]


def test_the_image_has_the_engine():
    dockerfile = (VISION / "vision-hailo" / "Dockerfile").read_text(encoding="utf-8")
    assert re.search(r'pip3 install [^\n]*"onnxruntime==[\d.]+"', dockerfile), "версия не закреплена или пакета нет"
