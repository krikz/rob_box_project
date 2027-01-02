"""Своё распознавание доезжает до stt_node целиком: пак кладёт модель туда, где её ждёт узел (#7419).

Звенья лежат в разных файлах, и разошлись бы они молча: узел без модели не падает, а слышит через облако. Сам узел
проверяют ``src/rob_box_voice/test/unit/core/test_own_stt.py`` и ``test/unit/stt``.
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
SOUND = REPO / "docker" / "sound"
MANIFEST = REPO / "docker" / "vision" / "scripts" / "resource_pack" / "manifest.yaml"
DEPLOY = REPO / ".github" / "workflows" / "L-Deploy and Verify.yml"
SOURCE = REPO / "src" / "rob_box_voice" / "rob_box_voice" / "core" / "own_stt.py"


def _constant(name: str) -> str:
    """Строка из ``own_stt.py``: импортировать узел сюда незачем."""
    found = re.search(rf'^{name} = (?:Path\()?"([^"]+)"', SOURCE.read_text(encoding="utf-8"), flags=re.MULTILINE)
    assert found, f"в own_stt.py нет константы {name}"
    return found.group(1)


def _files() -> list[str]:
    weights, tokens = re.search(r'^WEIGHTS, TOKENS = "([^"]+)", "([^"]+)"', SOURCE.read_text(encoding="utf-8"),
                                flags=re.MULTILINE).groups()
    return [f"{_constant('FOLDER')}/{name}" for name in (weights, tokens)]


def _host_path(container_path: str) -> str:
    """Куда на Sound Pi смотрит путь контейнера voice-assistant."""
    compose = yaml.safe_load((SOUND / "docker-compose.yaml").read_text(encoding="utf-8"))
    for volume in compose["services"]["voice-assistant"]["volumes"]:
        host, container = volume.split(":")[:2]
        if container_path.startswith(container + "/"):
            return host + container_path[len(container):]
    raise AssertionError(f"{container_path} не лежит ни в одном томе voice-assistant")


def _entry(target: str) -> dict:
    resources = yaml.safe_load(MANIFEST.read_text(encoding="utf-8"))["resources"]
    entries = [entry for entry in resources if entry.get("target") == target]
    assert len(entries) == 1, f"файл {target} должна класть ровно одна запись manifest.yaml, а их {len(entries)}"
    return entries[0]


@pytest.fixture(params=_files(), ids=lambda path: path.rsplit("/", 1)[-1])
def target(request) -> str:
    return _host_path(request.param)


def test_the_pack_puts_the_file_where_the_node_looks(target):
    entry = _entry(target)
    assert entry["type"] == "open" and entry["kind"] == "model-file" and entry["unpack"] == "none"
    assert re.fullmatch(r"[0-9a-f]{64}", entry["sha256"]), "без sha256 подмену или обрыв закачки не заметить"
    assert entry["url"].rsplit("/", 1)[-1] == target.rsplit("/", 1)[-1]
    assert re.search(r"/resolve/[0-9a-f]{40}/", entry["url"]), "адрес не закреплён за коммитом: файл сменится молча"


def test_without_the_model_the_release_goes_on(target):
    """Без модели робот слышит через облако, как прежде: ронять выкатку незачем."""
    assert (_entry(target)["required"], _entry(target)["on_missing"]) == ("soft", "degrade")


def test_the_release_asks_the_pack_for_the_file_and_looks_for_it(target):
    """Пак на Sound Pi зовётся с ``--only``: запись, которой нет в списке, на плату не попадёт."""
    deploy = DEPLOY.read_text(encoding="utf-8")
    calls = [names.split(",") for names in re.findall(r"\$RESOURCE_PACK --only ([\w,-]+)", deploy)]
    [sound] = [names for names in calls if "vosk-ru-small" in names]
    assert _entry(target)["name"] in sound and target in deploy


def test_the_robot_has_it_on_and_right_after_the_first_cloud():
    config = yaml.safe_load((SOUND / "config" / "voice_assistant" / "stt_node.yaml").read_text(encoding="utf-8"))
    settings = config["stt_node"]["ros__parameters"]
    assert settings["own_stt"] is True
    assert settings["stt_provider_chain"][:2] == ["yandex", _constant("NAME")]
