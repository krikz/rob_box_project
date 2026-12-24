"""Модель голоса доезжает до speaker_id_node целиком: пак кладёт веса, образ несёт sherpa-onnx (#3999, #4156).

Звенья лежат в разных файлах, и разошлись бы они молча: узел без весов или без пакета не падает, а возвращается на
resemblyzer — ошибок в узнавании голосов станет больше, а в тестах всё зелёное. Узел и модель проверяют
``src/rob_box_voice/test/unit/core/test_voice_model.py`` и ``test/unit/node/test_issue_3999_voice_model_param.py``.
"""

from __future__ import annotations

import json
import re
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
SOUND = REPO / "docker" / "sound"
MANIFEST = REPO / "docker" / "vision" / "scripts" / "resource_pack" / "manifest.yaml"
DEPLOY = REPO / ".github" / "workflows" / "L-Deploy and Verify.yml"
DOCKERFILE = SOUND / "voice_assistant" / "Dockerfile"
IMAGE_REQUIREMENTS = SOUND / "voice_assistant" / "requirements.txt"


def _configured_profile() -> str:
    """Параметр ``voice_model_profile`` узла: путь в контейнере или пусто (откат на resemblyzer)."""
    config = yaml.safe_load((SOUND / "config" / "voice_assistant" / "speaker_id_node.yaml").read_text(encoding="utf-8"))
    return next(iter(config.values()))["ros__parameters"]["voice_model_profile"]


def _profiles() -> list[Path]:
    return sorted((SOUND / "config" / "voice_assistant").glob("voice_model_*.json"))


def _voice_assistant_mounts() -> dict[str, str]:
    """Каталог в контейнере → каталог на Sound Pi (относительный — от ``docker/sound``)."""
    compose = yaml.safe_load((SOUND / "docker-compose.yaml").read_text(encoding="utf-8"))
    mounts = {}
    for volume in compose["services"]["voice-assistant"]["volumes"]:
        host, container = volume.split(":")[:2]
        mounts[container] = host
    return mounts


def _host_path(container_path: str) -> str:
    """Куда на Sound Pi смотрит путь контейнера voice-assistant."""
    for container, host in _voice_assistant_mounts().items():
        if container_path.startswith(container + "/"):
            return host + container_path[len(container) :]
    raise AssertionError(f"{container_path} не лежит ни в одном томе voice-assistant")


def _pack_entry(target: str) -> dict:
    """Запись Ресурсного пака, которая кладёт файл ``target``."""
    resources = yaml.safe_load(MANIFEST.read_text(encoding="utf-8"))["resources"]
    entries = [entry for entry in resources if entry.get("target") == target]
    assert len(entries) == 1, f"файл {target} должна класть ровно одна запись manifest.yaml, а их {len(entries)}"
    return entries[0]


@pytest.fixture(params=_profiles(), ids=lambda path: path.stem)
def weights(request) -> str:
    return json.loads(request.param.read_text(encoding="utf-8"))["weights"]


def test_there_is_a_profile_to_deliver():
    assert _profiles(), "в docker/sound/config/voice_assistant нет ни одного voice_model_*.json"


def test_configured_profile_reaches_the_container():
    configured = _configured_profile()
    if not configured:
        pytest.skip("параметр пуст: узел работает на resemblyzer")
    host = _host_path(configured)
    assert host.startswith("./"), f"{configured} приходит не из чекаута ({host}): выкатка его не обновит"
    assert (SOUND / host).is_file(), f"{configured}: в чекауте нет {SOUND / host}"


def test_weights_are_put_on_the_board_by_the_resource_pack(weights):
    entry = _pack_entry(_host_path(weights))
    assert entry["type"] == "open" and entry["kind"] == "model-file" and entry["unpack"] == "none"
    assert re.fullmatch(r"[0-9a-f]{64}", entry["sha256"]), "веса без sha256: подмену или обрыв закачки не заметить"
    assert entry["url"].rsplit("/", 1)[-1] == weights.rsplit("/", 1)[-1]


def test_missing_weights_do_not_stop_a_release(weights):
    """Без весов узел работает на resemblyzer, поэтому запись soft: ронять ею выкатку робота незачем."""
    entry = _pack_entry(_host_path(weights))
    assert (entry["required"], entry["on_missing"]) == ("soft", "degrade")
    assert "resemblyzer" in entry["degrade_note"]


def test_release_asks_the_pack_for_the_weights_and_looks_for_the_file(weights):
    """Пак на Sound Pi зовётся с ``--only``: запись, которой нет в списке, на плату не попадёт."""
    target = _host_path(weights)
    deploy = DEPLOY.read_text(encoding="utf-8")
    calls = [names.split(",") for names in re.findall(r"\$RESOURCE_PACK --only ([\w,-]+)", deploy)]
    sound_calls = [names for names in calls if "vosk-ru-small" in names]
    assert len(sound_calls) == 1, f"вызов пака для моделей Sound Pi не найден или не один: {calls}"
    assert _pack_entry(target)["name"] in sound_calls[0]
    assert target in deploy, "выкатка не проверяет, что файл весов встал"


def _pinned(package: str, text: str) -> str:
    versions = set(re.findall(rf'^\s*"?{re.escape(package)}==([\w.]+)"?', text, flags=re.MULTILINE))
    assert len(versions) == 1, f"{package}: ожидалась одна закреплённая версия, найдено {sorted(versions)}"
    return versions.pop()


def test_image_carries_the_runtime_of_the_voice_model():
    dockerfile = DOCKERFILE.read_text(encoding="utf-8")
    requirements = IMAGE_REQUIREMENTS.read_text(encoding="utf-8")
    assert _pinned("sherpa-onnx", dockerfile) == _pinned("sherpa-onnx", requirements)
    assert 'python3 -c "import sherpa_onnx;' in dockerfile, "сборка образа не проверяет, что пакет импортируется"
