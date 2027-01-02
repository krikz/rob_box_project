"""Нижние версии пакетов в образе голоса не ниже, чем в его requirements.txt (#7481).

``docker/sound/voice_assistant/requirements.txt`` правит dependabot, но сборка образа его не читает: Dockerfile ставит
пакеты своим списком ``pip3 install``. 28.12.2026 бамп #7472 поднял там ``pyyaml>=6.0.5`` (CVE-2026-142207), а в образе
остался 6.0.3 из системного ``python3-yaml`` — он уже выполнял ``pyyaml>=6.0`` из Dockerfile. Так же отставали
aiohttp 3.13.3 и coverage 7.13.5. Тест краснеет, пока Dockerfile не догонит файл: бамп становится виден, а не молчит.
Сеть не нужна: читаются только два файла.
"""

from __future__ import annotations

import re
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
REQUIREMENTS = REPO / "docker/sound/voice_assistant/requirements.txt"
DOCKERFILE = REPO / "docker/sound/voice_assistant/Dockerfile"

_REQUIREMENT = re.compile(r"^([A-Za-z0-9_.-]+)\s*((?:==|>=|~=|<=|>|<)[^#;]*)?")
_FLOOR = re.compile(r"(?:==|>=|~=)\s*([0-9][0-9A-Za-z.*+!-]*)")


def _name(text: str) -> str:
    return text.lower().replace("_", "-")


def _floor(spec: str) -> tuple:
    """Нижняя граница требования как числа: ``>=6.0.5,<7`` → (6, 0, 5); без границы — пусто."""
    match = _FLOOR.search(spec or "")
    return tuple(int(part) for part in re.findall(r"\d+", match.group(1))) if match else ()


def requirements_floors() -> dict:
    found = {}
    for raw in REQUIREMENTS.read_text(encoding="utf-8").splitlines():
        line = raw.split("#", 1)[0].strip()
        match = _REQUIREMENT.match(line) if line and not line.startswith("-") else None
        if match:
            found[_name(match.group(1))] = (match.group(2) or "").strip()
    return found


def image_floors() -> dict:
    """Пакеты всех ``RUN pip3 install`` образа: имя → требование, как в Dockerfile."""
    found, command = {}, []
    for raw in DOCKERFILE.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not command and not line.startswith("RUN pip3 install"):
            continue
        command.append(line.rstrip("\\").strip())
        if raw.rstrip().endswith("\\"):
            continue
        for requirement in re.findall(r'"([^"]+)"', " ".join(command).split("&&")[0]):
            match = _REQUIREMENT.match(requirement)
            if match and " @ " not in requirement:
                found[_name(match.group(1))] = (match.group(2) or "").strip()
        command = []
    return found


def test_the_parsers_see_the_packages_of_the_voice_layer():
    image, wanted = image_floors(), requirements_floors()
    assert {"pyyaml", "aiohttp", "coverage", "ddgs", "sherpa-onnx"} <= set(image), sorted(image)
    assert {"pyyaml", "aiohttp", "coverage", "ddgs"} <= set(wanted), sorted(wanted)


def test_the_image_installs_at_least_what_its_requirements_ask():
    image, wanted = image_floors(), requirements_floors()
    behind = [
        f"{name}: Dockerfile «{image[name] or 'без границы'}», requirements.txt «{wanted[name]}»"
        for name in sorted(set(image) & set(wanted))
        if _floor(wanted[name]) and _floor(image[name]) < _floor(wanted[name])
    ]
    assert not behind, (
        "образ голоса ставит пакеты ниже, чем просит docker/sound/voice_assistant/requirements.txt "
        f"(подними границу в RUN pip3 install Dockerfile): {behind}"
    )
