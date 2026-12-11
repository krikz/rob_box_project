"""Движок CHIMERA едет в образе voice-assistant, и образ согласован с хостом движка (#5492, ADR-0175).

До 11.12.2026 в образе были только пять клипов: ``docker exec voice-assistant ls /opt/chimera`` на роботе —
«No such file or directory». Движок собирается стадией ``chimera`` Dockerfile из закреплённого SHA. Здесь сверяется
то, что расходится молча: SHA стадии и ``PINNED_SHA`` хоста (иначе ``ChimeraHost.refusal()`` — ``sha_mismatch`` и
движок на роботе есть, но не поёт) и раскладка ``/opt/chimera`` (иначе CLI не находит словарь по зашитому пути).
Сети нет: читаются Dockerfile и модуль хоста.
"""

from __future__ import annotations

import re
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
DOCKERFILE = (REPO / "docker" / "sound" / "voice_assistant" / "Dockerfile").read_text(encoding="utf-8")
HOST = (REPO / "src" / "rob_box_mcp_tools" / "rob_box_mcp_tools" / "chimera_host" / "invoke.py").read_text(
    encoding="utf-8"
)


def _constant(name: str) -> str:
    found = re.search(rf'^{name}(?:: [^=]+)? = "([^"]+)"', HOST, re.MULTILINE)
    assert found, f"{name} не найден в chimera_host/invoke.py"
    return found.group(1)


def _stage() -> str:
    """Текст стадии ``chimera``: от её FROM до следующего FROM."""
    found = re.search(r"^FROM [^\n]* AS chimera\n(.*?)^FROM ", DOCKERFILE, re.MULTILINE | re.DOTALL)
    assert found, "стадия chimera пропала из Dockerfile voice-assistant"
    return found.group(1)


def test_the_stage_builds_the_sha_the_host_accepts() -> None:
    sha = re.search(r"^ARG CHIMERA_SHA=([0-9a-f]{40})$", _stage(), re.MULTILINE)
    assert sha, "ARG CHIMERA_SHA с полным SHA не найден в стадии chimera"
    assert sha.group(1) == _constant("PINNED_SHA")
    assert 'test "$(git rev-parse HEAD)" = "${CHIMERA_SHA}"' in _stage(), "стадия не сверяет, что собрала этот SHA"
    assert "printf '%s\\n' \"${CHIMERA_SHA}\" > /out/SOURCE_SHA" in _stage()


def test_the_stage_cross_compiles_on_the_build_machine_not_under_qemu() -> None:
    """Сборка Rust под qemu — десятки минут; стадия идёт на платформе сборочной машины и линкуется статически."""
    assert re.search(r"^FROM --platform=\$BUILDPLATFORM rust:[\d.]+ AS chimera$", DOCKERFILE, re.MULTILINE)
    stage = _stage()
    assert "arm64) target=aarch64-unknown-linux-musl" in stage
    assert "--locked" in stage and "-C linker=rust-lld" in stage


def test_the_image_layout_is_the_one_the_host_reads() -> None:
    host_dir, data_dir, mount = _constant("HOST_DIR"), _constant("DATA_DIR"), _constant("DATA_MOUNT")
    assert f"COPY --from=chimera /out {host_dir}" in DOCKERFILE
    stage = _stage()
    assert f"/out/{_constant('BINARY_NAME')}" in stage
    assert f"cp public/data/cmudict.txt.gz public/data/mandarin.txt.gz /out/{data_dir}/" in stage
    # путь, зашитый сборкой: <исходники>/crates/chimera-cli/../../public/data при исходниках в /opt/chimera/src
    assert "WORKDIR /opt/chimera/src" in stage and "git init -q ." in stage
    assert mount == f"{host_dir}/src/public/data"
    assert "/out/src/crates/chimera-cli" in stage, "без этого каталога «..» в зашитом пути не разрешаются"
    assert f"ln -s ../../{data_dir} /out/src/public/data" in stage


def test_the_image_proves_the_engine_starts_on_its_own_platform() -> None:
    assert re.search(r"^RUN /opt/chimera/chimera syllables \"[^\"]+\" > /dev/null", DOCKERFILE, re.MULTILINE)


def test_the_licenses_travel_with_the_binary_and_the_dictionaries() -> None:
    stage = _stage()
    assert "cp LICENSE /out/LICENSE.upstream" in stage
    assert "CMUDICT-LICENSE.txt" in stage and "MANDARIN-PINYIN-LICENSE.txt" in stage
