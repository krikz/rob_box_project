"""Тренер едет в образе voice-assistant (#7602): программа ``watch`` из krikz/sensorio, та же, что считает в приложении.

Расходится это молча: нет файла там, где его ищет тул, - робот отвечает «тренер не установлен». Сети нет: читаются Dockerfile и модуль
тула.
"""

from __future__ import annotations

import re
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
DOCKERFILE = (REPO / "docker/sound/voice_assistant/Dockerfile").read_text(encoding="utf-8")
TOOL = (REPO / "src/rob_box_mcp_tools/rob_box_mcp_tools/tools/count_squats.py").read_text(encoding="utf-8")


def _stage() -> str:
    found = re.search(r"^FROM --platform=\$BUILDPLATFORM rust:[\d.]+ AS sensorio\n(.*?)^FROM ", DOCKERFILE, re.MULTILINE | re.DOTALL)
    assert found, "стадия sensorio пропала из Dockerfile voice-assistant или собирается под qemu"
    return found.group(1)


def test_the_program_is_pinned_and_checked():
    assert re.search(r"^ARG SENSORIO_SHA=[0-9a-f]{40}$", _stage(), re.MULTILINE)
    assert 'test "$(git rev-parse HEAD)" = "${SENSORIO_SHA}"' in _stage()
    assert "--locked" in _stage() and "arm64) target=aarch64-unknown-linux-musl" in _stage()


def test_it_lies_where_the_tool_looks_for_it():
    path = re.search(r'^WATCH = \("([^"]+)",\)$', TOOL, re.MULTILINE).group(1)
    assert f"COPY --from=sensorio /out/watch {path}\n" in DOCKERFILE
    assert f"| {path} | grep -q" in DOCKERFILE, "образ не проверяет, что программа считает"
