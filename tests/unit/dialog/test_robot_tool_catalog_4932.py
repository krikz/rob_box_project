"""Каталог тулов - данные продукта робота (#4932 шаг 3, ADR-0167 «тулы - по владельцам продукта»).

Генератор (``tools/gen_tool_catalog.py``) пишет ``docker/sound/config/tool_catalog.json`` в формате ядра
(``rob_box_core.tool_catalog``, ``{"format": 1, "tools": [...]}``). compose даёт файл хостам диалога через env
``ROB_BOX_TOOL_CATALOG`` (каталог ``./config`` смонтирован в ``/config``); ядро читает его на импорте, env задан, а
файла нет - хост не стартует (не молчаливый откат к каталогу пакета). Хосты пишут в журнал, откуда взят каталог.
Правка описания тула - один PR робота, без релиза ядра и пина.
"""

from __future__ import annotations

import ast
from pathlib import Path

import pytest
import yaml

robot_profile = pytest.importorskip("rob_box_voice.robot_profile")

REPO = Path(__file__).resolve().parents[3]
COMPOSE = REPO / "docker" / "sound" / "docker-compose.yaml"
CATALOG = REPO / "docker" / "sound" / "config" / "tool_catalog.json"
CONTAINER_CATALOG = "/config/tool_catalog.json"
#: Сервисы, где идёт диалог с тулами: voice-assistant (dialog_node, stt_node, mcp_server), supervisor (ТАРС),
#: telegram-bot (импортирует rob_box_dialog).
DIALOG_SERVICES = ("voice-assistant", "supervisor", "telegram-bot")
HOSTS_LOGGING_THE_CATALOG = (
    REPO / "src" / "rob_box_voice" / "rob_box_voice" / "dialog_node.py",
    REPO / "src" / "rob_box_supervisor" / "rob_box_supervisor" / "operator_turns.py",
)

pytestmark = pytest.mark.skipif(not COMPOSE.is_file(), reason="нет docker/ (без стека Sound)")


def _environment(service: dict) -> dict:
    result = {}
    for item in service.get("environment", []):
        name, _, value = str(item).partition("=")
        result[name] = value
    return result


@pytest.mark.parametrize("name", DIALOG_SERVICES)
def test_dialog_services_read_the_product_catalog_from_config(name: str) -> None:
    service = yaml.safe_load(COMPOSE.read_text(encoding="utf-8"))["services"][name]

    assert _environment(service).get("ROB_BOX_TOOL_CATALOG") == CONTAINER_CATALOG
    assert "./config:/config:ro" in service["volumes"], "/config - это docker/sound/config, где лежит каталог"


def test_the_catalog_file_is_in_the_core_format() -> None:
    from rob_box_core import tool_catalog

    assert CATALOG.name == Path(CONTAINER_CATALOG).name and CATALOG.parent.name == "config"
    entries = tool_catalog.load_catalog_file(CATALOG)
    names = [entry["name"] for entry in entries]
    assert len(names) == len(set(names)) > 0
    assert b"\r\n" not in CATALOG.read_bytes(), "каталог едет в /config как есть - только LF (.gitattributes)"


@pytest.mark.parametrize("host", HOSTS_LOGGING_THE_CATALOG, ids=lambda p: p.stem)
def test_hosts_log_where_the_catalog_came_from(host: Path) -> None:
    calls = [n for n in ast.walk(ast.parse(host.read_text(encoding="utf-8-sig"))) if isinstance(n, ast.Call)]

    assert any(ast.unparse(n.func) == "robot_profile.tool_catalog_line" for n in calls)


def test_catalog_line_names_the_source_and_the_count(monkeypatch: pytest.MonkeyPatch) -> None:
    from rob_box_core import tool_catalog

    monkeypatch.setattr(tool_catalog, "CATALOG_SOURCE", CONTAINER_CATALOG)
    line = robot_profile.tool_catalog_line()

    assert line == f"каталог тулов: {CONTAINER_CATALOG} ({len(tool_catalog.TOOL_CATALOG)} тулов)"
    monkeypatch.setattr(tool_catalog, "CATALOG_SOURCE", tool_catalog.PACKAGE_SOURCE)
    assert robot_profile.tool_catalog_line().startswith("каталог тулов: package (")
