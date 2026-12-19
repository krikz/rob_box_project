"""Каталог тулов продукта: JSON-файл по env ``ROB_BOX_TOOL_CATALOG`` (rob_box_project#4932 шаг 3, ADR-0167).

Тулы принадлежат продукту: робот кладёт свой каталог файлом рядом с профилем (``docker/sound/config``), ядро читает
его на импорте ``rob_box_core.tool_catalog``. До этого каталог был данными ядра, и каждая правка описания тула шла
четырьмя шагами (робот → ядро → тег → пин; #5917: #5967 → core#120 → v0.7.88 → #5969).

Три случая, как у профиля: env не задан - каталог пакета; задан, а файл битый - ошибка с причиной (не молчаливый откат
к каталогу пакета); задан и цел - каталог продукта.
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

from rob_box_core import tool_catalog as tc
from rob_box_core._tool_catalog_data import TOOL_CATALOG_DATA


def _tool(name: str, **extra: object) -> dict:
    return {"name": name, "description": f"тул {name}", "parameters": {"type": "object", "properties": {}}, **extra}


def _write(tmp_path: Path, data: object, name: str = "tool_catalog.json") -> Path:
    file = tmp_path / name
    file.write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")
    return file


def _catalog(*tools: dict) -> dict:
    return {"format": tc.CATALOG_FORMAT, "tools": list(tools)}


# ── загрузчик ────────────────────────────────────────────────────────────


def test_product_file_is_read_and_sorted_by_name(tmp_path: Path) -> None:
    file = _write(tmp_path, _catalog(_tool("say", operator_visible=True, skill=["core"]), _tool("dance")))

    entries = tc.load_catalog_file(file)

    assert [e["name"] for e in entries] == ["dance", "say"]
    assert entries[1]["operator_visible"] is True
    assert entries[1]["skill"] == ["core"]


def test_package_catalog_round_trips_through_the_file_format(tmp_path: Path) -> None:
    """Каталог пакета, записанный в формате файла, даёт ровно те же записи: формат несёт всё, что знает запись."""
    file = _write(tmp_path, _catalog(*[dict(raw, skill=list(raw["skill"])) for raw in TOOL_CATALOG_DATA]))

    assert tc._build(tc.load_catalog_file(file)) == tc._build(TOOL_CATALOG_DATA)


@pytest.mark.parametrize(
    ("data", "why"),
    [
        ({"tools": [_tool("a")]}, "ждали объект с ключами format и tools"),
        ({"format": 2, "tools": [_tool("a")]}, "format 2, ядро понимает 1"),
        ({"format": 1, "tools": []}, "tools - непустой список тулов"),
        ({"format": 1, "tools": ["a"]}, "tools[0] - не объект"),
        ({"format": 1, "tools": [{"name": "a", "parameters": {}}]}, "нет ключей ['description']"),
        ({"format": 1, "tools": [_tool("a", llm_visibel=False)]}, "лишние ключи ['llm_visibel']"),
        ({"format": 1, "tools": [_tool(" ")]}, "name - непустая строка"),
        ({"format": 1, "tools": [dict(_tool("a"), parameters=[])]}, "parameters - объект JSON Schema"),
        ({"format": 1, "tools": [_tool("a"), _tool("b"), _tool("a")]}, "тулы повторяются: ['a']"),
    ],
)
def test_broken_product_file_names_the_reason(tmp_path: Path, data: object, why: str) -> None:
    file = _write(tmp_path, data)

    with pytest.raises(tc.ToolCatalogError) as excinfo:
        tc.load_catalog_file(file)

    assert why in str(excinfo.value)
    assert str(file) in str(excinfo.value)


def test_missing_or_non_json_file_is_an_error(tmp_path: Path) -> None:
    with pytest.raises(tc.ToolCatalogError, match="файла нет"):
        tc.load_catalog_file(tmp_path / "nope.json")
    broken = tmp_path / "broken.json"
    broken.write_text("{format: 1", encoding="utf-8")
    with pytest.raises(tc.ToolCatalogError, match="не читается как JSON"):
        tc.load_catalog_file(broken)


# ── env на импорте: чистый интерпретатор ─────────────────────────────────

_PROBE = (
    "from rob_box_core import tool_catalog as t; "
    "print(t.CATALOG_SOURCE); print(len(t.TOOL_CATALOG)); print(','.join(e.name for e in t.llm_visible_tools()))"
)


def _import_catalog(tmp_path: Path, env_value: "str | None") -> subprocess.CompletedProcess:
    """Импортировать каталог в чистом интерпретаторе с заданным env (cwd - не исходники: ядро - из окружения)."""
    env = {k: v for k, v in os.environ.items() if k != tc.CATALOG_ENV}
    if env_value is not None:
        env[tc.CATALOG_ENV] = env_value
    return subprocess.run(
        [sys.executable, "-c", _PROBE],
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        cwd=str(tmp_path),
        env=env,
        timeout=120,
    )


def test_env_points_the_catalog_at_the_product_file(tmp_path: Path) -> None:
    file = _write(tmp_path, _catalog(_tool("wave"), _tool("hidden", llm_visible=False)))

    done = _import_catalog(tmp_path, str(file))

    assert done.returncode == 0, done.stderr
    source, count, visible = done.stdout.splitlines()
    assert Path(source) == file
    assert (count, visible) == ("2", "wave")


@pytest.mark.parametrize("env_value", [None, "", "   "])
def test_without_env_the_package_catalog_is_used(tmp_path: Path, env_value: "str | None") -> None:
    done = _import_catalog(tmp_path, env_value)

    assert done.returncode == 0, done.stderr
    source, count, _ = done.stdout.splitlines()
    assert (source, count) == (tc.PACKAGE_SOURCE, str(len(TOOL_CATALOG_DATA)))


def test_env_with_a_missing_file_fails_the_import_instead_of_falling_back(tmp_path: Path) -> None:
    done = _import_catalog(tmp_path, str(tmp_path / "nope.json"))

    assert done.returncode != 0
    assert "ToolCatalogError" in done.stderr
    assert "файла нет" in done.stderr
