"""Typed access to the shared dialogue-tool catalog.

The catalog is the **single declaration** of every tool the robot exposes:
name, LLM-facing description, JSON-Schema parameters, and the behaviour
hints (``read_only`` / ``destructive`` / ``idempotent``). It is derived from
the ``MCPTool`` subclasses that actually implement ``execute()`` — see
``tools/gen_tool_catalog.py`` — so the schema the LLM is shown and the code
that runs cannot drift apart.

This module lives in ``rob_box_core`` because both sides need it and neither
may reach for the other's dependencies: ``rob_box_harness`` must stay free of
ROS2, and ``rob_box_mcp_tools`` must not depend on the harness. ``rob_box_core``
has no dependencies at all.

Каталог продукта (rob_box_project#4932 шаг 3, ADR-0167: «тулы - по владельцам продукта»). Тулы принадлежат продукту,
как персона и профиль: продукт кладёт свой каталог JSON-файлом и называет его env :data:`CATALOG_ENV` (у робота -
``/config/tool_catalog.json`` из ``docker/sound/config``, его пишет генератор робота). Формат :data:`CATALOG_FORMAT`::

    {"format": 1, "tools": [{"name": ..., "description": ..., "parameters": {...}, ...}, ...]}

Ключи тула - поля :class:`ToolCatalogEntry`. Каталог читается на импорте (``TOOL_CATALOG`` - значение модуля, у
потребителей есть таблицы, собранные на импорте), поэтому путь - env, а не ключ профиля: профиль хост читает позже.
Три случая, как у профиля (``rob_box_dialog.profile``):

* env не задан - каталог пакета (:data:`rob_box_core._tool_catalog_data.TOOL_CATALOG_DATA`): консоль, колонка, тесты;
* env задан, а файла нет или он битый - :class:`ToolCatalogError` на импорте: молча взять каталог пакета значит
  запустить продукт со старыми описаниями тулов;
* env задан и файл цел - каталог продукта. Откуда взят каталог - :data:`CATALOG_SOURCE` (строка лога хостов).

History: before this existed, the catalog was written twice — once as tool
classes, once as hand-maintained manifests in
``rob_box_harness/core/tool_registry.py``. They disagreed on parameter
*names* for ``navigate_to_waypoint`` and ``move_direction`` (every LLM-driven
waypoint navigation failed), omitted 13 registered tools from the LLM's view
entirely, and had degraded 29 of 38 shared descriptions to one-line stubs.
"""

from __future__ import annotations

import json
import os
from dataclasses import dataclass, field, fields
from pathlib import Path
from types import MappingProxyType
from typing import Any, Mapping

from rob_box_core._tool_catalog_data import TOOL_CATALOG_DATA

__all__ = [
    "ToolCatalogEntry",
    "ToolCatalogError",
    "TOOL_CATALOG",
    "CATALOG_ENV",
    "CATALOG_FORMAT",
    "CATALOG_SOURCE",
    "PACKAGE_SOURCE",
    "CORE_SKILL",
    "load_catalog_file",
    "get_tool",
    "llm_visible_tools",
    "operator_visible_tools",
    "telegram_visible_tools",
    "skill_names",
    "tool_names",
    "tools_for_skill",
]

#: Скилл, который предъявляется ВСЕГДА, независимо от активного домена.
#: Речь и базовый статус робота нужны в любом ходу.
CORE_SKILL: str = "core"

#: Env с путём к каталогу тулов продукта (JSON). Не задан или пуст - каталог пакета.
CATALOG_ENV: str = "ROB_BOX_TOOL_CATALOG"
#: Версия формата файла каталога продукта. Ломка формата - новая версия.
CATALOG_FORMAT: int = 1
#: :data:`CATALOG_SOURCE`, когда каталог взят из пакета ядра.
PACKAGE_SOURCE: str = "package"
#: Обязательные ключи тула в каталоге продукта (остальные поля :class:`ToolCatalogEntry` - со своими умолчаниями).
_REQUIRED_KEYS: tuple[str, ...] = ("name", "description", "parameters")


class ToolCatalogError(ValueError):
    """Каталог продукта задан, но прочитать его нельзя: нет файла, не JSON, не тот формат, битый тул."""


@dataclass(frozen=True)
class ToolCatalogEntry:
    """One tool's contract, shared by the LLM catalog and the MCP server."""

    name: str
    description: str
    #: OpenAI-style JSON Schema (``{"type": "object", "properties": {...}}``).
    parameters: Mapping[str, Any]
    #: Whether the tool is offered to the LLM. ``False`` keeps it executable
    #: over ``/mcp/execute`` while hiding it from the model — used for tools
    #: whose backend is gone (``generate_music``: MiniMax API 410 Gone).
    llm_visible: bool = True
    #: Предъявлять ли инструмент оператору (ТАРС) сверх llm-видимых. Для
    #: «ТАРС-только» инструментов (``llm_visible=False``), которые оператору
    #: нужны (``say``). Реестр оператора = ``operator_visible_tools()``.
    operator_visible: bool = False
    #: Предъявлять ли инструмент агенту чата Telegram сверх llm-видимых (ADR-0150 §9.2): ``say_aloud``.
    telegram_visible: bool = False
    read_only: bool = False
    destructive: bool = True
    idempotent: bool = False
    #: Инструмент запускает слышимую музыку (Renardo или mp3). Питает
    #: ``track_start_guard.TRACK_STARTING_TOOLS`` — единственный источник для
    #: лимита «один трек за ход» (был дублирован в frozenset'ах и дрейфовал).
    starts_music: bool = False
    execution_type: str = "medium"
    #: Источник события владельца об исходе действия (``/топик``, ``srv:/…``, ``action:/…``, ``inproc:<владелец>``;
    #: ADR-0150 §5.2). У тулов класса ``action.*`` обязателен — гард ``seam_without_consumer.py``.
    event_source: str = ""
    #: Доменные скиллы, в которые входит инструмент. Инструмент может
    #: входить в несколько (``stop_music`` — в composer, dj и player);
    #: описание при этом одно, оно здесь же, поэтому копии контракта,
    #: которая могла бы разойтись, не существует. Пусто у инструментов,
    #: скрытых от LLM. Проставляется генератором из ``SKILL_TOOLS``.
    skill: tuple[str, ...] = ()
    #: What ``execute()`` accepts, recorded so tests can prove the advertised
    #: schema and the runtime signature still agree. Frozen dataclass requires
    #: ``default_factory`` for mutable defaults — even ``MappingProxyType({})``
    #: is flagged as mutable by dataclasses in Python 3.11+.
    signature: Mapping[str, Any] = field(default_factory=dict)

    def to_openai_tool(self) -> dict[str, Any]:
        """Render this entry in OpenAI / DeepSeek / Qwen tool-call format."""
        return {
            "type": "function",
            "function": {
                "name": self.name,
                "description": self.description,
                "parameters": dict(self.parameters),
            },
            "annotations": {
                "readOnlyHint": self.read_only,
                "destructiveHint": self.destructive,
                "idempotentHint": self.idempotent,
            },
        }


#: Ключи тула в каталоге продукта - поля записи (опечатка в ключе не должна молча стать умолчанием).
_ENTRY_KEYS: frozenset[str] = frozenset(f.name for f in fields(ToolCatalogEntry))


def _fail(file: Path, why: str) -> ToolCatalogError:
    return ToolCatalogError(f"каталог тулов продукта {file}: {why}")


def _read_json(file: Path) -> Any:
    if not file.is_file():
        raise _fail(file, "файла нет")
    try:
        return json.loads(file.read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError, ValueError) as exc:
        raise _fail(file, f"не читается как JSON ({exc})") from exc


def _tools_list(file: Path, data: Any) -> list[Any]:
    """Тулы файла: объект ровно с ``format`` и ``tools``, формат :data:`CATALOG_FORMAT`, тулы - непустой список."""
    if not isinstance(data, dict) or set(data) != {"format", "tools"}:
        raise _fail(file, "ждали объект с ключами format и tools")
    if data["format"] != CATALOG_FORMAT:
        raise _fail(file, f"format {data['format']!r}, ядро понимает {CATALOG_FORMAT}")
    if not isinstance(data["tools"], list) or not data["tools"]:
        raise _fail(file, "tools - непустой список тулов")
    return data["tools"]


def _entry_keys_problem(entry: Mapping[str, Any]) -> str:
    """Чего не хватает и что лишнее в ключах тула ("" - ключи в порядке)."""
    missing = [key for key in _REQUIRED_KEYS if key not in entry]
    unknown = sorted(set(entry) - _ENTRY_KEYS)
    if missing or unknown:
        return f"нет ключей {missing}, лишние ключи {unknown}"
    return ""


def _entry_types_problem(entry: Mapping[str, Any]) -> str:
    """Что не так с типами обязательных полей тула ("" - всё в порядке)."""
    if not isinstance(entry["name"], str) or not entry["name"].strip():
        return "name - непустая строка"
    if not isinstance(entry["description"], str):
        return "description - строка"
    if not isinstance(entry["parameters"], dict):
        return "parameters - объект JSON Schema"
    return ""


def _checked_entry(file: Path, index: int, entry: Any) -> dict[str, Any]:
    if not isinstance(entry, dict):
        raise _fail(file, f"tools[{index}] - не объект")
    problem = _entry_keys_problem(entry) or _entry_types_problem(entry)
    if problem:
        raise _fail(file, f"tools[{index}] ({entry.get('name', '?')}): {problem}")
    return entry


def load_catalog_file(path: "str | os.PathLike[str]") -> tuple[dict[str, Any], ...]:
    """Прочитать каталог тулов продукта (формат :data:`CATALOG_FORMAT`): записи тулов, отсортированные по имени.

    :raises ToolCatalogError: нет файла, не JSON, не тот формат, тул без обязательного поля или с чужим ключом,
        повтор имени.
    """
    file = Path(path)
    entries = [_checked_entry(file, index, entry) for index, entry in enumerate(_tools_list(file, _read_json(file)))]
    names = [entry["name"] for entry in entries]
    twice = sorted({name for name in names if names.count(name) > 1})
    if twice:
        raise _fail(file, f"тулы повторяются: {twice}")
    return tuple(sorted(entries, key=lambda entry: entry["name"]))


def _catalog_data() -> tuple[tuple[dict[str, Any], ...], str]:
    """Записи каталога и откуда они: файл продукта из :data:`CATALOG_ENV`, иначе каталог пакета."""
    path = os.environ.get(CATALOG_ENV, "").strip()
    if not path:
        return TOOL_CATALOG_DATA, PACKAGE_SOURCE
    return load_catalog_file(path), str(Path(path))


def _build(raw_entries: tuple[Mapping[str, Any], ...]) -> tuple[ToolCatalogEntry, ...]:
    return tuple(
        ToolCatalogEntry(
            name=raw["name"],
            description=raw["description"],
            parameters=MappingProxyType(dict(raw["parameters"])),
            llm_visible=raw.get("llm_visible", True),
            operator_visible=raw.get("operator_visible", False),
            telegram_visible=raw.get("telegram_visible", False),
            read_only=raw.get("read_only", False),
            destructive=raw.get("destructive", True),
            idempotent=raw.get("idempotent", False),
            starts_music=raw.get("starts_music", False),
            execution_type=raw.get("execution_type", "medium"),
            event_source=raw.get("event_source", ""),
            skill=tuple(raw.get("skill", ())),
            signature=MappingProxyType(dict(raw.get("signature", {}))),
        )
        for raw in raw_entries
    )


_CATALOG_DATA, _SOURCE = _catalog_data()
#: Откуда взят каталог: путь файла продукта (:data:`CATALOG_ENV`) или :data:`PACKAGE_SOURCE`.
CATALOG_SOURCE: str = _SOURCE

#: Every tool, sorted by name — including ones hidden from the LLM.
TOOL_CATALOG: tuple[ToolCatalogEntry, ...] = _build(_CATALOG_DATA)

_BY_NAME: Mapping[str, ToolCatalogEntry] = MappingProxyType(
    {entry.name: entry for entry in TOOL_CATALOG}
)


def get_tool(name: str) -> ToolCatalogEntry:
    """Return the entry for *name*.

    :raises KeyError: if no such tool is declared.
    """
    try:
        return _BY_NAME[name]
    except KeyError:
        raise KeyError(f"tool {name!r} is not in the catalog") from None


def llm_visible_tools() -> tuple[ToolCatalogEntry, ...]:
    """Return the tools that should be offered to the LLM."""
    return tuple(entry for entry in TOOL_CATALOG if entry.llm_visible)


def operator_visible_tools() -> tuple[ToolCatalogEntry, ...]:
    """Вернуть инструменты оператора (ТАРС): llm-видимые ∪ operator_visible.

    Личность по-прежнему видит только :func:`llm_visible_tools`.
    """
    return tuple(
        entry
        for entry in TOOL_CATALOG
        if entry.llm_visible or entry.operator_visible
    )


def telegram_visible_tools() -> tuple[ToolCatalogEntry, ...]:
    """Вернуть инструменты агента чата Telegram: llm-видимые ∪ telegram_visible (``say_aloud``)."""
    return tuple(
        entry
        for entry in TOOL_CATALOG
        if entry.llm_visible or entry.telegram_visible
    )


def skill_names() -> tuple[str, ...]:
    """Вернуть имена всех объявленных скиллов, отсортированные."""
    seen: set[str] = set()
    for entry in TOOL_CATALOG:
        seen.update(entry.skill)
    return tuple(sorted(seen))


def tools_for_skill(
    *skills: str,
    include_core: bool = True,
) -> tuple[ToolCatalogEntry, ...]:
    """Вернуть llm_visible инструменты перечисленных скиллов.

    ``include_core`` добавляет :data:`CORE_SKILL` — он нужен в любом ходу
    (речь, статус, время), поэтому по умолчанию входит всегда.

    Пустой ``skills`` при ``include_core=True`` даёт ровно core: это
    состояние «скилл не активирован».

    :raises KeyError: если запрошен скилл, которого нет ни у одного
        инструмента — молча вернуть пустой набор значит предъявить LLM
        каталог без нужных инструментов и получить «нет такой функции».
    """
    requested = set(skills)
    if include_core:
        requested.add(CORE_SKILL)
    known = set(skill_names())
    unknown = sorted(requested - known)
    if unknown:
        raise KeyError(
            f"unknown skill(s): {', '.join(unknown)}; "
            f"known: {', '.join(sorted(known))}"
        )
    return tuple(
        entry
        for entry in TOOL_CATALOG
        if entry.llm_visible
        and requested.intersection(entry.skill)
    )


def tool_names(*, llm_visible_only: bool = False) -> tuple[str, ...]:
    """Return catalog tool names, optionally restricted to LLM-visible ones."""
    source = llm_visible_tools() if llm_visible_only else TOOL_CATALOG
    return tuple(entry.name for entry in source)
