#!/usr/bin/env python3
"""Generate the shared dialogue-tool catalog from the ``MCPTool`` classes.

Why this exists
---------------
The LLM-facing tool catalog used to be written **twice**: once as
``MCPTool`` subclasses in ``rob_box_mcp_tools/tools/*.py`` (which own
``execute()`` and are what the MCP server actually runs), and once as
hand-maintained ``ToolSpec`` manifests in
``rob_box_harness/core/tool_registry.py`` (which is what the LLM actually
saw). The two drifted badly — parameter *names* disagreed on
``navigate_to_waypoint`` and ``move_direction``, 13 registered tools were
missing from the LLM catalog entirely, and 29 of 38 shared descriptions
had degraded to one-line stubs on the harness side.

Now there is one declaration — the tool class — and this script derives
the pure-Python catalog that ``rob_box_harness`` (and anything else that
must not import ROS2) consumes.

Каталог продукта (#4932 шаг 3, ADR-0167: «тулы - по владельцам продукта»). Каталог - данные робота, а не ядра:
скрипт пишет ``docker/sound/config/tool_catalog.json`` (формат ядра ``rob_box_core.tool_catalog``:
``{"format": 1, "tools": [...]}``), compose даёт его хостам через env ``ROB_BOX_TOOL_CATALOG``
(``/config/tool_catalog.json``), тесты робота - тем же env из чекаута. Правка описания или схемы тула - один PR
робота, без релиза ядра и пина. Каталог пакета ядра (``_tool_catalog_data.py``) остаётся умолчанием продуктов без
своего файла; генератор его не пишет. Словари ядра для схем генератор читает из поставленного пакета пина.

Why AST instead of importing the classes
----------------------------------------
``rob_box_mcp_tools.tools`` cannot be imported without a ROS2 runtime
(``navigation.py`` imports ``rclpy.action`` at module scope, and most
tools build publishers in ``__init__``). Parsing the source keeps this
script runnable in plain CI, on a laptop, and inside the drift test.

Usage
-----
    python tools/gen_tool_catalog.py            # rewrite the product catalog
    python tools/gen_tool_catalog.py --check    # exit 1 if it is stale
"""

from __future__ import annotations

import argparse
import ast
import json
import pathlib
import re
import sys
from typing import Any

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
TOOLS_DIR = REPO_ROOT / "src" / "rob_box_mcp_tools" / "rob_box_mcp_tools" / "tools"
#: Каталог продукта робота: рядом с профилем (``assistant.yaml``), в контейнерах - ``/config/tool_catalog.json``.
OUT_FILE = REPO_ROOT / "docker" / "sound" / "config" / "tool_catalog.json"
#: Формат файла каталога - ``rob_box_core.tool_catalog.CATALOG_FORMAT`` (генератор не импортирует ядро: равенство
#: держит ``test_tool_catalog_sync``).
CATALOG_FORMAT = 1
#: ADR-0149 PR-6: узкие тулы движка v2 живут в ``engine/``, а не в ``tools/`` — каталог читает и их.
ENGINE_TOOL_SOURCES = (TOOLS_DIR.parent / "engine" / "engine_tools.py",)

DYNAMIC = object()
#: То же, что ``rob_box_mcp_tools.base.OPERATOR_SLICE_PREFIX`` (генератор не импортирует пакет с ROS; равенство держит
#: ``test_tool_catalog_is_current``): тул среза ``operator.*`` виден оператору.
OPERATOR_SLICE_PREFIX = "operator."


class ToolSourceError(RuntimeError):
    """A tool class could not be read statically — the generator must not guess."""


# ---------------------------------------------------------------------------
# AST helpers
# ---------------------------------------------------------------------------


def _literal(node: ast.AST) -> Any:
    """Evaluate a literal node, or return :data:`DYNAMIC` if it is computed."""
    try:
        return ast.literal_eval(node)
    except (ValueError, TypeError, SyntaxError, MemoryError, RecursionError):
        return DYNAMIC


def _returned_literal(fn: ast.AST) -> Any:
    """Return the literal a single-``return`` property yields."""
    for node in ast.walk(fn):
        if isinstance(node, ast.Return) and node.value is not None:
            return _literal(node.value)
    return None


def _param_from_call(call: ast.Call) -> dict[str, Any]:
    """Turn one ``MCPToolParameter(...)`` call into a plain dict."""
    kwargs = {kw.arg: kw.value for kw in call.keywords if kw.arg}
    param: dict[str, Any] = {}
    for key in ("name", "type", "description", "required", "enum", "default", "enum_strict", "minimum", "maximum"):
        if key in kwargs:
            value = _literal(kwargs[key])
            if value is DYNAMIC:
                # ``enum=list(KNOWN_ANIMATIONS)`` and friends: resolve the
                # module-level constant the call wraps rather than guessing.
                value = _resolve_constant(kwargs[key])
            param[key] = value
    param.setdefault("required", True)
    for nested, key in (("items", "items"), ("properties", "properties")):
        if nested in kwargs:
            param[key] = _nested_schema(kwargs[nested])
    return param


def _nested_schema(node: ast.AST) -> Any:
    """Recurse into ``items=MCPToolParameter(...)`` / ``properties={...}``."""
    if isinstance(node, ast.Call) and getattr(node.func, "id", None) == "MCPToolParameter":
        return _param_from_call(node)
    if isinstance(node, ast.Dict):
        out = {}
        for key, value in zip(node.keys, node.values):
            key_literal = _literal(key) if key is not None else None
            out[key_literal] = _nested_schema(value)
        return out
    return None


#: Module-level constants the generator is allowed to resolve, filled in by
#: :func:`_collect_module_constants` per source file.
_MODULE_CONSTANTS: dict[str, Any] = {}

#: ``{"NAME": <ast.List/ast.Tuple node>}`` for top-level ``NAME = [...]``
#: assignments in the file being parsed. Kept as raw AST (not literal-
#: evaluated) because the *elements* are ``MCPToolParameter(...)`` calls,
#: not literals — a tool's ``parameters`` may ``return`` such a shared list and
#: the generator reads it once instead of requiring copies of the schema inline.
_MODULE_LIST_CONSTANTS: dict[str, ast.AST] = {}

#: ``{"ClassName": {"ATTR": <ast node>}}`` for the file being parsed. Kept as
#: AST nodes so that ``DIRECTIONS = {"вперёд": {..., math.pi / 2}}`` — whose
#: *values* are not literals — can still answer ``.keys()``.
_CLASS_CONSTANTS: dict[str, dict[str, ast.AST]] = {}

#: The class whose ``parameters`` property is being read, so ``self.ATTR``
#: resolves against the right class body.
_CURRENT_CLASS: str = ""


def _class_attr_node(name: str, owner: str = "") -> ast.AST | None:
    return _CLASS_CONSTANTS.get(owner or _CURRENT_CLASS, {}).get(name)


def _resolve_constant(node: ast.AST) -> Any:
    """Resolve the handful of constant shapes tool schemas actually use.

    Supported: ``NAME``, ``self.ATTR``, ``OtherClass.ATTR``, ``list(...)`` /
    ``tuple(...)`` / ``sorted(...)`` around any of those, and ``.keys()`` on a
    dict literal (used by ``move_direction``, whose dict *values* contain
    ``math.pi`` and so are not literal-evaluable).
    """
    # NAME
    if isinstance(node, ast.Name):
        if node.id in _MODULE_CONSTANTS:
            return _MODULE_CONSTANTS[node.id]
        attr_node = _class_attr_node(node.id)
        if attr_node is not None:
            return _resolve_constant(attr_node)
        return DYNAMIC

    # self.ATTR / SomeClass.ATTR
    if isinstance(node, ast.Attribute):
        owner = getattr(node.value, "id", "")
        attr_node = _class_attr_node(node.attr, "" if owner == "self" else owner)
        if attr_node is not None:
            return _resolve_constant(attr_node)
        return DYNAMIC

    if isinstance(node, ast.Call):
        func = node.func
        # list(X) / tuple(X) / sorted(X)
        if getattr(func, "id", None) in ("list", "tuple", "sorted") and len(node.args) == 1:
            inner = _resolve_constant(node.args[0])
            if inner is not DYNAMIC and inner is not None:
                values = list(inner)
                return sorted(values) if func.id == "sorted" else values
            return DYNAMIC
        # X.keys() — read the keys straight off the dict literal.
        if isinstance(func, ast.Attribute) and func.attr == "keys":
            target = func.value
            resolved_node = target
            if isinstance(target, (ast.Name, ast.Attribute)):
                owner = getattr(getattr(target, "value", None), "id", "")
                found = _class_attr_node(
                    getattr(target, "attr", getattr(target, "id", "")),
                    "" if owner in ("self", "") else owner,
                )
                if found is not None:
                    resolved_node = found
            if isinstance(resolved_node, ast.Dict):
                keys = [_literal(k) for k in resolved_node.keys if k is not None]
                if all(isinstance(k, str) for k in keys):
                    return keys
            inner = _resolve_constant(target)
            if isinstance(inner, dict):
                return list(inner)
        return DYNAMIC

    literal = _literal(node)
    return literal if literal is not DYNAMIC else DYNAMIC


def _collect_class_constants(tree: ast.Module) -> dict[str, dict[str, ast.AST]]:
    """Collect ``ClassName.ATTR = <expr>`` assignments in each class body."""
    out: dict[str, dict[str, ast.AST]] = {}
    for cls in [n for n in ast.walk(tree) if isinstance(n, ast.ClassDef)]:
        attrs: dict[str, ast.AST] = {}
        for node in cls.body:
            if isinstance(node, ast.Assign):
                for target in node.targets:
                    if isinstance(target, ast.Name):
                        attrs[target.id] = node.value
            elif isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name):
                if node.value is not None:
                    attrs[node.target.id] = node.value
        out[cls.name] = attrs
    return out


#: Package-level modules whose literal constants tool schemas may reference,
#: with the names taken from each (``None`` — every literal constant).
#: Kept as an explicit list rather than "resolve any import" so the generator
#: never silently guesses at a value it cannot actually see. The dialogue's
#: knowledge module is read for the animation vocabulary only: its hundreds
#: of other constants must not leak into tool schemas by name.
#: Пакет ядра диалога (pyproject krikz/rob_box_dialog_core) и где робот держит его пин - Dockerfile голоса (#4932).
CORE_DISTRIBUTION = "rob-box-dialog-core"
CORE_PIN_DOCKERFILE = REPO_ROOT / "docker" / "sound" / "voice_assistant" / "Dockerfile"
_CORE_PIN = re.compile(r"rob_box_dialog_core@v(\d+\.\d+\.\d+)")


def _pinned_core_version() -> str:
    """Версия ядра по пину Dockerfile голоса (``…rob_box_dialog_core@vX.Y.Z``)."""
    found = _CORE_PIN.search(CORE_PIN_DOCKERFILE.read_text(encoding="utf-8"))
    if found is None:
        raise ToolSourceError(f"пин ядра не найден в {CORE_PIN_DOCKERFILE.relative_to(REPO_ROOT)}")
    return found.group(1)


def _installed_core_file(package: str, *parts: str) -> pathlib.Path:
    """Файл модуля ядра из поставленного пакета пина; пакета нет или он не той версии - :class:`ToolSourceError`
    (каталог из чужой версии словарей разошёлся бы с CI, где стоит пакет пина)."""
    from importlib import metadata

    try:
        distribution = metadata.distribution(CORE_DISTRIBUTION)
    except metadata.PackageNotFoundError:
        raise ToolSourceError(
            f"нет пакета ядра {CORE_DISTRIBUTION} (нужен {package}): поставь пин scripts/testing/install_dialog_core.sh"
        ) from None
    pin = _pinned_core_version()
    if distribution.version != pin:
        raise ToolSourceError(f"в окружении {CORE_DISTRIBUTION} {distribution.version}, пин робота {pin}")
    path = pathlib.Path(str(distribution.locate_file(pathlib.Path(package, *parts))))
    if not path.exists():
        raise ToolSourceError(f"в пакете {CORE_DISTRIBUTION} {pin} нет {package}/{'/'.join(parts)}")
    return path


def core_file(package: str, *parts: str) -> pathlib.Path:
    """Исходник модуля ядра диалога - файл поставленного пакета пина (копии ``src/<пакет>`` в монорепо нет с #4932)."""
    return _installed_core_file(package, *parts)


SHARED_CONSTANT_MODULES: tuple[tuple[pathlib.Path, tuple[str, ...] | None], ...] = (
    (TOOLS_DIR.parent / "animations.py", None),
    (core_file("rob_box_dialog", "knowledge.py"), ("KNOWN_ANIMATIONS",)),
    # виды генерации ``generate_music`` — одна таблица с путём музыки (#4015 ревью: не держать вторую в engine_tools)
    (core_file("rob_box_music", "source.py"), ("GEN_KINDS",)),
)


def _collect_shared_constants() -> dict[str, Any]:
    """Constants that tools in different files legitimately share.

    ``KNOWN_ANIMATIONS`` is declared once, in ``rob_box_dialog.knowledge``
    (#4103: the dialogue builds the show queue from it too), and re-exported
    by ``rob_box_mcp_tools.animations`` so ``speak_text`` and
    ``play_animation`` cannot disagree; the generator has to follow that
    import to render either enum.
    """
    shared: dict[str, Any] = {}
    for module, names in SHARED_CONSTANT_MODULES:
        if not module.exists():
            continue
        constants = _collect_module_constants(ast.parse(module.read_text(encoding="utf-8")))
        shared.update(constants if names is None else {n: constants[n] for n in names if n in constants})
    return shared


def _collect_module_constants(tree: ast.Module) -> dict[str, Any]:
    """Collect top-level ``NAME = <literal>`` assignments."""
    constants: dict[str, Any] = {}
    for node in tree.body:
        targets = []
        if isinstance(node, ast.Assign):
            targets = [t for t in node.targets if isinstance(t, ast.Name)]
            value = node.value
        elif isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name):
            targets = [node.target]
            value = node.value
        else:
            continue
        if value is None:
            continue
        literal = _literal(value)
        if literal is not DYNAMIC:
            for target in targets:
                constants[target.id] = literal
    return constants


def _collect_module_list_constants(tree: ast.Module) -> dict[str, ast.AST]:
    """Collect top-level ``NAME = [...]`` / ``NAME: T = [...]`` assignments.

    Unlike :func:`_collect_module_constants`, the value is kept as a raw
    ``ast.List``/``ast.Tuple`` node rather than literal-evaluated — a
    parameter list's elements are ``MCPToolParameter(...)`` calls, which
    ``ast.literal_eval`` cannot handle. See ``_ARRANGEMENT_PARAMETERS`` in
    ``tools/music.py`` (ADR-0132 PR-5).
    """
    out: dict[str, ast.AST] = {}
    for node in tree.body:
        targets = []
        if isinstance(node, ast.Assign):
            targets = [t for t in node.targets if isinstance(t, ast.Name)]
            value = node.value
        elif isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name):
            targets = [node.target]
            value = node.value
        else:
            continue
        if isinstance(value, (ast.List, ast.Tuple)):
            for target in targets:
                out[target.id] = value
    return out


# ---------------------------------------------------------------------------
# Dynamic descriptions
# ---------------------------------------------------------------------------


#: Tools whose ``description`` property is computed at runtime. Each entry
#: rebuilds the exact same string from the exact same source. Резолвер Химеры
#: дописывается ниже, рядом с ``_chimera_action_values``: текст берёт тот же список.
DYNAMIC_DESCRIPTIONS: dict[str, Any] = {}


def _sound_pack_triggers() -> list[str]:
    """Read ``play_sound``'s enum from the sound pack the tool itself loads.

    ``PlaySoundTool`` fills ``_available_sounds`` at construction time from
    ``sound_pack/sound_catalog.json``. The generator reads the same file, so
    adding a sound to the pack shows up as a catalog diff instead of leaving
    the LLM with a stale list.
    """
    import json

    catalog = json.loads((REPO_ROOT / "sound_pack" / "sound_catalog.json").read_text(encoding="utf-8"))
    # Mirrors PlaySoundTool._load_sounds_from_catalog exactly: the enum is the
    # ``trigger`` names, NOT the ``.mp3`` filenames the dict is keyed by.
    triggers = sorted(
        info["trigger"]
        for filename, info in catalog.get("sounds", {}).items()
        if filename.endswith(".mp3") and isinstance(info, dict) and "trigger" in info
    )
    if not triggers:
        raise ToolSourceError("sound_pack/sound_catalog.json yielded no triggers")
    return triggers


def _knowledge() -> Any:
    """``rob_box_music.knowledge`` из файла пакета пина (одна таблица знания), без импорта пакета."""
    import importlib.util

    path = core_file("rob_box_music", "knowledge.py")
    spec = importlib.util.spec_from_file_location("_knowledge_for_catalog", path)
    if spec is None or spec.loader is None:
        raise ToolSourceError(f"cannot load {path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def _mood_values() -> list[str]:
    """``request_music.mood`` enum — ключи ``rob_box_music.knowledge.MOOD_ENERGY`` (одна таблица знания)."""
    return sorted(_knowledge().MOOD_ENERGY)


def _engine_values() -> list[str]:
    """``request_music.engine`` enum — ``auto`` и ключи ``knowledge.MUSIC_ENGINES`` (одна таблица движков)."""
    return [_knowledge().ENGINE_AUTO, *_knowledge().MUSIC_ENGINES]


def _edit_values() -> list[str]:
    """``edit_music.change`` enum — ключи ``knowledge.TRACK_EDITS`` (одна таблица правок играющего, #4029) и следующий
    трек сета (``knowledge.NEXT_TRACK``, #6949)."""
    return [*_knowledge().TRACK_EDITS, _knowledge().NEXT_TRACK]


def _style_values() -> list[str]:
    """``dj_set.style`` enum — ``auto`` и ключи ``knowledge.STYLES`` (ADR-0153 S1; ``engine_tools.STYLE_CHOICES``)."""
    return ["auto", *_knowledge().STYLES]


def _gen_style_values() -> list[str]:
    """``generate_music.style`` enum — «» и ключи ``knowledge.GEN_STYLES`` (``engine_tools.GEN_STYLE_CHOICES``)."""
    return ["", *_knowledge().GEN_STYLES]


def _set_styles_values() -> list[str]:
    """``dj_set.styles[]`` enum — ключи ``knowledge.GEN_STYLES`` (стили по трекам сета, ADR-0158 В13)."""
    return list(_knowledge().GEN_STYLES)


def _chimera_package():
    """``chimera_package`` из дерева репо. Без ROS и без ``rob_box_music``: каталог их не импортирует."""
    import importlib.util

    path = REPO_ROOT / "src" / "rob_box_mcp_tools" / "rob_box_mcp_tools" / "chimera_package.py"
    spec = importlib.util.spec_from_file_location("_chimera_package_for_catalog", path)
    if spec is None or spec.loader is None:
        raise ToolSourceError(f"cannot load {path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def _chimera_delivery_dir() -> str:
    """Чекаут ``sound_pack/chimera`` — тот же каталог, что деплой монтирует в ``/ws/sound_pack/chimera``."""
    return str(REPO_ROOT / "sound_pack" / "chimera")


def _chimera_offer():
    """``chimera_offer`` из файла пакета пина. Без ROS: описание и поля схемы живут в ядре диалога."""
    import importlib.util

    path = core_file("rob_box_dialog", "chimera_offer.py")
    spec = importlib.util.spec_from_file_location("_chimera_offer_for_catalog", path)
    if spec is None or spec.loader is None:
        raise ToolSourceError(f"cannot load {path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def _chimera_action_values() -> list[str]:
    """``chimera_perform.action`` — ``enum_values`` поставки, не вторая таблица (ADR-0148, #5152)."""
    return list(_chimera_package().enum_values(_chimera_delivery_dir())[0])


def _chimera_description() -> str:
    """Текст ``chimera_perform`` из действий поставки — тот же список, что enum ``action``."""
    return _chimera_offer().perform_description(_chimera_action_values())


DYNAMIC_DESCRIPTIONS["chimera_perform"] = _chimera_description  # текст из enum поставки, не вторая копия строки


def _chimera_creature_values() -> list[str]:
    """``chimera_perform.creature`` — существа той же поставки."""
    return list(_chimera_package().enum_values(_chimera_delivery_dir())[1])


def _chimera_call_values() -> list[str]:
    """``chimera_perform.call`` — вызовы той же поставки."""
    return list(_chimera_package().enum_values(_chimera_delivery_dir())[2])


def _chimera_call_param() -> dict[str, Any]:
    """``chimera_perform.call`` целиком: enum и описание с парами «существо — вызовы» (#5492).

    Тул строит описание из своего профиля той же ``chimera_package.call_description``; здесь — из того же
    каталога поставки. Плоские списки существ и вызовов без пар дают модели «птица + писк» и отказ тула.
    """
    package = _chimera_package()
    return {
        "name": "call",
        "type": "string",
        "description": package.call_description(package.read_calls(_chimera_delivery_dir())),
        "required": False,
        "enum": _chimera_call_values(),
    }


def _dialog_knowledge() -> Any:
    """``rob_box_dialog.knowledge`` из файла пакета пина (одна таблица знания диалога), без импорта пакета."""
    import importlib.util

    path = core_file("rob_box_dialog", "knowledge.py")
    spec = importlib.util.spec_from_file_location("_dialog_knowledge_for_catalog", path)
    if spec is None or spec.loader is None:
        raise ToolSourceError(f"cannot load {path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def _duration_param() -> dict[str, Any]:
    """``play_animation.duration`` — описание из ``knowledge.FACE_SHOW_DURATION_HINT`` (#4089: одно правило времени)."""
    return {
        "name": "duration",
        "type": "number",
        "description": _dialog_knowledge().FACE_SHOW_DURATION_HINT,
        "required": False,
    }


def _face_param() -> dict[str, Any]:
    """``play_animation.face`` — объект-сцена лица из ``rob_box_dialog.knowledge.face_schema()`` (ADR-0150 §5.5.9).

    Та же схема, что у ``Command.expression.face``; зеркалит ``tools/animation.py::_face_parameter``.
    """
    schema = _dialog_knowledge().face_schema()
    props: dict[str, Any] = {
        name: {
            "name": name,
            "type": "string",
            "description": f"Слот лица «{name}»",
            "required": False,
            "enum": list(sub["enum"]),
        }
        for name, sub in schema["properties"].items()
        if "enum" in sub
    }
    duration = schema["properties"]["duration_s"]
    props["duration_s"] = {
        "name": "duration_s",
        "type": "number",
        "description": "Сколько держать сцену, секунды",
        "required": False,
        "minimum": duration["minimum"],
        "maximum": duration["maximum"],
    }
    return {
        "name": "face",
        "type": "object",
        "description": schema["description"],
        "required": False,
        "properties": props,
    }


#: ``(tool_name, param_name)`` → resolver целого параметра-объекта, схема которого строится из таблицы знания.
DYNAMIC_PARAMS = {
    ("play_animation", "face"): _face_param,
    ("play_animation", "duration"): _duration_param,
    ("chimera_perform", "call"): _chimera_call_param,  # enum и пары «существо — вызовы» из поставки
}


def _set_max_tracks() -> int:
    """``dj_set.tracks`` maximum — ``knowledge.SET_MAX_TRACKS`` (``set_plan.MAX_TRACKS``)."""
    return _knowledge().SET_MAX_TRACKS


#: ``(tool_name, param_name, "minimum"|"maximum")`` → resolver for bounds named by a constant from another module.
DYNAMIC_BOUNDS = {
    ("dj_set", "tracks", "maximum"): _set_max_tracks,
}


#: ``(tool_name, param_name)`` → resolver, for enums built from runtime data
#: rather than from a literal in the tool module.
DYNAMIC_ENUMS = {
    ("play_sound", "sound"): _sound_pack_triggers,
    ("request_music", "mood"): _mood_values,
    ("request_music", "engine"): _engine_values,
    ("dj_set", "style"): _style_values,
    ("generate_music", "style"): _gen_style_values,
    ("edit_music", "change"): _edit_values,
    ("dj_set", "styles[]"): _set_styles_values,  # ``items`` массива: ключ — имя параметра + «[]»
    ("chimera_perform", "action"): _chimera_action_values,  # поставка #5152, не литерал speak/sing/play
    ("chimera_perform", "creature"): _chimera_creature_values,
}


# ---------------------------------------------------------------------------
# Schema assembly — mirrors MCPTool.to_openai_tool_format()
# ---------------------------------------------------------------------------


def _json_schema(param: dict[str, Any]) -> dict[str, Any]:
    """Mirror :meth:`MCPToolParameter.to_json_schema`."""
    schema: dict[str, Any] = {
        "type": param.get("type"),
        "description": param.get("description", ""),
    }
    if param.get("enum") is not None:
        schema["enum"] = list(param["enum"])
    if param.get("default") is not None:
        schema["default"] = param["default"]
    for bound in ("minimum", "maximum"):
        if param.get(bound) is not None:
            schema[bound] = param[bound]
    if param.get("type") == "object" and param.get("properties"):
        schema["properties"] = {name: _json_schema(sub) for name, sub in param["properties"].items()}
        schema["required"] = [name for name, sub in param["properties"].items() if sub.get("required")]
        schema["additionalProperties"] = False
    if param.get("type") == "array" and param.get("items"):
        schema["items"] = _json_schema(param["items"])
    return schema


def _parameters_schema(params: list[dict[str, Any]]) -> dict[str, Any]:
    return {
        "type": "object",
        "properties": {p["name"]: _json_schema(p) for p in params},
        "required": [p["name"] for p in params if p.get("required")],
        "additionalProperties": False,
    }


# ---------------------------------------------------------------------------
# Extraction
# ---------------------------------------------------------------------------


#: Доменные скиллы: имя скилла -> имена инструментов из этого же каталога.
#:
#: ЕДИНСТВЕННОЕ объявление принадлежности. Скилл ссылается на инструменты
#: по имени и НЕ переобъявляет их контракт (описание, схему параметров) —
#: именно второе объявление контракта убило предыдущую попытку скиллов
#: (Compositor, e96b912d: navigate_to_waypoint рекламировал ``name`` при
#: ``waypoint`` в execute(), 13 инструментов не доехали до LLM вообще).
#:
#: Инструмент может входить в несколько скиллов: ``stop_music`` нужен и
#: композитору, и диджею, и плееру. Описание при этом одно — оно берётся
#: из каталога, поэтому разойтись не может по построению.
#:
#: ``core`` предъявляется ВСЕГДА, независимо от активного скилла.
SKILL_TOOLS: dict[str, tuple[str, ...]] = {
    "core": (
        "speak_text",
        "get_robot_status",
        "get_battery_level",
        "get_current_time",
        "get_perception_context",
        "listen_for_response",
    ),
    "composer": (
        "request_music",
        "generate_music",
        "lookup_melody",
        "search_melody",
        "add_music_material",
        "search_web",
        "get_music_state",
        "stop_music",
        "set_music_volume",
        "edit_music",
    ),
    "dj": (
        # ADR-0149: движок v2 (с PR-13b — единственный музыкальный путь)
        "dj_set",
        "request_music",
        "add_music_material",
        "get_music_state",
        "stop_music",
        "set_music_volume",
        "edit_music",
    ),
    "player": (
        "generate_music",
        "music_library",
        "stop_music",
    ),
    "navigation": (
        "navigate_to_waypoint",
        "navigate_to_coordinates",
        "move_direction",
        "approach_person",
        "find_person",
        # #6158 «понаблюдай»: доехать, посмотреть, доложить - в одном срезе с поездкой и поиском человека.
        "observe",
        # #7302 «что тут написано?»: доехать до двери и прочитать табличку - там же.
        "read_text",
        "follow_person",
        "follow_object",
        # #6270 гид: повернуться к людям рядом (к группе гостей) - на встрече и на каждой остановке экскурсии.
        "face_group",
        # #4369 предметы карты: что где стоит, подъехать к дивану, дать ему кличку - рядом с точками и поездками.
        "map_items",
        "go_to_map_item",
        "rename_map_item",
        "stop_navigation",
        "list_waypoints",
        "save_waypoint",
        "delete_waypoint",
        "clear_waypoints",
        "get_current_pose",
    ),
    "mapping": (
        "start_mapping",
        "continue_mapping",
        "finish_mapping",
        "optimize_map",
        "load_map",
        "list_maps",
        "delete_map",
    ),
    "voice-tts": (
        "set_voice",
        "set_volume",
        # Issue #3125 — «громче» роутится в voice-tts, а при играющей
        # музыке это просьба о МУЗЫКЕ: без этого тула в срезе модель
        # видела только set_volume (голос) и фантазировала.
        "set_music_volume",
        "set_pitch",
        "set_speed",
        "list_tts_voices",
        "set_tts_provider",
        "estimate_tts_duration",
    ),
    "memory": (
        "memory_save",
        "memory_search",
        "memory_context",
        "register_speaker",
    ),
    "expression": (
        "play_animation",
        "play_sound",
        "get_sound_info",
        "chimera_perform",
    ),
    "knowledge": (
        "search_web",
        "faq_search",
    ),
}


def _assign_skills(entries: list[dict[str, Any]]) -> None:
    """Проставить ``skill`` каждой записи и проверить обе стороны связи.

    Падаем на:

    * скилл ссылается на инструмент, которого нет в каталоге (опечатка,
      переименование, удалённый инструмент) — иначе LLM получит скилл,
      обещающий несуществующую функцию;
    * llm_visible инструмент не попал ни в один скилл — при включённом
      сужении каталога (Move B) такой инструмент стал бы невидимым молча.

    Инструменты, скрытые от LLM (``llm_visible=False``), от второй
    проверки освобождены: их всё равно никто не предъявляет.
    """
    by_name = {entry["name"]: entry for entry in entries}

    unknown: list[str] = []
    for skill, tool_names in sorted(SKILL_TOOLS.items()):
        for tool_name in tool_names:
            if tool_name not in by_name:
                unknown.append(f"{skill} -> {tool_name}")
    if unknown:
        raise SystemExit(
            "SKILL_TOOLS ссылается на инструменты, которых нет в каталоге:"
            + "\n  "
            + "\n  ".join(unknown)
            + "\nПроверь имя в tools/gen_tool_catalog.py::SKILL_TOOLS."
        )

    for entry in entries:
        entry["skill"] = tuple(
            skill for skill, tool_names in sorted(SKILL_TOOLS.items()) if entry["name"] in tool_names
        )

    orphans = sorted(entry["name"] for entry in entries if entry.get("llm_visible", True) and not entry["skill"])
    if orphans:
        raise SystemExit(
            f"{len(orphans)} llm_visible инструмент(ов) не отнесены "
            + "ни к одному скиллу:\n  "
            + "\n  ".join(orphans)
            + "\nДобавь их в tools/gen_tool_catalog.py::SKILL_TOOLS."
        )


def _event_source(cls: ast.ClassDef) -> str:
    """``event_source = "…"`` в теле класса тула (ADR-0150 §5.2): строка или константа модуля; нет — ``""``."""
    node = _CLASS_CONSTANTS.get(cls.name, {}).get("event_source")
    if node is None:
        return ""
    value = _resolve_constant(node)
    if not isinstance(value, str):
        raise ToolSourceError(f"{cls.name}.event_source must be a string literal or a module constant")
    return value


def extract_tools() -> list[dict[str, Any]]:
    """Read every ``MCPTool`` subclass under ``tools/`` into catalog entries."""
    global _MODULE_CONSTANTS, _MODULE_LIST_CONSTANTS, _CLASS_CONSTANTS, _CURRENT_CLASS, _PARAM_FACTORIES
    entries: list[dict[str, Any]] = []
    shared_constants = _collect_shared_constants()

    for source in sorted(TOOLS_DIR.glob("*.py")) + list(ENGINE_TOOL_SOURCES):
        if source.name == "__init__.py":
            continue
        tree = ast.parse(source.read_text(encoding="utf-8"))
        _MODULE_CONSTANTS = {**shared_constants, **_collect_module_constants(tree)}
        _MODULE_LIST_CONSTANTS = _collect_module_list_constants(tree)
        _CLASS_CONSTANTS = _collect_class_constants(tree)
        _PARAM_FACTORIES = _collect_param_factories(tree)

        for cls in [n for n in tree.body if isinstance(n, ast.ClassDef)]:
            bases = {getattr(b, "id", getattr(b, "attr", "")) for b in cls.bases}
            if "MCPTool" not in bases:
                continue
            _CURRENT_CLASS = cls.name

            entry: dict[str, Any] = {
                "llm_visible": True,
                "operator_visible": False,
                "read_only": False,
                "destructive": True,
                "idempotent": False,
                "starts_music": False,
                "execution_type": "medium",
                "event_source": _event_source(cls),
            }
            params: list[dict[str, Any]] | None = None
            signature: dict[str, Any] | None = None
            explicit: set[str] = set()

            for fn in [n for n in cls.body if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef))]:
                if fn.name == "name":
                    entry["name"] = _returned_literal(fn)
                elif fn.name == "description":
                    entry["description"] = _returned_literal(fn)
                elif fn.name == "parameters":
                    params = _extract_parameters(fn, cls.name, source.name)
                elif fn.name in (
                    "read_only",
                    "destructive",
                    "idempotent",
                    "llm_visible",
                    "operator_visible",
                    "telegram_visible",
                    "starts_music",
                ):
                    value = _returned_literal(fn)
                    if isinstance(value, bool):
                        entry[fn.name] = value
                elif fn.name == "execution_type":
                    for n in ast.walk(fn):
                        if isinstance(n, ast.Attribute) and getattr(n.value, "id", "") == "ToolExecutionType":
                            entry["execution_type"] = n.attr.lower()
                elif fn.name == "execute":
                    signature = _signature(fn)
                elif fn.name == "slice":
                    tool_slice = _returned_literal(fn)
                    if isinstance(tool_slice, str) and "operator_visible" not in explicit:
                        # MCPTool.operator_visible: тул среза operator.* виден оператору (ADR-0150 §9.3, PR-13b)
                        entry["operator_visible"] = tool_slice.startswith(OPERATOR_SLICE_PREFIX)
                if fn.name == "operator_visible":
                    explicit.add(fn.name)

            name = entry.get("name")
            if not isinstance(name, str) or not name:
                continue
            if params is None:
                raise ToolSourceError(f"{cls.name} ({source.name}) has no `parameters` property")
            if signature is None:
                raise ToolSourceError(f"{cls.name} ({source.name}) has no `execute` method")

            description = entry.get("description")
            if description is DYNAMIC or not isinstance(description, str):
                resolver = DYNAMIC_DESCRIPTIONS.get(name)
                if resolver is None:
                    raise ToolSourceError(
                        f"{name} has a computed description and no resolver in "
                        "DYNAMIC_DESCRIPTIONS — add one so the catalog stays exact"
                    )
                description = resolver()
            entry["description"] = description.strip()

            for param in params:
                param_resolver = DYNAMIC_PARAMS.get((name, param.get("name")))
                if param_resolver is not None:
                    param.clear()
                    param.update(param_resolver())
                if param.get("enum") is DYNAMIC:
                    resolver = DYNAMIC_ENUMS.get((name, param.get("name")))
                    if resolver is None:
                        raise ToolSourceError(
                            f"{name}.{param.get('name')} has a computed enum and no "
                            "resolver in DYNAMIC_ENUMS — add one so the LLM is told "
                            "the same values the tool validates against"
                        )
                    param["enum"] = resolver()
                items = param.get("items")
                if isinstance(items, dict) and items.get("enum") is not None and not isinstance(items["enum"], list):
                    item_resolver = DYNAMIC_ENUMS.get((name, f"{param.get('name')}[]"))
                    if item_resolver is None:
                        raise ToolSourceError(
                            f"{name}.{param.get('name')}[] has a computed enum and no resolver " "in DYNAMIC_ENUMS"
                        )
                    items["enum"] = item_resolver()
                for bound in ("minimum", "maximum"):
                    if param.get(bound) is DYNAMIC:
                        bound_resolver = DYNAMIC_BOUNDS.get((name, param.get("name"), bound))
                        if bound_resolver is None:
                            raise ToolSourceError(
                                f"{name}.{param.get('name')} has a computed {bound} and no "
                                "resolver in DYNAMIC_BOUNDS"
                            )
                        param[bound] = bound_resolver()

            entry["parameters"] = _parameters_schema(params)
            entry["signature"] = signature
            entries.append(entry)

    entries.sort(key=lambda e: e["name"])
    # Назначение скиллов — часть извлечения, а не отдельный шаг в main():
    # иначе его можно забыть, и ``test_tool_catalog_is_current`` начнёт
    # сравнивать каталог со скиллами против каталога без них.
    _assign_skills(entries)
    return entries


#: Module-level ``def _foo_param(...) -> MCPToolParameter`` factories in the
#: file being parsed. ``gen_library.py`` shares parameters between tools
#: this way, so the generator has to follow the call to see them.
_PARAM_FACTORIES: dict[str, ast.FunctionDef] = {}


def _collect_param_factories(tree: ast.Module) -> dict[str, ast.FunctionDef]:
    factories: dict[str, ast.FunctionDef] = {}
    for node in tree.body:
        if not isinstance(node, ast.FunctionDef):
            continue
        returns_param = any(
            isinstance(n, ast.Return)
            and isinstance(n.value, ast.Call)
            and getattr(n.value.func, "id", None) == "MCPToolParameter"
            for n in ast.walk(node)
        )
        if returns_param:
            factories[node.name] = node
    return factories


def _extract_parameters(fn: ast.AST, cls_name: str, filename: str) -> list[dict[str, Any]]:
    """Read the list a ``parameters`` property returns.

    Every element must resolve to a concrete ``MCPToolParameter`` — either
    written inline or produced by a module-level factory. Anything else
    raises: a schema the generator only *partly* understands is worse than
    no catalog at all, because the missing parameters would silently vanish
    from what the LLM is told (this is exactly how ``gen_*``'s mandatory
    ``track_id`` went missing while ``execute()`` still required it).
    """
    returned = None
    for node in ast.walk(fn):
        if isinstance(node, ast.Return) and node.value is not None:
            returned = node.value
            break
    # ``return SHARED_PARAMETERS`` — a bare name referring to a module-level
    # ``NAME = [MCPToolParameter(...), ...]`` (tools sharing one schema list by
    # identity, not by copy-pasted source).
    if isinstance(returned, ast.Name):
        resolved = _MODULE_LIST_CONSTANTS.get(returned.id)
        if resolved is not None:
            returned = resolved
    if not isinstance(returned, (ast.List, ast.Tuple)):
        raise ToolSourceError(f"{cls_name} ({filename}): `parameters` must return a list literal")

    params: list[dict[str, Any]] = []
    for element in returned.elts:
        params.append(_resolve_param_element(element, cls_name, filename))
    return params


def _resolve_param_element(node: ast.AST, cls_name: str, filename: str) -> dict[str, Any]:
    if isinstance(node, ast.Call):
        callee = getattr(node.func, "id", None)
        if callee == "MCPToolParameter":
            return _param_from_call(node)
        factory = _PARAM_FACTORIES.get(callee or "")
        if factory is not None:
            return _param_from_factory(factory, node)
    raise ToolSourceError(
        f"{cls_name} ({filename}): cannot resolve a `parameters` entry "
        f"({ast.dump(node)[:120]}…) — add a factory or inline the parameter"
    )


def _param_from_factory(factory: ast.FunctionDef, call: ast.Call) -> dict[str, Any]:
    """Resolve ``_prompt_param(required=False)`` style helpers.

    Keyword arguments at the call site override the factory's defaults, so
    ``_prompt_param(required=False)`` yields an optional parameter while a
    bare ``_prompt_param()`` yields the mandatory one.
    """
    inner = next(
        n for n in ast.walk(factory) if isinstance(n, ast.Call) and getattr(n.func, "id", None) == "MCPToolParameter"
    )
    param = _param_from_call(inner)

    # Factory defaults, then call-site overrides, for any field the factory
    # forwards from its own signature (`required=required`).
    forwarded = {kw.arg: kw.value.id for kw in inner.keywords if kw.arg and isinstance(kw.value, ast.Name)}
    arg_names = [a.arg for a in factory.args.args]
    defaults = dict(zip(arg_names[len(arg_names) - len(factory.args.defaults) :], factory.args.defaults))
    supplied = {kw.arg: kw.value for kw in call.keywords if kw.arg}
    for positional_name, value in zip(arg_names, call.args):
        supplied[positional_name] = value

    for field, source_arg in forwarded.items():
        node = supplied.get(source_arg, defaults.get(source_arg))
        if node is not None:
            resolved = _literal(node)
            if resolved is not DYNAMIC:
                param[field] = resolved
    return param


def _is_nested_param(fn: ast.AST, target: ast.Call) -> bool:
    """True when *target* sits inside another ``MCPToolParameter(...)`` call."""
    for node in ast.walk(fn):
        if isinstance(node, ast.Call) and getattr(node.func, "id", None) == "MCPToolParameter":
            if node is target:
                continue
            for descendant in ast.walk(node):
                if descendant is target:
                    return True
    return False


def _signature(fn: ast.AST) -> dict[str, Any]:
    """Record ``execute()``'s accepted arguments — the real runtime contract."""
    args = fn.args
    positional = [a.arg for a in args.args][1:]  # drop self
    defaults = len(args.defaults)
    required = positional[: len(positional) - defaults] if defaults else list(positional)
    return {
        "params": positional + [a.arg for a in args.kwonlyargs],
        "required": required,
        "accepts_kwargs": args.kwarg is not None,
    }


# ---------------------------------------------------------------------------
# Rendering
# ---------------------------------------------------------------------------

def render(entries: list[dict[str, Any]]) -> str:
    """Каталог продукта JSON-текстом: ``{"format": 1, "tools": [...]}``, тулы по имени, отступ 2, кириллица как есть."""
    return json.dumps({"format": CATALOG_FORMAT, "tools": entries}, ensure_ascii=False, indent=2) + "\n"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--check",
        action="store_true",
        help="exit 1 when the generated file is stale instead of rewriting it",
    )
    opts = parser.parse_args()

    rendered = render(extract_tools())

    if opts.check:
        # Байты, а не read_text: CRLF с Windows-чекаута - тоже дрейф (файл едет в /config контейнеров как есть).
        current = OUT_FILE.read_bytes().decode("utf-8") if OUT_FILE.exists() else ""
        if current != rendered:
            print(
                f"{OUT_FILE.relative_to(REPO_ROOT)} is stale — " "run `python tools/gen_tool_catalog.py`",
                file=sys.stderr,
            )
            return 1
        print("tool catalog is up to date")
        return 0

    OUT_FILE.parent.mkdir(parents=True, exist_ok=True)
    OUT_FILE.write_text(rendered, encoding="utf-8", newline="\n")
    print(f"wrote {OUT_FILE.relative_to(REPO_ROOT)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
