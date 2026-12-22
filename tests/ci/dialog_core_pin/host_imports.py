"""Имена, которые хосты монорепо берут из ядра, против установленного пина (#4245, #4932).

Образы ``voice-assistant``, ``telegram_bot`` и с #4932 шаг 5 образы Main ``perception`` и ``teleop`` ставят ядро
pip-ом из тега, а хосты копируют из монорепо (``COPY src/<пакет>`` в их Dockerfile). Хост импортирует имя, которого в теге нет, —
образ собирается, оба репо по отдельности зелёные, а на роботе первый вызов этого пути падает
``ImportError`` или ``AttributeError``. Так было 18.11.2026: ``note_proactive`` при пине v0.7.8.

Проверка статическая, по AST, ядро не импортируется. В счёт идут ``from <модуль ядра> import имя``,
``import <модуль ядра>`` и обращения ``модуль.ИМЯ`` к модулю ядра — под псевдонимом или полным
именем. Имя есть, если модуль пина его определяет, импортирует или называет в ``__all__``.
Модуль с ``import *`` или с ``__getattr__`` отсутствие имени не доказывает: такое обращение
расхождением не считается. Атрибуты классов и функций ядра не сверяются.

Список хостов один: строки ``COPY src/<пакет>`` в Dockerfile образов с пином. Без префикса пина
проверка падает, а не пропускается.
"""

from __future__ import annotations

import ast
import os
import re
import subprocess
from pathlib import Path
from typing import Iterable, NamedTuple

_REPO = Path(__file__).resolve().parents[3]
_CORE_TOPS = (
    "rob_box_core",
    "rob_box_dialog",
    "rob_box_dialog_host",
    "rob_box_harness",
    "rob_box_llm",
    "rob_box_music",
)
#: Dockerfile образов, которые ставят ядро пином и копируют хосты из ``src/`` (#4932 шаг 5: и Main).
_PIN_DOCKERFILES = (
    "docker/sound/voice_assistant/Dockerfile",
    "docker/sound/telegram_bot/Dockerfile",
    "docker/main/perception/Dockerfile",
    "docker/main/teleop/Dockerfile",
)
#: ``COPY [--chown=… …] src/<пакет>``: флаги COPY не прячут хост (teleop копирует себя с ``--chown``).
_COPY_RE = re.compile(r"^COPY\s+(?:--\S+\s+)*src/([A-Za-z0-9_]+)[/\s]", re.MULTILINE)
_SKIP_WALK = {"__pycache__", ".git", "test", "tests"}
_BLOCKS = (ast.If, ast.Try, ast.With, ast.For, ast.While)

_Names = tuple[set[str], bool]


class Ref(NamedTuple):
    """Одно обращение хоста к ядру: где, к какому модулю и за каким именем (пусто — сам модуль)."""

    where: str
    module: str
    name: str


# Отрицательный контроль: имени и модуля в ядре нет by construction.
SYNTHETIC_REFS = (
    Ref("синтетическое обращение, в src/ его нет", "rob_box_dialog.knowledge", "PIN_GUARD_SYNTHETIC_MISSING"),
    Ref("синтетическое обращение, в src/ его нет", "rob_box_dialog.pin_guard_synthetic_missing", ""),
)


def host_packages(repo: Path = _REPO) -> list[str]:
    """Пакеты монорепо, которые образы с пином копируют из ``src/``. Источник истины — их Dockerfile."""
    found: set[str] = set()
    for relative in _PIN_DOCKERFILES:
        found.update(_COPY_RE.findall((repo / relative).read_text(encoding="utf-8")))
    # IDL-пакеты (``*_msgs``) образы копируют ради package.xml для rosdep: кода, который зовёт ядро, в них нет.
    hosts = sorted(name for name in found - set(_CORE_TOPS) if not name.endswith("_msgs"))
    if not hosts:
        raise SystemExit("в Dockerfile образов с пином нет строк COPY src/<пакет>")
    return hosts


def _is_core(module: str) -> bool:
    return module.split(".")[0] in _CORE_TOPS


def _dotted(node: ast.AST) -> str:
    """``a.b.c`` для цепочки имён; для остального — пусто."""
    parts: list[str] = []
    while isinstance(node, ast.Attribute):
        parts.append(node.attr)
        node = node.value
    if not isinstance(node, ast.Name):
        return ""
    return ".".join([node.id, *reversed(parts)])


def file_references(source: str, where: str) -> list[Ref]:
    """Обращения одного файла хоста к ядру. ``where`` — путь файла для сообщения."""
    tree = ast.parse(source)
    refs: list[Ref] = []
    bound: dict[str, str] = {}  # как имя или цепочка в файле называет объект ядра
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom) and node.level == 0 and node.module and _is_core(node.module):
            for alias in node.names:
                if alias.name != "*":
                    refs.append(Ref(f"{where}:{node.lineno}", node.module, alias.name))
                    bound[alias.asname or alias.name] = f"{node.module}.{alias.name}"
        elif isinstance(node, ast.Import):
            for alias in node.names:
                if _is_core(alias.name):
                    refs.append(Ref(f"{where}:{node.lineno}", alias.name, ""))
                    bound[alias.asname or alias.name] = alias.name
    for node in ast.walk(tree):
        if isinstance(node, ast.Attribute):
            target = bound.get(_dotted(node.value))
            if target:
                # Цель может быть не модулем, а классом или функцией: это решает сверка с пином.
                refs.append(Ref(f"{where}:{node.lineno}", target, node.attr))
    return refs


def host_references(repo: Path = _REPO, hosts: Iterable[str] | None = None) -> list[Ref]:
    """Обращения всех хостов к ядру. Тесты хостов не входят: образ их не исполняет."""
    refs: list[Ref] = []
    for host in hosts if hosts is not None else host_packages(repo):
        for path in sorted((repo / "src" / host).rglob("*.py")):
            if _SKIP_WALK.intersection(path.parts) or path.name.startswith("test_"):
                continue
            try:
                source = path.read_text(encoding="utf-8-sig")
            except UnicodeError:
                continue
            refs.extend(file_references(source, path.relative_to(repo).as_posix()))
    if not refs:
        raise SystemExit(f"обращений хостов к ядру в {repo / 'src'} не найдено")
    return refs


def module_file(site: Path, module: str) -> Path | None:
    """Файл модуля в site-packages пина; нет — ``None``."""
    path = site.joinpath(*module.split("."))
    if path.with_suffix(".py").is_file():
        return path.with_suffix(".py")
    if (path / "__init__.py").is_file():
        return path / "__init__.py"
    return None


def _strings(node: ast.AST) -> list[str]:
    return [item.value for item in ast.walk(node) if isinstance(item, ast.Constant) and isinstance(item.value, str)]


def _all_call(node: ast.stmt) -> ast.Call | None:
    """Вызов ``__all__.extend(...)`` или ``__all__.append(...)`` верхнего уровня."""
    call = node.value if isinstance(node, ast.Expr) else None
    if isinstance(call, ast.Call) and _dotted(call.func) in {"__all__.extend", "__all__.append"}:
        return call
    return None


def module_names(path: Path) -> _Names:
    """Имена верхнего уровня модуля и признак «набор открыт» (``import *`` или ``__getattr__``)."""
    names: set[str] = set()
    open_ended = False

    def visit(body: list[ast.stmt]) -> None:
        nonlocal open_ended
        for node in body:
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                names.add(node.name)
                open_ended = open_ended or node.name == "__getattr__"
            elif isinstance(node, (ast.Assign, ast.AnnAssign, ast.AugAssign)):
                targets = node.targets if isinstance(node, ast.Assign) else [node.target]
                assigned = {item.id for target in targets for item in ast.walk(target) if isinstance(item, ast.Name)}
                names.update(assigned)
                if "__all__" in assigned and node.value is not None:
                    names.update(_strings(node.value))
            elif isinstance(node, ast.Import):
                names.update((alias.asname or alias.name).split(".")[0] for alias in node.names)
            elif isinstance(node, ast.ImportFrom):
                open_ended = open_ended or any(alias.name == "*" for alias in node.names)
                names.update(alias.asname or alias.name for alias in node.names if alias.name != "*")
            elif isinstance(node, _BLOCKS):
                if isinstance(node, ast.For):
                    names.update(item.id for item in ast.walk(node.target) if isinstance(item, ast.Name))
                visit(node.body)
                visit(getattr(node, "orelse", []))
                visit(getattr(node, "finalbody", []))
                for handler in getattr(node, "handlers", []):
                    visit(handler.body)
            elif _all_call(node) is not None:
                names.update(_strings(node))

    visit(ast.parse(path.read_text(encoding="utf-8-sig")).body)
    return names, open_ended


def _names(path: Path, cache: dict[Path, _Names]) -> _Names:
    if path not in cache:
        cache[path] = module_names(path)
    return cache[path]


def _resolves(ref: Ref, site: Path, cache: dict[Path, _Names]) -> bool:
    """Пин отдаёт то, за чем пришёл хост (или не может доказать обратного)."""
    path = module_file(site, ref.module)
    if path is None:
        # Файла нет. Либо модуля в пине нет, либо «модуль» — класс или функция, взятые по имени
        # (``from пакет.модуль import Класс``, потом ``Класс.атрибут``): их атрибуты не сверяем.
        parent, _, leaf = ref.module.rpartition(".")
        parent_path = module_file(site, parent) if parent and ref.name else None
        if parent_path is None:
            return False
        names, open_ended = _names(parent_path, cache)
        return leaf in names or open_ended
    if not ref.name or module_file(site, f"{ref.module}.{ref.name}") is not None:
        return True
    names, open_ended = _names(path, cache)
    return ref.name in names or open_ended


def missing_in_pin(refs: Iterable[Ref], site: Path) -> list[Ref]:
    """Обращения, которым в пине нечего отдать. Открытый набор имён расхождением не считается."""
    cache: dict[Path, _Names] = {}
    return sorted({ref for ref in refs if not _resolves(ref, site, cache)})


def pin_site_packages(python: str, pin: str) -> Path:
    """Каталог site-packages префикса, откуда чистый интерпретатор берёт ядро."""
    listing = "import pathlib, rob_box_dialog; print(pathlib.Path(rob_box_dialog.__file__).resolve().parents[1])"
    env = os.environ.copy()
    env.pop("PYTHONPATH", None)
    got = subprocess.run(
        [python, "-I", "-c", listing],
        capture_output=True,
        text=True,
        env=env,
        timeout=60,
        check=False,
    )
    if got.returncode != 0:
        detail = (got.stderr or got.stdout).strip()
        raise SystemExit(f"не нашёл site-packages пина {pin}: {detail}")
    site = Path(got.stdout.strip().splitlines()[-1])
    if "site-packages" not in site.parts:
        raise SystemExit(f"ядро пина {pin} стоит не в site-packages: {site}")
    return site


def refusal_lines(pin: str, missing: Iterable[Ref]) -> list[str]:
    """Текст падения: что берёт хост, тег, место. Пусто — пин отдаёт всё."""
    lines = []
    for ref in missing:
        what = f"{ref.module}.{ref.name}" if ref.name else f"модуль {ref.module}"
        lines.append(f"хост берёт из ядра {what}, в пине {pin} этого нет ({ref.where})")
    return lines


def host_imports_missing(python: str, pin: str, extra: Iterable[Ref] = ()) -> tuple[list[Ref], list[str]]:
    """Обращения хостов и строки отказа для тех, которым в установленном пине нечего отдать."""
    refs = host_references()
    absent = missing_in_pin([*refs, *extra], pin_site_packages(python, pin))
    return refs, refusal_lines(pin, absent)
