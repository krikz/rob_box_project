"""Образ ``quest`` несёт все свои пакеты ``rob_box_*`` (#5559; тот же класс, что #2081, #2089, #5053).

``quest_node`` импортировал ``rob_box_supervisor.core.state`` (разбор ``/avatar/state``), а Dockerfile собирал только
``rob_box_core`` и ``rob_box_quest``. Импорт стоял внутри ``try/except``: узел не падал, состояние молча
отбрасывалось, панель режимов в шлеме оставалась без данных.

Правило: каждый пакет ``rob_box_*``, который импортирует код ``src/rob_box_quest/rob_box_quest``, попадает в образ
одним из трёх путей — сборкой colcon в самом Dockerfile (с COPY исходников), готовым из общего образа ``msgs``
(пакеты сообщений) или пакетом ядра диалога ``rob-box-dialog-core`` по пину (#4932: ``rob_box_core`` и другие
пакеты ядра — pip, той же строкой, что у voice-assistant). Для пакетов первого пути исходники названы и в
``docker/build-manifest.yaml``: иначе правка пакета не пересоберёт образ. Пакет ядра из копии ``src/`` не собирается
и в хеше исходников не стоит: копия перекрыла бы пакет пина, а её правка зря пересобирала бы образ.

Сети нет: читаются только исходники, Dockerfile и манифест.
"""

from __future__ import annotations

import ast
import re
from pathlib import Path

import yaml

from tests.unit.core_source import CORE_PACKAGES

REPO = Path(__file__).resolve().parents[3]
QUEST_SRC = REPO / "src" / "rob_box_quest" / "rob_box_quest"
QUEST_DOCKERFILE = REPO / "docker" / "sound" / "quest" / "Dockerfile"
MSGS_DOCKERFILE = REPO / "docker" / "msgs" / "Dockerfile"
MANIFEST = REPO / "docker" / "build-manifest.yaml"

OWN_PACKAGE = "rob_box_quest"
# Ядро диалога пакетом по пину (#4932) — строка pip, как в docker/sound/voice_assistant/Dockerfile.
CORE_PIN_INSTALL = re.compile(
    r'"rob-box-dialog-core @ git\+https://github\.com/krikz/rob_box_dialog_core@v[0-9][0-9A-Za-z._-]*"'
)


def _imported_project_packages() -> dict[str, str]:
    """Пакеты ``rob_box_*`` из импортов кода консоли -> файл, где встретился (для сообщения об ошибке)."""
    found: dict[str, str] = {}
    for path in sorted(QUEST_SRC.rglob("*.py")):
        tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
        for node in ast.walk(tree):
            names: list[str] = []
            if isinstance(node, ast.Import):
                names = [alias.name for alias in node.names]
            elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
                names = [node.module]
            for name in names:
                root = name.split(".")[0]
                if root.startswith("rob_box_") and root != OWN_PACKAGE:
                    found.setdefault(root, f"{path.relative_to(REPO).as_posix()}:{node.lineno}")
    return found


def _colcon_selected(dockerfile: Path) -> set[str]:
    """Пакеты из всех ``colcon build --packages-select`` Dockerfile (с продолжением строки через ``\\``)."""
    joined = re.sub(r"\\\n", " ", dockerfile.read_text(encoding="utf-8"))
    selected: set[str] = set()
    for match in re.finditer(r"--packages-select((?:\s+[a-z0-9_]+)+)", joined):
        selected.update(match.group(1).split())
    return selected


def _quest_source_paths() -> list[str]:
    services = yaml.safe_load(MANIFEST.read_text(encoding="utf-8"))
    quest = _find_service(services, "quest")
    return [path for group in quest["source_hash"]["groups"] for path in group["paths"]]


def _find_service(node: object, name: str) -> dict:
    """Запись сервиса в манифесте: ключ ``name`` со словарём, где есть ``dockerfile``."""
    if isinstance(node, dict):
        candidate = node.get(name)
        if isinstance(candidate, dict) and "dockerfile" in candidate:
            return candidate
        for value in node.values():
            try:
                return _find_service(value, name)
            except KeyError:
                continue
    elif isinstance(node, list):
        for value in node:
            try:
                return _find_service(value, name)
            except KeyError:
                continue
    raise KeyError(name)


def test_the_console_imports_what_this_test_expects_to_guard() -> None:
    """Страховка самого теста: разбор импортов находит известные зависимости, а не пустое множество."""
    imported = _imported_project_packages()
    assert {"rob_box_core", "rob_box_supervisor", "rob_box_supervisor_msgs"} <= set(imported), imported


def test_every_imported_project_package_is_in_the_image() -> None:
    built_here = _colcon_selected(QUEST_DOCKERFILE)
    from_msgs_image = _colcon_selected(MSGS_DOCKERFILE)
    dockerfile = QUEST_DOCKERFILE.read_text(encoding="utf-8")
    assert OWN_PACKAGE in built_here
    assert "COPY --from=msgs /ws/install /ws/install" in dockerfile, "пакеты сообщений приходят из образа msgs"

    for package, where in _imported_project_packages().items():
        if package in from_msgs_image:
            continue
        if package in CORE_PACKAGES:
            assert CORE_PIN_INSTALL.search(dockerfile), (
                f"{where} импортирует {package} (ядро диалога), а docker/sound/quest/Dockerfile не ставит "
                "rob-box-dialog-core по пину"
            )
            continue
        assert package in built_here, (
            f"{where} импортирует {package}, а docker/sound/quest/Dockerfile его не собирает "
            f"(--packages-select: {sorted(built_here)}) и в образе msgs его нет ({sorted(from_msgs_image)})"
        )
        assert f"COPY src/{package}/{package} /ws/src/{package}/{package}" in dockerfile, (
            f"{package} выбран в colcon, но его исходники в образ не копируются"
        )
        assert f"COPY src/{package}/package.xml" in dockerfile and f"COPY src/{package}/setup.py" in dockerfile, package


def test_sources_of_built_packages_rebuild_the_image() -> None:
    """Правка пакета, собранного в образ, меняет хэш исходников образа — иначе на роботе останется старый код."""
    source_paths = _quest_source_paths()
    from_msgs_image = _colcon_selected(MSGS_DOCKERFILE)
    for package in _imported_project_packages():
        if package in from_msgs_image or package in CORE_PACKAGES:
            continue
        assert any(path == f"src/{package}" or path.startswith(f"src/{package}/") for path in source_paths), (
            f"исходники {package} не названы в source_hash сервиса quest (docker/build-manifest.yaml): {source_paths}"
        )


def test_dialog_core_comes_from_the_pin_not_from_the_copy() -> None:
    """#4932 шаг 2: ядро в образе — пакет пина. Копия src/ не собирается, не копируется и не стоит в хеше исходников."""
    dockerfile = QUEST_DOCKERFILE.read_text(encoding="utf-8")
    assert CORE_PIN_INSTALL.search(dockerfile), "docker/sound/quest/Dockerfile не ставит rob-box-dialog-core по пину"
    built_here = _colcon_selected(QUEST_DOCKERFILE)
    source_paths = _quest_source_paths()
    for package in sorted(CORE_PACKAGES):
        assert package not in built_here, f"{package} собирается colcon'ом из копии и перекрыл бы пакет пина"
        assert f"COPY src/{package}" not in dockerfile, f"копия {package} попала в образ рядом с пакетом пина"
        assert not any(path == f"src/{package}" or path.startswith(f"src/{package}/") for path in source_paths), (
            f"копия {package} стоит в source_hash сервиса quest: её правка зря пересобирала бы образ"
        )
