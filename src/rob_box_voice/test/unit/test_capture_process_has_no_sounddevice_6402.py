"""#6402: в процессе захвата звука нет ``sounddevice`` - иначе повторы ``audio_node`` не находят микрофон.

``audio_node`` на каждую попытку открыть захват создаёт новый ``pyaudio.PyAudio()``, чтобы PortAudio заново
перечислил устройства (#2701). PortAudio считает инициализации и строит список один раз, пока счётчик не дойдёт до
нуля; ``sounddevice`` инициализирует PortAudio при импорте и держит его до выхода процесса. С ним в процессе список
заморожен на момент импорта: после перезагрузки SoundPi 19.12.2026 узел сделал 61 попытку за 5 минут и микрофон не
нашёл, а свежий процесс в том же контейнере видел его сразу. Робот не слышал до перезапуска контейнера.

Здесь - текст исходников: от ``rob_box_voice.audio_node`` по импортам, которые исполняются при загрузке модулей,
``sounddevice`` недостижим. Узлам воспроизведения (``tts_node``, ``sound_node``) он по-прежнему нужен.
"""

from __future__ import annotations

import ast
import sys
import types
from pathlib import Path
from typing import Dict, Iterator, Optional, Set

import pytest

SRC = Path(__file__).resolve().parents[3]  # .../src
CAPTURE_NODE = "rob_box_voice.audio_node"


def _module_file(name: str) -> Optional[Path]:
    """Файл модуля в дереве ``src/<пакет>/<пакет>/...``; чужой модуль - ``None``."""
    parts = name.split(".")
    base = SRC / parts[0] / Path(*parts)
    for candidate in (base.with_suffix(".py"), base / "__init__.py"):
        if candidate.is_file():
            return candidate
    return None


def _import_time_nodes(tree: ast.AST) -> Iterator[ast.AST]:
    """Узлы, которые исполняются при импорте модуля: всё, кроме тел функций и веток ``if TYPE_CHECKING``."""
    stack = list(ast.iter_child_nodes(tree))
    while stack:
        node = stack.pop()
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)):
            continue
        if isinstance(node, ast.If) and "TYPE_CHECKING" in ast.unparse(node.test):
            stack.extend(node.orelse)
            continue
        yield node
        stack.extend(ast.iter_child_nodes(node))


def _imports(source: str, module: str, is_package: bool) -> Iterator[str]:
    """Имена, которые модуль импортирует при загрузке (относительные - развёрнуты в полные)."""
    package = module if is_package else module.rpartition(".")[0]
    for node in _import_time_nodes(ast.parse(source)):
        if isinstance(node, ast.Import):
            for alias in node.names:
                yield alias.name
        elif isinstance(node, ast.ImportFrom):
            base = node.module or ""
            if node.level:
                anchor = package.split(".")
                anchor = anchor[: len(anchor) - (node.level - 1)]
                base = ".".join(anchor + ([node.module] if node.module else []))
            yield base
            for alias in node.names:
                yield f"{base}.{alias.name}"


def _foreign_imports(start: str) -> Dict[str, str]:
    """Чужие пакеты, достижимые от ``start`` при импорте: ``{пакет: наш модуль, который его импортирует}``."""
    seen: Set[str] = set()
    foreign: Dict[str, str] = {}
    queue = [start]
    while queue:
        name = queue.pop()
        if name in seen:
            continue
        seen.add(name)
        path = _module_file(name)
        if path is None:
            continue
        parts = name.split(".")
        queue.extend(".".join(parts[:depth]) for depth in range(1, len(parts)))  # __init__ пакетов на пути
        for imported in _imports(path.read_text(encoding="utf-8"), name, path.name == "__init__.py"):
            if _module_file(imported) is not None:
                queue.append(imported)
            elif _module_file(imported.rpartition(".")[0]) is None:  # не имя из нашего модуля
                foreign.setdefault(imported.split(".")[0], name)
    return foreign


def test_capture_node_does_not_import_sounddevice():
    foreign = _foreign_imports(CAPTURE_NODE)
    assert "pyaudio" in foreign, "обход импортов не дошёл до pyaudio - тест ничего не проверяет"
    assert "sounddevice" not in foreign, (
        f"{foreign['sounddevice']} импортирует sounddevice при загрузке, а он достижим от {CAPTURE_NODE}: "
        "PortAudio в процессе захвата не завершится, и повтор открытия потока не найдёт микрофон (#6402). "
        "Импортируйте sounddevice внутри функции."
    )


def test_playback_nodes_are_seen_importing_sounddevice():
    """Обход видит ``sounddevice`` там, где он есть: иначе зелёный тест выше ничего бы не значил."""
    assert "sounddevice" in _foreign_imports("rob_box_voice.sound_node")


@pytest.mark.parametrize(
    "source, expected",
    [
        ("try:\n    import sounddevice as sd\nexcept ImportError:\n    sd = None\n", ["sounddevice"]),
        ("def late():\n    import sounddevice\n", []),
        (
            "from typing import TYPE_CHECKING\nif TYPE_CHECKING:\n    import sounddevice\n",
            ["typing", "typing.TYPE_CHECKING"],
        ),
        ("from .utils import audio_utils\n", ["pkg.utils", "pkg.utils.audio_utils"]),
        ("from . import core\n", ["pkg", "pkg.core"]),
    ],
    ids=["try-на-уровне-модуля", "в-функции", "только-для-типов", "относительный", "из-пакета"],
)
def test_walker_reads_import_time_imports(source, expected):
    assert sorted(_imports(source, "pkg.node", is_package=False)) == sorted(expected)


def _audio_utils(monkeypatch, sounddevice: Optional[types.ModuleType]):
    """``audio_utils`` с подставным ``pyaudio`` и заданным ``sounddevice`` (``None`` - не установлен)."""
    monkeypatch.setitem(sys.modules, "pyaudio", types.SimpleNamespace(PyAudio=object))
    monkeypatch.setitem(sys.modules, "sounddevice", sounddevice)  # None в sys.modules - ImportError при импорте
    path = SRC / "rob_box_voice" / "rob_box_voice" / "utils" / "audio_utils.py"
    module = types.ModuleType("audio_utils_6402")
    exec(compile(path.read_text(encoding="utf-8"), str(path), "exec"), module.__dict__)  # noqa: S102 - свой исходник
    return module


def test_playback_device_lookup_imports_sounddevice_when_called(monkeypatch):
    devices = [
        {"name": "jack", "max_output_channels": 2},
        {"name": "ReSpeaker 4 Mic Array (UAC1.0): USB Audio (hw:0,0)", "max_output_channels": 0},
        {"name": "ReSpeaker 4 Mic Array (UAC1.0): USB Audio (hw:0,0)", "max_output_channels": 2},
    ]
    fake = types.ModuleType("sounddevice")
    fake.query_devices = lambda: devices
    module = _audio_utils(monkeypatch, fake)
    assert not hasattr(module, "sd"), "sounddevice не должен жить в модуле после его загрузки"
    assert module.find_respeaker_device_sounddevice() == 2


def test_playback_device_lookup_without_sounddevice_finds_nothing(monkeypatch):
    module = _audio_utils(monkeypatch, None)
    assert module.find_respeaker_device_sounddevice() is None
