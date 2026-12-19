"""Логгер rclpy: только ``.warning()`` — в rclpy Lyrical у ``RcutilsLogger`` нет ``.warn()`` (#6302).

На Humble ``warn`` — устаревший синоним ``warning``; в rclpy Lyrical (10.0.x) его убрали, и вызов
``self.get_logger().warn(...)`` бросает ``AttributeError`` ровно там, где узел хотел предупредить
(поймано тестом ``rob_box_perception/health_monitor.py`` в образе Lyrical, 19.12.2026). ``.warning`` есть
в обоих дистрибутивах, поэтому правило действует уже на develop. Здесь — текст исходников: вызов
``get_logger().warn(`` и ``.warn(`` у имени, которому в том же файле присвоен ``get_logger()``
(``log = node.get_logger()``, ``self._log = self.get_logger()``). Логгер, переданный в другой модуль
аргументом (``SileroTTSProvider(logger=...)``), страж не видит — такие места правятся по ревью.
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
# Сабмодули (src/ros2leds, src/vesc_nexus) — свои репозитории со своим CI: их правка идёт туда, а сюда — сдвиг gitlink
# (ros2leds: .warn → .warning — отдельный PR в krikz/ros2leds).
SUBMODULES = tuple(
    line.split("=", 1)[1].strip() + "/"
    for line in (ROOT / ".gitmodules").read_text(encoding="utf-8").splitlines()
    if line.strip().startswith("path")
) if (ROOT / ".gitmodules").exists() else ()
SOURCES = sorted(
    path
    for folder in ("src", "docker", "scripts", "tools")
    for path in (ROOT / folder).rglob("*.py")
    if "__pycache__" not in path.parts
    and not {"test", "tests"} & set(path.relative_to(ROOT).parts)
    and not path.relative_to(ROOT).as_posix().startswith(SUBMODULES)
)
WARN_CALL = re.compile(r"get_logger\(\)\s*\.warn\s*\(")
# log = node.get_logger()  /  self._log = self.get_logger()  /  logger: RcutilsLogger = self.get_logger()
ASSIGNED = re.compile(r"(?P<name>(?:self\.)?[A-Za-z_]\w*)\s*(?::\s*[\w.\[\]]+\s*)?=\s*[\w.()\[\]]*get_logger\(\)\s*$")
# Голос, арбитр и llm_adapter правит их хозяин одним PR после выкатки №103 (доска KEK, 19.12.2026 18:49Z).
# Пока файл в списке — страж его пропускает. Поправили файл — уберите его отсюда.
PENDING = {
    "src/rob_box_mcp_tools/rob_box_mcp_tools/llm_adapter.py",
    "src/rob_box_supervisor/rob_box_supervisor/arbiter_node.py",
    "src/rob_box_voice/rob_box_voice/audio_node.py",
    "src/rob_box_voice/rob_box_voice/command_node.py",
    "src/rob_box_voice/rob_box_voice/core/minimax_warmup.py",
    "src/rob_box_voice/rob_box_voice/core/provider_recovery.py",
    "src/rob_box_voice/rob_box_voice/core/sound_requests.py",
    "src/rob_box_voice/rob_box_voice/sound_node.py",
    "src/rob_box_voice/rob_box_voice/stt_node.py",
    "src/rob_box_voice/rob_box_voice/tts_node.py",
}


def _offenders(text: str) -> list[int]:
    lines = text.splitlines()
    names = {match.group("name") for line in lines if (match := ASSIGNED.search(line.strip()))}
    calls = [re.compile(rf"(?<![\w.]){re.escape(name)}\.warn\s*\(") for name in names]
    return [
        number
        for number, line in enumerate(lines, start=1)
        if WARN_CALL.search(line) or any(call.search(line) for call in calls)
    ]


@pytest.mark.parametrize(
    "code",
    [
        "        self.get_logger().warn(f'нет кадра {topic}')",
        "            self.node.get_logger().warn('⚠️ Интернет недоступен')",
        "    node.get_logger() .warn ('x')",
        "log = node.get_logger()\nlog.warn('x')",
        "        self._log = self.get_logger()\n        self._log.warn(f'арбитр: {why}')",
    ],
)
def test_guard_sees_warn(code):
    assert _offenders(code) == [len(code.splitlines())]


@pytest.mark.parametrize(
    "code",
    [
        "        self.get_logger().warning(f'нет кадра {topic}')",
        "        warnings.warn('deprecated', DeprecationWarning)",
        "        guard.warn(message)",
        "log = node.get_logger()\nlog.warning('x')\ncatalog.warn('y')",
    ],
)
def test_guard_leaves_other_calls_alone(code):
    assert _offenders(code) == []


def test_no_rclpy_logger_warn():
    found = []
    for path in SOURCES:
        relative = path.relative_to(ROOT).as_posix()
        if relative in PENDING:
            continue
        found += [f"{relative}:{number}" for number in _offenders(path.read_text(encoding="utf-8", errors="replace"))]
    assert found == [], (
        "у логгера rclpy вызван .warn(...) — в rclpy Lyrical его нет, узел упадёт AttributeError; "
        f"пишите .warning(...): {found}"
    )


def test_submodules_are_known():
    """Пропуск сабмодулей — по .gitmodules, а не по зашитым именам."""
    assert "src/ros2leds/" in SUBMODULES


def test_pending_files_still_exist():
    """Список отложенных не должен прятать опечатки и удалённые файлы."""
    missing = sorted(relative for relative in PENDING if not (ROOT / relative).exists())
    assert missing == [], missing
