"""Одно место вызова логгера rclpy — одна важность (стенд 15.12.2026: ``stop_navigation`` падал на остановке в пути).

rclpy (``RcutilsLogger.log``) запоминает важность за местом вызова — файл, функция, строка — и на вызов с другой
важностью с той же строки бросает ``ValueError: Logger severity cannot be changed between calls``. Код вида
``(log.warning if ok else log.info)(line)`` или ``level = log.warn if ... else log.info; level(line)`` проходит
первый вызов и падает на первой смене условия — у ``ControllerHalt`` это был halt без цели (INFO), а следующий,
с погашенной целью (WARN), уронил тул остановки. ``getattr(logger, level)(line)`` — то же самое другими словами
(22.12.2026, #5896: узел перелокализации падал на первой поправке). Здесь — текст исходников: важность выбирают
двумя строками вызова.
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
SOURCES = sorted(
    path
    for folder in ("src", "docker", "scripts")
    for path in (ROOT / folder).rglob("*.py")
    if "__pycache__" not in path.parts
)
SEVERITY = r"(?:warning|warn|info|error|debug|fatal)"
# (log.warning if условие else log.info)(...)
CALL_OF_CHOICE = re.compile(rf"\(\s*[\w.()]*\.{SEVERITY}\s+if\s+.+\s+else\s+[\w.()]*\.{SEVERITY}\s*\)\s*\(")
# level = self.get_logger().warn if условие else self.get_logger().info
CHOICE_ASSIGNED = re.compile(rf"=\s*[\w.()]*\.{SEVERITY}\s+if\s+.+\s+else\s+[\w.()]*\.{SEVERITY}\s*$")
# Логгер узла: logger, self._logger, log(), node.get_logger(). Модуль logging важность за строкой не держит.
LOGGER = r"(?!logging\b)[\w.()]*log(?:ger)?(?:\(\))?"
# getattr(node.get_logger(), level)(...); write = getattr(logger, level). Имя строкой ("info") — важность одна.
BY_NAME = rf"getattr\(\s*{LOGGER}\s*,(?!\s*[\"']\w+[\"']\s*[,)]).+\)"
CALL_BY_NAME = re.compile(rf"{BY_NAME}\s*\(")
BY_NAME_ASSIGNED = re.compile(rf"=\s*{BY_NAME}\s*$")
PATTERNS = (CALL_OF_CHOICE, CHOICE_ASSIGNED, CALL_BY_NAME, BY_NAME_ASSIGNED)


def _offenders(text: str) -> list[int]:
    return [
        number
        for number, line in enumerate(text.splitlines(), start=1)
        if any(pattern.search(line) for pattern in PATTERNS)
    ]


@pytest.mark.parametrize(
    "line",
    [
        "        (log.warning if kind == CANCEL_CONFIRMED else log.info)(line)",
        '    (log().warning if missing else log().info)(f"режим {mode}")',
        "        level = self.get_logger().warn if self._peak_ma > LIMIT else self.get_logger().info",
        "        getattr(node.get_logger(), level)(line)",
        '        getattr(self.get_logger(), "warning" if level == "warning" else "info")(line)',
        "                getattr(logger, level)(message)",
        "        write = getattr(self._logger, level)",
    ],
)
def test_guard_sees_the_pattern(line):
    assert _offenders(line) == [1]


@pytest.mark.parametrize(
    "line",
    [
        "        if kind == CANCEL_CONFIRMED:",
        "            log.warning(line)",
        "        mode = 'warning' if strict else 'info'",
        "        text = log_line if ok else other_line",
        '        self._logger = getattr(node, "logger", None) or node.get_logger()',
        '        warn = getattr(logger, "warning", None)',
        "    return [call.args[0] for call in getattr(node.get_logger(), level).call_args_list]",
        "        getattr(logging, level)(line)",
    ],
)
def test_guard_leaves_plain_code_alone(line):
    assert _offenders(line) == []


def test_no_logger_call_switches_severity_on_one_line():
    found = []
    for path in SOURCES:
        lines = _offenders(path.read_text(encoding="utf-8", errors="replace"))
        found += [f"{path.relative_to(ROOT).as_posix()}:{number}" for number in lines]
    assert found == [], (
        "важность логгера выбирается на одной строке вызова — rclpy бросит ValueError при смене условия; "
        f"разнесите на две строки (if/else): {found}"
    )
