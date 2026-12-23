"""`printf … | grep -q` под pipefail не пишут: найденная строка изредка читается как ненайденная.

`grep -q` выходит на первом совпадении. Встроенные в bash `printf` и `echo` пишут построчно, и если им ещё есть
что писать, они получают SIGPIPE — код 141. С `pipefail` это код всей связки, и условие ложно именно тогда, когда
текст найден. На списке из восьми имён контейнеров так ошибалось 5 проверок из 3000, на длинном тексте — каждая.

Чем это кончалось: `ros2 topic list` в `hil.sh` (#5387), перезапуск роутера (#5453), «контейнер пропал» после
выкатки у живого контейнера, второй оверлей одного CAN-контроллера в `config.txt`, упавшие без причины тесты.

Правильно: `grep -q 'шаблон' <<<"$текст"` — трубы нет, и терять нечего.

Граница проверки. Внешняя программа слева (`docker … | grep -q`) копит вывод и пишет блоками: пока он короче
блока, запись одна и заканчивается раньше, чем grep успевает выйти. Такие места проверка не ищет.
"""

from __future__ import annotations

import re
import subprocess
from pathlib import Path, PurePosixPath

import pytest

REPO = Path(__file__).resolve().parents[3]

SHELL_SUFFIXES = {".sh", ".bash", ".yml", ".yaml"}
SHEBANG = re.compile(rb"#!.*\b(?:ba|da)?sh\b")

# Аргументы printf/echo: простые символы, экранированные, строки в одинарных и двойных кавычках (внутри них
# `|` и `;` — текст, а не конец команды).
WRITER = r"""\b(?:printf|echo)\b(?:[^|;&'"\\\n]|\\.|'[^'\n]*'|"(?:[^"\\\n]|\\.)*")*"""
QUIET_GREP = r"""\|\s*(?:\w+=\S*\s+)*[ef]?grep\s+(?:-\S+\s+)*?(?:-[A-Za-z]*q[A-Za-z]*|--quiet|--silent)(?=\s)"""
PIPE_INTO_QUIET_GREP = re.compile(WRITER + QUIET_GREP)

# `shell: bash` GitHub запускает как `bash --noprofile --norc -eo pipefail`; без `shell:` — просто `bash -e`.
PIPEFAIL = re.compile(r"\bpipefail\b|\bshell:\s*bash\b")
SOURCED = re.compile(r"""(?:^|[;&|({]|\bthen|\bdo)\s*(?:source|\.)\s+["']?([^\s"';&|)]+)""", re.MULTILINE)


def shell_code(text: str) -> str:
    """Код без комментариев; команда, перенесённая на следующую строку, склеена в одну."""
    lines = [line for line in text.splitlines() if not line.lstrip().startswith("#")]
    return re.sub(r"\\\n\s*|(?<=\|)[ \t]*\n\s*", " ", "\n".join(lines))


def violations(code: str) -> list[str]:
    return [" ".join(match.group(0).split()) for match in PIPE_INTO_QUIET_GREP.finditer(code)]


def is_shell_file(name: str, path: Path) -> bool:
    posix = PurePosixPath(name)
    if posix.suffix in SHELL_SUFFIXES or posix.name.startswith("Dockerfile"):
        return True
    if posix.suffix:
        return False
    with path.open("rb") as stream:
        return SHEBANG.match(stream.readline()) is not None


def shell_files() -> dict[str, str]:
    """Скрипты, workflow, compose и Dockerfile из git: путь → код."""
    listing = subprocess.run(["git", "ls-files", "-z"], cwd=REPO, capture_output=True, check=True, timeout=60)
    files = {}
    for name in listing.stdout.decode("utf-8").split("\0"):
        path = REPO / name
        # evidence/ — слепки прошлых прогонов, их не исполняют; path.is_file() отсекает подмодули и ссылки.
        if not name or name.startswith("evidence/") or not path.is_file():
            continue
        if is_shell_file(name, path):
            files[name] = shell_code(path.read_text(encoding="utf-8", errors="replace"))
    return files


def under_pipefail(files: dict[str, str]) -> set[str]:
    """Файлы, где включён pipefail, и библиотеки, которые такой файл подключает через source."""
    direct = {name for name, code in files.items() if PIPEFAIL.search(code)}
    sourced = {PurePosixPath(target).name for name in direct for target in SOURCED.findall(files[name])}
    return direct | {name for name in files if PurePosixPath(name).name in sourced}


@pytest.fixture(scope="module")
def files() -> dict[str, str]:
    return shell_files()


def test_no_printf_into_quiet_grep_under_pipefail(files):
    found = [f"{name}: {text}" for name in sorted(under_pipefail(files)) for text in violations(files[name])]

    assert not found, "Пишите `grep -q 'шаблон' <<<\"$текст\"` (почему — в начале этого файла):\n" + "\n".join(found)


def test_the_check_sees_scripts_workflows_and_libraries(files):
    """Пустой обход выглядел бы как чистый репозиторий."""
    checked = under_pipefail(files)

    assert {
        "scripts/ci/check_container_status.sh",
        "host/main/ensure_can_overlays.sh",
        ".github/workflows/L-E2E Voice Test.yml",
        "scripts/maintenance/robbox_aliases.sh",
    } <= checked
    assert "host/main/piboot-validate" in files


@pytest.mark.parametrize(
    "script",
    [
        """printf '%s\\n' "$names" | grep -q rtabmap""",
        """echo "$names" | grep -qxF -- "$name" && exit 0""",
        """if ! printf '%s' "$text" | LC_ALL=C grep -i -q 'a|b'; then""",
        """echo "$text" | egrep --quiet 'a'""",
        """printf '%s|%s\\n' "$a" "$b" | grep -Eq '^x'""",
        """printf '%s\\n' "$names" \\\n    | grep -q rtabmap""",
        """printf '%s\\n' "$names" |\n    grep -q rtabmap""",
    ],
)
def test_the_pipe_is_found(script):
    assert violations(shell_code(script))


@pytest.mark.parametrize(
    "script",
    [
        """grep -q rtabmap <<<"$names\"""",
        """# printf '%s\\n' "$names" | grep -q rtabmap""",
        """printf '%s\\n' "$names" | grep rtabmap""",
        """printf '%s\\n' "$names" | grep -c rtabmap""",
        """echo "нет файла" || grep -q rtabmap names.txt""",
        """echo "начали"; docker ps | grep -q rtabmap""",
        """docker ps --format '{{.Names}}' | grep -q rtabmap""",
    ],
)
def test_other_commands_are_left_alone(script):
    assert not violations(shell_code(script))


def test_pipefail_reaches_sourced_libraries():
    files = {
        "a/run.sh": 'set -euo pipefail\nsource "$DIR/lib.sh"',
        "a/lib.sh": "echo lib",
        "a/plain.sh": "set -e",
        "wf.yml": "shell: bash",
    }

    assert under_pipefail(files) == {"a/run.sh", "a/lib.sh", "wf.yml"}
