"""``.github/workflows/README.md`` = сами workflow, команды запуска в документах - их настоящие имена и входы.

Зачем. Прежнее описание называло четыре сборки, которых давно нет, и молчало о 18 workflow из 31. Команды выкатки
в двух документах передавали вход ``branch``, которого у ``L: Deploy and Verify`` нет, и GitHub такой запуск отклонял
(HTTP 422). Поэтому тест держит два правила:

* у каждого файла ``.github/workflows/*.yml`` одна строка в таблицах README, столбец «Запуск» повторяет ключ ``on:``;
* команду ``gh workflow run`` или ``gh-workflow-dispatch.sh`` из живого документа GitHub примет: такой workflow есть и
  запускается руками, входы названы верно, обязательные не забыты, значение входа-списка - из списка.

Команды в записях о прошлом (``HISTORY`` и файлы с датой в имени) были верны тогда, их тест не читает.
"""

import re
import shlex
import subprocess
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
README = ".github/workflows/README.md"
#: Файл → его содержимое. Ключ ``on:`` PyYAML читает как ``True``.
WORKFLOWS = {
    path.name: yaml.safe_load(path.read_text(encoding="utf-8"))
    for path in sorted((ROOT / ".github/workflows").glob("*.y*ml"))
}

#: Ключи ``on:`` → слова столбца «Запуск».
TRIGGERS = {
    "pull_request": "PR",
    "push": "push",
    "schedule": "по часам",
    "workflow_dispatch": "вручную",
    "workflow_call": "вызов",
    "workflow_run": "после другого",
}
#: Решения, планы и отчёты: рассказывают, как было.
HISTORY = ("docs/adr/", "docs/design/", "docs/fixes/", "docs/plans/", "docs/reports/", "docs/research/", "evidence/")
DATED = re.compile(r"\d{4}-\d{2}-\d{2}")

FENCED = re.compile(r"^[ \t]*(`{3,}|~{3,})[^\n]*\n(.*?)^[ \t]*\1", re.MULTILINE | re.DOTALL)
INLINE = re.compile(r"`([^`]+)`")
COMMAND = re.compile(r"(?:gh workflow run|gh-workflow-dispatch\.sh)[ \t]+(\S.*)")
INPUT = re.compile(r"(\w[\w-]*)=(.*)")
#: Место, куда человек подставит своё: ``<кто>``, ``$REF``, ``...``.
PLACEHOLDER = re.compile(r"[<$…]|\.\.\.")


def _rows() -> list[tuple[str, set[str]]]:
    """Строки таблиц README: файл и слова столбца «Запуск»."""
    lines = (ROOT / README).read_text(encoding="utf-8").splitlines()
    cells = [line.strip("|").split("|") for line in lines if line.startswith("| `")]
    return [(cell[0].strip(" `"), set(cell[1].strip().split(", "))) for cell in cells]


def _commands(text: str) -> list[str]:
    """Что стоит после ``gh workflow run`` и ``gh-workflow-dispatch.sh`` в блоках кода и в обратных кавычках."""
    blocks = [block for _, block in FENCED.findall(text)]
    inline = [" ".join(code.split()) for code in INLINE.findall(FENCED.sub("", text))]
    return COMMAND.findall(re.sub(r"\s*\\\n\s*", " ", "\n".join(blocks + inline)))


def _living_commands() -> list[tuple[str, str]]:
    """Команды запуска из документов, по которым работают сейчас: документ и команда."""
    listing = subprocess.run(["git", "ls-files", "-z", "*.md"], cwd=ROOT, capture_output=True, check=True, timeout=60)
    documents = listing.stdout.decode("utf-8").strip("\0").split("\0")
    living = [name for name in documents if not name.startswith(HISTORY) and not DATED.search(name)]
    return [(name, command) for name in living for command in _commands((ROOT / name).read_text(encoding="utf-8"))]


def _launch_forms() -> dict[str, dict]:
    """Входы ручного запуска - по имени файла и по имени workflow."""
    forms = {}
    for file, workflow in WORKFLOWS.items():
        if "workflow_dispatch" in workflow[True]:
            forms[file] = forms[workflow["name"]] = (workflow[True]["workflow_dispatch"] or {}).get("inputs", {})
    return forms


def _refusal(command: str) -> list[str]:
    """За что GitHub отклонит запуск; пустой список - примет."""
    name, *rest = shlex.split(command, comments=True)
    if PLACEHOLDER.search(name):
        return []
    inputs = _launch_forms().get(name)
    if inputs is None:
        return [f"нет workflow «{name}», который запускают руками"]
    given = dict(match.groups() for match in map(INPUT.fullmatch, rest) if match)
    required = {key for key, spec in inputs.items() if spec.get("required") and "default" not in spec}
    problems = [f"нет входа «{key}»" for key in given.keys() - inputs.keys()]
    problems += [f"не назван обязательный вход «{key}»" for key in required - given.keys()]
    for key in given.keys() & inputs.keys():
        options = inputs[key].get("options", [given[key]])
        if given[key] not in options and not PLACEHOLDER.search(given[key]):
            problems.append(f"вход «{key}»: «{given[key]}» нет в списке {options}")
    return sorted(problems)


def test_every_workflow_has_one_row():
    rows = [file for file, _ in _rows()]
    assert sorted(rows) == sorted(WORKFLOWS), (
        f"{README}: у каждого workflow должна быть одна строка.\n"
        f"Есть файл, нет строки: {sorted(set(WORKFLOWS) - set(rows))}\n"
        f"Есть строка, нет файла: {sorted(set(rows) - set(WORKFLOWS))}"
    )


@pytest.mark.parametrize("file", WORKFLOWS)
def test_launch_column(file):
    triggers = set(WORKFLOWS[file][True])
    unknown = sorted(triggers - set(TRIGGERS))
    assert not unknown, f"{file}: для {unknown} нет слова - добавь его в TRIGGERS и объясни в {README}"
    assert dict(_rows()).get(file) == {TRIGGERS[trigger] for trigger in triggers}, f"{README}: «Запуск» у {file}"


def test_parser_sees_wrapped_commands():
    """Перенос строки, отступ блока и команда посреди абзаца не прячут её от проверки."""
    text = """\
Сборка: `gh workflow run a.yml
--ref develop`, а просто `gh workflow run` - не команда.

  ```bash
  gh workflow run "L: B" --ref develop \\
    -f one=1
  ```
"""
    assert _commands(text) == ['"L: B" --ref develop -f one=1', "a.yml --ref develop"]


def test_documented_commands_are_accepted():
    commands = _living_commands()
    assert README in dict(commands), "разбор документов не нашёл команд даже в README"
    refused = [f"{name}: {command}: {why}" for name, command in commands for why in _refusal(command)]
    assert not refused, "GitHub отклонит запуск:\n" + "\n".join(refused)
