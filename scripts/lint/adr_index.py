#!/usr/bin/env python3
"""Список ADR: собирает ``docs/adr/README.md`` из шапок файлов и держит порядок (ADR-0181).

В ``docs/adr`` лежит только то, что действует. Сразу под заголовком у каждого файла — статус, тема и суть::

    # ADR-0148: Код решает, LLM говорит

    > **Статус:** действует. **Тема:** Диалог и голос.
    > **Суть:** всё, что можно вычислить, решает код; модель понимает просьбу и говорит.

У статуса «частично» есть третья строка — что в тексте уже неверно::

    > **Устарело:** порядок провайдеров, его задаёт ADR-0124.

Снятое решение удаляют из ``docs/adr``, а в ``docs/adr/removed.md`` добавляют строку: что решали, почему сняли,
что вместо него и ссылка на текст в git.

    python3 scripts/lint/adr_index.py           # пересобрать README.md
    python3 scripts/lint/adr_index.py --check   # CI: ничего не писать, выйти с 1, если порядок нарушен

Проверяется: имя и номер файла, номер в заголовке, что номер не занят дважды и не взят у снятого решения, шапка,
свежесть README.md, пути ``docs/adr/<файл>.md`` и ссылки ``ADR-NNNN §X`` во всём репозитории.
"""

from __future__ import annotations

import argparse
import re
import subprocess
import sys
from collections.abc import Iterator
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
README = "README.md"
REMOVED = "removed.md"
STATUSES = ("действует", "частично", "отложено")
#: Темы в том порядке, в каком они стоят в списке.
THEMES = (
    "Как работаем",
    "Диалог и голос",
    "Музыка",
    "Люди: лицо и голос",
    "Зрение",
    "Езда и карта",
    "Шлем",
    "Платы и связь",
    "Сборка и выкатка",
    "Студия",
)
#: С этих решений начинают знакомство с проектом.
START_WITH = ("0018", "0148", "0150", "0159", "0162")
GIST_LIMIT = 180

FILE_NAME = re.compile(r"^((?:AF-)?\d{4})-[a-z0-9][a-z0-9-]*\.md$")
TITLE = re.compile(r"^# ADR-((?:AF-)?\d{4})(?:-[a-z0-9]+)?\b")
HEAD = re.compile(r"^> \*\*Статус:\*\* ([^.]+)\. \*\*Тема:\*\* ([^.]+)\.$")
GIST = re.compile(r"^> \*\*Суть:\*\* (.+)$")
OUTDATED = re.compile(r"^> \*\*Устарело:\*\* (.+)$")
#: Строка таблицы снятых: номер — в первой ячейке, после якоря.
REMOVED_ROW = re.compile(r"^\| (?:<a id=\"[^\"]*\"></a>)?((?:AF-)?\d{4}) \|")
#: До ADR-0181 один номер занимали по два-три файла: одни сняты, другие действуют. С него номер берут один раз.
FIRST_UNIQUE = 181
ADR_PATH = re.compile(r"(\S*)\badr/((?:AF-)?\d{4}-[a-z0-9-]+\.md)")
SIBLING_LINK = re.compile(r"\]\(((?:AF-)?\d{4}-[a-z0-9-]+\.md)")
#: Номер раздела: «3», «2.10», «2а», «5.5.7».
SECTION = r"\d{1,2}[a-zа-я]?(?:\.\d{1,2}[a-zа-я]?)*"
#: Раздел начинает заголовок или абзац, который открывается жирным номером: «**9.2.3 Общий динамик.**».
SECTION_HEAD = re.compile(rf"^(?:#+ +|(?:[-*] )?\*\*)(?:§ ?)?({SECTION})(?=[\s.:)]|$)")
SECTION_ITEM = re.compile(r"^ {0,3}(\d{1,2})[.)] ")
#: «ADR-0150 §5.1, §6.2–§6.3»: номер решения и все его разделы подряд.
SECTION_LINK = re.compile(rf"ADR-(\d{{4}})[)»\"'`]*\s?((?:§§? ?{SECTION}[\s,;/и–-]*)+)")


@dataclass(frozen=True)
class Adr:
    """Одно действующее решение: то, что стоит в шапке файла."""

    file: str
    number: str
    status: str
    theme: str
    gist: str
    outdated: str


def read_adr(path: Path) -> tuple[Adr | None, list[str]]:
    """Шапка файла и нарушения в ней."""
    name = FILE_NAME.match(path.name)
    if not name:
        return None, [f"{path.name}: имя файла — NNNN-слова-через-дефис.md"]
    lines = path.read_text(encoding="utf-8").splitlines()
    title = TITLE.match(lines[0] if lines else "")
    problems = []
    if not title or title.group(1) != name.group(1):
        problems.append(f"{path.name}: первая строка — «# ADR-{name.group(1)}: …»")
    head = next((match for match in map(HEAD.match, lines[:6]) if match), None)
    gist = next((match for match in map(GIST.match, lines[:8]) if match), None)
    outdated = next((match for match in map(OUTDATED.match, lines[:9]) if match), None)
    if not head or not gist:
        problems.append(f"{path.name}: под заголовком нужны строки «> **Статус:** … **Тема:** …» и «> **Суть:** …»")
        return None, problems
    status, theme = head.groups()
    if status not in STATUSES:
        problems.append(f"{path.name}: статус «{status}», а бывает: {', '.join(STATUSES)}")
    if theme not in THEMES:
        problems.append(f"{path.name}: темы «{theme}» нет в списке THEMES")
    if len(gist.group(1)) > GIST_LIMIT:
        problems.append(f"{path.name}: суть длиннее {GIST_LIMIT} знаков ({len(gist.group(1))})")
    if (status == "частично") != bool(outdated):
        problems.append(f"{path.name}: строка «> **Устарело:** …» есть у статуса «частично» и только у него")
    return Adr(path.name, name.group(1), status, theme, gist.group(1), outdated.group(1) if outdated else ""), problems


def removed_numbers(adr_dir: Path) -> set[str]:
    """Номера снятых решений: второй раз их не берут."""
    path = adr_dir / REMOVED
    if not path.exists():
        return set()
    rows = map(REMOVED_ROW.match, path.read_text(encoding="utf-8").splitlines())
    return {row.group(1) for row in rows if row}


def collect(adr_dir: Path) -> tuple[list[Adr], list[str]]:
    """Все решения каталога и все нарушения порядка в нём."""
    found, problems = [], []
    for path in sorted(adr_dir.iterdir()):
        if path.is_dir():
            problems.append(f"{path.name}/: в docs/adr только файлы")
            continue
        if path.name in (README, REMOVED):
            continue
        adr, wrong = read_adr(path)
        problems += wrong
        if adr:
            found.append(adr)
    owner: dict[str, str] = {}
    for adr in found:
        if adr.number in owner:
            problems.append(f"{adr.file}: номер {adr.number} уже занят файлом {owner[adr.number]}")
        owner.setdefault(adr.number, adr.file)
    for number in sorted(removed_numbers(adr_dir) & owner.keys()):
        if number.isdigit() and int(number) >= FIRST_UNIQUE:
            problems.append(f"{owner[number]}: номер {number} был у снятого решения, возьми следующий")
    return found, problems


def render(found: list[Adr]) -> str:
    """Текст README.md."""
    by_number = {adr.number: adr for adr in found}
    start = ", ".join(f"[{number}]({by_number[number].file})" for number in START_WITH if number in by_number)
    parts = [
        "# Решения (ADR)",
        "",
        "Здесь только то, что действует. Снятые решения — в [removed.md](removed.md): что решали, почему сняли, что",
        "вместо них и где прочитать текст.",
        "",
        "Список собирает `python3 scripts/lint/adr_index.py` из шапок файлов, руками его не правят. Как завести,",
        "поправить и снять решение — [ADR-0181](0181-adr-order.md).",
        "",
        f"**Начать отсюда:** {start}.",
    ]
    for theme in THEMES:
        rows = [adr for adr in found if adr.theme == theme]
        if not rows:
            continue
        parts += ["", f"## {theme}", "", "| № | Суть | Статус |", "|---|---|---|"]
        for adr in sorted(rows, key=lambda item: item.number):
            status = f"{adr.status}. Устарело: {adr.outdated}" if adr.outdated else adr.status
            parts.append(f"| [{adr.number}]({adr.file}) | {adr.gist} | {status} |")
    return "\n".join(parts) + "\n"


def ours(prefix: str, content: str) -> bool:
    """Путь ведёт в этот репозиторий и на сегодняшний ``develop``, а не на коммит, где файл ещё лежал."""
    if "rbt_infra" in content:
        return False
    if "://" not in prefix:
        return True
    return "krikz/rob_box_project/" in prefix and ("/blob/develop/" in prefix or "/blob/main/" in prefix)


def grep(root: Path, pattern: str) -> Iterator[tuple[str, str, str]]:
    """Строки файлов git с образцом: файл, номер строки, текст."""
    listing = subprocess.run(
        ["git", "grep", "-n", "-I", "-E", pattern],
        cwd=root,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=False,
    ).stdout
    for line in listing.splitlines():
        place, number, content = line.split(":", 2)
        yield place, number, content


def lost_paths(root: Path) -> list[str]:
    """Упоминания ``docs/adr/<файл>.md``, которых в каталоге нет. Чужие репозитории и заготовки тестов не в счёт."""
    lost = []
    for place, number, content in grep(root, r"(adr/|\]\()(AF-)?[0-9]{4}-[a-z0-9-]+\.md"):
        if place.rsplit("/", 1)[-1].startswith("test_") or place == f"docs/adr/{REMOVED}":
            continue
        names = [name for prefix, name in ADR_PATH.findall(content) if ours(prefix, content)]
        if place.startswith("docs/adr/"):
            names += SIBLING_LINK.findall(content)
        for name in names:
            if not (root / "docs/adr" / name).exists():
                lost.append(f"{place}:{number}: нет файла docs/adr/{name} — снятое решение ищи в docs/adr/{REMOVED}")
    return lost


def sections(text: str) -> set[str]:
    """Номера разделов решения. Пункт списка — тоже раздел: «§9.1» бывает и подразделом, и пунктом 1 раздела 9."""
    found: set[str] = set()
    chapter = ""
    for line in text.splitlines():
        head = SECTION_HEAD.match(line)
        item = SECTION_ITEM.match(line)
        if head:
            found.add(head.group(1))
            chapter = head.group(1) if line.startswith("#") else chapter
        elif item and chapter:
            found.add(f"{chapter}.{item.group(1)}")
    return found


def lost_sections(root: Path) -> list[str]:
    """Ссылки «ADR-NNNN §X» на раздел, которого в решении нет: его убрали или номер решения не тот."""
    known = {
        path.name[:4]: sections(path.read_text(encoding="utf-8")) for path in (root / "docs/adr").glob("[0-9]*.md")
    }
    gone = removed_numbers(root / "docs/adr")
    lost = []
    for place, number, content in grep(root, r"ADR-[0-9]{4}"):
        for link in SECTION_LINK.finditer(content):
            adr = link.group(1)
            for section in re.findall(rf"§ ?({SECTION})", link.group(2)):
                if adr in known and section not in known[adr]:
                    twin = f"; под этим номером было и снятое — docs/adr/{REMOVED}" if adr in gone else ""
                    lost.append(f"{place}:{number}: в ADR-{adr} нет раздела {section}{twin}")
    return lost


def check(root: Path) -> list[str]:
    """Все нарушения порядка: каталог, список, номера снятых, пути, разделы."""
    adr_dir = root / "docs/adr"
    found, problems = collect(adr_dir)
    readme = adr_dir / README
    if not problems and (not readme.exists() or readme.read_text(encoding="utf-8") != render(found)):
        problems.append("docs/adr/README.md отстал от файлов: python3 scripts/lint/adr_index.py")
    return problems + lost_paths(root) + lost_sections(root)


def main(argv: list[str] | None = None, root: Path = ROOT) -> int:
    parser = argparse.ArgumentParser(description="Список ADR и проверка порядка в docs/adr")
    parser.add_argument("--check", action="store_true", help="ничего не писать, выйти с 1 при нарушениях")
    args = parser.parse_args(argv)
    if not args.check:
        found, problems = collect(root / "docs/adr")
        if not problems:
            (root / "docs/adr" / README).write_text(render(found), encoding="utf-8", newline="\n")
            print(f"docs/adr/README.md: решений {len(found)}")
            return 0
    else:
        problems = check(root)
        if not problems:
            print("ADR: порядок")
            return 0
    print("\n".join(problems), file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
