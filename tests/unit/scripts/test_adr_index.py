"""scripts/lint/adr_index.py: в docs/adr только действующее, список собран из шапок, номера и пути верны (ADR-0181)."""

from __future__ import annotations

import importlib.util
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "scripts" / "lint" / "adr_index.py"
_spec = importlib.util.spec_from_file_location("adr_index", SCRIPT)
adr_index = importlib.util.module_from_spec(_spec)
sys.modules["adr_index"] = adr_index
_spec.loader.exec_module(adr_index)

VOICE = "# ADR-0150: Диалог\n\n> **Статус:** действует. **Тема:** Диалог и голос.\n> **Суть:** модель отдаёт команду.\n"
WAKE = (
    "# ADR-0065: Вейк\n\n> **Статус:** частично. **Тема:** Диалог и голос.\n"
    "> **Суть:** имена робота — одна таблица.\n> **Устарело:** таблица лежит в ядре.\n"
)
ORDER = "# ADR-0181: Порядок\n\n> **Статус:** действует. **Тема:** Как работаем.\n> **Суть:** список собирает скрипт.\n"
REMOVED = '# Снятые\n\n| № | Что решали |\n|---|---|\n| <a id="0190-old"></a>0190 | старое |\n| 0014 | карточки |\n'


@pytest.fixture
def repo(tmp_path: Path) -> Path:
    """Репозиторий с тремя решениями, списком снятых и собранным README."""
    adr_dir = tmp_path / "docs" / "adr"
    adr_dir.mkdir(parents=True)
    (adr_dir / "0150-dialog.md").write_text(VOICE, encoding="utf-8")
    (adr_dir / "0065-wake.md").write_text(WAKE, encoding="utf-8")
    (adr_dir / "0181-adr-order.md").write_text(ORDER, encoding="utf-8")
    (adr_dir / "removed.md").write_text(REMOVED, encoding="utf-8")
    subprocess.run(["git", "init", "-q"], cwd=tmp_path, check=True)
    assert adr_index.main([], root=tmp_path) == 0
    subprocess.run(["git", "add", "-A"], cwd=tmp_path, check=True)
    return tmp_path


def problems(repo: Path) -> str:
    subprocess.run(["git", "add", "-A"], cwd=repo, check=True)
    return "\n".join(adr_index.check(repo))


def write(repo: Path, name: str, text: str) -> None:
    path = repo / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")


def test_list_groups_decisions_by_theme_and_names_the_outdated_part(repo):
    readme = (repo / "docs/adr/README.md").read_text(encoding="utf-8")

    assert "## Диалог и голос" in readme
    assert "| [0150](0150-dialog.md) | модель отдаёт команду. | действует |" in readme
    assert "| частично. Устарело: таблица лежит в ядре. |" in readme
    assert readme.index("[0065]") < readme.index("| [0150]")
    assert "**Начать отсюда:** [0150](0150-dialog.md)." in readme
    assert "## Музыка" not in readme, "пустых тем в списке нет"
    assert problems(repo) == ""


def test_changed_head_makes_the_list_stale(repo):
    write(repo, "docs/adr/0150-dialog.md", VOICE.replace("отдаёт команду", "пишет текст"))

    assert "README.md отстал от файлов" in problems(repo)

    assert adr_index.main([], root=repo) == 0
    assert problems(repo) == ""


@pytest.mark.parametrize(
    "text, words",
    [
        ("# ADR-0151: Без шапки\n\nСтатус: Proposed\n", "под заголовком нужны строки"),
        (VOICE.replace("0150", "0151").replace("действует", "Proposed"), "статус «Proposed»"),
        (VOICE.replace("0150", "0151").replace("Диалог и голос", "Разное"), "темы «Разное» нет"),
        (VOICE.replace("0150", "0151").replace("команду", "команду " * 30), "суть длиннее"),
        (VOICE.replace("0150", "0151").replace("действует", "частично"), "строка «> **Устарело:** …»"),
        (VOICE, "первая строка — «# ADR-0151: …»"),
    ],
    ids=["no-head", "status", "theme", "long-gist", "partly-without-outdated", "foreign-number"],
)
def test_broken_head_is_named(repo, text, words):
    write(repo, "docs/adr/0151-new.md", text)

    assert words in problems(repo)


def test_a_number_is_taken_once(repo):
    write(repo, "docs/adr/0150-second.md", VOICE)

    assert "номер 0150 уже занят файлом 0150-dialog.md" in problems(repo)


def test_a_number_of_a_removed_decision_is_not_reused_since_0181(repo):
    write(repo, "docs/adr/0190-again.md", VOICE.replace("0150", "0190"))
    write(repo, "docs/adr/0014-again.md", VOICE.replace("0150", "0014"))

    found = problems(repo)

    assert "номер 0190 был у снятого решения" in found
    assert (
        "номер 0014" not in found
    ), "до ADR-0181 один номер занимали по несколько файлов: часть снята, часть действует"


def test_file_name_and_folders_are_checked(repo):
    write(repo, "docs/adr/notes.md", "заметка\n")
    write(repo, "docs/adr/retros/report.md", "отчёт\n")

    found = problems(repo)

    assert "notes.md: имя файла" in found
    assert "retros/: в docs/adr только файлы" in found


def test_paths_to_missing_decisions_are_found_everywhere(repo):
    write(repo, "src/node.py", "# почему так: docs/adr/0014-cards.md\n")
    write(repo, "docs/guide.md", "[живое](adr/0150-dialog.md), [снятое](adr/0014-cards.md)\n")
    write(repo, "docs/adr/0150-dialog.md", VOICE + "\n[соседнее](0014-cards.md)\n")

    found = problems(repo)

    for place in ("src/node.py:1", "docs/guide.md:1", "docs/adr/0150-dialog.md:6"):
        assert f"{place}: нет файла docs/adr/0014-cards.md" in found


def test_paths_of_other_repositories_and_of_old_commits_are_left_alone(repo):
    write(
        repo,
        "docs/guide.md",
        "https://github.com/krikz/rbt_infra/blob/main/docs/adr/0001-network.md\n"
        "https://github.com/krikz/rob_box_project/blob/a91b2aadb/docs/adr/0014-cards.md\n",
    )
    write(repo, "tests/test_names.py", "NAME = 'docs/adr/0145-x.md'\n")

    assert problems(repo) == ""


def test_links_to_missing_sections_are_found_everywhere(repo):
    write(
        repo,
        "docs/adr/0150-dialog.md",
        VOICE + "\n## 5. Действия\n\n1. Вопрос.\n\n### 5.5 Срок\n\n**5.5.3 Отказ.** Молча не бывает.\n",
    )
    write(repo, "src/node.py", "# ADR-0150 §5, §5.1 и §5.5.3; у снятого раздел не проверить: ADR-0014 §2\n")

    assert problems(repo) == "", "раздел — заголовок, пункт списка или абзац с жирным номером"

    write(repo, "src/node.py", "# срок и отказ (ADR-0150 §5.5, §18.3)\n")

    assert problems(repo) == "src/node.py:1: в ADR-0150 нет раздела 18.3"


def test_a_missing_section_may_belong_to_a_removed_decision_with_the_same_number(repo):
    write(repo, "docs/adr/0014-again.md", VOICE.replace("0150", "0014"))
    write(repo, "src/node.py", "# почему карточка одна — ADR-0014 §2\n")

    assert "в ADR-0014 нет раздела 2; под этим номером было и снятое — docs/adr/removed.md" in problems(repo)


def test_this_repository_keeps_the_order():
    assert adr_index.check(ROOT) == []
