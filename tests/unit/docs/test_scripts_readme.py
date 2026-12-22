"""``scripts/README.md`` = каталоги ``scripts/``.

Зачем. Прежний список называл семь каталогов из двадцати восьми и скрипты, которых уже нет. Новый скрипт ищут в этой
таблице, поэтому у каждого каталога в ней одна строка, а файлы из столбца «С чего начать» на месте.
"""

import re
from pathlib import Path

import pytest

SCRIPTS = Path(__file__).resolve().parents[3] / "scripts"


def _rows() -> list[tuple[str, list[str]]]:
    """Строки таблицы: каталог и файлы из столбца «С чего начать»."""
    lines = (SCRIPTS / "README.md").read_text(encoding="utf-8").splitlines()
    cells = [line.strip("|").split("|") for line in lines if line.startswith("| [`")]
    return [(re.search(r"`(.+?)/`", cell[0])[1], re.findall(r"`(.+?)`", cell[-1])) for cell in cells]


def test_every_directory_has_one_row():
    table = [directory for directory, _ in _rows()]
    directories = [path.name for path in SCRIPTS.iterdir() if path.is_dir() and path.name[0] not in "._"]
    assert sorted(table) == sorted(directories), (
        "scripts/README.md: у каждого каталога должна быть одна строка.\n"
        f"Есть каталог, нет строки: {sorted(set(directories) - set(table))}\n"
        f"Есть строка, нет каталога: {sorted(set(table) - set(directories))}"
    )


@pytest.mark.parametrize(("directory", "files"), _rows())
def test_start_here_files_exist(directory, files):
    assert files, f"scripts/README.md: у {directory}/ не сказано, с чего начать"
    missing = [name for name in files if not (SCRIPTS / directory / name).is_file()]
    assert not missing, f"scripts/README.md: в scripts/{directory}/ нет {missing}"
