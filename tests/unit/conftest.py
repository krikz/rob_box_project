"""Доли каталога tests/unit для параллельных заданий CI: ``pytest tests/unit --shard 2/4``.

Зачем. Один процесс pytest проходил каталог 16 минут (13.12.2026: 975 с из 1415 с задания «Offline Unit Tests»), и
каждый PR ждал 24 минуты. Задания GitHub идут разом: каталог делится на доли, каждая доля - своё задание
(``unit-tree-tests`` в ``.github/workflows/G-Lint Code.yml``).

Как делится:

* pytest собирает весь каталог, как при прогоне целиком; тесты чужих долей снимаются после сбора. Каждый файл
  импортируется в каждой доле, в том же порядке: что файл видит при импорте, от долей не зависит. Файл, который не
  импортируется, - отказ каждой доли.
* Доля теста считается от пути его файла (crc32), не от места файла в списке. Тесты одного файла идут в одной доле и
  в прежнем порядке. Новый или переименованный файл не сдвигает остальные файлы между долями.
* Без ключа ``--shard`` ничего не меняется.

Все доли вместе запускают каждый тест ровно один раз (tests/unit/test_unit_tree_shards.py). Что CI запускает все
доли, сверяет tests/unit/test_ci_covers_unit_dirs.py.

Правило для автора теста: файл проходит и один (``pytest путь/к/test_файлу.py``). Тест, которому нужно состояние
после теста из другого файла, в долях падает, когда эти файлы расходятся: тесты чужих долей не идут.
"""

from __future__ import annotations

import zlib

import pytest


def shard_number(path: str, total: int) -> int:
    """Номер доли файла, счёт с единицы. Зависит только от пути: сосед файла на него не влияет."""
    return zlib.crc32(path.encode("utf-8")) % total + 1


def parse_shard(text: str) -> tuple[int, int]:
    """``"2/4"`` → (2, 4). Номер вне 1..N или не число - ошибка вызова, а не доля без тестов."""
    number, slash, total = text.partition("/")
    if not (slash and number.isdecimal() and total.isdecimal()) or not 1 <= int(number) <= int(total):
        raise pytest.UsageError(f"--shard {text!r}: нужен вид K/N, где 1 <= K <= N, например 2/4")
    return int(number), int(total)


def pytest_addoption(parser: pytest.Parser) -> None:
    parser.addoption(
        "--shard",
        default=None,
        metavar="K/N",
        help="запустить долю K из N: тесты файлов, у которых crc32 пути даёт остаток K-1 от деления на N",
    )


def pytest_configure(config: pytest.Config) -> None:
    # Разбор до сбора: с опечаткой в ключе pytest не тратит время на импорт каталога.
    if config.getoption("--shard"):
        parse_shard(config.getoption("--shard"))


def pytest_report_header(config: pytest.Config) -> str | None:
    if not config.getoption("--shard"):
        return None
    number, total = parse_shard(config.getoption("--shard"))
    return f"shard: доля {number} из {total} (tests/unit/conftest.py)"


def pytest_collection_modifyitems(config: pytest.Config, items: list[pytest.Item]) -> None:
    if not config.getoption("--shard"):
        return
    number, total = parse_shard(config.getoption("--shard"))
    mine: list[pytest.Item] = []
    others: list[pytest.Item] = []
    for item in items:
        # Начало nodeid - путь файла от rootdir pytest, с прямыми косыми чертами на любой системе.
        (mine if shard_number(item.nodeid.split("::", 1)[0], total) == number else others).append(item)
    if others:
        config.hook.pytest_deselected(items=others)
    items[:] = mine
