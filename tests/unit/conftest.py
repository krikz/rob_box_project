"""Доли каталога tests/unit для параллельных заданий CI: ``pytest tests/unit --shard 2/2``.

Зачем. Один процесс pytest проходит каталог 20 минут (27.12.2026). Каталог делится на доли, каждая доля - своё задание
GitHub (``unit-tree-tests`` в ``.github/workflows/G-Lint Code.yml``) и идёт в четыре потока pytest-xdist: ``-n 4``.

Как делится:

* pytest собирает весь каталог, как при прогоне целиком; тесты чужих долей снимаются после сбора. Каждый файл
  импортируется в каждой доле, в том же порядке: что файл видит при импорте, от долей не зависит. Файл, который не
  импортируется, - отказ каждой доли.
* Доля теста считается от пути его файла (хеш пути), не от места файла в списке. Тесты одного файла идут в одной
  доле, в одном её потоке (``--dist loadfile``) и в прежнем порядке. Новый или переименованный файл не сдвигает
  остальные файлы между долями.
* Хеш делит поровну файлы, а не секунды: несколько долгих файлов в одной доле делают её вдвое дольше соседних.
  Выравнивает доли добавка ``SHARD_SALT``; подобрать её заново по журналам CI - ``scripts/ci/unit_shard_balance.py``.
* Без ключа ``--shard`` ничего не меняется.

Все доли вместе запускают каждый тест ровно один раз (tests/unit/test_unit_tree_shards.py). Что CI запускает все
доли, сверяет tests/unit/test_ci_covers_unit_dirs.py.

Правило для автора теста: файл проходит и один (``pytest путь/к/test_файлу.py``), и рядом с тремя другими сразу. Тест,
которому нужно состояние после теста из другого файла, падает, когда эти файлы расходятся по долям и потокам; порт и
путь вне ``tmp_path`` тест занимает у соседа.
"""

from __future__ import annotations

import hashlib

import pytest

#: Добавка к пути перед хешем. Подобрана 27.12.2026 по времени файлов в журналах CI (PR #7332, 1272 с тестов): в долях
#: по 636 с. С прежней было 452 и 820 с. Смена добавки перекладывает все файлы разом - менять её стоит, только когда
#: доли снова разошлись.
SHARD_SALT = "133:"


def shard_number(path: str, total: int, salt: str = SHARD_SALT) -> int:
    """Номер доли файла, счёт с единицы. Зависит только от пути и добавки: сосед файла на него не влияет.

    Хеш - sha256, а не crc32. У crc32 добавка у путей одной длины только переставляет номера долей: файлы,
    попавшие в одну долю, остаются вместе при любой добавке, и два долгих файла так не развести.
    """
    digest = hashlib.sha256((salt + path).encode("utf-8")).digest()
    return int.from_bytes(digest[:8], "big") % total + 1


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
        help="запустить долю K из N: файл относится к доле по хешу своего пути (shard_number)",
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
