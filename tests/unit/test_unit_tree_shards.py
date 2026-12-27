"""tests/unit/conftest.py: ключ ``--shard K/N`` делит каталог тестов на доли для параллельных заданий CI.

Проверяется на настоящем pytest во временном каталоге с копией conftest: доли вместе запускают каждый тест ровно один
раз, тесты одного файла идут в одной доле, каждый файл импортируется в каждой доле, ошибка сбора - отказ каждой доли,
доля без тестов - отказ, а не зелёный прогон.
"""

from __future__ import annotations

import importlib.util
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

CONFTEST = Path(__file__).resolve().with_name("conftest.py")
spec = importlib.util.spec_from_file_location("unit_tree_shards_conftest", CONFTEST)
shards = importlib.util.module_from_spec(spec)
spec.loader.exec_module(shards)

PYTEST_ARGS = ["-o", "addopts=", "-p", "no:cacheprovider"]
#: Коды pytest: тесты прошли; тест упал; сбор прерван; ошибка вызова; ни одного теста не запущено.
OK, FAILED, INTERRUPTED, USAGE, NO_TESTS = 0, 1, 2, 4, 5


# ── счёт доли ─────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize("total", [1, 2, 3, 4, 7])
def test_every_file_has_one_shard_between_one_and_total(total: int) -> None:
    files = [f"tests/unit/d{index % 5}/test_{index:03d}.py" for index in range(200)]
    numbers = [shards.shard_number(name, total) for name in files]
    assert set(numbers) <= set(range(1, total + 1))
    assert numbers == [shards.shard_number(name, total) for name in files], "доля файла не зависит от вызова"


def test_files_spread_over_the_shards() -> None:
    """Счёт, который сложил бы все файлы в одну долю, тесты не потерял бы, но доля шла бы вдвое дольше."""
    files = [f"tests/unit/d{index % 7}/test_{index:03d}.py" for index in range(400)]
    counts = [sum(shards.shard_number(name, 4) == number for name in files) for number in (1, 2, 3, 4)]
    assert sum(counts) == 400 and min(counts) >= 70 and max(counts) <= 130, counts


def test_shard_of_a_file_is_pinned() -> None:
    """Доля - от пути файла. Смена счёта или добавки перекладывает все файлы разом; делать её можно только намеренно."""
    assert shards.shard_number("tests/unit/test_ci_covers_unit_dirs.py", 2) == 1
    assert shards.shard_number("tests/unit/e2e_scripts/test_e2e_voice_test_gate1.py", 2) == 2
    assert shards.shard_number("tests/unit/e2e_scripts/test_harness_batch_11_wake_replay.py", 2) == 1


def test_two_longest_files_go_to_different_shards() -> None:
    """Добавка SHARD_SALT подобрана по времени в CI: файлы на 206 и 102 с не идут в одной доле."""
    longest = (
        "tests/unit/docker/test_main_trial_checks.py",
        "tests/unit/e2e_scripts/test_issue_4951_stt_inject_fallback.py",
    )
    for name in longest:
        assert (CONFTEST.parents[2] / name).is_file(), f"{name}: файла нет - добавку пора подбирать заново"
    assert sorted(shards.shard_number(name, 2) for name in longest) == [1, 2]
    without_salt = {shards.shard_number(name, 2, salt="") for name in longest}
    assert len(without_salt) == 1, "без добавки долгие файлы делят долю - иначе добавка не нужна"


def test_shard_key_is_parsed() -> None:
    assert shards.parse_shard("2/4") == (2, 4)
    assert shards.parse_shard("1/1") == (1, 1)
    assert shards.parse_shard("12/12") == (12, 12)


@pytest.mark.parametrize("text", ["", "2", "/4", "2/", "0/4", "5/4", "2/0", "-1/4", "a/b", "1/4/2", "1.0/4", " 1/4"])
def test_wrong_shard_key_is_refused(text: str) -> None:
    with pytest.raises(pytest.UsageError, match="--shard"):
        shards.parse_shard(text)


# ── настоящий pytest во временном каталоге ────────────────────────────────────────────────────

FILES = [f"tests/{'heavy' if index < 7 else 'light'}/test_part_{index:02d}.py" for index in range(12)]
TESTS_PER_FILE = 3


@pytest.fixture()
def tree(tmp_path: Path) -> tuple[Path, Path]:
    """Двенадцать файлов в двух каталогах, 36 тестов. Импорт файла и каждый тест пишут строку в журнал."""
    log = tmp_path / "ran.jsonl"
    body = (
        "import json, os\n"
        "import pytest\n"
        "def _note(name):\n"
        f"    with open({str(log)!r}, 'a', encoding='utf-8') as handle:\n"
        "        handle.write(json.dumps([__file__, name, os.getpid()]) + '\\n')\n"
        "_note('<import>')\n"
        "def test_first():\n"
        "    _note('first')\n"
        "@pytest.mark.parametrize('value', [1, 2])\n"
        "def test_second(value):\n"
        "    _note(f'second-{value}')\n"
    )
    for name in FILES:
        path = tmp_path / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(body, encoding="utf-8")
    shutil.copyfile(CONFTEST, tmp_path / "tests" / "conftest.py")
    return tmp_path, log


def _run(root: Path, *extra: str) -> subprocess.CompletedProcess:
    # В CI этот файл сам идёт в потоке pytest-xdist: его отметок вложенному прогону не передаём.
    env = {key: value for key, value in os.environ.items() if not key.startswith("PYTEST_")}
    env.update(PYTHONUTF8="1", PYTHONIOENCODING="utf-8")
    command = [sys.executable, "-m", "pytest", "tests", *PYTEST_ARGS, *extra]
    return subprocess.run(command, cwd=root, env=env, capture_output=True, text=True, encoding="utf-8", timeout=120)


def _log(root: Path, log: Path) -> list[tuple[str, str, int]]:
    """Строки журнала: (файл от корня дерева, имя теста или '<import>', pid)."""
    if not log.exists():
        return []
    rows = [json.loads(line) for line in log.read_text(encoding="utf-8").splitlines()]
    return [(Path(name).resolve().relative_to(root.resolve()).as_posix(), test, pid) for name, test, pid in rows]


def _ran(root: Path, log: Path) -> list[tuple[str, str, int]]:
    return [row for row in _log(root, log) if row[1] != "<import>"]


def _expected(number: int, total: int) -> set[str]:
    return {name for name in FILES if shards.shard_number(name, total) == number}


@pytest.mark.parametrize("total", [1, 3])
def test_all_shards_together_run_every_test_exactly_once(tree, total: int) -> None:
    root, log = tree
    seen = 0
    for number in range(1, total + 1):
        done = _run(root, "--shard", f"{number}/{total}")
        expected = _expected(number, total)
        assert expected, "дерево подобрано так, чтобы у каждой доли были файлы"
        assert done.returncode == OK, done.stdout + done.stderr
        assert f"shard: доля {number} из {total}" in done.stdout
        rows = _ran(root, log)[seen:]
        seen += len(rows)
        assert {name for name, _test, _pid in rows} == expected, "доля запускает файлы своего номера и только их"
        assert len({pid for _name, _test, pid in rows}) == 1
    ran = _ran(root, log)
    assert len(ran) == len(FILES) * TESTS_PER_FILE
    assert len({(name, test) for name, test, _pid in ran}) == len(ran), "каждый тест - ровно один раз"
    for name in FILES:
        assert len({pid for other, _test, pid in ran if other == name}) == 1, "тесты одного файла идут в одной доле"


def test_shard_in_threads_runs_every_test_once_and_keeps_a_file_together(tree) -> None:
    """Так доли идут в CI: потоки берут файлы целиком, тесты файла не расходятся по процессам."""
    pytest.importorskip("xdist")
    if os.name != "posix":
        pytest.skip("журнал пишут несколько процессов разом: строки целы только в POSIX")
    root, log = tree
    for number in (1, 2):
        done = _run(root, "--shard", f"{number}/2", "-n", "3", "--dist", "loadfile")
        assert done.returncode == OK, done.stdout + done.stderr
    ran = _ran(root, log)
    assert len({(name, test) for name, test, _pid in ran}) == len(ran) == len(FILES) * TESTS_PER_FILE
    for name in FILES:
        assert len({pid for other, _test, pid in ran if other == name}) == 1, "тесты одного файла идут в одном потоке"
    assert len({pid for _name, _test, pid in ran}) > 2, "тесты идут в несколько потоков"


def test_every_shard_imports_every_file(tree) -> None:
    """Что файл видит при импорте, от долей не зависит: путь в sys.path, который добавил соседний файл, на месте."""
    root, log = tree
    for number in (1, 2):
        assert _run(root, "--shard", f"{number}/2").returncode == OK
    imports = [name for name, test, _pid in _log(root, log) if test == "<import>"]
    assert sorted(imports) == sorted(FILES * 2)


def test_without_the_key_the_whole_directory_runs(tree) -> None:
    root, log = tree
    done = _run(root)
    assert done.returncode == OK, done.stdout + done.stderr
    assert "deselected" not in done.stdout and "shard:" not in done.stdout
    assert len(_ran(root, log)) == len(FILES) * TESTS_PER_FILE


def test_file_that_does_not_import_fails_every_shard_and_nothing_runs(tree) -> None:
    root, log = tree
    (root / "tests" / "light" / "test_part_11.py").write_text("import no_such_module_at_all\n", encoding="utf-8")
    for number in (1, 2, 3):
        done = _run(root, "--shard", f"{number}/3")
        assert done.returncode == INTERRUPTED, done.stdout + done.stderr
        assert "no_such_module_at_all" in done.stdout
    assert _ran(root, log) == []


def test_failing_test_fails_only_its_shard(tree) -> None:
    root, _log_path = tree
    broken = FILES[4]
    (root / broken).write_text("def test_broken():\n    assert 1 == 2\n", encoding="utf-8")
    codes = {number: _run(root, "--shard", f"{number}/3").returncode for number in (1, 2, 3)}
    assert codes.pop(shards.shard_number(broken, 3)) == FAILED
    assert set(codes.values()) == {OK}


@pytest.mark.parametrize("value, quiet", [("5/4", ()), ("a/b", ("-q",))])
def test_wrong_key_stops_pytest_before_any_file_is_imported(tree, value: str, quiet: tuple) -> None:
    """И с -q тоже: в тихом режиме pytest не печатает заголовок прогона, ключ обязан разобраться до сбора сам."""
    root, log = tree
    done = _run(root, "--shard", value, *quiet)
    assert done.returncode == USAGE, done.stdout + done.stderr
    assert "--shard" in done.stderr and "K/N" in done.stderr
    assert _log(root, log) == []


def test_shard_without_tests_is_a_failure_not_a_green_run(tree) -> None:
    root, log = tree
    total = 50
    empty = next(number for number in range(1, total + 1) if not _expected(number, total))
    done = _run(root, "--shard", f"{empty}/{total}")
    assert done.returncode == NO_TESTS, done.stdout + done.stderr
    assert _ran(root, log) == []


def test_other_selection_keys_still_apply(tree) -> None:
    root, log = tree
    done = _run(root, "--shard", "1/1", "-k", "first")
    assert done.returncode == OK, done.stdout + done.stderr
    assert {test for _name, test, _pid in _ran(root, log)} == {"first"}
