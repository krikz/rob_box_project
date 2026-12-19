"""scripts/ci/unit_shard_balance.py: время файлов tests/unit из журналов долей CI и подбор добавки SHARD_SALT."""

from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location("unit_shard_balance", ROOT / "scripts" / "ci" / "unit_shard_balance.py")
balance = importlib.util.module_from_spec(spec)
spec.loader.exec_module(balance)

#: Журнал доли, как его отдаёт GitHub: метка времени, затем строка pytest -v. Перед шагом доли - чужой шаг.
LOG = """\
2026-12-13T06:43:40.0000000Z tests/unit/other/test_before.py::test_from_an_earlier_step PASSED [100%]
2026-12-13T06:43:56.4658168Z plugins: anyio-4.16.0, asyncio-1.5.0
2026-12-13T06:44:09.7458436Z collecting ... collected 5637 items / 4572 deselected / 1065 selected
2026-12-13T06:44:09.7459028Z
2026-12-13T06:44:10.2458436Z tests/unit/dialog/test_a.py::test_one PASSED [  0%]
2026-12-13T06:44:12.2458436Z tests/unit/dialog/test_a.py::TestGroup::test_two[case 1] PASSED [  0%]
2026-12-13T06:44:12.7458436Z tests/unit/docker/test_b.py::test_three SKIPPED (нет пакета) [  1%]
2026-12-13T06:44:22.7458436Z tests/unit/docker/test_b.py::test_four FAILED [  1%]
2026-12-13T06:44:22.9000000Z ============================= slowest 20 durations =============================
2026-12-13T06:44:22.9100000Z 10.00s call     tests/unit/docker/test_b.py::test_four
2026-12-13T06:44:23.0000000Z FAILED tests/unit/docker/test_b.py::test_four - assert 1 == 2
"""


def test_seconds_of_a_file_are_the_gaps_between_the_lines_of_its_tests() -> None:
    seconds = balance.file_seconds(LOG)
    assert set(seconds) == {"tests/unit/dialog/test_a.py", "tests/unit/docker/test_b.py"}
    # Первый тест считается от строки collected: 0,5 с; второй - от первого: 2,0 с.
    assert seconds["tests/unit/dialog/test_a.py"] == pytest.approx(2.5)
    assert seconds["tests/unit/docker/test_b.py"] == pytest.approx(10.5)


def test_lines_before_the_collection_and_the_summary_are_not_counted() -> None:
    """Строка чужого шага до сбора и строки итога (durations, FAILED …) временем теста не считаются."""
    assert "tests/unit/other/test_before.py" not in balance.file_seconds(LOG)
    assert sum(balance.file_seconds(LOG).values()) == pytest.approx(13.0)
    assert balance.file_seconds("2026-12-13T06:44:10.2Z tests/unit/x/test_a.py::test_one PASSED [  0%]\n") == {}


def test_shard_number_comes_from_the_conftest_of_the_directory() -> None:
    """Скрипт не держит второй формулы: раскладка, которую он считает, - та, что исполнит CI."""
    conftest = balance.load_conftest()
    seconds = {f"tests/unit/d/test_{index:02d}.py": 1.0 for index in range(40)}
    sums = balance.shard_sums(seconds, 4, conftest.SHARD_SALT, conftest.shard_number)
    expected = [0.0] * 4
    for path in seconds:
        expected[conftest.shard_number(path, 4) - 1] += 1.0
    assert sums == expected and sum(sums) == 40


def test_shard_sums_follow_the_given_salt() -> None:
    conftest = balance.load_conftest()
    seconds = {f"tests/unit/d/test_{index:02d}.py": float(index) for index in range(40)}
    layouts = []
    for salt in ("0:", "1:", "2:"):
        expected = [0.0] * 4
        for path, value in seconds.items():
            expected[conftest.shard_number(path, 4, salt) - 1] += value
        assert balance.shard_sums(seconds, 4, salt, conftest.shard_number) == expected
        layouts.append(expected)
    assert layouts[0] != layouts[1] != layouts[2], "добавка меняет раскладку"


def test_best_salt_splits_the_heavy_files() -> None:
    conftest = balance.load_conftest()
    seconds = {f"tests/unit/e2e/test_heavy_{index}.py": 60.0 for index in range(4)}
    seconds.update({f"tests/unit/d/test_{index:03d}.py": 0.5 for index in range(120)})
    found = balance.best_salts(seconds, 4, 200, conftest.shard_number)
    assert [worst for worst, _salt, _sums in found] == sorted(worst for worst, _salt, _sums in found)
    worst, salt, sums = found[0]
    assert sum(sums) == pytest.approx(sum(seconds.values()))
    assert worst < 60 + 60, "у лучшей добавки два долгих файла в одну долю не попадают"
    heavy_shards = {conftest.shard_number(path, 4, salt) for path in seconds if "heavy" in path}
    assert heavy_shards == {1, 2, 3, 4}


def test_report_from_saved_logs_names_the_current_split_and_the_candidates(tmp_path: Path, capsys) -> None:
    log = tmp_path / "shard.log"
    log.write_text(LOG, encoding="utf-8")
    assert balance.main(["--logs", str(log), "--total", "2", "--tries", "8"]) == 0
    out = capsys.readouterr().out
    assert "файлов 2, тестов на 13 с, поровну на 2 долей: 6 с" in out
    assert f"сейчас, добавка {balance.load_conftest().SHARD_SALT!r}" in out
    assert out.count("самая долгая") == 6, "строка текущей раскладки и пять лучших добавок"


def test_logs_without_test_lines_are_an_error(tmp_path: Path, capsys) -> None:
    log = tmp_path / "other.log"
    log.write_text("2026-12-13T06:44:10.2Z Run actions/checkout@v7\n", encoding="utf-8")
    assert balance.main(["--logs", str(log)]) == 1
    assert "нет строк тестов" in capsys.readouterr().err


def test_job_ids_and_log_files_do_not_mix() -> None:
    with pytest.raises(SystemExit):
        balance.main([])
    with pytest.raises(SystemExit):
        balance.main(["123", "--logs", "a.log"])
