"""scripts/ci/unit_shard_balance.py: время файлов tests/unit из журналов долей CI и подбор добавки SHARD_SALT."""

from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location("unit_shard_balance", ROOT / "scripts" / "ci" / "unit_shard_balance.py")
balance = importlib.util.module_from_spec(spec)
spec.loader.exec_module(balance)

#: Журнал доли, как его отдаёт GitHub: метка времени, затем строка pytest-xdist с ключом -v. Поток печатает имя теста,
#: когда берёт его, и итог, когда кончил. Перед шагом доли - чужой шаг.
LOG = """\
2026-12-27T01:03:40.0000000Z [gw0] [100%] PASSED tests/unit/other/test_before.py::test_from_an_earlier_step
2026-12-27T01:04:04.4658168Z created: 4/4 workers
2026-12-27T01:04:09.7458436Z 4 workers [4652 items]
2026-12-27T01:04:09.7459028Z
2026-12-27T01:04:09.8000000Z tests/unit/dialog/test_a.py::test_one
2026-12-27T01:04:09.8000001Z tests/unit/docker/test_b.py::test_three
2026-12-27T01:04:10.2458436Z [gw0] [  0%] PASSED tests/unit/dialog/test_a.py::test_one
2026-12-27T01:04:10.7458436Z [gw1] [  0%] SKIPPED tests/unit/docker/test_b.py::test_three
2026-12-27T01:04:12.2458436Z [gw0] [  1%] PASSED tests/unit/dialog/test_a.py::TestGroup::test_two[case 1]
2026-12-27T01:04:20.7458436Z [gw1] [ 10%] FAILED tests/unit/docker/test_b.py::test_four
2026-12-27T01:04:22.9000000Z ============================= slowest 20 durations =============================
2026-12-27T01:04:22.9100000Z 10.00s call     tests/unit/docker/test_b.py::test_four
2026-12-27T01:04:23.0000000Z FAILED tests/unit/docker/test_b.py::test_four - assert 1 == 2
"""


def test_seconds_of_a_file_are_the_gaps_between_the_results_of_its_thread() -> None:
    seconds = balance.file_seconds(LOG)
    assert set(seconds) == {"tests/unit/dialog/test_a.py", "tests/unit/docker/test_b.py"}
    # Поток 0: первый тест - от строки «4 workers» 0,5 с, второй - от первого 2,0 с. Поток 1 считает своё: 1,0 и 10,0 с.
    assert seconds["tests/unit/dialog/test_a.py"] == pytest.approx(2.5)
    assert seconds["tests/unit/docker/test_b.py"] == pytest.approx(11.0)


def test_lines_before_the_threads_and_the_summary_are_not_counted() -> None:
    """Строка чужого шага до готовности потоков и строки итога (durations, FAILED …) временем теста не считаются."""
    assert "tests/unit/other/test_before.py" not in balance.file_seconds(LOG)
    assert sum(balance.file_seconds(LOG).values()) == pytest.approx(13.5)
    assert balance.file_seconds("2026-12-27T01:04:10.2Z [gw0] [  0%] PASSED tests/unit/x/test_a.py::test_one\n") == {}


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
    assert "файлов 2, тестов на 14 с, поровну на 2 долей: 7 с" in out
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
