"""Сторож версии агента (#4375): код агента изменился — версия обязана измениться.

Зачем. «F: Update Robot» (status) сравнивает версию агента на плате с версией в репозитории и так находит
плату со старым агентом. Если код меняется, а AGENT_VERSION нет, сравнение молчит. 10–11.12.2026 четыре PR
изменили role_switch.py и activation.py при версии 0.2.4.

Как работает. В host/chuangong/agent_fingerprint.json записаны версия агента и отпечаток его кода. Отпечаток —
sha256 по именам и содержимому всех *.py каталога host/chuangong/chuangong. Значение AGENT_VERSION и вид
перевода строки в отпечаток не входят. Тест сверяет запись с чекаутом.

Что делать, когда тест красный:
  1. Код изменился, версия прежняя: поднять AGENT_VERSION в host/chuangong/chuangong/__init__.py.
  2. Записать новый отпечаток: python host/chuangong/tests/test_agent_version_guard.py --write
"""

from __future__ import annotations

import hashlib
import json
import re
import shutil
import sys
from pathlib import Path

AGENT_DIR = Path(__file__).resolve().parents[1] / "chuangong"
RECORD_PATH = Path(__file__).resolve().parents[1] / "agent_fingerprint.json"
WRITE_COMMAND = "python host/chuangong/tests/test_agent_version_guard.py --write"
_VERSION_LINE = re.compile(rb'(?m)^AGENT_VERSION *= *"([^"]*)"$')
_CODE_EDIT = "\n# правка кода\n".encode("utf-8")


def _normalized(path: Path) -> bytes:
    return path.read_bytes().replace(b"\r\n", b"\n")


def agent_version(agent_dir: Path) -> str:
    found = _VERSION_LINE.search(_normalized(agent_dir / "__init__.py"))
    if found is None:
        raise AssertionError(f"в {agent_dir / '__init__.py'} нет строки AGENT_VERSION = \"...\"")
    return found.group(1).decode("utf-8")


def code_fingerprint(agent_dir: Path) -> str:
    digest = hashlib.sha256()
    for path in sorted(agent_dir.glob("*.py"), key=lambda item: item.name):
        content = _VERSION_LINE.sub(b'AGENT_VERSION = ""', _normalized(path))
        digest.update(path.name.encode("utf-8") + b"\0" + content + b"\0")
    return digest.hexdigest()


def read_record(record_path: Path) -> dict[str, str]:
    if not record_path.is_file():
        return {}
    return json.loads(record_path.read_text(encoding="utf-8"))


def verdict(record: dict[str, str], version: str, fingerprint: str) -> str | None:
    """None — запись соответствует чекауту. Иначе — что сделать."""
    same_code = record.get("code_sha256") == fingerprint
    same_version = record.get("agent_version") == version
    if same_code and same_version:
        return None
    if not same_code and same_version:
        return (
            f"Код агента chuangong изменился, а AGENT_VERSION прежний ({version}). "
            "Подними AGENT_VERSION в host/chuangong/chuangong/__init__.py, "
            f"затем запиши отпечаток: {WRITE_COMMAND}"
        )
    return f"Запись host/chuangong/agent_fingerprint.json не соответствует чекауту. Запиши отпечаток: {WRITE_COMMAND}"


def write_record(agent_dir: Path, record_path: Path) -> str | None:
    """Записать отпечаток. Отказ (текст причины), если код изменился, а версия прежняя."""
    record = read_record(record_path)
    version = agent_version(agent_dir)
    fingerprint = code_fingerprint(agent_dir)
    if record and record.get("code_sha256") != fingerprint and record.get("agent_version") == version:
        return verdict(record, version, fingerprint)
    record_path.write_text(
        json.dumps({"agent_version": version, "code_sha256": fingerprint}, indent=2) + "\n",
        encoding="utf-8",
        newline="\n",
    )
    return None


def _agent_copy(tmp_path: Path) -> Path:
    copy = tmp_path / "chuangong"
    shutil.copytree(AGENT_DIR, copy, ignore=shutil.ignore_patterns("__pycache__"))
    return copy


def _set_version(agent_dir: Path, version: str) -> None:
    init_path = agent_dir / "__init__.py"
    content = _VERSION_LINE.sub(f'AGENT_VERSION = "{version}"'.encode(), _normalized(init_path))
    init_path.write_bytes(content)


def test_record_matches_checkout() -> None:
    problem = verdict(read_record(RECORD_PATH), agent_version(AGENT_DIR), code_fingerprint(AGENT_DIR))
    assert problem is None, problem


def test_code_change_without_version_bump_is_reported(tmp_path: Path) -> None:
    agent_dir = _agent_copy(tmp_path)
    record = {"agent_version": agent_version(agent_dir), "code_sha256": code_fingerprint(agent_dir)}
    with (agent_dir / "state.py").open("ab") as source:
        source.write(_CODE_EDIT)

    problem = verdict(record, agent_version(agent_dir), code_fingerprint(agent_dir))

    assert problem is not None
    assert "AGENT_VERSION прежний" in problem
    assert WRITE_COMMAND in problem


def test_new_module_without_version_bump_is_reported(tmp_path: Path) -> None:
    agent_dir = _agent_copy(tmp_path)
    record = {"agent_version": agent_version(agent_dir), "code_sha256": code_fingerprint(agent_dir)}
    (agent_dir / "new_module.py").write_bytes(b"")

    problem = verdict(record, agent_version(agent_dir), code_fingerprint(agent_dir))

    assert problem is not None
    assert "AGENT_VERSION прежний" in problem


def test_code_change_with_version_bump_asks_only_for_new_record(tmp_path: Path) -> None:
    agent_dir = _agent_copy(tmp_path)
    record = {"agent_version": agent_version(agent_dir), "code_sha256": code_fingerprint(agent_dir)}
    with (agent_dir / "state.py").open("ab") as source:
        source.write(_CODE_EDIT)
    _set_version(agent_dir, "9.9.9")

    problem = verdict(record, agent_version(agent_dir), code_fingerprint(agent_dir))

    assert problem is not None
    assert "AGENT_VERSION прежний" not in problem
    assert WRITE_COMMAND in problem


def test_version_value_is_not_part_of_fingerprint(tmp_path: Path) -> None:
    agent_dir = _agent_copy(tmp_path)
    before = code_fingerprint(agent_dir)
    _set_version(agent_dir, "9.9.9")

    assert agent_version(agent_dir) == "9.9.9"
    assert code_fingerprint(agent_dir) == before


def test_line_endings_are_not_part_of_fingerprint(tmp_path: Path) -> None:
    agent_dir = _agent_copy(tmp_path)
    before = code_fingerprint(agent_dir)
    for path in agent_dir.glob("*.py"):
        path.write_bytes(_normalized(path).replace(b"\n", b"\r\n"))

    assert code_fingerprint(agent_dir) == before
    assert agent_version(agent_dir) == agent_version(AGENT_DIR)


def test_write_refuses_code_change_without_version_bump(tmp_path: Path) -> None:
    agent_dir = _agent_copy(tmp_path)
    record_path = tmp_path / "agent_fingerprint.json"
    assert write_record(agent_dir, record_path) is None
    first = record_path.read_bytes()
    with (agent_dir / "state.py").open("ab") as source:
        source.write(_CODE_EDIT)

    refusal = write_record(agent_dir, record_path)

    assert refusal is not None and "AGENT_VERSION прежний" in refusal
    assert record_path.read_bytes() == first


def test_write_records_code_change_after_version_bump(tmp_path: Path) -> None:
    agent_dir = _agent_copy(tmp_path)
    record_path = tmp_path / "agent_fingerprint.json"
    assert write_record(agent_dir, record_path) is None
    with (agent_dir / "state.py").open("ab") as source:
        source.write(_CODE_EDIT)
    _set_version(agent_dir, "9.9.9")

    assert write_record(agent_dir, record_path) is None

    record = read_record(record_path)
    assert record == {"agent_version": "9.9.9", "code_sha256": code_fingerprint(agent_dir)}
    assert verdict(record, agent_version(agent_dir), code_fingerprint(agent_dir)) is None


def main(arguments: list[str]) -> int:
    if arguments != ["--write"]:
        print(f"Использование: {WRITE_COMMAND}", file=sys.stderr)
        return 2
    refusal = write_record(AGENT_DIR, RECORD_PATH)
    if refusal is not None:
        print(refusal, file=sys.stderr)
        return 1
    print(f"Записано: {RECORD_PATH} (агент {agent_version(AGENT_DIR)})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
