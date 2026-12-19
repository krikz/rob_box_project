"""host/common/docker-logs: журналы контейнеров читаются после обрыва питания (issue #5384).

Обрыв питания оставляет в конце json-журнала контейнера блок нулей или оборванную запись; dockerd после включения
дописывает строки следом, и ``docker logs`` на этом месте молча останавливается. Опыт 10.12.2026 (docker 29.8.2,
журнал из 300 строк): 4096 нулей после 150-й строки — чтение целиком даёт 150 строк, ``--since`` после повреждения —
ни одной; оборванная 150-я строка — 149 и ни одной. Строки с метками времени назад чтение не ломают.

``robbox-docker-log-repair`` до старта docker оставляет в хвосте журнала только целые записи. Здесь — журналы тех
же видов, что в опыте, и юнит как текст: когда запускается и куда его кладёт ``sync_host_files.sh``.
"""

from __future__ import annotations

import configparser
import importlib.util
import json
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
SOURCE = REPO / "host" / "common" / "docker-logs"
SCRIPT = SOURCE / "robbox-docker-log-repair.py"
UNIT = SOURCE / "robbox-docker-log-repair.service"
SYNC = REPO / "scripts" / "deploy" / "sync_host_files.sh"

_spec = importlib.util.spec_from_file_location("robbox_docker_log_repair", SCRIPT)
repair = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(repair)

CONTAINER = "6f92d6caf3f1d638d02fe6afaa28aad79b3776910349ba86d3b656fa481bfdce"


def record(number: int, text: str = "") -> bytes:
    """Запись json-журнала, как её пишет docker: одна строка, поля log, stream, time."""
    stamp = f"2026-12-10T08:{number // 60 % 60:02d}:{number % 60:02d}.{number:09d}Z"
    line = {"log": f"line {number} {text}\n", "stream": "stdout", "time": stamp}
    return json.dumps(line, separators=(",", ":")).encode("utf-8")


def journal(first: int, last: int) -> bytes:
    return b"".join(record(number) + b"\n" for number in range(first, last + 1))


def numbers(path: Path) -> list:
    """Номера записей файла по порядку; падает, если в файле есть что-то кроме целых записей."""
    found = []
    for line in path.read_bytes().split(b"\n"):
        if not line:
            continue
        assert repair.record_is_whole(line), line[:80]
        found.append(int(json.loads(line)["log"].split()[1]))
    return found


@pytest.fixture
def log(tmp_path: Path) -> Path:
    directory = tmp_path / "docker" / "containers" / CONTAINER
    directory.mkdir(parents=True)
    return directory / f"{CONTAINER}-json.log"


# ── Что считается целой записью ──────────────────────────────────────────────


def test_whole_record_is_a_json_object_with_log_and_time() -> None:
    assert repair.record_is_whole(record(1))
    assert repair.record_is_whole(record(2, 'кириллица и "кавычки" {"log":'))
    assert not repair.record_is_whole(b"")
    assert not repair.record_is_whole(record(3)[:-10])  # оборвана
    assert not repair.record_is_whole(b"\x00" * 64)
    assert not repair.record_is_whole(b"\x00" * 8 + record(4))
    assert not repair.record_is_whole(b'{"stream":"stdout"}')  # целый JSON, но не запись журнала
    assert not repair.record_is_whole(b"[1, 2, 3]")
    assert not repair.record_is_whole(b'{"log":"\xff\xfe","time":"2026-12-10T08:00:00Z"}')  # не UTF-8


def test_record_glued_to_damage_is_saved() -> None:
    whole = record(151)
    assert repair.salvage(b"\x00" * 300 + whole) == whole
    assert repair.salvage(record(150)[:40] + whole) == whole
    assert repair.salvage(record(150)[:40] + record(151)[:30] + whole) == whole
    assert repair.salvage(record(150)[:40]) is None
    assert repair.salvage(b"\x00" * 4096) is None


# ── Журналы из опыта ─────────────────────────────────────────────────────────


def test_whole_journal_is_not_opened_for_writing(log: Path) -> None:
    log.write_bytes(journal(1, 300))
    log.chmod(0o444)  # запись в такой файл упала бы
    before = (log.read_bytes(), log.stat().st_mtime_ns)

    assert repair.repair_tail(str(log)) == (0, 0)

    assert (log.read_bytes(), log.stat().st_mtime_ns) == before


def test_zeros_left_by_the_power_cut_are_cut_off(log: Path) -> None:
    log.write_bytes(journal(1, 150) + b"\x00" * 4096)

    removed, dropped = repair.repair_tail(str(log))

    assert (removed, dropped) == (4096, 1)
    assert log.read_bytes() == journal(1, 150)


def test_torn_last_record_is_cut_off(log: Path) -> None:
    torn = record(150)[: len(record(150)) // 2]
    log.write_bytes(journal(1, 149) + torn)

    removed, dropped = repair.repair_tail(str(log))

    assert (removed, dropped) == (len(torn), 1)
    assert log.read_bytes() == journal(1, 149)


def test_torn_record_followed_by_zeros_is_cut_off(log: Path) -> None:
    log.write_bytes(journal(1, 149) + record(150)[:30] + b"\x00" * 2000)

    assert repair.repair_tail(str(log))[0] == 2030
    assert log.read_bytes() == journal(1, 149)


@pytest.mark.parametrize(
    "damage",
    [
        b"\x00" * 4096,  # блок нулей; первая запись после включения прилипла к нему
        b"\x00" * 300,
        record(150)[:37],  # оборванная запись без перевода строки
    ],
)
def test_records_written_after_the_power_on_are_kept(log: Path, damage: bytes) -> None:
    # Состояние из опыта: docker уже дописал строки после повреждения (плата без этого юнита).
    log.write_bytes(journal(1, 149) + damage + journal(151, 300))

    removed, dropped = repair.repair_tail(str(log))

    assert (removed, dropped) == (len(damage), 1)
    assert numbers(log) == list(range(1, 150)) + list(range(151, 301))


def test_damage_longer_than_the_window_is_found_by_a_growing_window(log: Path) -> None:
    log.write_bytes(journal(1, 150) + b"\x00" * 50_000)

    removed, _dropped = repair.repair_tail(str(log), window=512)

    assert removed == 50_000
    assert log.read_bytes() == journal(1, 150)


def test_window_that_starts_inside_a_record_does_not_take_it_for_damage(log: Path) -> None:
    content = journal(1, 5000)
    log.write_bytes(content)
    log.chmod(0o444)

    for window in (100, 777, 4096, 65_537):
        assert repair.repair_tail(str(log), window=window) == (0, 0)

    assert log.read_bytes() == content


def test_only_the_tail_is_read_so_old_damage_deep_in_the_file_stays(log: Path) -> None:
    # Повреждение из прошлого далеко от конца уходит с пересозданием контейнера; хвост при этом цел.
    content = journal(1, 100) + b"\x00" * 64 + journal(101, 5000)
    log.write_bytes(content)

    assert repair.repair_tail(str(log), window=4096) == (0, 0)
    assert log.read_bytes() == content


def test_last_record_without_the_newline_gets_it(log: Path) -> None:
    # Запись дошла до диска без перевода строки: следующая запись docker прилипла бы к ней.
    log.write_bytes(journal(1, 149) + record(150))

    assert repair.repair_tail(str(log)) == (-1, 0)

    assert log.read_bytes() == journal(1, 150)


def test_journal_of_nothing_but_damage_becomes_empty(log: Path) -> None:
    log.write_bytes(b"\x00" * 8192)

    assert repair.repair_tail(str(log), window=1024)[0] == 8192
    assert log.read_bytes() == b""


def test_empty_journal_is_left_alone(log: Path) -> None:
    log.write_bytes(b"")
    assert repair.repair_tail(str(log)) == (0, 0)


def test_dry_run_reports_and_changes_nothing(log: Path) -> None:
    content = journal(1, 150) + b"\x00" * 4096
    log.write_bytes(content)

    assert repair.repair_tail(str(log), dry_run=True) == (4096, 1)
    assert log.read_bytes() == content


def test_repair_is_idempotent(log: Path) -> None:
    log.write_bytes(journal(1, 149) + record(150)[:37] + journal(151, 300))
    repair.repair_tail(str(log))
    once = log.read_bytes()

    assert repair.repair_tail(str(log)) == (0, 0)
    assert log.read_bytes() == once


# ── Запуск целиком ───────────────────────────────────────────────────────────


def docker_tree(tmp_path: Path) -> Path:
    """Каталог данных docker с тремя контейнерами: целый журнал, повреждённый, и архивный файл рядом."""
    root = tmp_path / "docker"
    for index, content in enumerate((journal(1, 50), journal(1, 50) + b"\x00" * 1000, journal(1, 50))):
        container = f"{index:064x}"
        directory = root / "containers" / container
        directory.mkdir(parents=True)
        (directory / f"{container}-json.log").write_bytes(content)
        (directory / "config.v2.json").write_text(json.dumps({"Name": f"/service-{index}"}), encoding="utf-8")
    # Архивный журнал и посторонний файл: их не трогают, даже повреждённые.
    archived = root / "containers" / f"{2:064x}" / f"{2:064x}-json.log.1"
    archived.write_bytes(journal(1, 10) + b"\x00" * 100)
    (root / "containers" / f"{2:064x}" / "hostname").write_bytes(b"\x00\x00")
    return root


def run(arguments: list, capsys: pytest.CaptureFixture) -> str:
    assert repair.main(arguments) == 0
    return capsys.readouterr().out


def test_every_container_journal_is_checked_and_only_the_damaged_one_changes(
    tmp_path: Path, capsys: pytest.CaptureFixture
) -> None:
    root = docker_tree(tmp_path)
    archived = root / "containers" / f"{2:064x}" / f"{2:064x}-json.log.1"

    output = run(["--docker-root", str(root), "--pid-file", str(tmp_path / "docker.pid")], capsys)

    for index in range(3):
        assert (root / "containers" / f"{index:064x}" / f"{index:064x}-json.log").read_bytes() == journal(1, 50)
    assert archived.read_bytes() == journal(1, 10) + b"\x00" * 100
    assert "service-1: вырезано 1000 байт" in output
    assert "service-0" not in output and "service-2" not in output
    assert "журналов проверено: 3, с повреждённым хвостом: 1, не проверено: 0" in output


def test_docker_is_alive_only_with_a_pid_file_and_its_process(tmp_path: Path) -> None:
    process = tmp_path / "proc"
    (process / "4242").mkdir(parents=True)
    pid_file = tmp_path / "docker.pid"
    assert not repair.docker_is_running(str(pid_file), str(process))  # после обрыва питания /run пуст
    pid_file.write_text("4242\n", encoding="ascii")
    assert repair.docker_is_running(str(pid_file), str(process))
    # Файл с PID остался, процесса нет: docker не работает.
    assert not repair.docker_is_running(str(pid_file), str(tmp_path / "empty-proc"))
    pid_file.write_text("не число\n", encoding="utf-8")
    assert not repair.docker_is_running(str(pid_file), str(process))


def test_running_docker_means_hands_off(tmp_path: Path, capsys: pytest.CaptureFixture, monkeypatch) -> None:
    root = docker_tree(tmp_path)
    damaged = root / "containers" / f"{1:064x}" / f"{1:064x}-json.log"
    before = damaged.read_bytes()
    monkeypatch.setattr(repair, "docker_is_running", lambda *_arguments: True)

    output = run(["--docker-root", str(root)], capsys)

    assert "docker работает" in output
    assert damaged.read_bytes() == before


def test_named_files_of_a_stopped_container_can_be_repaired_beside_a_running_docker(
    tmp_path: Path, capsys: pytest.CaptureFixture, monkeypatch
) -> None:
    root = docker_tree(tmp_path)
    damaged = root / "containers" / f"{1:064x}" / f"{1:064x}-json.log"
    monkeypatch.setattr(repair, "docker_is_running", lambda *_arguments: True)

    output = run(["--allow-running", str(damaged)], capsys)

    assert damaged.read_bytes() == journal(1, 50)
    assert "журналов проверено: 1, с повреждённым хвостом: 1" in output


def test_missing_newline_is_reported_in_words(tmp_path: Path, capsys: pytest.CaptureFixture) -> None:
    root = docker_tree(tmp_path)
    journal_path = root / "containers" / f"{0:064x}" / f"{0:064x}-json.log"
    journal_path.write_bytes(journal(1, 49) + record(50))

    output = run(["--docker-root", str(root), "--pid-file", str(tmp_path / "docker.pid")], capsys)

    assert "service-0: дописан перевод строки" in output
    assert journal_path.read_bytes() == journal(1, 50)


def test_journal_that_cannot_be_read_does_not_stop_the_rest(
    tmp_path: Path, capsys: pytest.CaptureFixture, monkeypatch
) -> None:
    root = docker_tree(tmp_path)
    unreadable = str(root / "containers" / f"{0:064x}" / f"{0:064x}-json.log")
    real_repair = repair.repair_tail

    def repair_or_fail(path: str, **options):
        if path == unreadable:
            raise OSError(5, "Input/output error")  # карта памяти после обрыва питания
        return real_repair(path, **options)

    monkeypatch.setattr(repair, "repair_tail", repair_or_fail)

    output = run(["--docker-root", str(root), "--pid-file", str(tmp_path / "docker.pid")], capsys)

    assert "service-0: журнал не проверен" in output and "Input/output error" in output
    assert "service-1: вырезано 1000 байт" in output
    assert "журналов проверено: 2, с повреждённым хвостом: 1, не проверено: 1" in output


def test_board_without_container_directory_is_not_an_error(tmp_path: Path, capsys: pytest.CaptureFixture) -> None:
    output = run(["--docker-root", str(tmp_path / "нет"), "--pid-file", str(tmp_path / "docker.pid")], capsys)
    assert "журналов проверено: 0" in output


def test_docker_root_comes_from_the_daemon_settings(tmp_path: Path) -> None:
    settings = tmp_path / "daemon.json"
    assert repair.docker_root(str(settings)) == "/var/lib/docker"
    settings.write_text('{"insecure-registries": ["192.168.2.122:5000"]}', encoding="utf-8")
    assert repair.docker_root(str(settings)) == "/var/lib/docker"
    settings.write_text('{"data-root": "/mnt/ssd/docker"}', encoding="utf-8")
    assert repair.docker_root(str(settings)) == "/mnt/ssd/docker"
    settings.write_text("{не json", encoding="utf-8")
    assert repair.docker_root(str(settings)) == "/var/lib/docker"


def test_container_is_named_by_its_config_or_by_its_id(tmp_path: Path) -> None:
    root = docker_tree(tmp_path)
    named = root / "containers" / f"{1:064x}" / f"{1:064x}-json.log"
    assert repair.container_name(str(named)) == "service-1"
    (named.parent / "config.v2.json").write_text("{оборван", encoding="utf-8")
    assert repair.container_name(str(named)) == f"{1:064x}"[:12]


# ── Юнит и место в деплое ────────────────────────────────────────────────────


def _unit() -> configparser.ConfigParser:
    parser = configparser.ConfigParser(strict=False, interpolation=None)
    parser.optionxform = str
    parser.read(UNIT, encoding="utf-8")
    return parser


def test_unit_runs_before_every_docker_start_and_never_holds_it() -> None:
    unit = _unit()
    assert unit["Service"]["Type"] == "oneshot"
    assert unit["Unit"]["Before"].split() == ["docker.service"]
    # Перед каждым стартом docker, а не только при загрузке платы.
    assert unit["Install"]["WantedBy"] == "docker.service"
    # Только порядок: сбой починки не должен отменять старт docker.
    for section in ("Unit", "Install"):
        for key in ("Requires", "RequiredBy", "BindsTo", "PartOf", "Requisite"):
            assert key not in unit[section], f"{key}: docker стартует и без починки журналов"
    assert "docker" not in unit["Unit"].get("After", "")
    # Срок есть и он короткий: зависшая починка не держит загрузку платы.
    assert 10 <= int(unit["Service"]["TimeoutStartSec"]) <= 120


def test_unit_and_deploy_name_the_same_installed_script() -> None:
    assert _unit()["Service"]["ExecStart"] == "/usr/local/sbin/robbox-docker-log-repair"
    sync = SYNC.read_text(encoding="utf-8")
    assert 'DOCKER_LOG_SCRIPT_DST="$root/usr/local/sbin/robbox-docker-log-repair"' in sync
    assert 'DOCKER_LOG_UNIT="robbox-docker-log-repair.service"' in sync
    assert SCRIPT.read_text(encoding="utf-8").startswith("#!/usr/bin/env python3\n")


def test_script_needs_nothing_but_the_standard_library() -> None:
    """На плате скрипт идёт системным python3 до старта docker: pip-пакетов там нет."""
    allowed = {"__future__", "argparse", "json", "os", "sys", "pathlib", "typing"}
    imported = set()
    for line in SCRIPT.read_text(encoding="utf-8").splitlines():
        words = line.split()
        if line.startswith("import ") or line.startswith("from "):
            imported.add(words[1].split(".")[0])
    assert imported <= allowed, imported - allowed


@pytest.mark.parametrize("board", ["main", "vision", "sound"])
def test_containers_of_the_robot_write_json_file_journals(board: str) -> None:
    """Починка знает только формат json-file. Сменят драйвер журнала — юнит надо пересмотреть."""
    compose = yaml.safe_load((REPO / "docker" / board / "docker-compose.yaml").read_text(encoding="utf-8"))
    assert compose["x-container-logs"]["driver"] == "json-file"
