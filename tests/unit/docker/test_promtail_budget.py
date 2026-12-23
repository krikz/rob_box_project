"""Журналы робота уходят на площадку сами, переживают обрыв связи и укладываются в бюджет (#5409, ADR-0180).

Замер 10.12.2026: робот отдавал площадке 2,16 МБ журналов в час; 23.12.2026 из них 42 % — статистика RTAB-Map,
строка на кадр. Без связи promtail сдавался после десяти повторов: пачка выбрасывалась через 8–9 минут, и час
обрыва терялся целиком.

Тест читает настройки promtail трёх плат как YAML и примеряет их выражения к строкам журналов. Выражения
написаны на общем подмножестве RE2 (promtail) и ``re``. Что настройки делают на живом promtail, проверено
опытом: числа — в ADR-0180.
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
ROLES = ("main", "vision", "sound")


def _text(role: str) -> str:
    return (REPO / "docker" / role / "config" / "monitoring" / "promtail-config.yaml").read_text(encoding="utf-8")


def _client(role: str) -> dict:
    clients = yaml.safe_load(_text(role))["clients"]
    assert len(clients) == 1, f"docker/{role}: два получателя удваивают трафик журналов"
    return clients[0]


def _stages(role: str, job: str) -> list[dict]:
    jobs = yaml.safe_load(_text(role))["scrape_configs"]
    return next(entry for entry in jobs if entry["job_name"] == job)["pipeline_stages"]


def _only(role: str, job: str, stage: str) -> dict:
    found = [entry[stage] for entry in _stages(role, job) if stage in entry]
    assert len(found) == 1, f"docker/{role}, {job}: ступеней {stage} — {len(found)}"
    return found[0]


def _promtail_environment(role: str) -> dict:
    compose = yaml.safe_load((REPO / "docker" / role / "docker-compose.yaml").read_text(encoding="utf-8"))
    return dict(str(entry).split("=", 1) for entry in compose["services"]["promtail"]["environment"])


@pytest.mark.parametrize("role", ROLES)
def test_outage_does_not_make_promtail_give_up(role: str) -> None:
    backoff = _client(role)["backoff_config"]

    assert backoff["max_retries"] == 0, "0 — повторять без предела; любой предел выбрасывает пачку при долгом обрыве"
    assert backoff["max_period"] == "1m", "связь вернулась — журнал должен пойти не позже чем через минуту"


@pytest.mark.parametrize("role", ROLES)
def test_every_line_names_its_robot_and_board(role: str) -> None:
    labels = _client(role)["external_labels"]
    env = (REPO / "docker" / role / ".env").read_text(encoding="utf-8")

    assert labels == {"host": f"{role}-pi", "robot": "${ROBOT_ID}"}
    assert _promtail_environment(role)["ROBOT_ID"] == "${ROBOT_ID}"
    assert re.search(r"^ROBOT_ID=\S+$", env, re.MULTILINE), f"docker/{role}/.env: без ROBOT_ID метка robot пустая"


@pytest.mark.parametrize("role", ROLES)
def test_variable_expansion_does_not_spoil_the_file(role: str) -> None:
    """``-config.expand-env=true`` подставляет переменные по всему файлу, вместе с комментариями, и съедает ``\\``."""
    text = _text(role)
    names = {name.split(":", 1)[0] for name in re.findall(r"\$\{([^}]*)\}", text)}

    assert "\\" not in text, "обратная косая черта до promtail не доходит: вместо неё пиши класс, [(] или [0-9]"
    assert names == {"LOKI_HOST", "ROBOT_ID"} == names & set(_promtail_environment(role))
    rest = re.sub(r"\$\{[^}]*\}", "", text).replace("+$)'", "")
    assert "$" not in rest, "одиночный $ подстановка примет за переменную"


@pytest.mark.parametrize("role", ROLES)
def test_rtabmap_statistics_are_thinned_by_frame_number(role: str) -> None:
    stage = _only(role, "docker", "drop")
    line = "[rtabmap-2] [INFO] [1798019282.206535875] [rtabmap.rtabmap]: rtabmap ({}): Rate=1.00s, Limit=0.000s"
    kept = [number for number in range(1, 1001) if not re.search(stage["expression"], line.format(number))]

    assert kept == [*range(1, 10), *range(100, 1001, 100)]
    assert "rtabmap_statistics" == stage["drop_counter_reason"]
    for other in (
        "[rtabmap-2] [WARN] [1.0] [rtabmap.rtabmap]: rtabmap (1234): loop closure rejected",
        "[rtabmap-2] [ERROR] [1.0] [rtabmap.rtabmap]: Did not receive data since 5 seconds!",
        "[icp_odometry-1] [WARN] [1.0] [rtabmap.icp_odometry]: Registration failed",
    ):
        assert not re.search(stage["expression"], other), other


@pytest.mark.parametrize(
    "message, shipped",
    [
        ("sshd-session[812]: Accepted publickey for ros2 from 10.1.1.1 port 50514 ssh2: ED25519 SHA256:abc", True),
        ("sshd-session[812]: Failed password for root from 10.1.1.77 port 50514 ssh2", True),
        ("sshd[812]: Invalid user admin from 10.1.1.77 port 50514", True),
        ("sshd-session[812]: Connection closed by authenticating user root 10.1.1.77 port 50514 [preauth]", True),
        ("sshd-session[812]: Connection closed by 10.1.1.77 port 50514 [preauth]", True),
        ("sudo:     ros2 : TTY=pts/0 ; PWD=/home/ros2 ; USER=root ; COMMAND=/usr/bin/apt update", True),
        ("sudo: pam_unix(sudo:session): session opened for user root(uid=0) by ros2(uid=1000)", True),
        ("sshd-session[812]: pam_unix(sshd:session): session opened for user ros2(uid=1000) by ros2(uid=0)", False),
        ("sshd-session[812]: Received disconnect from 10.1.1.1 port 50514:11: disconnected by user", False),
        ("sshd-session[812]: Disconnected from user ros2 10.1.1.1 port 50514", False),
        ("sshd[812]: Connection closed by 10.1.1.1 port 50514", False),
        ("systemd-logind[640]: New session 4711 of user ros2.", False),
        ("systemd-logind[640]: Session 4711 logged out. Waiting for processes to exit.", False),
        ("systemd-logind[640]: Removed session 4711.", False),
        ("CRON[901]: pam_unix(cron:session): session closed for user root", False),
    ],
)
def test_ssh_keeps_who_came_in_and_drops_the_session_chatter(message: str, shipped: bool) -> None:
    expression = _only("main", "system", "drop")["expression"]

    assert bool(re.search(expression, f"2026-12-23T08:12:44.123456+00:00 main {message}")) is not shipped


@pytest.mark.parametrize("role", ROLES)
def test_host_journal_keeps_its_own_time(role: str) -> None:
    """После обрыва файл читается с задержкой в часы: время строки берём из неё самой."""
    names = [next(iter(stage)) for stage in _stages(role, "system")]
    expression = _only(role, "system", "regex")["expression"]
    stamp = _only(role, "system", "timestamp")
    found = re.match(expression, "2026-12-23T08:12:44.123456+00:00 main sshd[812]: Accepted publickey")

    assert names.index("regex") < names.index("timestamp")
    assert found and found.group(stamp["source"]) == "2026-12-23T08:12:44.123456+00:00"
    assert stamp["format"] == "RFC3339Nano"
    assert not re.match(expression, "[    12.345678] usb 1-1: new high-speed USB device")


@pytest.mark.parametrize("role", ROLES)
@pytest.mark.parametrize("job, label", [("docker", "container"), ("system", "filename")])
def test_one_looping_node_cannot_eat_the_channel(role: str, job: str, label: str) -> None:
    limit = _only(role, job, "limit")
    names = [next(iter(stage)) for stage in _stages(role, job)]

    assert limit["by_label_name"] == label, "потолок общий на всех: один узел закрыл бы журнал остальным"
    assert limit["drop"] is True, "drop: false тормозит чтение, и журнал отстаёт навсегда"
    # Самый разговорчивый контейнер после отбора — до 0,5 строки в секунду. Двое суток без связи проходят целиком.
    assert limit["burst"] >= 2 * 24 * 3600 * 0.5
    assert limit["rate"] <= 20
    assert names.index("drop") < names.index("limit"), "намеренно снятые строки не должны расходовать потолок"
