"""Проверки консоли площадки после выкатки (#6302): scripts/quest/site_trial_checks.py — строки 1–7 раздела 4.4
docs/runbooks/lyrical-first-trial.md одной командой.

Ошибиться скрипт может в две стороны: сказать PASS, когда консоль робота не слышит или шлюз на правилах Humble, и
сказать FAIL на норме — тогда его перестанут запускать. Поэтому суждения проверены на сыром выводе команд, снятом с
настоящих машин 21.12.2026 (набор №6), и на тех отказах, ради которых строки заведены.
"""

from __future__ import annotations

import importlib.util
import json
import re
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
SCRIPT = REPO / "scripts" / "quest" / "site_trial_checks.py"
RUNBOOK = REPO / "docs" / "runbooks" / "lyrical-first-trial.md"

_SPEC = importlib.util.spec_from_file_location("site_trial_checks", SCRIPT)
assert _SPEC is not None and _SPEC.loader is not None
checks = importlib.util.module_from_spec(_SPEC)
sys.modules[_SPEC.name] = checks  # dataclass ищет свой модуль в sys.modules
_SPEC.loader.exec_module(checks)  # type: ignore[union-attr]

# Сырой вывод с консоли и Main Pi, набор №6 (`6a99743ea`), 21.12.2026 23:5xZ.
CONSOLE_INSPECT = "localhost:5000/krikz/rob_box:quest-lyrical-dev-162145b-amd64 healthy 0\n"
RMW_CONSOLE = "0.10.9-1resolute.20261211.113911"
RMW_MAIN = "0.10.9-1resolute.20261210.231843"
ROUTER_REST = (
    '{"zid":"4d5a","metadata":null,"sessions":[{"peer":"68cc","whatami": "router"},{"peer":"cbb5","whatami":"router"}]}'
)
HEALTHZ = {
    "status": "ok",
    "sessions_active": 0,
    "server_version": "0.1.0",
    "robot": {"age_ms": 76, "supervisor_service": "ok", "dock_service": "missing", "type_mismatch": []},
    "hil": {"on": False, "world": None, "since": None},
}
HZ = "average rate: 10.029\n\tmin: 0.097s max: 0.103s std dev: 0.00121s window: 91\n"


def _hz(rate: float) -> str:
    return f"WARNING: topic does not appear to be published yet\naverage rate: {rate:.3f}\n\tmin: 0.1s window: 40\n"


def test_the_robot_of_21_12_passes_every_row() -> None:
    rows = [
        checks.judge_console(CONSOLE_INSPECT),
        checks.judge_rmw(RMW_CONSOLE, RMW_MAIN),
        checks.judge_gateway("12\n", "healthy\n", ROUTER_REST),
        checks.judge_healthz(json.dumps(HEALTHZ)),
        checks.judge_journal("0\n"),
        checks.judge_rates({topic: _hz(rate) for (topic, _l, _h), rate in zip(checks.RATE_TOPICS, (10.03, 5.0, 4.79))}),
    ]
    assert [row.verdict for row in rows] == ["PASS"] * 6, [row.line() for row in rows]
    assert [row.number for row in rows] == ["1", "2", "3", "4", "5", "6"]


@pytest.mark.parametrize(
    "inspect, reason",
    [
        ("localhost:5000/krikz/rob_box:quest-lyrical-dev-162145b-amd64 unhealthy 0", "здоровье unhealthy"),
        ("localhost:5000/krikz/rob_box:quest-lyrical-dev-162145b-amd64 healthy 3", "перезапусков 3"),
        ("localhost:5000/krikz/rob_box:quest-manual amd64 healthy 0", "ответ не по форме"),
        ("localhost:5000/krikz/rob_box:quest-test healthy 0", "тег образа"),
        ("", "контейнера"),
    ],
)
def test_console_row_fails_and_names_the_reason(inspect: str, reason: str) -> None:
    row = checks.judge_console(inspect)
    assert row.verdict == "FAIL" and reason in row.detail


def test_rmw_compares_the_author_version_not_the_build_tail() -> None:
    assert checks.upstream_version(RMW_CONSOLE) == "0.10.9"
    assert checks.judge_rmw(RMW_CONSOLE, "0.10.10-1resolute.20261220.000000").verdict == "FAIL"
    assert checks.judge_rmw("", RMW_MAIN).verdict == "FAIL"


@pytest.mark.parametrize(
    "rules, health, rest, reason",
    [
        ("0", "healthy", ROUTER_REST, "правилах Humble"),
        ("12", "unhealthy", ROUTER_REST, "здоровье unhealthy"),
        ("12", "healthy", '{"sessions":[{"whatami":"router"}]}', "соседей-роутеров 1"),
        ("grep: /tmp/zenoh_site_gateway.json5: No such file", "healthy", ROUTER_REST, "правилах Humble"),
    ],
)
def test_gateway_row_fails_on_humble_rules_bad_health_or_a_lost_link(rules, health, rest, reason) -> None:
    row = checks.judge_gateway(rules, health, rest)
    assert row.verdict == "FAIL" and reason in row.detail


@pytest.mark.parametrize(
    "robot, reason",
    [
        ({"age_ms": -1}, "робот не слышен"),
        ({"age_ms": 4200}, "робот не слышен"),
        ({"supervisor_service": "missing"}, "служба руля missing"),
        ({"type_mismatch": ["/odom"]}, "разные версии сообщений: /odom"),
    ],
)
def test_healthz_row_fails_when_the_robot_is_not_heard_or_messages_differ(robot: dict, reason: str) -> None:
    health = json.loads(json.dumps(HEALTHZ))
    health["robot"].update(robot)
    row = checks.judge_healthz(json.dumps(health))
    assert row.verdict == "FAIL" and reason in row.detail


def test_healthz_of_an_image_older_than_6464_is_a_failure_not_a_pass() -> None:
    health = json.loads(json.dumps(HEALTHZ))
    del health["robot"]["type_mismatch"]
    assert "старше #6464" in checks.judge_healthz(json.dumps(health)).detail


def test_healthz_that_is_not_the_console_answer_fails() -> None:
    assert checks.judge_healthz("<html>502 Bad Gateway</html>").verdict == "FAIL"
    assert checks.judge_healthz("").verdict == "FAIL"


def test_healthz_names_the_hil_stand_when_it_is_on() -> None:
    health = json.loads(json.dumps(HEALTHZ))
    health["hil"] = {"on": True, "world": "polygon", "since": 1797886254.1}
    row = checks.judge_healthz(json.dumps(health))
    assert row.verdict == "PASS" and "стенд HIL: polygon" in row.detail


def test_journal_row_counts_bad_lines() -> None:
    assert checks.judge_journal("0\n").verdict == "PASS"
    assert checks.judge_journal("").verdict == "PASS"  # grep -c без совпадений на некоторых сборках молчит
    assert checks.judge_journal("2\n").verdict == "FAIL"
    assert checks.judge_journal("Error: No such container").verdict == "FAIL"


def test_rates_row_takes_the_last_average_of_the_output() -> None:
    assert checks.average_rate("average rate: 3.000\naverage rate: 10.029\n") == pytest.approx(10.029)
    assert checks.average_rate("WARNING: topic does not appear to be published yet\n") is None


def test_a_ceiling_camera_at_15_hz_is_a_warning_and_a_silent_camera_is_a_failure() -> None:
    lidar, color, ceiling = (topic for topic, _l, _h in checks.RATE_TOPICS)
    unthrottled = checks.judge_rates({lidar: _hz(10.0), color: _hz(5.0), ceiling: _hz(15.1)})
    assert unthrottled.verdict == "WARN" and "прореживание" in unthrottled.detail
    silent = checks.judge_rates({lidar: _hz(10.0), color: "", ceiling: _hz(5.0)})
    assert silent.verdict == "FAIL" and "нет данных" in silent.detail
    slow_lidar = checks.judge_rates({lidar: _hz(4.0), color: _hz(5.0), ceiling: _hz(5.0)})
    assert slow_lidar.verdict == "FAIL" and "норма 9–11" in slow_lidar.detail


def test_main_reports_rows_and_exit_codes(monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]) -> None:
    rows = [checks.Row("1", "консоль", "PASS", "ок"), checks.Row("6", "данные через шлюз", "WARN", "15 Гц")]
    monkeypatch.setattr(checks, "collect", lambda site, gateway: list(rows))
    assert checks.main(["--site-ssh", "ros2@site", "--gateway-ssh", "ros2@main"]) == 0
    out = capsys.readouterr().out
    assert "[1] консоль: PASS — ок" in out and "ИТОГ: FAIL 0, WARN 1 (строки 6)" in out
    rows.append(checks.Row("4", "/healthz", "FAIL", "робот не слышен"))
    assert checks.main(["--site-ssh", "ros2@site", "--gateway-ssh", "ros2@main"]) == 1

    def no_answer(site: str, gateway: str) -> list:
        raise checks.SshError("ros2@site: нет ответа за 60 с")

    monkeypatch.setattr(checks, "collect", no_answer)
    assert checks.main(["--site-ssh", "ros2@site", "--gateway-ssh", "ros2@main"]) == 2


def test_the_norms_are_the_ones_of_the_runbook_table() -> None:
    """Числа нормы скрипта и таблицы раздела 4.4 одни: правка одного без другого — красный тест."""
    text = RUNBOOK.read_text(encoding="utf-8")
    section = text[text.index("### 4.4.") : text.index("### 4.5.")]
    assert "scripts/quest/site_trial_checks.py" in section, "раздел 4.4 не называет скрипт проверок"
    assert re.search(r"`robot\.age_ms` 0…500", section) and checks.ROBOT_AGE_MAX_MS == 500
    assert "≈10 Гц; ≈5 Гц; ≈5 Гц" in section
    assert [round((low + high) / 2) for _topic, low, high in checks.RATE_TOPICS] == [10, 5, 5]


# --- строка 7: не опрашивать таблицы, пока идут объявления (zenoh#2581) ----------------------------------------------

AGES_MAIN_AFTER_DEPLOY = "zenoh-site-gateway 410\nnav2 395\nrtabmap 3600\nbad line\nlslidar 12\n"
AGES_SITE = "rob-box-quest-site 7200\nzenoh-site-router 300000\nzenoh-site-gate 21600\nzenoh-site-watchdog 104000\n"


def test_ages_are_read_per_container_and_junk_is_skipped() -> None:
    assert checks.parse_ages(AGES_MAIN_AFTER_DEPLOY) == {
        "zenoh-site-gateway": 410,
        "nav2": 395,
        "rtabmap": 3600,
        "lslidar": 12,
    }
    assert checks.parse_ages("") == {}


def test_tables_are_not_queried_while_a_container_is_young_and_the_row_says_which() -> None:
    row = checks.judge_quiet(checks.parse_ages(AGES_MAIN_AFTER_DEPLOY + AGES_SITE))
    assert row is not None and row.number == "7" and row.verdict == "WARN"
    assert "lslidar поднят 12 с назад" in row.detail and "zenoh#2581" in row.detail and "через 588 с" in row.detail


def test_tables_are_queried_when_everything_is_older_than_the_quiet_period() -> None:
    quiet = {name: checks.QUIET_MIN_S for name in ("zenoh-site-gateway", "nav2", "rob-box-quest-site")}
    assert checks.judge_quiet(quiet) is None


def test_unknown_ages_mean_do_not_query() -> None:
    row = checks.judge_quiet({})
    assert row is not None and row.verdict == "WARN" and "не прочитан" in row.detail


def test_main_with_tables_does_not_touch_the_routers_right_after_a_deploy(
    monkeypatch: pytest.MonkeyPatch, capsys
) -> None:
    """22.12.2026 02:03Z: сверка через 7 минут после пересоздания шлюза его повесила. Теперь она не идёт вовсе."""
    monkeypatch.setattr(checks, "collect", lambda site, gateway: [checks.Row("1", "консоль", "PASS", "ок")])
    answers = {"ros2@main": AGES_MAIN_AFTER_DEPLOY, "ros2@site": AGES_SITE}
    monkeypatch.setattr(checks, "run_remote", lambda host, command, timeout=60.0: answers[host])

    def forbidden(site: str, gateway: str) -> checks.Row:
        raise AssertionError("таблицы опрошены во время объявлений")

    monkeypatch.setattr(checks, "tables_row", forbidden)
    assert checks.main(["--site-ssh", "ros2@site", "--gateway-ssh", "ros2@main", "--tables"]) == 0
    assert "[7] службы и подписки робота у площадки: WARN — не запускал" in capsys.readouterr().out

    answers["ros2@main"] = "zenoh-site-gateway 4000\nlslidar 4000\n"
    monkeypatch.setattr(
        checks, "tables_row", lambda site, gateway: checks.Row("7", "таблицы", "PASS", "нет у площадки 0")
    )
    assert checks.main(["--site-ssh", "ros2@site", "--gateway-ssh", "ros2@main", "--tables"]) == 0
    assert "[7] таблицы: PASS" in capsys.readouterr().out


def test_the_age_command_asks_the_machine_clock_not_the_pc() -> None:
    command = checks.ages_command(checks.SITE_CONTAINERS)
    assert command.startswith("now=$(date +%s);") and "{{.State.StartedAt}}" in command
    assert "--filter name=zenoh-site --filter name=rob-box-quest-site" in command


# --- на самой машине площадки и с файлом настроек ssh (шаг выкатки) ---------------------------------------------------


def test_local_site_runs_commands_through_bash_without_ssh(monkeypatch: pytest.MonkeyPatch) -> None:
    calls = []

    def fake_run(argv, **kwargs):
        calls.append(argv)
        return checks.subprocess.CompletedProcess(argv, 255, stdout="healthy\n", stderr="")

    monkeypatch.setattr(checks.subprocess, "run", fake_run)
    # Код 255 у bash — не «ssh не ответил»: это ответ самой команды.
    assert checks.run_remote(checks.LOCAL, "docker inspect x") == "healthy\n"
    assert calls == [["bash", "-c", "docker inspect x"]]
    with pytest.raises(checks.SshError):
        checks.run_remote("ros2@main", "true")


def test_main_with_site_local_and_ssh_config(monkeypatch: pytest.MonkeyPatch, capsys) -> None:
    seen = {}

    def fake_collect(site: str, gateway: str) -> list:
        seen["site"], seen["gateway"], seen["options"] = site, gateway, list(checks.SSH_OPTIONS)
        return [checks.Row("1", "консоль", "PASS", "ок")]

    monkeypatch.setattr(checks, "collect", fake_collect)
    monkeypatch.setattr(checks, "SSH_OPTIONS", list(checks.SSH_OPTIONS))
    assert checks.main(["--site-local", "--gateway-ssh", "robbox-main", "--ssh-config", "/runner/ssh_config"]) == 0
    assert seen["site"] == checks.LOCAL and seen["gateway"] == "robbox-main"
    assert seen["options"][:2] == ["-F", "/runner/ssh_config"]
    with pytest.raises(SystemExit):
        checks.main(["--site-local", "--site-ssh", "ros2@site", "--gateway-ssh", "robbox-main"])


def test_tables_row_on_the_site_machine_reads_the_site_router_without_ssh(monkeypatch: pytest.MonkeyPatch) -> None:
    calls = []

    def fake_run(argv, **kwargs):
        calls.append(argv)
        return checks.subprocess.CompletedProcess(argv, 0, stdout="подписки: нет у площадки 0\n", stderr="")

    monkeypatch.setattr(checks.subprocess, "run", fake_run)
    row = checks.tables_row(checks.LOCAL, "ros2@main")
    assert row.verdict == "PASS" and "--site-ssh" not in calls[0]
    checks.tables_row("ros2@site", "ros2@main")
    assert calls[1][-2:] == ["--site-ssh", "ros2@site"]


def test_ssh_options_of_the_deploy_runner_are_passed_to_ssh(monkeypatch: pytest.MonkeyPatch) -> None:
    """Шаг выкатки отдаёт свой $SSH_OPTS одной строкой: файл настроек и ключи — перед ключами скрипта."""
    seen = {}
    monkeypatch.setattr(checks, "SSH_OPTIONS", list(checks.SSH_OPTIONS))
    monkeypatch.setattr(
        checks, "collect", lambda site, gateway: seen.setdefault("options", list(checks.SSH_OPTIONS)) and []
    )
    options = "-F /runner/_work/_temp/robbox_ssh_config -o StrictHostKeyChecking=no -o ConnectTimeout=10"
    assert checks.main(["--site-local", "--gateway-ssh", "ros2@robbox-main", "--ssh-options", options]) == 0
    assert seen["options"][:6] == options.split()
    assert seen["options"][6:] == ["-o", "BatchMode=yes", "-o", "ConnectTimeout=15"]


def test_password_from_the_environment_goes_through_sshpass_not_the_command_line(
    monkeypatch: pytest.MonkeyPatch, capsys
) -> None:
    """Набор №9 (22.12.2026): у раннера выкатки ключа на платах нет — шаг §4.4 упал на «Permission denied». Пароль —
    из переменной окружения через `sshpass -e`; BatchMode=no раньше умолчания (ssh берёт первое значение ключа)."""
    monkeypatch.setattr(checks, "SSH_OPTIONS", list(checks.SSH_OPTIONS))
    monkeypatch.setattr(checks, "SSH_PREFIX", [])
    monkeypatch.setenv("STEP_PASSWORD", "secret-word")
    monkeypatch.setenv("SSHPASS", "прежний")  # setenv: после теста переменная вернётся как была
    calls = []

    def fake_run(argv, **kwargs):
        calls.append(argv)
        return checks.subprocess.CompletedProcess(argv, 0, stdout="ok\n", stderr="")

    def fake_collect(site: str, gateway: str) -> list:
        checks.run_remote(gateway, "docker ps")
        return [checks.Row("1", "консоль", "PASS", "ок")]

    monkeypatch.setattr(checks.subprocess, "run", fake_run)
    monkeypatch.setattr(checks, "collect", fake_collect)
    options = "-F /runner/ssh_config -o ConnectTimeout=10"
    argv = ["--site-local", "--gateway-ssh", "ros2@robbox-main", "--ssh-options", options]
    assert checks.main([*argv, "--ssh-password-env", "STEP_PASSWORD"]) == 0
    (call,) = calls
    assert call[:3] == ["sshpass", "-e", "ssh"] and "secret-word" not in " ".join(call)
    assert call.index("BatchMode=no") < call.index("BatchMode=yes")
    assert checks.os.environ["SSHPASS"] == "secret-word"

    monkeypatch.setenv("STEP_PASSWORD", "")
    assert checks.main([*argv, "--ssh-password-env", "STEP_PASSWORD"]) == 2
    assert "STEP_PASSWORD пуста" in capsys.readouterr().err



def test_healthz_is_read_inside_the_console_container() -> None:
    """У раннера выкатки своего curl может не быть; в образе консоли он есть (им ходит её healthcheck)."""
    source = SCRIPT.read_text(encoding="utf-8")
    assert 'f"docker exec {CONSOLE} curl -s --max-time 5 {HEALTHZ}"' in source
