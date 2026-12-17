"""Тесты scripts/ci/check_container_logs.py (шаг «[<Pi>] Check Container Logs»).

SSH подменяется функцией-раннером: тест видит, какие команды уходят на Pi, и
отдаёт заранее заданные «логи». Фильтры critical/warning — настоящие, из
deployment_issue_dedup.py (тот же модуль, что использует скрипт).
"""

from __future__ import annotations

import importlib.util
import json
from datetime import datetime, timedelta, timezone
from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[1] / "check_container_logs.py"
_spec = importlib.util.spec_from_file_location("check_container_logs", SCRIPT)
MODULE = importlib.util.module_from_spec(_spec)
assert _spec is not None and _spec.loader is not None
_spec.loader.exec_module(MODULE)


class FakePi:
    def __init__(
        self,
        containers: dict[str, str],
        ps_rc: int = 0,
        log_rc: int = 0,
        inspect: dict[str, str] | None = None,
        inspect_rc: int = 0,
    ):
        self.containers = containers
        self.ps_rc = ps_rc
        self.log_rc = log_rc
        # None — граница текущего запуска не задана: inspect «не сработал».
        self.inspect = inspect
        self.inspect_rc = inspect_rc
        self.commands: list[str] = []

    def __call__(self, command: str) -> tuple[int, str]:
        self.commands.append(command)
        if "docker compose ps" in command:
            # compose v2 печатает JSON-lines
            return self.ps_rc, "\n".join(json.dumps({"Name": n, "State": "running"}) for n in self.containers)
        if "docker inspect" in command:
            if self.inspect is None or self.inspect_rc != 0:
                return self.inspect_rc or 1, "inspect failed"
            for name, answer in self.inspect.items():
                if command.endswith(f" {name}"):
                    return 0, answer
            return 1, "no such container"
        for name, logs in self.containers.items():
            if f" {name} " in command + " ":
                return self.log_rc, logs
        return 1, ""


def run(containers, scope="sound", **kw):
    pi = FakePi(containers, **kw)
    result = MODULE.check_logs(pi, scope=scope, environment="staging", compose_dir="~/rob_box_project/docker/" + scope)
    return pi, result


def test_clean_logs_give_no_findings():
    pi, result = run({"voice-assistant": "[INFO] stt_node ready\n[INFO] tts_node ready"})
    assert result["critical"] == 0 and result["warning"] == 0
    assert result["findings"] == [] and result["report"] == []
    assert any(cmd.startswith("cd ~/rob_box_project/docker/sound && docker compose ps") for cmd in pi.commands)


def test_critical_line_is_reported_with_init_context_and_finding_schema():
    logs = "boot line 1\n[ERROR] scsynth crashed: segfault in audio thread\nlast line"
    _, result = run({"supercollider": logs})
    assert result["critical"] == 1
    finding = result["findings"][0]
    assert finding == {
        "environment": "staging",
        "scope": "sound",
        "container": "supercollider",
        "kind": "critical_log",
        "severity": "critical",
        "summary": "Critical log pattern detected",
        "raw_text": "[ERROR] scsynth crashed: segfault in audio thread",
    }
    report = "\n".join(result["report"])
    assert "=== supercollider CRITICAL ERRORS ===" in report
    assert "=== supercollider INITIALIZATION CONTEXT ===" in report


def test_warning_counted_separately_and_scope_exclusions_apply():
    hp = "[WARN] HPFONOFF: write_parameter вернул False (устройство занято?). Используется дефолт firmware."
    _, sound = run({"voice-assistant": hp}, scope="sound")
    assert sound["warning"] == 0  # правило живёт в scope sound (ADR-0159)

    _, vision = run({"voice-assistant": hp}, scope="vision")
    assert vision["warning"] == 1 and vision["findings"][0]["kind"] == "warning_log"


def test_healthy_cadvisor_info_klog_line_does_not_give_critical_finding():
    # Issue #3664 п.1: на каждом деплое три cadvisor (Vision/Sound/Main) давали critical
    # из-за INFO-строки klog; контейнеры при этом здоровы -> deploy-issue быть не должно.
    gce = (
        "I1019 20:55:15.630362       1 gce.go:45] Error while reading product_name: "
        "open /sys/class/dmi/id/product_name: no such file or directory"
    )
    for scope, name in (("vision", "cadvisor-vision"), ("sound", "cadvisor-sound"), ("main", "cadvisor")):
        started = "I1019 20:55:14.000000       1 main.go:1] started"
        _, result = run({name: "\n".join([started, gce])}, scope=scope)
        assert result["critical"] == 0, scope
        assert result["warning"] == 0 and result["findings"] == [], scope


def test_cadvisor_blind_on_docker29_is_critical_again_after_3664_fix():
    # Issue #3664 п.2 вылечен (cadvisor v0.60.6, #4336): понижение снято, рецидив слепоты
    # (containerd snapshotter не распознан) снова critical и заводит deploy-issue.
    layer = (
        "E1019 20:59:21.591612       1 manager.go:1116] Failed to create existing container: "
        "/system.slice/docker-782c.scope: failed to identify the read-write layer ID for container "
        '"782c". - open /rootfs/var/lib/docker/image/overlayfs/layerdb/mounts/782c/mount-id: '
        "no such file or directory"
    )
    _, result = run({"cadvisor-sound": layer}, scope="sound")
    assert result["critical"] == 1
    assert result["findings"][0]["severity"] == "critical"


def test_real_error_next_to_cadvisor_noise_is_still_critical():
    gce = "I1019 20:55:15.630362       1 gce.go:45] Error while reading product_name: no such file or directory"
    real = "E1019 21:00:01.000000       1 manager.go:77] Failed to start container manager: cannot mount cgroup"
    _, result = run({"cadvisor": "\n".join([gce, real])}, scope="main")
    assert result["critical"] == 1
    assert result["findings"][0]["raw_text"] == real


def test_logs_are_fetched_head_and_tail_per_container():
    # inspect не сработал → прежнее поведение: полный лог, по два вызова на контейнер.
    pi, _ = run({"a": "ok", "b": "ok"})
    logs_cmds = [c for c in pi.commands if "docker logs" in c]
    assert sum("--tail 10000" in c and "head -50" in c for c in logs_cmds) == 2
    assert sum("--tail 150" in c for c in logs_cmds) == 2
    assert all("--since" not in c for c in logs_cmds)


STARTED_AT = "2026-11-22T19:25:10.042849631Z"
OLD_ERROR = "[ERROR] oak_frame_watchdog: кадр старше порога — выходим, контейнер перезапустится"
NEW_ERROR = "[ERROR] scsynth crashed: segfault in audio thread"


def test_error_before_start_is_recovered_not_critical(capsys):
    """(а) Ошибка только до StartedAt, RestartCount=1 → не красит, но видна в сводке."""
    full = f"{OLD_ERROR}\n[INFO] контейнер перезапустился"
    pi = FakePi(
        {"oak-d": full},
        inspect={"oak-d": f"{STARTED_AT} 1"},
    )

    def runner(command: str) -> tuple[int, str]:
        if "docker logs" in command and "--since" in command:
            pi.commands.append(command)
            return 0, "[INFO] контейнер перезапустился"
        return pi(command)

    result = MODULE.check_logs(runner, scope="vision", environment="staging", compose_dir="x")
    report = "\n".join(result["report"])

    assert result["critical"] == 0 and result["warning"] == 0 and result["findings"] == []
    assert f"=== oak-d RECOVERED BEFORE START (RestartCount=1, StartedAt={STARTED_AT}) ===" in report
    assert OLD_ERROR in report
    assert any(f"--since {STARTED_AT}" in c for c in pi.commands)
    assert "CRITICAL errors found" not in capsys.readouterr().out


def test_error_after_start_stays_critical():
    """(б) Ошибка после StartedAt — critical, как раньше."""
    pi = FakePi({"oak-d": NEW_ERROR}, inspect={"oak-d": f"{STARTED_AT} 1"})
    result = MODULE.check_logs(pi, scope="vision", environment="staging", compose_dir="x")

    assert result["critical"] == 1
    assert result["findings"][0]["raw_text"] == NEW_ERROR
    assert "RECOVERED BEFORE START" not in "\n".join(result["report"])
    assert any(f"--since {STARTED_AT}" in c for c in pi.commands)


def test_inspect_failure_warns_and_keeps_old_behavior(capsys):
    """(в) docker inspect вернул код != 0 → предупреждение и находка считается."""
    pi = FakePi({"oak-d": OLD_ERROR}, inspect_rc=1)
    result = MODULE.check_logs(pi, scope="vision", environment="staging", compose_dir="x")
    out = capsys.readouterr().out

    assert "::warning title=Logs window unavailable::oak-d:" in out
    assert result["critical"] == 1
    assert result["findings"][0]["raw_text"] == OLD_ERROR
    assert all("--since" not in c for c in pi.commands if "docker logs" in c)


def test_no_restart_keeps_previous_behavior():
    """(г) Без рестарта и без старых строк поведение не меняется: окно есть, счётчики те же."""
    pi = FakePi({"voice-assistant": "[INFO] stt_node ready"}, inspect={"voice-assistant": f"{STARTED_AT} 0"})
    result = MODULE.check_logs(pi, scope="sound", environment="staging", compose_dir="x")

    assert result["critical"] == 0 and result["warning"] == 0
    assert result["findings"] == [] and result["report"] == []
    assert any(f"--since {STARTED_AT}" in c for c in pi.commands)
    assert not any("docker logs" in c and "--since" not in c for c in pi.commands)


def test_failed_ps_does_not_crash_and_is_not_silent(capsys):
    _, result = run({}, ps_rc=255)
    assert result["critical"] == 0
    assert "::warning" in capsys.readouterr().out


def test_unavailable_logs_warn_but_do_not_abort_other_containers(capsys):
    pi = FakePi({"a": "[ERROR] fatal: boom crashed", "b": "ok"}, log_rc=1)
    result = MODULE.check_logs(pi, scope="main", environment="staging", compose_dir="x")
    out = capsys.readouterr().out
    assert out.count("::warning title=Logs unavailable::") == 2
    assert result["critical"] == 1  # лог прочитан, несмотря на ненулевой код


def test_main_writes_outputs_findings_and_report(tmp_path, monkeypatch):
    out = tmp_path / "gh_output"
    findings = tmp_path / "findings.jsonl"
    logs = tmp_path / "sound_logs.txt"
    fake = FakePi({"voice-assistant": "[ERROR] tts_node crashed: segfault"})
    monkeypatch.setattr(MODULE, "make_ssh_runner", lambda *a, **k: fake)
    for key, value in {
        "SCOPE": "sound",
        "PI_HOST": "10.1.1.12",
        "PI_USER": "ros2",
        "PI_PASSWORD": "open",
        "PI_SSH_OPTS": "-o X=y",
        "PI_COMPOSE_DIR": "~/rob_box_project/docker/sound",
        "ENVIRONMENT": "staging",
        "FINDINGS_FILE": str(findings),
        "LOGS_FILE": str(logs),
        "GITHUB_OUTPUT": str(out),
    }.items():
        monkeypatch.setenv(key, value)

    assert MODULE.main() == 0

    outputs = dict(line.split("=", 1) for line in out.read_text(encoding="utf-8").splitlines())
    assert outputs == {"critical_count": "1", "warning_count": "0", "has_issues": "true"}
    assert json.loads(findings.read_text(encoding="utf-8").splitlines()[0])["container"] == "voice-assistant"
    assert "voice-assistant CRITICAL ERRORS" in logs.read_text(encoding="utf-8")


def test_main_clean_run_has_empty_report_and_has_issues_false(tmp_path, monkeypatch):
    """Прежний bash писал `echo ""` в файл отчёта, и has_issues был true всегда."""
    out = tmp_path / "gh_output"
    logs = tmp_path / "vision_logs.txt"
    monkeypatch.setattr(MODULE, "make_ssh_runner", lambda *a, **k: FakePi({"oak-d": "all fine"}))
    for key, value in {
        "SCOPE": "vision",
        "PI_HOST": "h",
        "PI_USER": "u",
        "PI_PASSWORD": "p",
        "PI_SSH_OPTS": "",
        "PI_COMPOSE_DIR": "d",
        "LOGS_FILE": str(logs),
        "GITHUB_OUTPUT": str(out),
    }.items():
        monkeypatch.setenv(key, value)
    monkeypatch.delenv("FINDINGS_FILE", raising=False)

    assert MODULE.main() == 0
    assert logs.read_text(encoding="utf-8") == ""
    assert "has_issues=false" in out.read_text(encoding="utf-8")


def test_ssh_runner_builds_sshpass_argv_and_maps_timeout(monkeypatch):
    seen = {}

    class Proc:
        returncode, stdout, stderr = 0, "out", ""

    def fake_run(argv, **kwargs):
        seen["argv"], seen["kwargs"] = argv, kwargs
        return Proc()

    monkeypatch.setattr(MODULE.subprocess, "run", fake_run)
    run_remote = MODULE.make_ssh_runner("10.1.1.12", "ros2", "open", "-o StrictHostKeyChecking=no -o ConnectTimeout=10")
    assert run_remote("uptime") == (0, "out")
    assert seen["argv"] == [
        "sshpass",
        "-p",
        "open",
        "ssh",
        "-o",
        "StrictHostKeyChecking=no",
        "-o",
        "ConnectTimeout=10",
        "ros2@10.1.1.12",
        "uptime",
    ]
    assert seen["kwargs"]["timeout"] == MODULE.SSH_CALL_TIMEOUT_SEC

    def boom(argv, **kwargs):
        raise MODULE.subprocess.TimeoutExpired(argv, 1)

    monkeypatch.setattr(MODULE.subprocess, "run", boom)
    assert run_remote("uptime") == (124, "")


def test_giant_initial_conf_line_is_clipped_in_the_report_only():
    """Issue #5124: «Initial conf: {...» zenohd — десятки КБ в одну строку.

    В комментарий карточки деплоя уезжает INITIALIZATION CONTEXT. Строку режем
    в отчёте; сырой текст finding и сам лог не трогаем.
    """
    conf = "Initial conf: {" + "x" * 4000 + "}"
    logs = conf + "\n[ERROR] scsynth crashed: segfault in audio thread\nshort tail"
    _, result = run({"zenoh-router-sound": logs})

    assert result["critical"] == 1
    assert result["findings"][0]["raw_text"] == "[ERROR] scsynth crashed: segfault in audio thread"
    report = "\n".join(result["report"])
    assert conf not in report
    clipped = [line for line in result["report"] if line.startswith("Initial conf:")]
    assert len(clipped) == 1
    assert len(clipped[0]) <= MODULE.REPORT_LINE_LIMIT
    assert "обрезано" in clipped[0]
    assert str(len(conf)) in clipped[0]


def test_short_report_lines_are_not_clipped():
    logs = "boot line\n[ERROR] scsynth crashed: segfault in audio thread\nlast line"
    _, result = run({"supercollider": logs})
    report = "\n".join(result["report"])
    assert "boot line" in report and "last line" in report
    assert "обрезано" not in report


# --- эхо health_monitor и строка proximity_guard в разных контейнерах (run 48077579766) ---
#
# Деплой 08.12.2026 покраснел на одной строке: эхо в perception. В контейнере proximity-guard
# в том же окне стояли строка слепоты ноды и возврат через 4 с. Строки ниже — из того прогона.

GUARD_ECHO = (
    "[health_monitor-4]   [ERROR] proximity_guard (74s ago): 🛡️ нет свежих скана или одометрии (> 0.5 с) — "
    "зона НЕ контро"
)
GUARD_BLIND = (
    "[ERROR] [1796739061.198243178] [proximity_guard]: 🛡️ нет свежих скана или одометрии (> 0.5 с) — "
    "зона НЕ контролируется"
)
GUARD_OK = "[INFO] [1796739065.085431118] [proximity_guard]: 🛡️ скан и одометрия идут — зона под контролем"


def _findings(result) -> list[tuple[str, str, str]]:
    return [(f["container"], f["severity"], f["raw_text"]) for f in result["findings"]]


def test_guard_echo_in_perception_is_not_critical_when_guard_container_recovered():
    # Порядок контейнеров в `compose ps` не важен: соседи читаются до разбора.
    for names in (("perception", "proximity-guard"), ("proximity-guard", "perception")):
        dumps = {"perception": GUARD_ECHO, "proximity-guard": f"{GUARD_BLIND}\n{GUARD_OK}"}
        _, result = run({name: dumps[name] for name in names}, scope="main")

        assert result["critical"] == 0, names
        # Стартовая слепота не прячется: warning контейнера защиты, один.
        assert _findings(result) == [("proximity-guard", "warning", GUARD_BLIND)], names


def test_unrecovered_guard_blindness_is_one_critical_in_the_guard_container():
    _, result = run({"perception": GUARD_ECHO, "proximity-guard": GUARD_BLIND}, scope="main")

    assert result["critical"] == 1
    assert _findings(result) == [("proximity-guard", "critical", GUARD_BLIND)]


def test_guard_echo_stays_critical_when_guard_container_has_no_blind_line():
    # Контейнер защиты перезапустился или его лог не прочитан: сверять эхо не с чем.
    _, result = run({"perception": GUARD_ECHO, "proximity-guard": GUARD_OK}, scope="main")

    assert result["critical"] == 1
    assert _findings(result) == [("perception", "critical", GUARD_ECHO)]


def test_logs_of_every_container_are_read_once_before_classification():
    pi, _ = run({"perception": GUARD_ECHO, "proximity-guard": f"{GUARD_BLIND}\n{GUARD_OK}"}, scope="main")

    log_commands = [command for command in pi.commands if "docker logs" in command]
    assert len(log_commands) == 4  # по два чтения (начало и хвост) на контейнер, без повторов


# --- restart_scope=changed: контейнеры, которых выкатка не пересоздавала (#6130) ---------------

DEPLOY_STARTED_AT = "2026-12-17T13:56:41Z"
ECHO = "[health_monitor-3]   [ERROR] context_aggregator (104s ago): ❌ Нода упала: /stt_node"


# Журнал читается через 4 минуты после начала выкатки: окно 240 с (+ запас AGE_MARGIN_SEC).
CHECKED_AT = datetime(2026, 12, 17, 13, 56, 41, tzinfo=timezone.utc) + timedelta(seconds=240)


def run_changed(containers, inspect, scope="main"):
    pi = FakePi(containers, inspect=inspect)
    result = MODULE.check_logs(
        pi,
        scope=scope,
        environment="staging",
        compose_dir="~/rob_box_project/docker/" + scope,
        deploy_started_at=DEPLOY_STARTED_AT,
        now=lambda: CHECKED_AT,
    )
    return pi, result


def test_node_down_echo_in_a_kept_container_is_a_deploy_transient_not_critical():
    """17.12.2026, выкатка №46: голос на Sound Pi пересоздан, `perception` на Main Pi — нет и видит пропажу ноды."""
    pi, result = run_changed({"perception": f"[INFO] perception up\n{ECHO}"}, {"perception": "2026-12-17T13:32:27.1Z 0"})
    assert result["critical"] == 0 and result["warning"] == 0
    assert result["findings"] == []
    report = "\n".join(result["report"])
    assert "=== perception DEPLOY TRANSIENT" in report
    assert "Нода упала: /stt_node" in report
    assert any(f"--since {DEPLOY_STARTED_AT}" in command for command in pi.commands), pi.commands


def test_real_error_in_a_kept_container_is_still_critical():
    real = "[ERROR] [rtabmap]: Memory allocation failed: out of memory"
    _, result = run_changed({"perception": f"{ECHO}\n{real}"}, {"perception": "2026-12-17T13:32:27.1Z 0"})
    assert result["critical"] == 1
    assert result["findings"][0]["raw_text"] == real


def test_container_recreated_by_this_deploy_keeps_the_old_rules():
    """Пересозданный выкаткой контейнер: окно — с его старта, «Нода упала» решает дедуп, как раньше."""
    pi, result = run_changed({"perception": ECHO}, {"perception": "2026-12-17T13:58:31.4Z 0"})
    assert result["critical"] == 1
    assert any("--since 2026-12-17T13:58:31.4Z" in command for command in pi.commands), pi.commands
    assert "DEPLOY TRANSIENT" not in "\n".join(result["report"])


def test_without_deploy_start_time_nothing_changes():
    pi = FakePi({"perception": ECHO}, inspect={"perception": "2026-12-17T13:32:27.1Z 0"})
    result = MODULE.check_logs(pi, scope="main", environment="staging", compose_dir="~/rob_box_project/docker/main")
    assert result["critical"] == 1


BLIND_ECHO = "[health_monitor-3]   [ERROR] proximity_guard ({age}s ago): 🛡️ нет свежих скана или одометрии (> 0.5 с) — зона НЕ контро"


def _health_report(*lines: str) -> str:
    """Сводка health_monitor, как в журнале `perception`: последние ошибки печатаются заново каждый период."""
    return "\n".join(
        [
            "[health_monitor-3] 🏥 HEALTH REPORT",
            "[health_monitor-3] Status: ✅ HEALTHY",
            "[health_monitor-3] --- Recent Errors ---",
            *lines,
        ]
    )


def test_health_report_echo_of_an_event_before_the_deploy_is_not_critical():
    """17.12.2026, выкатка №47: «proximity_guard (1369s ago)» — слепота с конца стенда HIL, за 19 мин до выкатки."""
    old_node_down = "[health_monitor-3]   [ERROR] context_aggregator (1344s ago): ❌ Нода упала: /stt_node"
    logs = _health_report(BLIND_ECHO.format(age=1369), old_node_down)
    _, result = run_changed({"perception": logs}, {"perception": "2026-12-17T13:32:27.1Z 0"})
    assert result["critical"] == 0 and result["warning"] == 0
    assert result["findings"] == []
    report = "\n".join(result["report"])
    assert "=== perception BEFORE DEPLOY" in report
    assert "proximity_guard (1369s ago)" in report
    assert "DEPLOY TRANSIENT" not in report, "старое «Нода упала» — тоже до выкатки, а не переход этой выкатки"


def test_health_report_echo_of_an_event_during_the_deploy_still_counts():
    """Слепота proximity_guard после начала выкатки (возраст меньше окна) — critical, как раньше."""
    _, result = run_changed({"perception": _health_report(BLIND_ECHO.format(age=120))}, {"perception": "2026-12-17T13:32:27.1Z 0"})
    assert result["critical"] == 1
    assert "BEFORE DEPLOY" not in "\n".join(result["report"])


def test_recreated_container_does_not_split_by_age():
    """Пересозданный выкаткой контейнер — правила прежние: возраст в сводке не разбирается."""
    _, result = run_changed({"perception": _health_report(BLIND_ECHO.format(age=1369))}, {"perception": "2026-12-17T13:58:31.4Z 0"})
    assert result["critical"] == 1
    assert "BEFORE DEPLOY" not in "\n".join(result["report"])


def test_split_before_window_is_strict_and_ignores_lines_without_age():
    logs = "\n".join(["a (271s ago): x", "b (270s ago): y", "c без возраста", "d (5m ago): z"])
    rest, before = MODULE.split_before_window(logs, 270)
    assert before == ["a (271s ago): x"]
    assert rest.splitlines() == ["b (270s ago): y", "c без возраста", "d (5m ago): z"]


def test_kept_by_deploy_compares_start_times():
    assert MODULE.kept_by_deploy("2026-12-17T13:32:27.123456789Z", DEPLOY_STARTED_AT) is True
    assert MODULE.kept_by_deploy("2026-12-17T13:58:31.4Z", DEPLOY_STARTED_AT) is False
    assert MODULE.kept_by_deploy(None, DEPLOY_STARTED_AT) is False
    assert MODULE.kept_by_deploy("2026-12-17T13:32:27Z", None) is False
    assert MODULE.kept_by_deploy("garbage", DEPLOY_STARTED_AT) is False
