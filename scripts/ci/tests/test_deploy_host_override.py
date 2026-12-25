"""Адреса деплоя настраиваются переменными, дефолт — нынешние (Refs #4375).

Смена топологии не должна требовать правки workflow: SSH-адреса Pi и registry
берутся из ROBBOX_MAIN_HOST / ROBBOX_VISION_HOST / ROBBOX_SOUND_HOST /
ROBBOX_REGISTRY_HOST, а без них остаются 10.1.1.10 / .11 / .12 / 192.168.2.122:5000
байт в байт. Иначе выезд робота за свою сеть ломает деплой до правки четырёх
веток case.

Порт ssh на плату — ROBBOX_MAIN_SSH_PORT / ROBBOX_VISION_SSH_PORT /
ROBBOX_SOUND_SSH_PORT. Сборочная машина вне сети робота видит платы через проброс
портов на роутере робота (10.12.2026: 192.168.2.121, порты 2220 / 2221 / 2222):
адрес у трёх плат один, поэтому деплой зовёт их по именам из файла настроек ssh,
который пишет scripts/ci/board_ssh_targets.sh. Адрес больше не называет плату, поэтому
деплой спрашивает роль у самой платы (scripts/deploy/check_board_role.sh), а ping за
пробросом не зовёт: на него отвечает роутер.
"""

import os
import re
import shutil
import socket
import subprocess
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
WORKFLOW = ROOT / ".github" / "workflows" / "L-Deploy and Verify.yml"
TARGETS = ROOT / "scripts" / "ci" / "board_ssh_targets.sh"
FORWARDED = {
    "ROBBOX_MAIN_HOST": "192.168.2.121",
    "ROBBOX_VISION_HOST": "192.168.2.121",
    "ROBBOX_SOUND_HOST": "192.168.2.121",
    "ROBBOX_MAIN_SSH_PORT": "2220",
    "ROBBOX_VISION_SSH_PORT": "2221",
    "ROBBOX_SOUND_SSH_PORT": "2222",
}

DEFAULTS = {
    "main_pi_ip": "10.1.1.10",
    "vision_pi_ip": "10.1.1.11",
    "sound_pi_ip": "10.1.1.12",
    "SERVICE_IMAGE_PREFIX": "192.168.2.122:5000/krikz/rob_box",
}


def _setup_step():
    data = yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))
    found = [
        s
        for job in data["jobs"].values()
        for s in job.get("steps", [])
        if s.get("id") == "setup"
    ]
    assert len(found) == 1
    return found[0]["run"]


def _setup_until_outputs():
    """Кусок шага setup, который только пишет GITHUB_ENV. Дальше идут
    github.ref_name и ключ выкатки (#5400) — их этот тест не исполняет. Раньше
    граница была маркером бана #4653; бан снят (#5110), граница — первая запись
    GITHUB_OUTPUT."""
    text = _setup_step()
    marker = 'echo "branch='
    assert marker in text, "граница прогона setup (echo branch) не найдена"
    return text.split(marker)[0]


def _run(environment, registry_source, hosts):
    """Прогон шага setup до записи outputs. Слепой бан #4653 снят (#5110):
    local+production больше не делает exit 1 в Setup."""
    text = _setup_until_outputs()
    text = text.replace("${{ inputs.environment }}", environment)
    text = text.replace("${{ inputs.registry_source }}", registry_source)
    proc = _run_raw(text, hosts)
    assert proc.returncode == 0, proc.stderr.decode("utf-8", "replace")
    out = {}
    for line in (Path.cwd() / "gh_env").read_text(encoding="utf-8").splitlines():
        key, _, value = line.partition("=")
        out[key] = value  # как в GitHub: побеждает последняя запись ключа
    return out


def _run_raw(text, hosts):
    """Шаг идёт из корня репозитория, как в деплое: он зовёт scripts/ci/board_ssh_targets.sh.
    Файлы шага (GITHUB_ENV, RUNNER_TEMP) — в каталоге теста."""
    env = dict(os.environ)
    env.update(hosts)
    env["GITHUB_ENV"] = str(Path.cwd() / "gh_env")
    env["RUNNER_TEMP"] = str(Path.cwd())
    return subprocess.run(
        ["bash", "-e", "-c", text],
        cwd=ROOT,
        env=env,
        capture_output=True,
        timeout=30,
    )


@pytest.fixture(autouse=True)
def _clean_env(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    for name in (
        "ROBBOX_MAIN_HOST",
        "ROBBOX_VISION_HOST",
        "ROBBOX_SOUND_HOST",
        "ROBBOX_REGISTRY_HOST",
        "ROBBOX_MAIN_SSH_PORT",
        "ROBBOX_VISION_SSH_PORT",
        "ROBBOX_SOUND_SSH_PORT",
    ):
        monkeypatch.delenv(name, raising=False)


@pytest.mark.parametrize("environment", ["production", "staging", "test", "local"])
def test_default_hosts_are_the_current_addresses(environment):
    """Без переменных адреса байт в байт прежние во всех четырёх ветках."""
    got = _run(environment, "local", {})
    for key, value in DEFAULTS.items():
        assert got[key] == value, f"{environment}: {key}"


def test_override_replaces_hosts_without_editing_the_workflow():
    """Переменные меняют и SSH-адреса, и registry; тег образа ветка не трогает."""
    got = _run(
        "staging",
        "local",
        {
            "ROBBOX_MAIN_HOST": "10.9.1.10",
            "ROBBOX_VISION_HOST": "10.9.1.11",
            "ROBBOX_SOUND_HOST": "10.9.1.12",
            "ROBBOX_REGISTRY_HOST": "10.9.1.249:5000",
        },
    )
    assert got["main_pi_ip"] == "10.9.1.10"
    assert got["vision_pi_ip"] == "10.9.1.11"
    assert got["sound_pi_ip"] == "10.9.1.12"
    assert got["SERVICE_IMAGE_PREFIX"] == "10.9.1.249:5000/krikz/rob_box"
    assert got["IMAGE_TAG"] == "dev"


def test_github_registry_ignores_the_registry_override():
    """Override registry действует только на local: github остаётся ghcr."""
    got = _run("staging", "github", {"ROBBOX_REGISTRY_HOST": "10.9.1.249:5000"})
    assert got["SERVICE_IMAGE_PREFIX"] == "ghcr.io/krikz/rob_box"


def test_chrony_uses_the_same_main_host_default():
    """setup_chrony.sh берёт сервер из ROBBOX_MAIN_HOST, без неё — 10.1.1.10."""
    text = (ROOT / "scripts" / "maintenance" / "setup_chrony.sh").read_text(
        encoding="utf-8"
    )
    assert 'DEFAULT_SERVER="${ROBBOX_MAIN_HOST:-10.1.1.10}"' in text


def test_workflow_has_no_bare_host_literal_in_the_setup_step():
    """Адрес в шаге встречается только как дефолт переменной, не голым литералом."""
    step = _setup_until_outputs()
    bare = re.findall(r"(?<![:-])\b10\.1\.1\.(?:10|11|12|249)\b", step)
    assert bare == [], bare


# ── Порт ssh на плату: платы за пробросом портов на роутере робота (#4375) ───────────────


def _ssh_opts_line():
    lines = [
        line.strip()
        for line in _setup_step().splitlines()
        if line.strip().startswith('echo "SSH_OPTS=')
    ]
    assert len(lines) == 1, lines
    return lines[0]


DEPLOY_KEY = "/runner/_work/_temp/robbox_deploy_key"
KNOWN_HOSTS = "/runner/_work/_temp/robbox_known_hosts"


def _ssh_opts(target_opts="", key=DEPLOY_KEY):
    """SSH_OPTS, какой её составит деплой: пути ключа выкатки, ключей плат и файла настроек ssh подставлены."""
    line = _ssh_opts_line().replace("${ssh_target_opts}", target_opts).replace("${deploy_key}", key)
    line = line.replace("${known_hosts}", KNOWN_HOSTS)
    return re.fullmatch(r'echo "SSH_OPTS=(.*)" >> \$GITHUB_ENV', line).group(1)


def test_without_ports_the_deploy_goes_by_address_as_before():
    """Переменных портов нет: имена плат — адреса, файла настроек ssh нет, SSH_OPTS прежний."""
    got = _run("staging", "local", {})
    assert (got["main_pi_ip"], got["vision_pi_ip"], got["sound_pi_ip"]) == (
        "10.1.1.10",
        "10.1.1.11",
        "10.1.1.12",
    )
    assert (got["main_pi_addr"], got["vision_pi_addr"], got["sound_pi_addr"]) == (
        "10.1.1.10",
        "10.1.1.11",
        "10.1.1.12",
    )
    assert (
        got["main_pi_ssh_port"],
        got["vision_pi_ssh_port"],
        got["sound_pi_ssh_port"],
    ) == ("22", "22", "22")
    assert got["ssh_target_opts"] == ""
    assert not (Path.cwd() / "robbox_ssh_config").exists()


def test_forwarded_ports_turn_the_boards_into_ssh_names():
    """Три платы за одним адресом: деплой зовёт их по именам, адрес и порт — в файле настроек ssh."""
    got = _run("staging", "local", FORWARDED)
    assert (got["main_pi_ip"], got["vision_pi_ip"], got["sound_pi_ip"]) == (
        "robbox-main",
        "robbox-vision",
        "robbox-sound",
    )
    assert (
        got["main_pi_addr"]
        == got["vision_pi_addr"]
        == got["sound_pi_addr"]
        == "192.168.2.121"
    )
    assert (
        got["main_pi_ssh_port"],
        got["vision_pi_ssh_port"],
        got["sound_pi_ssh_port"],
    ) == ("2220", "2221", "2222")
    config = Path.cwd() / "robbox_ssh_config"
    assert got["ssh_target_opts"] == f"-F {config} "
    blocks = re.findall(
        r"(?m)^Host (\S+)\n    HostName (\S+)\n    Port (\d+)$",
        config.read_text(encoding="utf-8"),
    )
    assert blocks == [
        ("robbox-main", "192.168.2.121", "2220"),
        ("robbox-vision", "192.168.2.121", "2221"),
        ("robbox-sound", "192.168.2.121", "2222"),
    ]


def test_one_forwarded_port_is_enough_to_switch_to_names():
    """Имена — для всех трёх сразу: смесь «адрес и имя» дала бы две платы под одним адресом."""
    got = _run("staging", "local", {"ROBBOX_SOUND_SSH_PORT": "2222"})
    assert (got["main_pi_ip"], got["vision_pi_ip"], got["sound_pi_ip"]) == (
        "robbox-main",
        "robbox-vision",
        "robbox-sound",
    )
    text = (Path.cwd() / "robbox_ssh_config").read_text(encoding="utf-8")
    assert (
        "HostName 10.1.1.10\n    Port 22\n" in text
        and "HostName 10.1.1.12\n    Port 2222\n" in text
    )


@pytest.mark.skipif(shutil.which("ssh") is None, reason="нужен клиент ssh")
def test_ssh_resolves_the_names_to_the_forwarded_address_and_port():
    """Настоящий ssh читает файл и SSH_OPTS так, как их составит деплой."""
    got = _run("staging", "local", FORWARDED)
    ssh_opts = _ssh_opts(got["ssh_target_opts"])
    for name, port in (
        ("robbox-main", "2220"),
        ("robbox-vision", "2221"),
        ("robbox-sound", "2222"),
    ):
        resolved = subprocess.run(
            ["ssh", *ssh_opts.split(), "-G", f"ros2@{name}"],
            capture_output=True,
            text=True,
            timeout=30,
            check=True,
        ).stdout.splitlines()
        assert "hostname 192.168.2.121" in resolved, name
        assert f"port {port}" in resolved, name
        assert "user ros2" in resolved and "stricthostkeychecking true" in resolved


@pytest.mark.skipif(shutil.which("ssh") is None, reason="нужен клиент ssh")
def test_deploy_ssh_enters_only_by_the_deploy_key():
    """#5400: ssh берёт ключ выкатки и никакой другой, а пароль не спрашивает.

    Без IdentitiesOnly ssh перебрал бы и свои ключи раннера; без BatchMode на отказ
    платы он ждал бы пароль до срока шага. Файл ключа здесь настоящий: вместо
    отсутствующего ssh молча берёт ключи по умолчанию.
    """
    key = Path.cwd() / "robbox_deploy_key"
    key.touch()
    resolved = subprocess.run(
        ["ssh", *_ssh_opts(key=str(key)).split(), "-G", "ros2@10.1.1.10"],
        capture_output=True,
        text=True,
        timeout=30,
        check=True,
    ).stdout.splitlines()
    assert [row for row in resolved if row.startswith("identityfile")] == [f"identityfile {key}"]
    assert "identitiesonly yes" in resolved
    assert "batchmode yes" in resolved


def test_ssh_opts_are_written_out_in_full():
    """Строка SSH_OPTS целиком: файл настроек ssh (без проброса его нет), ключ выкатки, сроки.

    ``-o IPQoS=none`` в конце — с 12.12.2026 (#5535), ключ в начале — с 25.12.2026, сверка ключа платы — с
    26.12.2026 (#5400).
    """
    assert _ssh_opts_line().startswith('echo "SSH_OPTS=${ssh_target_opts}-i ${deploy_key} ')
    assert _ssh_opts() == (
        f"-i {DEPLOY_KEY} -o IdentitiesOnly=yes -o BatchMode=yes "
        f"-o StrictHostKeyChecking=yes -o UserKnownHostsFile={KNOWN_HOSTS} -o GlobalKnownHostsFile=/dev/null "
        "-o ConnectTimeout=10 "
        "-o ServerAliveInterval=5 -o ServerAliveCountMax=3 -o IPQoS=none"
    )


@pytest.mark.skipif(shutil.which("ssh") is None, reason="нужен клиент ssh")
def test_deploy_ssh_does_not_mark_its_packets():
    """Настоящий ssh с SSH_OPTS деплоя не метит пакеты классом обслуживания (#5535).

    12.12.2026 точка доступа площадки не доставляла кадры одного приоритета.
    Клиент ssh по умолчанию метит пакеты 0x10 и 0x08: оба значения попадали
    в этот приоритет. С IPQoS=none метки нет ни в каком сеансе.
    """
    resolved = subprocess.run(
        ["ssh", *_ssh_opts().split(), "-G", "ros2@10.1.1.10"],
        capture_output=True,
        text=True,
        timeout=30,
        check=True,
    ).stdout.splitlines()
    assert "ipqos none none" in resolved, [
        row for row in resolved if row.startswith("ipqos")
    ]


@pytest.mark.parametrize("port", ["0", "65536", "22a", "-1", "2220 2221"])
def test_bad_port_stops_the_deploy_before_ssh(port):
    text = (
        _setup_until_outputs()
        .replace("${{ inputs.environment }}", "staging")
        .replace("${{ inputs.registry_source }}", "local")
    )
    proc = _run_raw(text, {"ROBBOX_MAIN_SSH_PORT": port})
    assert proc.returncode != 0
    assert "порт ssh Main Pi неверный" in proc.stderr.decode("utf-8", "replace")


def _steps():
    data = yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))
    return [step for job in data["jobs"].values() for step in job.get("steps", [])]


def _connectivity_step():
    probes = [
        step.get("run", "") for step in _steps() if "/dev/tcp/" in step.get("run", "")
    ]
    assert len(probes) == 1
    return probes[0]


def _probe_board_function():
    """Текст функции probe_board из шага проверки связи — как он стоит в workflow."""
    text = _connectivity_step()
    start = text.index("probe_board() {")
    end = text.index("\n}\n", start) + 3
    return text[start:end]


def _run_probe(tmp_path, addr, port, ping_rc):
    """probe_board с подменой ping: настоящий ping в тесте не ходит никуда."""
    calls = tmp_path / "ping_calls"
    script = (
        f"ping() {{ echo \"$*\" >> '{calls}'; return {ping_rc}; }}\n"
        "CONNECTIVITY_OK=true\n"
        f"{_probe_board_function()}"
        f"probe_board 'Main Pi' '{addr}' '{port}'\n"
        'echo "RESULT=$CONNECTIVITY_OK"\n'
    )
    proc = subprocess.run(
        ["bash", "-c", script],
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=30,
    )
    assert proc.returncode == 0, proc.stderr
    pings = calls.read_text(encoding="utf-8").splitlines() if calls.exists() else []
    return proc.stdout, pings


def _listening_socket():
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.bind(("127.0.0.1", 0))
    server.listen(1)
    return server


def test_connectivity_step_probes_the_real_address_and_port():
    """Проверка связи идёт на адрес и порт платы, а не на имя из файла ssh и не на порт 22."""
    text = _connectivity_step()
    for board, label in (
        ("vision", "Vision Pi"),
        ("sound", "Sound Pi"),
        ("main", "Main Pi"),
    ):
        call = f'probe_board "{label}" "${{{{ env.{board}_pi_addr }}}}" "${{{{ env.{board}_pi_ssh_port }}}}"'
        assert text.count(call) == 1, call
    assert "_pi_ip" not in text, "проверка связи зовёт плату по имени из файла ssh"
    function = _probe_board_function()
    assert "</dev/tcp/$addr/$port" in function
    assert "/22" not in text, "порт 22 зашит в проверку связи"


def test_forwarded_board_is_probed_by_its_ssh_port_without_ping(tmp_path):
    """За пробросом на ping отвечает роутер, а не плата: ping не зовут, связь показывает порт ssh."""
    with _listening_socket() as server:
        port = server.getsockname()[1]
        out, pings = _run_probe(tmp_path, "127.0.0.1", port, ping_rc=1)
    assert pings == [], "ping ушёл на адрес роутера"
    assert "ping skipped" in out
    assert f"✅ Main Pi SSH port ({port}) is open" in out
    assert out.strip().endswith("RESULT=true")


def test_closed_forwarded_port_stops_the_deploy(tmp_path):
    """Проброса нет или плата выключена: порт закрыт — деплой дальше не идёт."""
    with _listening_socket() as server:
        port = server.getsockname()[1]
    out, pings = _run_probe(tmp_path, "127.0.0.1", port, ping_rc=0)
    assert pings == []
    assert f"❌ Main Pi SSH port ({port}) is NOT accessible" in out
    assert out.strip().endswith("RESULT=false")


def test_board_on_port_22_is_still_pinged(tmp_path):
    """Без проброса проверка прежняя: ping на адрес платы, молчание останавливает деплой."""
    out, pings = _run_probe(tmp_path, "127.0.0.1", "22", ping_rc=1)
    assert pings == ["-c 1 -W 2 127.0.0.1"]
    assert "⚠️  Main Pi is NOT reachable via ICMP (ping)" in out
    assert out.strip().endswith("RESULT=false")


def test_targets_script_rejects_a_config_path_with_a_space(tmp_path):
    """SSH_OPTS подставляется без кавычек: путь с пробелом развалился бы на два слова."""
    proc = subprocess.run(
        [
            "bash",
            str(TARGETS),
            "192.168.2.121",
            "192.168.2.121",
            "192.168.2.121",
            str(tmp_path / "с пробелом" / "config"),
        ],
        env={**os.environ, "ROBBOX_MAIN_SSH_PORT": "2220"},
        capture_output=True,
        timeout=30,
    )
    assert proc.returncode == 2
    assert "с пробелом" in proc.stderr.decode("utf-8", "replace")


# ── Роль платы: за адресом и портом должна стоять ожидаемая плата (#4375) ─────────────────

ROLE_CHECK = ROOT / "scripts" / "deploy" / "check_board_role.sh"


def _fake_board(tmp_path, body='exec bash -c "${@: -1}"'):
    """Подмена «команды до платы»: последний аргумент исполняется здесь, как ssh исполнил бы на плате."""
    board = tmp_path / "fake_ssh"
    board.write_text(f"#!/usr/bin/env bash\n{body}\n", encoding="utf-8")
    board.chmod(0o755)
    return board


def _check_role(tmp_path, expected, role_file_text, board=None):
    role_file = tmp_path / "chuangong.env"
    if role_file_text is not None:
        role_file.write_text(role_file_text, encoding="utf-8")
    board = board or _fake_board(tmp_path)
    return subprocess.run(
        [
            "bash",
            str(ROLE_CHECK),
            expected,
            str(board),
            "-o",
            "LogLevel=ERROR",
            "ros2@robbox-board",
        ],
        env={**os.environ, "BOARD_ROLE_FILE": str(role_file)},
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=30,
    )


def test_board_with_the_expected_role_passes(tmp_path):
    proc = _check_role(
        tmp_path, "vision", "CHUANGONG_ROBOT_ID=RBXU100001\nCHUANGONG_NODE=vision\n"
    )
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert "✅ Vision Pi: плата называет роль vision" in proc.stdout


def test_quoted_role_value_is_read_the_same(tmp_path):
    proc = _check_role(tmp_path, "sound", 'CHUANGONG_NODE="sound"  \n')
    assert proc.returncode == 0, proc.stdout + proc.stderr


def test_another_board_behind_the_address_stops_the_deploy(tmp_path):
    """Строка проброса перепутана: порт Main Pi ведёт на Vision Pi."""
    proc = _check_role(tmp_path, "main", "CHUANGONG_NODE=vision\n")
    assert proc.returncode == 1
    assert (
        "::error title=Board role (#4375)::Деплой роли main пришёл на плату с ролью vision"
        in proc.stdout
    )
    assert "ROBBOX_MAIN_HOST" in proc.stdout and "ROBBOX_MAIN_SSH_PORT" in proc.stdout


@pytest.mark.parametrize(
    "role_file_text", [None, "CHUANGONG_ROBOT_ID=RBXU100001\n", "CHUANGONG_NODE=\n"]
)
def test_board_without_a_role_mark_warns_and_passes(tmp_path, role_file_text):
    """Плата до первой установки агента роль не называет: деплой не блокируется, но говорит об этом."""
    proc = _check_role(tmp_path, "main", role_file_text)
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert "::warning title=Board role (#4375)::Main Pi" in proc.stdout
    assert "Роль не проверена" in proc.stdout


def test_silent_board_stops_the_deploy(tmp_path):
    """ssh не дошёл до платы: состояние неизвестно, деплой вслепую не идёт."""
    board = _fake_board(
        tmp_path,
        body="echo 'ssh: connect to host 192.168.2.121 port 2220: Connection refused' >&2\nexit 255",
    )
    proc = _check_role(tmp_path, "main", "CHUANGONG_NODE=main\n", board=board)
    assert proc.returncode == 2
    assert "Не удалось спросить роль у платы Main Pi (rc=255)" in proc.stdout
    assert "Connection refused" in proc.stdout


def test_a_board_that_refuses_the_deploy_key_says_what_to_do(tmp_path):
    """#5400: проверка роли — первый вход выкатки. Отказ в ключе — не «плата молчит»: сказано, где взять порядок."""
    refusal = "ros2@192.168.2.121: Permission denied (publickey,password)."
    board = _fake_board(tmp_path, body=f"echo '{refusal}' >&2\nexit 255")
    proc = _check_role(tmp_path, "sound", "CHUANGONG_NODE=sound\n", board=board)
    assert proc.returncode == 2
    assert "::error title=Deploy key (#5400)::Sound Pi: плата не приняла ключ выкатки" in proc.stdout
    assert "docs/runbooks/ssh-keys.md, раздел 5" in proc.stdout
    assert refusal in proc.stdout
    assert "Не удалось спросить роль" not in proc.stdout


def test_ssh_noise_on_stderr_does_not_hide_the_role(tmp_path):
    board = _fake_board(
        tmp_path,
        body="echo \"Warning: Permanently added '[192.168.2.121]:2221' (ED25519) to the list of known hosts.\" >&2\n"
        'exec bash -c "${@: -1}"',
    )
    proc = _check_role(tmp_path, "vision", "CHUANGONG_NODE=vision\n", board=board)
    assert proc.returncode == 0, proc.stdout + proc.stderr


@pytest.mark.parametrize("arguments", [[], ["main"], ["router", "true"]])
def test_role_check_rejects_a_wrong_call(arguments):
    proc = subprocess.run(
        ["bash", str(ROLE_CHECK), *arguments],
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=30,
    )
    assert proc.returncode == 2
    assert "usage:" in proc.stderr


def test_role_step_runs_before_the_hil_lock_and_before_any_stop():
    """Роль спрашивают до замка HIL (его тоже читают у Main Pi) и до любых остановок на платах."""
    steps = _steps()
    names = [step.get("name", "") for step in steps]
    index = names.index("[All Pi] Board role check (#4375)")
    step = steps[index]
    assert step["if"] == "!inputs.dry_run"
    for later in (
        "[Main Pi] HIL lock (#4371)",
        "[Vision Pi] Stop Containers",
        "[Sound Pi] Stop Containers",
        "[Main Pi] Stop Containers",
    ):
        assert index < names.index(later), later
    assert names.index("Verify SSH Tools and Connectivity") < index
    run = step["run"]
    assert "scripts/deploy/check_board_role.sh" in run and "$SSH_OPTS" in run
    for board in ("main", "vision", "sound"):
        assert f'"{board}:${{{{ env.{board}_pi_ip }}}}"' in run
    assert "exit 1" in run
