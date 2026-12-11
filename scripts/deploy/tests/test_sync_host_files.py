"""scripts/deploy/sync_host_files.sh: юнит автозапуска, агент chuangong, настройка needrestart, срок старта
containerd, таймер часов и починка журналов контейнеров на плате следуют чекауту (#4375, #5324, #5349, #5364, #5384).

Скрипт идёт по-настоящему, через bash, на «плате» в каталоге теста (``--root``). ``systemctl`` подменён
в PATH и пишет свои аргументы в журнал; повышения прав нет. Агента ставит настоящий
``host/chuangong/install.sh`` — в тот же подменённый корень, как в его собственных тестах.
"""

from __future__ import annotations

import getpass
import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
SCRIPT = REPO / "scripts" / "deploy" / "sync_host_files.sh"
AGENT_SRC = REPO / "host" / "chuangong"
NEEDRESTART_SRC = REPO / "host" / "common" / "needrestart" / "50-robbox.conf"
CONTAINERD_SRC = REPO / "host" / "common" / "containerd" / "10-robbox-start-timeout.conf"
CLOCK_SRC = REPO / "host" / "common" / "clock"
CLOCK_UNITS = ("robbox-clock-save.service", "robbox-clock-save.timer")
DOCKER_LOG_SRC = REPO / "host" / "common" / "docker-logs"
DOCKER_LOG_UNIT = "robbox-docker-log-repair.service"
pytestmark = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

OLD_UNIT = "[Service]\nExecStart=/usr/bin/docker compose up -d --pull never\n"
BOARD_ENV = "CHUANGONG_NODE=sound\nCHUANGONG_MODE=observe\nCHUANGONG_REGISTRY=http://registry.example:5000\n"
FAKE_SYSTEMCTL = r"""#!/usr/bin/env bash
echo "systemctl $*" >> "$FAKE_LOG"
if [ "$1" = is-active ]; then
    echo inactive
    exit 3
fi
exit "${FAKE_SYSTEMCTL_RC:-0}"
"""
# Повышение прав, которое отказывает на команде с FAKE_SUDO_FAIL в аргументах.
FAKE_SUDO = r"""#!/usr/bin/env bash
echo "sudo $*" >> "$FAKE_LOG"
for arg in "$@"; do
    if [ -n "${FAKE_SUDO_FAIL:-}" ] && [[ "$arg" == *"$FAKE_SUDO_FAIL"* ]]; then
        echo "sudo: отказано" >&2
        exit 1
    fi
done
exec "$@"
"""


class Board:
    """Плата, на которой юнит и агент уже стоят — как после setup_node.sh месяц назад."""

    def __init__(self, tmp_path: Path, role: str = "sound") -> None:
        self.role = role
        self.root = tmp_path / "board"
        self.systemd = self.root / "etc/systemd/system"
        self.unit = self.systemd / f"robbox-{role}.service"
        self.agent = self.root / "opt/rob_box/chuangong/chuangong"
        self.env = self.root / "etc/chuangong/chuangong.env"
        # Каталога нет, пока тест не скажет, что needrestart на плате установлен.
        self.needrestart = self.root / "etc/needrestart/conf.d/50-robbox.conf"
        # Юнита containerd нет, пока тест не скажет, что containerd на плате установлен.
        self.containerd_unit = self.root / "usr/lib/systemd/system/containerd.service"
        self.containerd_timeout = self.systemd / "containerd.service.d/10-robbox-start-timeout.conf"
        # Каталога chrony нет, пока тест не скажет, что chrony на плате установлен.
        self.chrony = self.root / "etc/chrony"
        self.clock_script = self.root / "usr/local/sbin/robbox-clock-save"
        # Юнита docker нет, пока тест не скажет, что docker на плате установлен.
        self.docker_unit = self.root / "usr/lib/systemd/system/docker.service"
        self.docker_log_script = self.root / "usr/local/sbin/robbox-docker-log-repair"
        self.log = tmp_path / "calls.log"
        self.bin = tmp_path / "bin"
        self.systemd.mkdir(parents=True)
        self.agent.mkdir(parents=True)
        self.env.parent.mkdir(parents=True)
        self.bin.mkdir()
        for name, text in (("systemctl", FAKE_SYSTEMCTL), ("fake-sudo", FAKE_SUDO)):
            (self.bin / name).write_text(text, encoding="utf-8")
            (self.bin / name).chmod(0o755)
        self.log.write_text("", encoding="utf-8")
        self.env.write_text(BOARD_ENV, encoding="utf-8")

    def install_unit(self, text: str | None = None) -> None:
        source = REPO / "host" / self.role / f"robbox-{self.role}.service"
        self.unit.write_text(source.read_text(encoding="utf-8") if text is None else text, encoding="utf-8")

    def install_agent(self, version: str | None = None, drop: str | None = None) -> None:
        """Код агента из чекаута; с ``version`` — «старый»: другая версия и нет файла ``drop``."""
        for source in (AGENT_SRC / "chuangong").glob("*.py"):
            shutil.copy(source, self.agent / source.name)
        for unit in ("chuangong.service", "chuangong.timer"):
            shutil.copy(AGENT_SRC / "systemd" / unit, self.systemd / unit)
        if version is not None:
            init = self.agent / "__init__.py"
            source = init.read_text(encoding="utf-8")
            init.write_text(
                re.sub(r"(?m)^AGENT_VERSION = .*$", f'AGENT_VERSION = "{version}"', source), encoding="utf-8"
            )
        if drop is not None:
            (self.agent / drop).unlink()

    def install_needrestart(self, text: str | None = None) -> None:
        """needrestart на плате стоит (есть ``conf.d``); с ``text`` — ещё и наш файл с таким содержимым."""
        self.needrestart.parent.mkdir(parents=True, exist_ok=True)
        if text is not None:
            self.needrestart.write_text(text, encoding="utf-8")

    def install_containerd(self, text: str | None = None) -> None:
        """containerd на плате стоит (есть его юнит); с ``text`` — ещё и наш файл срока с таким содержимым."""
        self.containerd_unit.parent.mkdir(parents=True, exist_ok=True)
        self.containerd_unit.write_text("[Service]\nExecStart=/usr/bin/containerd\n", encoding="utf-8")
        if text is not None:
            self.containerd_timeout.parent.mkdir(parents=True, exist_ok=True)
            self.containerd_timeout.write_text(text, encoding="utf-8")

    def install_chrony(self, clock_files: bool = False) -> None:
        """chrony на плате стоит (есть ``/etc/chrony``); с ``clock_files`` — ещё и файлы часов из чекаута."""
        self.chrony.mkdir(parents=True, exist_ok=True)
        if clock_files:
            self.clock_script.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(CLOCK_SRC / "robbox-clock-save.sh", self.clock_script)
            for unit in CLOCK_UNITS:
                shutil.copy(CLOCK_SRC / unit, self.systemd / unit)

    def install_docker(self, log_repair_files: bool = False) -> None:
        """docker на плате стоит (есть его юнит); с ``log_repair_files`` — ещё и починка журналов из чекаута."""
        self.docker_unit.parent.mkdir(parents=True, exist_ok=True)
        self.docker_unit.write_text("[Service]\nExecStart=/usr/bin/dockerd\n", encoding="utf-8")
        if log_repair_files:
            self.docker_log_script.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(DOCKER_LOG_SRC / "robbox-docker-log-repair.py", self.docker_log_script)
            shutil.copy(DOCKER_LOG_SRC / DOCKER_LOG_UNIT, self.systemd / DOCKER_LOG_UNIT)

    def docker_log_repair_matches(self) -> bool:
        files = [
            (DOCKER_LOG_SRC / "robbox-docker-log-repair.py", self.docker_log_script),
            (DOCKER_LOG_SRC / DOCKER_LOG_UNIT, self.systemd / DOCKER_LOG_UNIT),
        ]
        return all(target.exists() and source.read_bytes() == target.read_bytes() for source, target in files)

    def clock_matches(self) -> bool:
        files = [(CLOCK_SRC / "robbox-clock-save.sh", self.clock_script)]
        files += [(CLOCK_SRC / unit, self.systemd / unit) for unit in CLOCK_UNITS]
        return all(target.exists() and source.read_bytes() == target.read_bytes() for source, target in files)

    def run(self, *args: str, **env: str) -> subprocess.CompletedProcess:
        full_env = {
            **os.environ,
            "PATH": f"{self.bin}{os.pathsep}{os.environ.get('PATH', '/usr/bin:/bin')}",
            "FAKE_LOG": str(self.log),
            "SYNC_HOST_SUDO": "",
            "CHUANGONG_SKIP_APT": "1",
            "CHUANGONG_USER": getpass.getuser(),
            "CHUANGONG_SYSTEMCTL": "systemctl",
            **env,
        }
        return subprocess.run(
            ["bash", str(SCRIPT), "--role", self.role, "--root", str(self.root), *args],
            env=full_env,
            input="",
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=120,
        )

    def calls(self, prefix: str = "") -> list[str]:
        return [call for call in self.log.read_text(encoding="utf-8").splitlines() if call.startswith(prefix)]

    def agent_files(self) -> dict[str, bytes]:
        return {path.name: path.read_bytes() for path in sorted(self.agent.glob("*.py"))}


def checkout_agent() -> dict[str, bytes]:
    return {path.name: path.read_bytes() for path in sorted((AGENT_SRC / "chuangong").glob("*.py"))}


def test_board_that_matches_the_checkout_is_left_alone(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert "расхождений нет" in result.stdout
    assert board.calls() == [], "совпадающую плату не трогают: ни daemon-reload, ни установщика"


def test_show_names_the_differences_and_writes_nothing(tmp_path):
    board = Board(tmp_path)
    board.install_unit(OLD_UNIT)
    board.install_agent(version="0.1.0", drop="cancel.py")
    before = (board.unit.read_bytes(), board.agent_files())

    result = board.run()

    assert result.returncode == 0, result.stderr
    assert "robbox-sound.service: отличается от чекаута" in result.stdout
    assert "на плате 0.1.0" in result.stdout
    assert "Расхождений: 2" in result.stdout and "--apply" in result.stdout
    assert (board.unit.read_bytes(), board.agent_files()) == before
    assert board.calls() == []


def test_apply_installs_the_unit_and_reloads_systemd_without_starting_it(tmp_path):
    board = Board(tmp_path)
    board.install_unit(OLD_UNIT)
    board.install_agent()

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert board.unit.read_bytes() == (REPO / "host/sound/robbox-sound.service").read_bytes()
    # Контейнеры не трогаются: юнит не запускают и не перезапускают, только перечитывают описание.
    assert board.calls("systemctl") == ["systemctl daemon-reload"]
    assert "приведено к чекауту: 1" in result.stdout


def test_apply_brings_an_old_agent_to_the_checkout_and_keeps_its_settings(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent(version="0.1.0", drop="cancel.py")

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert board.agent_files() == checkout_agent(), "код агента на плате равен коду из чекаута файл в файл"
    assert board.env.read_text(encoding="utf-8") == BOARD_ENV, "режим и реестр агента — настройка платы, не чекаута"
    # Таймер и юниты только спрашивают: установщик узнаёт, включён ли таймер, чтобы честно это назвать.
    assert sorted(board.calls("systemctl")) == [
        "systemctl is-active chuangong.service",
        "systemctl is-enabled --quiet chuangong.timer",
    ], "таймер и юниты не трогают"
    assert "агент приведён к чекауту" in result.stdout


def test_same_version_with_different_code_is_synced(tmp_path):
    """Версию поднимают не в каждом PR: 09.12 на платах и в develop стояла 0.2.3 при разном коде."""
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    (board.agent / "status.py").write_text("# код прошлого коммита\n", encoding="utf-8")

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert "отличается от чекаута (код)" in result.stdout
    assert board.agent_files() == checkout_agent()


def test_failed_agent_install_is_an_error_and_the_old_code_stays(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent(version="0.1.0")
    before = board.agent_files()

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo", FAKE_SUDO_FAIL="install.sh")

    assert result.returncode == 1
    assert "install.sh завершился с ошибкой" in result.stderr
    assert board.agent_files() == before


def test_changed_timer_is_installed_and_the_running_timer_takes_the_new_schedule(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    (board.systemd / "chuangong.timer").write_text("[Timer]\nOnUnitInactiveSec=1h\n", encoding="utf-8")

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert "chuangong.timer" in result.stdout
    assert (board.systemd / "chuangong.timer").read_bytes() == (AGENT_SRC / "systemd/chuangong.timer").read_bytes()
    # try-restart: активный таймер берёт новое расписание, выключенный остаётся выключенным.
    assert "systemctl try-restart chuangong.timer" in board.calls("systemctl")
    assert not any(call.split()[1] in ("enable", "start", "restart") for call in board.calls("systemctl"))


def test_new_code_alone_does_not_restart_the_timer(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent(version="0.1.0")

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    timer_calls = [call for call in board.calls("systemctl") if "chuangong.timer" in call]
    assert timer_calls == ["systemctl is-enabled --quiet chuangong.timer"], "таймер только спрошен, не перезапущен"


def test_what_is_not_installed_on_the_board_is_not_installed_by_the_sync(tmp_path):
    """Первая установка — решение оператора (setup_node.sh), а не побочное действие деплоя."""
    board = Board(tmp_path)

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert not board.unit.exists()
    assert not (board.agent / "__init__.py").exists()
    assert result.stdout.count("не установлен — пропуск") == 2
    assert board.calls() == []


def test_vision_has_no_unit_in_host_and_only_the_agent_is_synced(tmp_path):
    """Юнит Vision Pi ставит свой шаг деплоя; в host/vision его нет."""
    board = Board(tmp_path, role="vision")
    board.install_agent(version="0.1.0")

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert "в чекауте нет host/vision/robbox-vision.service" in result.stdout
    assert board.agent_files() == checkout_agent()


def test_failed_unit_install_is_an_error_and_the_agent_is_still_synced(tmp_path):
    board = Board(tmp_path)
    board.install_unit(OLD_UNIT)
    board.install_agent(version="0.1.0")

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo", FAKE_SUDO_FAIL="robbox-sound.service")

    assert result.returncode == 1
    assert "установка не удалась" in result.stderr
    assert board.unit.read_text(encoding="utf-8") == OLD_UNIT
    assert board.agent_files() == checkout_agent(), "сбой одного файла не оставляет второй отставшим"
    assert "не удалось привести к чекауту: 1 из 6" in result.stderr


def test_failed_daemon_reload_is_an_error(tmp_path):
    board = Board(tmp_path)
    board.install_unit(OLD_UNIT)
    board.install_agent()

    result = board.run("--apply", FAKE_SYSTEMCTL_RC="1")

    assert result.returncode == 1
    assert "daemon-reload не удался" in result.stderr


def test_sudo_password_goes_to_stdin_of_every_command_and_never_to_its_arguments(tmp_path):
    """Без TTY пароль идёт в `sudo -S` через stdin — каждой команде, а не один раз в кэш.

    Кэш sudo без TTY привязан к pid родителя: вызов из подоболочки или конвейера его не видит
    (замер 09.12.2026 на трёх платах). В аргументах команд и в выводе пароля нет.
    """
    board = Board(tmp_path)
    board.install_unit(OLD_UNIT)
    board.install_agent(version="0.1.0")
    (board.bin / "fake-sudo").write_text(
        '#!/usr/bin/env bash\necho "sudo $*" >> "$FAKE_LOG"\n'
        'if [ "$1" = -S ]; then read -r secret; echo "stdin:${#secret}" >> "$FAKE_LOG"; shift 3; fi\nexec "$@"\n',
        encoding="utf-8",
    )

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo", SUDO_PASSWORD="s3cret-pass")

    assert result.returncode == 0, result.stderr
    sudo_calls = board.calls("sudo")
    assert len(sudo_calls) == 3, f"install юнита, daemon-reload, установщик агента: {sudo_calls}"
    assert all(call.startswith("sudo -S -p  ") for call in sudo_calls), sudo_calls
    assert board.calls("stdin:") == ["stdin:11"] * 3, "каждая команда получила пароль на stdin"
    assert "s3cret-pass" not in board.log.read_text(encoding="utf-8")
    assert "s3cret-pass" not in result.stdout + result.stderr
    assert board.agent_files() == checkout_agent()


def test_without_a_password_sudo_is_called_plainly(tmp_path):
    """С TTY пароль спрашивает сам sudo: скрипт не подсовывает ему пустой stdin."""
    board = Board(tmp_path)
    board.install_unit(OLD_UNIT)
    board.install_agent()

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo")

    assert result.returncode == 0, result.stderr
    assert board.calls("sudo") == [
        f"sudo install -m 0644 {REPO / 'host/sound/robbox-sound.service'} {board.unit}",
        "sudo systemctl daemon-reload",
    ]


def test_locale_that_the_board_does_not_have_adds_no_noise_of_its_own(tmp_path):
    """Раннер передаёт по ssh LC_ALL=en_US.UTF-8, а на Vision Pi и Sound Pi такой локали нет.

    Сам bash предупреждает об этом один раз на старте — это не наше. Но строки скрипта не должны добавлять
    свои предупреждения: в деплое 09.12.2026 их было по четыре на плату.
    """
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent(version="0.1.0")

    result = board.run("--apply", LC_ALL="xx_XX.UTF-8")

    assert result.returncode == 0, result.stderr
    assert "sync_host_files.sh: line" not in result.stderr, result.stderr
    assert board.agent_files() == checkout_agent()


def test_needrestart_file_puts_the_program_into_list_mode_and_nothing_else() -> None:
    """Единственная строка кода файла — режим списка; остальное — пояснение (#5364)."""
    code = [
        line.strip()
        for line in NEEDRESTART_SRC.read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.lstrip().startswith("#")
    ]
    assert code == ["$nrconf{restart} = 'l';"]


def test_needrestart_file_is_installed_on_a_board_that_has_needrestart(tmp_path):
    """10.12.2026 на платах файла не было: needrestart сам перезапускал сеть, время, containerd и hailort."""
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_needrestart()

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert board.needrestart.read_bytes() == NEEDRESTART_SRC.read_bytes()
    assert "приведено к чекауту: 1" in result.stdout
    assert "службы не перезапускались" in result.stdout
    assert board.calls() == [], "файл настройки: ни одной службы скрипт не трогает"


def test_show_names_the_missing_needrestart_file_and_writes_nothing(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_needrestart()

    result = board.run()

    assert result.returncode == 0, result.stderr
    assert "needrestart 50-robbox.conf: на плате нет" in result.stdout
    assert "Расхождений: 1" in result.stdout and "--apply" in result.stdout
    assert not board.needrestart.exists()


def test_needrestart_file_edited_on_the_board_returns_to_the_checkout(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_needrestart("$nrconf{restart} = 'a';\n")

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert "needrestart 50-robbox.conf: отличается от чекаута" in result.stdout
    assert "-$nrconf{restart} = 'a';" in result.stdout, "разница показана: видно, что было на плате"
    assert board.needrestart.read_bytes() == NEEDRESTART_SRC.read_bytes()


def test_needrestart_file_that_matches_is_left_alone(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_needrestart(NEEDRESTART_SRC.read_text(encoding="utf-8"))

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo")

    assert result.returncode == 0, result.stderr
    assert "needrestart 50-robbox.conf: совпадает с чекаутом" in result.stdout
    assert "расхождений нет" in result.stdout
    assert board.calls() == []


def test_board_without_needrestart_gets_no_file(tmp_path):
    """Каталога /etc/needrestart/conf.d нет — программы нет; скрипт каталог не создаёт."""
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert "needrestart на плате не установлен" in result.stdout
    assert not board.needrestart.parent.exists()


def test_failed_needrestart_install_is_an_error_and_the_rest_is_still_synced(tmp_path):
    board = Board(tmp_path)
    board.install_unit(OLD_UNIT)
    board.install_agent()
    board.install_needrestart()

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo", FAKE_SUDO_FAIL="50-robbox.conf")

    assert result.returncode == 1
    assert "needrestart 50-robbox.conf: установка не удалась" in result.stderr
    assert "не удалось привести к чекауту: 1 из 6" in result.stderr
    assert not board.needrestart.exists()
    assert board.unit.read_bytes() == (REPO / "host/sound/robbox-sound.service").read_bytes()


def test_containerd_file_gives_the_service_more_than_the_default_ninety_seconds() -> None:
    """Единственная настройка файла — срок старта; он длиннее 90 с, которых Vision Pi не хватало (#5324)."""
    code = [
        line.strip()
        for line in CONTAINERD_SRC.read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.lstrip().startswith("#")
    ]
    assert code[0] == "[Service]"
    assert len(code) == 2 and code[1].startswith("TimeoutStartSec=")
    assert 180 <= int(code[1].split("=", 1)[1]) <= 900


def test_containerd_timeout_is_installed_on_a_board_that_has_containerd(tmp_path):
    """Vision Pi 10.12.2026: containerd не уложился в 90 с, docker упал, юнит стека отменился."""
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_containerd()

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert board.containerd_timeout.read_bytes() == CONTAINERD_SRC.read_bytes()
    assert "приведено к чекауту: 1" in result.stdout
    assert "containerd не перезапускался" in result.stdout
    # Срок действует со следующего старта службы: работающий containerd и контейнеры не трогаются.
    assert board.calls("systemctl") == ["systemctl daemon-reload"]


def test_show_names_the_missing_containerd_timeout_and_writes_nothing(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_containerd()

    result = board.run()

    assert result.returncode == 0, result.stderr
    assert "containerd 10-robbox-start-timeout.conf: на плате нет" in result.stdout
    assert "Расхождений: 1" in result.stdout and "--apply" in result.stdout
    assert not board.containerd_timeout.parent.exists()
    assert board.calls() == []


def test_containerd_timeout_edited_on_the_board_returns_to_the_checkout(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_containerd("[Service]\nTimeoutStartSec=30\n")

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert "containerd 10-robbox-start-timeout.conf: отличается от чекаута" in result.stdout
    assert "-TimeoutStartSec=30" in result.stdout, "разница показана: видно, что было на плате"
    assert board.containerd_timeout.read_bytes() == CONTAINERD_SRC.read_bytes()


def test_containerd_timeout_that_matches_is_left_alone(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_containerd(CONTAINERD_SRC.read_text(encoding="utf-8"))

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo")

    assert result.returncode == 0, result.stderr
    assert "containerd 10-robbox-start-timeout.conf: совпадает с чекаутом" in result.stdout
    assert "расхождений нет" in result.stdout
    assert board.calls() == []


def test_board_without_containerd_gets_no_timeout_file(tmp_path):
    """Юнита containerd.service нет — программы нет; скрипт каталог containerd.service.d не создаёт."""
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert "containerd на плате не установлен" in result.stdout
    assert not board.containerd_timeout.parent.exists()


def test_failed_containerd_timeout_install_is_an_error_and_the_rest_is_still_synced(tmp_path):
    board = Board(tmp_path)
    board.install_unit(OLD_UNIT)
    board.install_agent()
    board.install_containerd()

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo", FAKE_SUDO_FAIL="10-robbox-start-timeout.conf")

    assert result.returncode == 1
    assert "containerd 10-robbox-start-timeout.conf: установка не удалась" in result.stderr
    assert "не удалось привести к чекауту: 1 из 6" in result.stderr
    assert not board.containerd_timeout.exists()
    assert board.unit.read_bytes() == (REPO / "host/sound/robbox-sound.service").read_bytes()


def test_clock_save_is_installed_and_its_timer_started_on_a_board_that_has_chrony(tmp_path):
    """10.12.2026 после обрыва питания платы стартовали с 29.09 и 12.10 (#5349)."""
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_chrony()

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert board.clock_matches()
    assert os.access(board.clock_script, os.X_OK), "скрипт запускает служба: он исполняемый"
    assert "приведено к чекауту: 1" in result.stdout
    assert "таймер включён" in result.stdout
    assert board.calls("systemctl") == ["systemctl daemon-reload", "systemctl enable --now robbox-clock-save.timer"]


def test_show_names_the_missing_clock_save_and_writes_nothing(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_chrony()

    result = board.run()

    assert result.returncode == 0, result.stderr
    assert "часы robbox-clock-save: на плате нет" in result.stdout
    assert "Расхождений: 1" in result.stdout and "--apply" in result.stdout
    assert not board.clock_script.exists()
    assert not (board.systemd / "robbox-clock-save.timer").exists()
    assert board.calls() == []


def test_changed_clock_script_is_updated_and_the_timer_is_left_as_it_is(tmp_path):
    """Таймер, который выключили руками, обновление скрипта не включает."""
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_chrony(clock_files=True)
    board.clock_script.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert "часы robbox-clock-save: отличается от чекаута (скрипт)" in result.stdout
    assert board.clock_matches()
    assert "таймер не включался и не выключался" in result.stdout
    assert board.calls("systemctl") == ["systemctl daemon-reload"]


def test_changed_clock_timer_takes_the_new_schedule_only_if_it_runs(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_chrony(clock_files=True)
    (board.systemd / "robbox-clock-save.timer").write_text("[Timer]\nOnUnitActiveSec=3600\n", encoding="utf-8")

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert board.clock_matches()
    assert board.calls("systemctl") == ["systemctl daemon-reload", "systemctl try-restart robbox-clock-save.timer"]


def test_clock_save_that_matches_is_left_alone(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_chrony(clock_files=True)

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo")

    assert result.returncode == 0, result.stderr
    assert "часы robbox-clock-save: совпадает с чекаутом" in result.stdout
    assert "расхождений нет" in result.stdout
    assert board.calls() == []


def test_board_without_chrony_gets_no_clock_save(tmp_path):
    """Каталога /etc/chrony нет — скрипту часов некого спросить; файлы не ставятся."""
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert "chrony на плате не установлен" in result.stdout
    assert not board.clock_script.exists()


def test_failed_clock_timer_start_is_an_error(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_chrony()

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo", FAKE_SUDO_FAIL="--now")

    assert result.returncode == 1
    assert "таймер не включился" in result.stderr
    assert "не удалось привести к чекауту: 1 из 6" in result.stderr


def test_docker_log_repair_is_installed_and_enabled_on_a_board_that_has_docker(tmp_path):
    """10.12.2026 после обрыва питания ``docker logs`` показывал журнал только до выключения (#5384)."""
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_docker()

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert board.docker_log_repair_matches()
    assert os.access(board.docker_log_script, os.X_OK), "скрипт запускает служба: он исполняемый"
    assert "приведено к чекауту: 1" in result.stdout
    assert "юнит включён" in result.stdout
    # Включён, но не запущен: при работающем docker журналы никто не трогает, docker не перезапускается.
    assert board.calls("systemctl") == ["systemctl daemon-reload", f"systemctl enable {DOCKER_LOG_UNIT}"]


def test_show_names_the_missing_docker_log_repair_and_writes_nothing(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_docker()

    result = board.run()

    assert result.returncode == 0, result.stderr
    assert "журналы robbox-docker-log-repair: на плате нет" in result.stdout
    assert "Расхождений: 1" in result.stdout and "--apply" in result.stdout
    assert not board.docker_log_script.exists()
    assert not (board.systemd / DOCKER_LOG_UNIT).exists()
    assert board.calls() == []


def test_changed_docker_log_repair_script_is_updated_and_the_unit_is_left_as_it_is(tmp_path):
    """Юнит, который выключили руками, обновление скрипта не включает."""
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_docker(log_repair_files=True)
    board.docker_log_script.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert "журналы robbox-docker-log-repair: отличается от чекаута (скрипт)" in result.stdout
    assert board.docker_log_repair_matches()
    assert "юнит не включался и не выключался" in result.stdout
    assert board.calls("systemctl") == ["systemctl daemon-reload"]


def test_docker_log_repair_that_matches_is_left_alone(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_docker(log_repair_files=True)

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo")

    assert result.returncode == 0, result.stderr
    assert "журналы robbox-docker-log-repair: совпадает с чекаутом" in result.stdout
    assert "расхождений нет" in result.stdout
    assert board.calls() == []


def test_board_without_docker_gets_no_log_repair(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert "docker на плате не установлен" in result.stdout
    assert not board.docker_log_script.exists()
    assert not (board.systemd / DOCKER_LOG_UNIT).exists()


def test_failed_docker_log_repair_enable_is_an_error(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_docker()

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo", FAKE_SUDO_FAIL="enable")

    assert result.returncode == 1
    assert "юнит не включился" in result.stderr
    assert "не удалось привести к чекауту: 1 из 6" in result.stderr


@pytest.mark.parametrize("args", [(), ("--role", "katana"), ("--role", "sound", "--restart")])
def test_bad_arguments(tmp_path, args):
    result = subprocess.run(["bash", str(SCRIPT), *args], capture_output=True, text=True, encoding="utf-8", timeout=30)

    assert result.returncode == 2
