"""scripts/deploy/sync_host_files.sh: юнит автозапуска, агент chuangong, настройка needrestart, срок старта
containerd, таймер часов, починка журналов контейнеров, файл sshd, настройки chrony, правило udev платы датчиков,
юнит ровной отправки TCP, настройка ARP, список ключей ssh, правило sudo и юниты чистого выключения на плате следуют
чекауту (#4375, #5324, #5349, #5364, #5384, #5396, #5400, #5535, #5611, #5711, #5952).

Скрипт идёт по-настоящему, через bash, на «плате» в каталоге теста (``--root``). ``systemctl``, ``sshd``, ``udevadm``,
``sysctl``, ``ip``, ``ping`` и ``visudo`` подменены в PATH и пишут свои аргументы в журнал; повышения прав нет.
Агента ставит настоящий ``host/chuangong/install.sh`` — в тот же подменённый корень, как в его собственных тестах.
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
BOOT_TRACE_SRC = REPO / "host" / "common" / "boot-trace"
BOOT_TRACE_UNIT = "robbox-boot-trace.service"
VISION_MASKED = REPO / "host" / "vision" / "masked-units.txt"
SSHD_IPQOS_SRC = REPO / "host" / "common" / "ssh" / "10-ipqos-none.conf"
SSHD_KEYS_ONLY_SRC = REPO / "host" / "common" / "ssh" / "05-keys-only.conf"
CHRONY_SETUP = REPO / "scripts" / "maintenance" / "setup_chrony.sh"
SENSOR_HUB_UDEV_SRC = REPO / "host" / "sound" / "udev" / "99-robbox-sensor-hub.rules"
TCP_PACING_UNIT = "robbox-tcp-pacing.service"
TCP_PACING_SRC = REPO / "host" / "main" / "net" / TCP_PACING_UNIT
ARP_SYSCTL_SRC = REPO / "host" / "common" / "sysctl" / "60-robbox-arp.conf"
AUTHORIZED_KEYS_SRC = REPO / "host" / "common" / "ssh" / "authorized_keys"
SUDO_RULE_SRC = REPO / "host" / "common" / "sudo" / "robbox-ros2"
POWER_OFF_SRC = REPO / "host" / "common" / "power"
POWER_OFF_UNITS = ("robbox-power-off.path", "robbox-power-off.service")
pytestmark = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

OLD_UNIT = "[Service]\nExecStart=/usr/bin/docker compose up -d --pull never\n"
BOARD_ENV = "CHUANGONG_NODE=sound\nCHUANGONG_MODE=observe\nCHUANGONG_REGISTRY=http://registry.example:5000\n"
# /etc/chrony/chrony.conf на платах 12.12.2026, до #5349: так его писал setup_chrony.sh. У клиента три шага.
BOARD_CLIENT_CHRONY_CONF = """\
# managed-by: scripts/maintenance/setup_chrony.sh (ADR-0137)
# role: {role}
# Не править руками: перезаписывается setup_chrony.sh. Обоснование — docs/adr/0137-*.md

# Только Main Pi (проводной линк). Внешних пулов нет намеренно:
# межпайное расхождение не должно зависеть от интернета (ADR-0137).
server {server} iburst prefer minpoll 2 maxpoll 4

driftfile /var/lib/chrony/chrony.drift
makestep 1.0 3
rtcsync
logdir /var/log/chrony
"""
BOARD_MAIN_CHRONY_CONF = """\
# managed-by: scripts/maintenance/setup_chrony.sh (ADR-0137)
# role: main
# Не править руками: перезаписывается setup_chrony.sh. Обоснование — docs/adr/0137-*.md

# Внешнее время (абсолютное). Межпайное — от этого не зависит (Vision ходит только сюда).
pool ru.pool.ntp.org iburst maxsources 2
pool 0.ru.pool.ntp.org iburst maxsources 2
pool 1.ru.pool.ntp.org iburst maxsources 2
pool pool.ntp.org iburst maxsources 2

# Раздаём время Vision Pi.
allow {subnet}
# Без интернета продолжаем раздавать своё время: общее для двух Pi важнее абсолютного.
local stratum 10

driftfile /var/lib/chrony/chrony.drift
makestep 1.0 3
rtcsync
logdir /var/log/chrony
"""
# Служба работает, только если тест назвал её в FAKE_ACTIVE_UNITS. chrony не стартует с настройками,
# в которых есть строка FAKE_CHRONY_REJECTS: настоящий chronyd на непонятной строке выходит с ошибкой.
FAKE_SYSTEMCTL = r"""#!/usr/bin/env bash
echo "systemctl $*" >> "$FAKE_LOG"
if [ "$1" = is-active ]; then
    case " ${FAKE_ACTIVE_UNITS:-} " in
        *" $2 "*)
            echo active
            exit 0
            ;;
    esac
    echo inactive
    exit 3
fi
# mask: ставит маску (ссылку на /dev/null) в $FAKE_SYSTEMD_DIR, как настоящий systemctl; FAKE_MASK_FAIL — отказ,
# FAKE_MASK_NOOP — «успех» без маски.
if [ "$1" = mask ]; then
    [ -z "${FAKE_MASK_FAIL:-}" ] || exit 1
    if [ -z "${FAKE_MASK_NOOP:-}" ]; then
        for unit in "$@"; do
            case "$unit" in
                mask | --*) ;;
                *) ln -sfn /dev/null "$FAKE_SYSTEMD_DIR/$unit" ;;
            esac
        done
    fi
    exit 0
fi
if [ "$1" = restart ] && [ "$2" = chrony ] && [ -n "${FAKE_CHRONY_REJECTS:-}" ] \
    && grep -qF -- "$FAKE_CHRONY_REJECTS" "$FAKE_CHRONY_CONF" 2> /dev/null; then
    echo "Job for chrony.service failed because the control process exited with error code." >&2
    exit 1
fi
exit "${FAKE_SYSTEMCTL_RC:-0}"
"""
# sshd: ``-t`` отвечает кодом FAKE_SSHD_TEST_RC; ``-T`` печатает действующее значение IPQoS так, как его складывает
# настоящий sshd с Include в начале sshd_config: последнее значение из файлов sshd_config.d по порядку имён и
# самого sshd_config (замер 12.12.2026 на OpenSSH 8.9, 9.2, 9.6 и 10.2); без строки IPQoS — значение, которое
# стояло на платах до #5535. Для PasswordAuthentication — первое значение в том же порядке, без строки — yes.
FAKE_SSHD = r"""#!/usr/bin/env bash
echo "sshd $*" >> "$FAKE_LOG"
mode=""
config=""
while [ "$#" -gt 0 ]; do
    case "$1" in
        -t) mode=test ;;
        -T) mode=dump ;;
        -f)
            config="$2"
            shift
            ;;
    esac
    shift
done
if [ "$mode" = test ]; then
    exit "${FAKE_SSHD_TEST_RC:-0}"
fi
value="$(cat "$(dirname "$config")"/sshd_config.d/*.conf "$config" 2> /dev/null \
    | sed -n 's/^IPQoS[[:space:]]*//p' | tail -n 1)"
case "$value" in
    "") value="lowdelay throughput" ;;
    *" "*) ;;
    *) value="$value $value" ;;
esac
echo "port 22"
echo "ipqos $value"
password="$(cat "$(dirname "$config")"/sshd_config.d/*.conf "$config" 2> /dev/null \
    | sed -n 's/^PasswordAuthentication[[:space:]]*//p' | head -n 1)"
echo "passwordauthentication ${password:-yes}"
"""
# udevadm отказывает на подкоманде из FAKE_UDEVADM_FAIL (control или trigger).
FAKE_UDEVADM = r"""#!/usr/bin/env bash
echo "udevadm $*" >> "$FAKE_LOG"
if [ -n "${FAKE_UDEVADM_FAIL:-}" ] && [ "$1" = "$FAKE_UDEVADM_FAIL" ]; then
    echo "udevadm: отказ" >&2
    exit 1
fi
exit 0
"""
# Правило на Sound Pi 12.12.2026 (чтение с платы): его писал setup_node.sh, когда плата датчиков была на ESP32
# и подключалась через TTL-USB конвертер. USB-номера модуля YD-RP2040 в нём нет.
BOARD_SENSOR_HUB_RULE = """\
# ROBBOX Sound Pi (ADR-0159): сенсорный хаб ESP32 через TTL-USB конвертер.
# Compose монтирует /dev/sensor_hub, а не /dev/ttyUSBN — номер плавает.
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", SYMLINK+="sensor_hub", MODE="0666"
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", SYMLINK+="sensor_hub", MODE="0666"
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d3", SYMLINK+="sensor_hub", MODE="0666"
SUBSYSTEM=="tty", ATTRS{idVendor}=="0403", ATTRS{idProduct}=="6001", SYMLINK+="sensor_hub", MODE="0666"
SUBSYSTEM=="tty", ATTRS{idVendor}=="067b", ATTRS{idProduct}=="2303", SYMLINK+="sensor_hub", MODE="0666"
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


# sysctl: состояние ядра — файл FAKE_SYSCTL_STATE со строками «ключ=значение» (последняя строка ключа действует).
# ``-p файл`` дописывает ключи файла (код FAKE_SYSCTL_P_RC; при FAKE_SYSCTL_P_IGNORES ядро «не принимает» значения),
# ``-w ключ=значение`` дописывает их, ``-n ключ`` печатает действующее значение.
FAKE_SYSCTL = r"""#!/usr/bin/env bash
echo "sysctl $*" >> "$FAKE_LOG"
state="$FAKE_SYSCTL_STATE"
case "$1" in
    -n)
        sed -n "s/^$2=//p" "$state" | tail -n 1
        ;;
    -p)
        rc="${FAKE_SYSCTL_P_RC:-0}"
        if [ "$rc" -ne 0 ]; then
            echo "sysctl: cannot open \"$2\"" >&2
            exit "$rc"
        fi
        if [ -z "${FAKE_SYSCTL_P_IGNORES:-}" ]; then
            sed -n 's/^\([a-z0-9_.]*\)[[:space:]]*=[[:space:]]*\(.*\)$/\1=\2/p' "$2" >> "$state"
        fi
        ;;
    -w)
        shift
        printf '%s\n' "$@" >> "$state"
        ;;
esac
"""
# ip: маршруты по умолчанию — FAKE_DEFAULT_ROUTES (как на Sound Pi 16.12.2026: Wi-Fi с метрикой 600 — первым,
# чтобы скрипт выбирал по метрике, а не по порядку строк); остальные вызовы только пишутся в журнал.
FAKE_IP = r"""#!/usr/bin/env bash
echo "ip $*" >> "$FAKE_LOG"
if [ "$*" = "-4 route show default" ]; then
    printf '%s\n' "${FAKE_DEFAULT_ROUTES-default via 10.1.1.1 dev wlan0 proto dhcp src 10.1.1.22 metric 600
default via 10.1.1.1 dev eth0 proto dhcp src 10.1.1.12 metric 100}"
fi
exit 0
"""
FAKE_PING = r"""#!/usr/bin/env bash
echo "ping $*" >> "$FAKE_LOG"
exit "${FAKE_PING_RC:-0}"
"""
FAKE_VISUDO = r"""#!/usr/bin/env bash
echo "visudo $*" >> "$FAKE_LOG"
if [ -n "${FAKE_VISUDO_REJECTS:-}" ]; then
    echo "$2:12:1: syntax error" >&2
    exit 1
fi
echo "$2: parsed OK"
"""
# Ядро платы 16.12.2026: значения ARP по умолчанию.
KERNEL_ARP_DEFAULTS = "net.ipv4.conf.all.arp_ignore=0\nnet.ipv4.conf.all.arp_announce=0\n"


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
        self.chrony_conf = self.chrony / "chrony.conf"
        self.clock_script = self.root / "usr/local/sbin/robbox-clock-save"
        # Юнита docker нет, пока тест не скажет, что docker на плате установлен.
        self.docker_unit = self.root / "usr/lib/systemd/system/docker.service"
        self.docker_log_script = self.root / "usr/local/sbin/robbox-docker-log-repair"
        # Файла давления нет, пока тест не скажет, что ядро платы его считает.
        self.psi_io = self.root / "proc/pressure/io"
        self.boot_trace_script = self.root / "usr/local/sbin/robbox-boot-trace"
        # Каталога sshd_config.d нет, пока тест не скажет, что sshd на плате его читает.
        self.sshd_config = self.root / "etc/ssh/sshd_config"
        self.sshd_ipqos = self.root / "etc/ssh/sshd_config.d/10-ipqos-none.conf"
        self.sshd_keys_only = self.root / "etc/ssh/sshd_config.d/05-keys-only.conf"
        # Правила udev платы датчиков нет, пока тест не скажет, что setup_node.sh его ставил.
        self.sensor_hub_udev = self.root / "etc/udev/rules.d/99-robbox-sensor-hub.rules"
        # Программы tc нет, пока тест не скажет, что iproute2 на плате установлен.
        self.tc = self.root / "usr/sbin/tc"
        self.tcp_pacing = self.systemd / TCP_PACING_UNIT
        # Каталога sysctl.d нет, пока тест не скажет, что он на плате есть.
        self.sysctl_dir = self.root / "etc/sysctl.d"
        self.arp_sysctl = self.sysctl_dir / "60-robbox-arp.conf"
        self.sysctl_state = tmp_path / "sysctl.state"
        self.sysctl_state.write_text(KERNEL_ARP_DEFAULTS, encoding="utf-8")
        # Каталога /home/ros2 нет, пока тест не скажет, что он на плате есть.
        self.home = self.root / "home/ros2"
        self.authorized_keys = self.home / ".ssh/authorized_keys"
        # Каталога sudoers.d нет, пока тест не скажет, что он на плате есть.
        self.sudo_rule = self.root / "etc/sudoers.d/robbox-ros2"
        self.log = tmp_path / "calls.log"
        self.bin = tmp_path / "bin"
        self.systemd.mkdir(parents=True)
        self.agent.mkdir(parents=True)
        self.env.parent.mkdir(parents=True)
        self.bin.mkdir()
        fakes = (
            ("systemctl", FAKE_SYSTEMCTL),
            ("fake-sudo", FAKE_SUDO),
            ("sshd", FAKE_SSHD),
            ("udevadm", FAKE_UDEVADM),
            ("sysctl", FAKE_SYSCTL),
            ("ip", FAKE_IP),
            ("ping", FAKE_PING),
            ("visudo", FAKE_VISUDO),
        )
        for name, text in fakes:
            (self.bin / name).write_text(text, encoding="utf-8")
            (self.bin / name).chmod(0o755)
        self.log.write_text("", encoding="utf-8")
        self.env.write_text(BOARD_ENV, encoding="utf-8")
        # Юниты выключения выкатка ставит на любую плату: они уже стоят, пока тест не уберёт.
        for unit in POWER_OFF_UNITS:
            shutil.copy(POWER_OFF_SRC / unit, self.systemd / unit)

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

    def install_sensor_hub_udev(self, text: str = BOARD_SENSOR_HUB_RULE) -> None:
        """Правило udev платы датчиков на плате стоит: по умолчанию то, что setup_node.sh писал до модуля YD-RP2040."""
        self.sensor_hub_udev.parent.mkdir(parents=True, exist_ok=True)
        self.sensor_hub_udev.write_text(text, encoding="utf-8")

    def install_tc(self, unit_text: str | None = None) -> None:
        """iproute2 на плате стоит (есть ``/usr/sbin/tc``); с ``unit_text`` — ещё и юнит ровной отправки с ним."""
        self.tc.parent.mkdir(parents=True, exist_ok=True)
        self.tc.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
        self.tc.chmod(0o755)
        if unit_text is not None:
            self.tcp_pacing.write_text(unit_text, encoding="utf-8")

    def install_sysctl_dir(self, text: str | None = None) -> None:
        """Каталог /etc/sysctl.d на плате есть; с ``text`` — ещё и наш файл ARP с таким содержимым."""
        self.sysctl_dir.mkdir(parents=True, exist_ok=True)
        if text is not None:
            self.arp_sysctl.write_text(text, encoding="utf-8")

    def install_home(self, keys: str | None = None) -> None:
        """Каталог ros2 на плате есть; с ``keys`` — ещё и список ключей ssh с таким содержимым."""
        self.home.mkdir(parents=True, exist_ok=True)
        if keys is not None:
            self.authorized_keys.parent.mkdir(exist_ok=True)
            self.authorized_keys.write_text(keys, encoding="utf-8")
            self.authorized_keys.chmod(0o600)

    def install_sudoers(self, rule: str | None = None) -> None:
        """Каталог /etc/sudoers.d на плате есть; с ``rule`` — ещё и наше правило с таким содержимым."""
        self.sudo_rule.parent.mkdir(parents=True, exist_ok=True)
        if rule is not None:
            self.sudo_rule.write_text(rule, encoding="utf-8")

    def kernel(self, key: str) -> str | None:
        """Действующее значение net.ipv4.conf.all.<key> в «ядре» подменённого sysctl."""
        values = [
            line.split("=", 1)[1]
            for line in self.sysctl_state.read_text(encoding="utf-8").splitlines()
            if line.startswith(f"net.ipv4.conf.all.{key}=")
        ]
        return values[-1] if values else None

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

    def checkout_chrony_conf(self, *extra: str) -> str:
        """Настройки chrony, какими их пишет ``setup_chrony.sh`` из чекаута для роли платы."""
        result = subprocess.run(
            ["bash", str(CHRONY_SETUP), "--print-config", "--role", self.role, *extra],
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=30,
            check=True,
        )
        return result.stdout

    def install_chrony_conf(self, text: str | None = None) -> None:
        """chrony на плате настроен: файл с ``text``, без ``text`` — как пишет чекаут. Файлы часов на месте."""
        self.install_chrony(clock_files=True)
        self.chrony_conf.write_text(self.checkout_chrony_conf() if text is None else text, encoding="utf-8")

    def install_docker(self, log_repair_files: bool = False) -> None:
        """docker на плате стоит (есть его юнит); с ``log_repair_files`` — ещё и починка журналов из чекаута."""
        self.docker_unit.parent.mkdir(parents=True, exist_ok=True)
        self.docker_unit.write_text("[Service]\nExecStart=/usr/bin/dockerd\n", encoding="utf-8")
        if log_repair_files:
            self.docker_log_script.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(DOCKER_LOG_SRC / "robbox-docker-log-repair.py", self.docker_log_script)
            shutil.copy(DOCKER_LOG_SRC / DOCKER_LOG_UNIT, self.systemd / DOCKER_LOG_UNIT)

    def install_sshd(self, text: str | None = None, include: bool = True) -> None:
        """sshd на плате читает ``sshd_config.d`` (каталог и строка Include); с ``text`` — ещё и наш файл."""
        self.sshd_ipqos.parent.mkdir(parents=True, exist_ok=True)
        head = "Include /etc/ssh/sshd_config.d/*.conf\n" if include else ""
        self.sshd_config.write_text(head + "KbdInteractiveAuthentication no\nUsePAM yes\n", encoding="utf-8")
        if text is not None:
            self.sshd_ipqos.write_text(text, encoding="utf-8")

    def install_psi(self, boot_trace_files: bool = False) -> None:
        """Ядро платы считает давление (есть ``/proc/pressure/io``); с ``boot_trace_files`` — ещё и запись загрузки."""
        self.psi_io.parent.mkdir(parents=True, exist_ok=True)
        self.psi_io.write_text("some avg10=0.00 avg60=0.00 avg300=0.00 total=0\n", encoding="utf-8")
        if boot_trace_files:
            self.boot_trace_script.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(BOOT_TRACE_SRC / "robbox-boot-trace.sh", self.boot_trace_script)
            shutil.copy(BOOT_TRACE_SRC / BOOT_TRACE_UNIT, self.systemd / BOOT_TRACE_UNIT)

    def power_off_matches(self) -> bool:
        files = [(POWER_OFF_SRC / unit, self.systemd / unit) for unit in POWER_OFF_UNITS]
        return all(target.exists() and source.read_bytes() == target.read_bytes() for source, target in files)

    def boot_trace_matches(self) -> bool:
        files = [
            (BOOT_TRACE_SRC / "robbox-boot-trace.sh", self.boot_trace_script),
            (BOOT_TRACE_SRC / BOOT_TRACE_UNIT, self.systemd / BOOT_TRACE_UNIT),
        ]
        return all(target.exists() and source.read_bytes() == target.read_bytes() for source, target in files)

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
            "FAKE_CHRONY_CONF": str(self.chrony_conf),
            "FAKE_SYSCTL_STATE": str(self.sysctl_state),
            "FAKE_SYSTEMD_DIR": str(self.systemd),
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
    assert "не удалось привести к чекауту: 1 из 17" in result.stderr


def test_failed_daemon_reload_is_an_error(tmp_path):
    board = Board(tmp_path)
    board.install_unit(OLD_UNIT)
    board.install_agent()

    result = board.run("--apply", FAKE_SYSTEMCTL_RC="1")

    assert result.returncode == 1
    assert "daemon-reload не удался" in result.stderr


def test_sudo_is_called_plainly(tmp_path):
    """Пароля у скрипта нет: на плате его не спрашивает правило, а у человека на терминале спросит сам sudo."""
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
    assert "не удалось привести к чекауту: 1 из 17" in result.stderr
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
    assert "не удалось привести к чекауту: 1 из 17" in result.stderr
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
    assert "не удалось привести к чекауту: 1 из 17" in result.stderr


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
    assert "не удалось привести к чекауту: 1 из 17" in result.stderr


@pytest.mark.parametrize("role", ["main", "vision", "sound"])
def test_boot_trace_is_installed_and_enabled_but_not_started(tmp_path, role):
    """#4533: холодный старт Vision Pi после пропажи питания — 2–7 минут; запись нужна с начала следующей загрузки."""
    board = Board(tmp_path, role=role)
    if role != "vision":
        board.install_unit()
    board.install_agent()
    board.install_psi()

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert board.boot_trace_matches()
    assert os.access(board.boot_trace_script, os.X_OK), "скрипт запускает служба: он исполняемый"
    assert "юнит включён, запишет следующую загрузку" in result.stdout
    # Включён, но не запущен: плата давно работает, запись первых минут сейчас не имеет смысла.
    assert board.calls("systemctl") == ["systemctl daemon-reload", f"systemctl enable {BOOT_TRACE_UNIT}"]


def test_show_names_the_missing_boot_trace_and_writes_nothing(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_psi()

    result = board.run()

    assert result.returncode == 0, result.stderr
    assert "запись загрузки robbox-boot-trace: на плате нет" in result.stdout
    assert "Расхождений: 1" in result.stdout
    assert not board.boot_trace_script.exists()
    assert board.calls() == []


def test_changed_boot_trace_script_is_updated_and_the_unit_is_left_as_it_is(tmp_path):
    """Юнит, который выключили руками, обновление скрипта не включает."""
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_psi(boot_trace_files=True)
    board.boot_trace_script.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert "запись загрузки robbox-boot-trace: отличается от чекаута (скрипт)" in result.stdout
    assert board.boot_trace_matches()
    assert "юнит не включался и не выключался" in result.stdout
    assert board.calls("systemctl") == ["systemctl daemon-reload"]


def test_boot_trace_that_matches_is_left_alone(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_psi(boot_trace_files=True)

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo")

    assert result.returncode == 0, result.stderr
    assert "запись загрузки robbox-boot-trace: совпадает с чекаутом" in result.stdout
    assert board.calls() == []


def test_board_whose_kernel_has_no_pressure_gets_no_boot_trace(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert "ядро не считает давление" in result.stdout
    assert not board.boot_trace_script.exists()
    assert not (board.systemd / BOOT_TRACE_UNIT).exists()


def test_boot_trace_unit_that_does_not_switch_on_is_an_error(tmp_path):
    # Имя теста без слова «enable»: подменённый sudo отказывает по подстроке в любом аргументе, а путь
    # временного каталога pytest берёт начало имени теста.
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_psi()

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo", FAKE_SUDO_FAIL="enable")

    assert result.returncode == 1
    assert "юнит не включился" in result.stderr
    assert "не удалось привести к чекауту: 1 из 17" in result.stderr


def test_sshd_file_stops_the_marking_and_sets_nothing_else() -> None:
    """Единственная строка настроек файла — ``IPQoS none``; остальное — пояснение (#5535)."""
    code = [
        line.strip()
        for line in SSHD_IPQOS_SRC.read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.lstrip().startswith("#")
    ]
    assert code == ["IPQoS none"]


def test_sshd_file_is_installed_checked_and_the_running_sshd_rereads_its_settings(tmp_path):
    """12.12.2026 ответы sshd плат с меткой 0x08 не доходили до сборочной машины: ssh без терминала висел."""
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_sshd()

    result = board.run("--apply", FAKE_ACTIVE_UNITS="ssh")

    assert result.returncode == 0, result.stderr
    assert board.sshd_ipqos.read_bytes() == SSHD_IPQOS_SRC.read_bytes()
    assert oct(board.sshd_ipqos.stat().st_mode & 0o777) == "0o644"
    assert "приведено к чекауту: 1" in result.stdout
    assert "действует ipqos none none, reload сделан" in result.stdout
    # Порядок: сначала sshd проверяет настройки и называет действующее значение, потом служба их перечитывает.
    # reload, не restart: открытые сеансы, и сеанс деплоя тоже, остаются.
    assert board.calls() == [
        f"sshd -t -f {board.sshd_config}",
        f"sshd -T -f {board.sshd_config}",
        "systemctl is-active ssh",
        "systemctl reload ssh",
    ]


def test_sshd_that_does_not_run_is_not_reloaded(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_sshd()

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert board.sshd_ipqos.read_bytes() == SSHD_IPQOS_SRC.read_bytes()
    assert "служба ssh не активна — файл подействует с её старта" in result.stdout
    assert board.calls("systemctl") == ["systemctl is-active ssh"]


def test_show_names_the_missing_sshd_file_and_writes_nothing(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_sshd()

    result = board.run()

    assert result.returncode == 0, result.stderr
    assert "sshd 10-ipqos-none.conf: на плате нет" in result.stdout
    assert "Расхождений: 1" in result.stdout and "--apply" in result.stdout
    assert not board.sshd_ipqos.exists()
    assert board.calls() == []


def test_sshd_file_put_by_hand_returns_to_the_checkout(tmp_path):
    """12.12.2026 файл на три платы положили руками, с другим пояснением: первый деплой заменяет его файлом чекаута."""
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_sshd("# положен руками\nIPQoS none\n")
    scratch = tmp_path / "scratch"
    scratch.mkdir()

    result = board.run("--apply", FAKE_ACTIVE_UNITS="ssh", TMPDIR=str(scratch))

    assert result.returncode == 0, result.stderr
    assert "sshd 10-ipqos-none.conf: отличается от чекаута" in result.stdout
    assert "-# положен руками" in result.stdout, "разница показана: видно, что было на плате"
    assert board.sshd_ipqos.read_bytes() == SSHD_IPQOS_SRC.read_bytes()
    assert "systemctl reload ssh" in board.calls("systemctl")
    assert list(scratch.iterdir()) == [], "копия прежнего файла для возврата убрана"


def test_sshd_file_that_matches_is_left_alone(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_sshd(SSHD_IPQOS_SRC.read_text(encoding="utf-8"))

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo", FAKE_ACTIVE_UNITS="ssh")

    assert result.returncode == 0, result.stderr
    assert "sshd 10-ipqos-none.conf: совпадает с чекаутом" in result.stdout
    assert "расхождений нет" in result.stdout
    assert board.calls() == [], "совпадающий файл: sshd не проверяют и не трогают"


@pytest.mark.parametrize("missing", ["directory", "include-line"])
def test_board_whose_sshd_does_not_read_the_directory_gets_no_file(tmp_path, missing):
    """Файл в каталоге, который sshd не читает, ничего бы не менял; каталог скрипт не создаёт."""
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_sshd(include=missing != "include-line")
    if missing == "directory":
        board.sshd_ipqos.parent.rmdir()

    result = board.run("--apply", FAKE_ACTIVE_UNITS="ssh")

    assert result.returncode == 0, result.stderr
    assert "sshd на плате не читает /etc/ssh/sshd_config.d" in result.stdout
    assert not board.sshd_ipqos.exists()
    assert board.sshd_ipqos.parent.exists() is (missing != "directory"), "каталог скрипт не создаёт и не убирает"
    assert board.calls() == []


def test_settings_that_sshd_rejects_do_not_stay_on_the_board(tmp_path):
    """С настройками, которые sshd не принимает, он не поднимется после перезагрузки: на плату будет не зайти."""
    board = Board(tmp_path)
    board.install_unit(OLD_UNIT)
    board.install_agent()
    board.install_sshd()

    result = board.run("--apply", FAKE_ACTIVE_UNITS="ssh", FAKE_SSHD_TEST_RC="255")

    assert result.returncode == 1
    assert "sshd -t не принял настройки с новым файлом; на плате возвращено прежнее состояние" in result.stderr
    assert "не удалось привести к чекауту: 1 из 17" in result.stderr
    assert not board.sshd_ipqos.exists()
    assert "systemctl reload ssh" not in board.calls("systemctl"), "работающий sshd непринятых настроек не читает"
    assert board.unit.read_bytes() == (REPO / "host/sound/robbox-sound.service").read_bytes()


def test_rejected_settings_bring_the_previous_file_back(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_sshd("# положен руками\nIPQoS none\n")
    scratch = tmp_path / "scratch"
    scratch.mkdir()

    result = board.run(
        "--apply",
        SYNC_HOST_SUDO="fake-sudo",
        FAKE_ACTIVE_UNITS="ssh",
        FAKE_SSHD_TEST_RC="255",
        TMPDIR=str(scratch),
    )

    assert result.returncode == 1
    assert "на плате возвращено прежнее состояние" in result.stderr
    assert board.sshd_ipqos.read_text(encoding="utf-8") == "# положен руками\nIPQoS none\n"
    assert "systemctl reload ssh" not in board.calls("systemctl")
    assert list(scratch.iterdir()) == [], "копия прежнего файла для возврата убрана"


def test_file_that_a_later_sshd_file_overrides_is_an_error_and_does_not_stay(tmp_path):
    """Для IPQoS sshd слушает последнее значение. Файл, который не действует, не должен выглядеть как «совпадает»."""
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_sshd()
    (board.sshd_ipqos.parent / "60-site.conf").write_text("IPQoS af21 cs1\n", encoding="utf-8")

    result = board.run("--apply", FAKE_ACTIVE_UNITS="ssh")

    assert result.returncode == 1
    assert "действующее значение IPQoS — «af21 cs1», а не «none none»" in result.stderr
    assert "на плате возвращено прежнее состояние" in result.stderr
    assert not board.sshd_ipqos.exists()
    assert "systemctl reload ssh" not in board.calls("systemctl")

    again = board.run("--apply", FAKE_ACTIVE_UNITS="ssh")

    assert again.returncode == 1, "следующий деплой повторяет попытку и предупреждение"


def test_earlier_sshd_file_with_its_own_ipqos_does_not_stop_the_install(tmp_path):
    """Значение из файла с более ранним именем наш файл перебивает: sshd слушает последнее."""
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_sshd()
    (board.sshd_ipqos.parent / "05-site.conf").write_text("IPQoS af21 cs1\n", encoding="utf-8")

    result = board.run("--apply", FAKE_ACTIVE_UNITS="ssh")

    assert result.returncode == 0, result.stderr
    assert board.sshd_ipqos.read_bytes() == SSHD_IPQOS_SRC.read_bytes()
    assert "действует ipqos none none" in result.stdout


def test_failed_sshd_reload_is_an_error_and_the_file_does_not_stay(tmp_path):
    """Работающий sshd остался на прежних настройках: файл убран, следующий деплой повторит попытку."""
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_sshd()

    result = board.run("--apply", FAKE_ACTIVE_UNITS="ssh", FAKE_SYSTEMCTL_RC="1")

    assert result.returncode == 1
    assert board.calls("systemctl") == ["systemctl is-active ssh", "systemctl reload ssh"]
    assert "systemctl reload ssh не удался" in result.stderr
    assert "на плате возвращено прежнее состояние" in result.stderr
    assert not board.sshd_ipqos.exists()


def test_failed_sshd_file_install_is_an_error_and_the_rest_is_still_synced(tmp_path):
    board = Board(tmp_path)
    board.install_unit(OLD_UNIT)
    board.install_agent()
    board.install_sshd()

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo", FAKE_SUDO_FAIL="10-ipqos-none.conf")

    assert result.returncode == 1
    assert "sshd 10-ipqos-none.conf: установка не удалась" in result.stderr
    assert "не удалось привести к чекауту: 1 из 17" in result.stderr
    assert not board.sshd_ipqos.exists()
    assert board.calls("sshd") == [], "файл не встал: проверять и перечитывать нечего"
    assert board.unit.read_bytes() == (REPO / "host/sound/robbox-sound.service").read_bytes()


def test_rejected_settings_that_cannot_be_removed_are_named_as_a_danger(tmp_path):
    """Вернуть прежнее не вышло: оператор должен узнать это до перезагрузки платы."""
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_sshd()
    (board.bin / "fake-sudo").write_text(
        '#!/usr/bin/env bash\necho "sudo $*" >> "$FAKE_LOG"\nif [ "$1" = rm ]; then exit 1; fi\nexec "$@"\n',
        encoding="utf-8",
    )

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo", FAKE_SSHD_TEST_RC="255")

    assert result.returncode == 1
    assert "вернуть прежнее состояние не удалось" in result.stderr
    assert "sudo sshd -t" in result.stderr and str(board.sshd_ipqos) in result.stderr
    assert "возвращено прежнее состояние" not in result.stderr
    assert board.sshd_ipqos.exists()


def chrony_board(tmp_path: Path, role: str = "sound", conf: str | None = None) -> Board:
    """Плата, на которой расходиться могут только настройки chrony: юнит, агент и файлы часов совпадают."""
    board = Board(tmp_path, role)
    if role != "vision":
        board.install_unit()
    board.install_agent()
    board.install_chrony_conf(conf)
    return board


@pytest.mark.parametrize("role", ["sound", "vision"])
def test_client_chrony_conf_gets_the_step_that_always_follows_main_pi_and_chrony_restarts(tmp_path, role):
    """12.12.2026 Sound Pi истратил три шага на сохранённые часы Main Pi и отставал от него на 23 минуты (#5349)."""
    board = chrony_board(tmp_path, role, BOARD_CLIENT_CHRONY_CONF.format(role=role, server="10.1.1.10"))
    scratch = tmp_path / "scratch"
    scratch.mkdir()

    result = board.run("--apply", FAKE_ACTIVE_UNITS="chrony", TMPDIR=str(scratch))

    assert result.returncode == 0, result.stderr
    assert "настройки chrony: отличается от чекаута" in result.stdout
    assert "-makestep 1.0 3" in result.stdout and "+makestep 1.0 -1" in result.stdout, "разница показана"
    assert board.chrony_conf.read_text(encoding="utf-8") == board.checkout_chrony_conf()
    assert "makestep 1.0 -1" in board.chrony_conf.read_text(encoding="utf-8").splitlines()
    assert oct(board.chrony_conf.stat().st_mode & 0o777) == "0o644"
    assert "приведено к чекауту: 1" in result.stdout
    assert "chrony перезапущен и сверяет часы заново" in result.stdout
    # chronyd читает настройки только при старте; перезапуск начинает счёт шагов заново.
    assert board.calls() == ["systemctl is-active chrony", "systemctl restart chrony"]
    assert list(scratch.iterdir()) == [], "временные файлы убраны"


def test_show_names_the_changed_chrony_line_and_writes_nothing(tmp_path):
    old = BOARD_CLIENT_CHRONY_CONF.format(role="sound", server="10.1.1.10")
    board = chrony_board(tmp_path, "sound", old)
    scratch = tmp_path / "scratch"
    scratch.mkdir()

    result = board.run(FAKE_ACTIVE_UNITS="chrony", TMPDIR=str(scratch))

    assert result.returncode == 0, result.stderr
    assert "настройки chrony: отличается от чекаута" in result.stdout
    assert "+makestep 1.0 -1" in result.stdout
    assert "Расхождений: 1" in result.stdout and "--apply" in result.stdout
    assert board.chrony_conf.read_text(encoding="utf-8") == old
    assert board.calls() == []
    assert list(scratch.iterdir()) == [], "временные файлы убраны"


def test_chrony_conf_that_matches_is_left_alone(tmp_path):
    board = chrony_board(tmp_path, "sound")

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo", FAKE_ACTIVE_UNITS="chrony")

    assert result.returncode == 0, result.stderr
    assert "настройки chrony: совпадает с чекаутом" in result.stdout
    assert "расхождений нет" in result.stdout
    assert board.calls() == [], "совпадающий файл: chrony не перезапускают"


@pytest.mark.parametrize("subnet", ["10.1.1.0/24", "192.168.50.0/24"], ids=["robot-network", "other-network"])
def test_main_pi_chrony_conf_written_before_the_change_matches_and_the_time_server_is_not_restarted(tmp_path, subnet):
    """Настройки Main Pi прежние: перезапуск сервера времени оставил бы обе клиентские платы без источника.

    Сеть ``allow`` задают при установке (ROBBOX_ALLOW_SUBNET); деплой её не меняет.
    """
    board = chrony_board(tmp_path, "main", BOARD_MAIN_CHRONY_CONF.format(subnet=subnet))

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo", FAKE_ACTIVE_UNITS="chrony")

    assert result.returncode == 0, result.stderr
    assert "настройки chrony: совпадает с чекаутом" in result.stdout
    assert board.chrony_conf.read_text(encoding="utf-8") == BOARD_MAIN_CHRONY_CONF.format(subnet=subnet)
    assert board.calls() == []


def test_time_server_address_given_at_install_is_kept(tmp_path):
    """Адрес Main Pi задают при установке (``--server``, ROBBOX_MAIN_HOST); деплой его не меняет."""
    board = chrony_board(tmp_path, "vision", BOARD_CLIENT_CHRONY_CONF.format(role="vision", server="10.1.1.20"))

    result = board.run("--apply", FAKE_ACTIVE_UNITS="chrony")

    assert result.returncode == 0, result.stderr
    installed = board.chrony_conf.read_text(encoding="utf-8")
    assert installed == board.checkout_chrony_conf("--server", "10.1.1.20")
    assert "server 10.1.1.20 iburst prefer minpoll 2 maxpoll 4" in installed.splitlines()
    assert "makestep 1.0 -1" in installed.splitlines()


def test_stopped_chrony_is_not_started_and_reads_the_file_when_it_starts(tmp_path):
    board = chrony_board(tmp_path, "sound", BOARD_CLIENT_CHRONY_CONF.format(role="sound", server="10.1.1.10"))

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert board.chrony_conf.read_text(encoding="utf-8") == board.checkout_chrony_conf()
    assert "служба chrony не активна — файл подействует с её старта" in result.stdout
    assert board.calls() == ["systemctl is-active chrony"]


def test_chrony_conf_that_setup_chrony_did_not_write_is_left_alone(tmp_path):
    """Файл пакета или файл, написанный руками, деплой не трогает: первая установка — setup_node.sh."""
    by_hand = "pool ntp.ubuntu.com iburst\nmakestep 1 3\n"
    board = chrony_board(tmp_path, "sound", by_hand)

    result = board.run("--apply", FAKE_ACTIVE_UNITS="chrony")

    assert result.returncode == 0, result.stderr
    assert "настройки chrony: /etc/chrony/chrony.conf писал не setup_chrony.sh" in result.stdout
    assert "расхождений нет" in result.stdout
    assert board.chrony_conf.read_text(encoding="utf-8") == by_hand
    assert board.calls() == []


def test_board_with_chrony_but_without_its_conf_file_gets_none(tmp_path):
    board = chrony_board(tmp_path, "sound")
    board.chrony_conf.unlink()

    result = board.run("--apply", FAKE_ACTIVE_UNITS="chrony")

    assert result.returncode == 0, result.stderr
    assert "настройки chrony: на плате нет /etc/chrony/chrony.conf — пропуск" in result.stdout
    assert not board.chrony_conf.exists()
    assert board.calls() == []


def test_chrony_conf_written_for_another_role_is_an_error_and_is_not_touched(tmp_path):
    """Клиент с настройками сервера или сервер с настройками клиента: деплой не выбирает, какая роль верна."""
    for_main = BOARD_MAIN_CHRONY_CONF.format(subnet="10.1.1.0/24")
    board = chrony_board(tmp_path, "sound", for_main)

    result = board.run("--apply", FAKE_ACTIVE_UNITS="chrony")

    assert result.returncode == 1
    assert "настройки chrony: файл на плате написан для роли «main», а плата — sound; файл не тронут" in result.stderr
    assert "не удалось привести к чекауту: 1 из 17" in result.stderr
    assert board.chrony_conf.read_text(encoding="utf-8") == for_main
    assert board.calls() == []


def test_settings_that_chronyd_rejects_bring_the_previous_file_back_and_chrony_runs_on_it(tmp_path):
    """С настройками, которые chronyd не принял, служба не стартует, и часы платы уходят от Main Pi."""
    old = BOARD_CLIENT_CHRONY_CONF.format(role="sound", server="10.1.1.10")
    board = chrony_board(tmp_path, "sound", old)
    scratch = tmp_path / "scratch"
    scratch.mkdir()

    result = board.run(
        "--apply",
        SYNC_HOST_SUDO="fake-sudo",
        FAKE_ACTIVE_UNITS="chrony",
        FAKE_CHRONY_REJECTS="makestep 1.0 -1",
        TMPDIR=str(scratch),
    )

    assert result.returncode == 1
    assert "chrony с новыми настройками не стартовал; прежний файл возвращён, chrony стартовал с ним" in result.stderr
    assert "не удалось привести к чекауту: 1 из 17" in result.stderr
    assert board.chrony_conf.read_text(encoding="utf-8") == old
    # Второй запуск — `restart`, а не `try-restart`: после неудачного старта служба уже не работает.
    assert board.calls("systemctl") == [
        "systemctl is-active chrony",
        "systemctl restart chrony",
        "systemctl restart chrony",
    ]
    assert list(scratch.iterdir()) == [], "копия прежнего файла для возврата убрана"

    again = board.run("--apply", FAKE_ACTIVE_UNITS="chrony", FAKE_CHRONY_REJECTS="makestep 1.0 -1")

    assert again.returncode == 1, "следующий деплой повторяет попытку и предупреждение"


def test_chrony_that_does_not_start_on_the_previous_file_either_is_named_as_a_danger(tmp_path):
    """Вернуть прежнее не вышло: оператор должен узнать, что плата осталась без chrony."""
    old = BOARD_CLIENT_CHRONY_CONF.format(role="sound", server="10.1.1.10")
    board = chrony_board(tmp_path, "sound", old)

    result = board.run("--apply", FAKE_ACTIVE_UNITS="chrony", FAKE_CHRONY_REJECTS="driftfile")

    assert result.returncode == 1
    assert "вернуть прежний файл или запустить chrony не удалось" in result.stderr
    assert "systemctl status chrony" in result.stderr and str(board.chrony_conf) in result.stderr
    assert "прежний файл возвращён" not in result.stderr
    assert board.chrony_conf.read_text(encoding="utf-8") == old


def test_failed_chrony_conf_install_is_an_error_and_the_rest_is_still_synced(tmp_path):
    old = BOARD_CLIENT_CHRONY_CONF.format(role="sound", server="10.1.1.10")
    board = chrony_board(tmp_path, "sound", old)
    board.install_unit(OLD_UNIT)
    scratch = tmp_path / "scratch"
    scratch.mkdir()

    result = board.run(
        "--apply",
        SYNC_HOST_SUDO="fake-sudo",
        FAKE_SUDO_FAIL="chrony.conf",
        FAKE_ACTIVE_UNITS="chrony",
        TMPDIR=str(scratch),
    )

    assert result.returncode == 1
    assert "настройки chrony: установка не удалась" in result.stderr
    assert "не удалось привести к чекауту: 1 из 17" in result.stderr
    assert board.chrony_conf.read_text(encoding="utf-8") == old
    assert "systemctl restart chrony" not in board.calls("systemctl"), "файл не встал: перезапускать нечего"
    assert board.unit.read_bytes() == (REPO / "host/sound/robbox-sound.service").read_bytes()
    assert list(scratch.iterdir()) == [], "временные файлы убраны"


def test_sensor_hub_rule_names_the_module_and_gives_every_device_the_same_name() -> None:
    """Каждая строка правила - последовательное устройство по USB-номерам и одно имя /dev/sensor_hub (#5611)."""
    code = [
        line.strip()
        for line in SENSOR_HUB_UDEV_SRC.read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.lstrip().startswith("#")
    ]
    ids = []
    for line in code:
        match = re.fullmatch(
            r'SUBSYSTEM=="tty", ATTRS\{idVendor\}=="([0-9a-f]{4})", ATTRS\{idProduct\}=="([0-9a-f]{4})", '
            r'SYMLINK\+="sensor_hub", MODE="0666"',
            line,
        )
        assert match, f"строка правила не того вида: {line}"
        ids.append(match.groups())
    assert ("2e8a", "800a") in ids, "нет модуля YD-RP2040 с прошивкой robot_sensor_hub"
    assert {("10c4", "ea60"), ("1a86", "7523"), ("1a86", "55d3"), ("0403", "6001"), ("067b", "2303")} <= set(ids)
    assert len(ids) == len(set(ids))


def test_sensor_hub_rule_from_before_the_module_gets_its_usb_id_and_udev_rereads_the_rules(tmp_path):
    """12.12.2026 правило на Sound Pi знало только TTL-USB конвертеры: модуль YD-RP2040 остался бы без имени."""
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_sensor_hub_udev()

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert board.sensor_hub_udev.read_bytes() == SENSOR_HUB_UDEV_SRC.read_bytes()
    assert "udev 99-robbox-sensor-hub.rules: отличается от чекаута" in result.stdout
    assert '+SUBSYSTEM=="tty", ATTRS{idVendor}=="2e8a", ATTRS{idProduct}=="800a"' in result.stdout
    assert "приведено к чекауту: 1" in result.stdout
    # Сначала правила перечитываются, потом повторный проход: уже подключённая плата получает имя без перетыкания.
    assert board.calls("udevadm") == ["udevadm control --reload-rules", "udevadm trigger --subsystem-match=tty"]
    assert board.calls("systemctl") == [], "ни одна служба не тронута"


def test_show_names_the_changed_sensor_hub_rule_and_writes_nothing(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_sensor_hub_udev()

    result = board.run()

    assert result.returncode == 0, result.stderr
    assert "udev 99-robbox-sensor-hub.rules: отличается от чекаута" in result.stdout
    assert "Расхождений: 1" in result.stdout and "--apply" in result.stdout
    assert board.sensor_hub_udev.read_text(encoding="utf-8") == BOARD_SENSOR_HUB_RULE
    assert board.calls() == []


def test_sensor_hub_rule_that_matches_is_left_alone(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_sensor_hub_udev(SENSOR_HUB_UDEV_SRC.read_text(encoding="utf-8"))

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo")

    assert result.returncode == 0, result.stderr
    assert "udev 99-robbox-sensor-hub.rules: совпадает с чекаутом" in result.stdout
    assert "расхождений нет" in result.stdout
    assert board.calls() == []


def test_board_where_setup_did_not_put_the_sensor_hub_rule_gets_none(tmp_path):
    """Первая установка - дело setup_node.sh: деплой правило не ставит, только держит равным чекауту."""
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert "udev 99-robbox-sensor-hub.rules: на плате не установлено" in result.stdout
    assert not board.sensor_hub_udev.exists()
    assert board.calls("udevadm") == []


@pytest.mark.parametrize("role", ["main", "vision"])
def test_sensor_hub_rule_is_a_sound_pi_matter(tmp_path, role):
    """Плата датчиков подключена к Sound Pi; файл с тем же именем на другой плате скрипт не трогает."""
    board = Board(tmp_path, role=role)
    if role == "main":
        board.install_unit()
    board.install_agent()
    board.install_sensor_hub_udev()

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert "99-robbox-sensor-hub.rules" not in result.stdout
    assert board.sensor_hub_udev.read_text(encoding="utf-8") == BOARD_SENSOR_HUB_RULE
    assert board.calls("udevadm") == []


def test_failed_sensor_hub_rule_install_is_an_error_and_the_rest_is_still_synced(tmp_path):
    board = Board(tmp_path)
    board.install_unit(OLD_UNIT)
    board.install_agent()
    board.install_sensor_hub_udev()

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo", FAKE_SUDO_FAIL="99-robbox-sensor-hub.rules")

    assert result.returncode == 1
    assert "udev 99-robbox-sensor-hub.rules: установка не удалась" in result.stderr
    assert "не удалось привести к чекауту: 1 из 17" in result.stderr
    assert board.sensor_hub_udev.read_text(encoding="utf-8") == BOARD_SENSOR_HUB_RULE
    assert board.calls("udevadm") == [], "правила не перечитываются, если файл не установлен"
    assert board.unit.read_bytes() == (REPO / "host/sound/robbox-sound.service").read_bytes()


@pytest.mark.parametrize(
    ("failing", "consequence"),
    [("control", "после перезагрузки"), ("trigger", "после перетыкания")],
)
def test_failed_udev_step_is_an_error_that_says_when_the_rule_takes_effect(tmp_path, failing, consequence):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_sensor_hub_udev()

    result = board.run("--apply", FAKE_UDEVADM_FAIL=failing)

    assert result.returncode == 1
    assert consequence in result.stderr
    assert board.sensor_hub_udev.read_bytes() == SENSOR_HUB_UDEV_SRC.read_bytes(), "файл уже установлен"


def unit_settings(path: Path) -> list[str]:
    """Строки юнита без комментариев и пустых строк."""
    lines = path.read_text(encoding="utf-8").splitlines()
    return [line.strip() for line in lines if line.strip() and not line.lstrip().startswith("#")]


def test_pacing_unit_puts_fq_on_eth0_only_and_takes_it_back_on_stop() -> None:
    """Юнит трогает одну дисциплину очереди на одном интерфейсе: can0, can1 и мосты docker остаются как были."""
    settings = unit_settings(TCP_PACING_SRC)

    assert "ExecStart=/usr/sbin/tc qdisc replace dev eth0 root fq" in settings
    assert "ExecStop=/usr/sbin/tc qdisc replace dev eth0 root fq_codel" in settings
    assert [line for line in settings if line.startswith("Exec")] == [
        "ExecStart=/usr/sbin/tc qdisc replace dev eth0 root fq",
        "ExecStop=/usr/sbin/tc qdisc replace dev eth0 root fq_codel",
    ]
    # Без RemainAfterExit oneshot считается остановленным сразу после запуска: ExecStop вернул бы fq_codel тут же.
    assert "Type=oneshot" in settings and "RemainAfterExit=yes" in settings
    assert "ConditionPathExists=/sys/class/net/eth0" in settings
    assert "WantedBy=multi-user.target" in settings


def test_main_pi_without_the_pacing_unit_gets_it_enabled_and_started(tmp_path):
    """13.12.2026 на Main Pi стоял fq_codel: окно TCP уходило пачкой, шлюз площадки повторял 0,51 % сегментов."""
    board = Board(tmp_path, role="main")
    board.install_unit()
    board.install_agent()
    board.install_tc()

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert board.tcp_pacing.read_bytes() == TCP_PACING_SRC.read_bytes()
    assert f"ровная отправка {TCP_PACING_UNIT}: на плате нет" in result.stdout
    assert "приведено к чекауту: 1" in result.stdout
    # Запуск сразу: fq встаёт на eth0 этой же выкаткой, а не после перезагрузки платы.
    assert board.calls("systemctl") == ["systemctl daemon-reload", f"systemctl enable --now {TCP_PACING_UNIT}"]


def test_show_names_the_missing_pacing_unit_and_writes_nothing(tmp_path):
    board = Board(tmp_path, role="main")
    board.install_unit()
    board.install_agent()
    board.install_tc()

    result = board.run()

    assert result.returncode == 0, result.stderr
    assert f"ровная отправка {TCP_PACING_UNIT}: на плате нет" in result.stdout
    assert "Расхождений: 1" in result.stdout and "--apply" in result.stdout
    assert not board.tcp_pacing.exists()
    assert board.calls() == []


def test_pacing_unit_edited_on_the_board_returns_to_the_checkout_without_being_enabled(tmp_path):
    """Юнит, выключенный на плате руками, выкатка обратно не включает: только файл и перезапуск работающего."""
    board = Board(tmp_path, role="main")
    board.install_unit()
    board.install_agent()
    board.install_tc("[Service]\nType=oneshot\nExecStart=/usr/sbin/tc qdisc replace dev eth0 root pfifo_fast\n")

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert board.tcp_pacing.read_bytes() == TCP_PACING_SRC.read_bytes()
    assert f"ровная отправка {TCP_PACING_UNIT}: отличается от чекаута" in result.stdout
    assert "+ExecStart=/usr/sbin/tc qdisc replace dev eth0 root fq" in result.stdout
    assert board.calls("systemctl") == ["systemctl daemon-reload", f"systemctl try-restart {TCP_PACING_UNIT}"]


def test_pacing_unit_that_matches_is_left_alone(tmp_path):
    board = Board(tmp_path, role="main")
    board.install_unit()
    board.install_agent()
    board.install_tc(TCP_PACING_SRC.read_text(encoding="utf-8"))

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo")

    assert result.returncode == 0, result.stderr
    assert f"ровная отправка {TCP_PACING_UNIT}: совпадает с чекаутом" in result.stdout
    assert "расхождений нет" in result.stdout
    assert board.calls() == []


@pytest.mark.parametrize("role", ["sound", "vision"])
def test_pacing_unit_is_a_main_pi_matter(tmp_path, role):
    """Замер сделан на Main Pi, с неё идёт поток шлюза площадки. На другие платы юнит не ставится."""
    board = Board(tmp_path, role=role)
    if role == "sound":
        board.install_unit()
    board.install_agent()
    board.install_tc()

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert TCP_PACING_UNIT not in result.stdout
    assert not board.tcp_pacing.exists()
    assert board.calls("systemctl") == []


def test_main_pi_without_tc_gets_no_pacing_unit(tmp_path):
    """Юнит зовёт /usr/sbin/tc. Без программы он упал бы при каждом старте платы."""
    board = Board(tmp_path, role="main")
    board.install_unit()
    board.install_agent()

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert f"ровная отправка {TCP_PACING_UNIT}: на плате нет /usr/sbin/tc" in result.stdout
    assert not board.tcp_pacing.exists()
    assert board.calls("systemctl") == []


def test_failed_pacing_unit_install_is_an_error_and_the_rest_is_still_synced(tmp_path):
    board = Board(tmp_path, role="main")
    board.install_unit(OLD_UNIT)
    board.install_agent()
    board.install_tc()

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo", FAKE_SUDO_FAIL=TCP_PACING_UNIT)

    assert result.returncode == 1
    assert f"ровная отправка {TCP_PACING_UNIT}: установка не удалась" in result.stderr
    assert "не удалось привести к чекауту: 1 из 17" in result.stderr
    assert not board.tcp_pacing.exists()
    assert f"systemctl enable --now {TCP_PACING_UNIT}" not in board.calls("systemctl"), "нет файла — нечего включать"
    assert board.unit.read_bytes() == (REPO / "host/main/robbox-main.service").read_bytes()


def test_pacing_unit_that_does_not_start_is_an_error_that_says_what_is_missing(tmp_path):
    board = Board(tmp_path, role="main")
    board.install_unit()
    board.install_agent()
    board.install_tc()

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo", FAKE_SUDO_FAIL="--now")

    assert result.returncode == 1
    assert "юнит установлен, но не включился — ровной отправки нет" in result.stderr
    assert board.tcp_pacing.read_bytes() == TCP_PACING_SRC.read_bytes(), "файл уже установлен"


def test_failed_restart_of_a_changed_pacing_unit_is_an_error(tmp_path):
    board = Board(tmp_path, role="main")
    board.install_unit()
    board.install_agent()
    board.install_tc("[Service]\nType=oneshot\nExecStart=/usr/sbin/tc qdisc replace dev eth0 root pfifo_fast\n")

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo", FAKE_SUDO_FAIL="try-restart")

    assert result.returncode == 1
    assert "юнит обновлён, но systemctl try-restart не удался" in result.stderr
    assert board.tcp_pacing.read_bytes() == TCP_PACING_SRC.read_bytes(), "файл уже установлен"


@pytest.mark.parametrize("args", [(), ("--role", "katana"), ("--role", "sound", "--restart")])
def test_bad_arguments(tmp_path, args):
    result = subprocess.run(["bash", str(SCRIPT), *args], capture_output=True, text=True, encoding="utf-8", timeout=30)

    assert result.returncode == 2


# --- #5952: ARP отвечает только адаптер, на котором адрес ------------------------------------------------------


def test_board_without_the_arp_file_gets_it_applied_and_asks_the_gateway_from_the_wire(tmp_path):
    """16.12.2026: 2 МБ на 10.1.1.10/.11/.12 пришли на wlan0 всех трёх плат — роутер учил их адреса за Wi-Fi."""
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_sysctl_dir()

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert board.arp_sysctl.read_bytes() == ARP_SYSCTL_SRC.read_bytes()
    assert "ARP одним адаптером 60-robbox-arp.conf: на плате нет" in result.stdout
    assert "действуют arp_ignore=1, arp_announce=2 (было 0 и 0)" in result.stdout
    assert (board.kernel("arp_ignore"), board.kernel("arp_announce")) == ("1", "2")
    assert board.calls("sysctl -p") == [f"sysctl -p {board.arp_sysctl}"]
    # Шлюз спрашивается с основного интерфейса — с наименьшей метрикой маршрута, а не с первой строки.
    assert board.calls("ip neigh") == ["ip neigh del 10.1.1.1 dev eth0"]
    assert board.calls("ping") == ["ping -c 1 -W 2 -I eth0 10.1.1.1"]
    assert "плата спросила шлюз 10.1.1.1 с eth0" in result.stdout
    assert "приведено к чекауту: 1" in result.stdout
    assert board.calls("systemctl") == [], "ни одна служба не тронута"


def test_show_names_the_missing_arp_file_and_changes_nothing(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_sysctl_dir()

    result = board.run()

    assert result.returncode == 0, result.stderr
    assert "ARP одним адаптером 60-robbox-arp.conf: на плате нет" in result.stdout
    assert "Расхождений: 1" in result.stdout
    assert not board.arp_sysctl.exists()
    assert board.calls() == []


def test_arp_file_that_matches_is_left_alone(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_sysctl_dir(ARP_SYSCTL_SRC.read_text(encoding="utf-8"))

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert "ARP одним адаптером 60-robbox-arp.conf: совпадает с чекаутом" in result.stdout
    assert board.calls() == [], "совпадающий файл: sysctl не зовут, шлюз не спрашивают"


def test_board_without_sysctl_dir_is_skipped(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert "ARP одним адаптером 60-robbox-arp.conf: на плате нет /etc/sysctl.d — пропуск" in result.stdout
    assert board.calls() == []


@pytest.mark.parametrize(
    ("env", "reason"),
    [
        ({"FAKE_SYSCTL_P_RC": "255"}, "sysctl -p не применил файл"),
        ({"FAKE_SYSCTL_P_IGNORES": "1"}, "после sysctl -p действуют arp_ignore=0, arp_announce=0, а не 1 и 2"),
    ],
)
def test_arp_file_the_kernel_did_not_take_is_rolled_back(tmp_path, env, reason):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_sysctl_dir("# прежний файл\nnet.ipv4.conf.all.arp_ignore = 0\n")
    scratch = tmp_path / "scratch"
    scratch.mkdir()

    result = board.run("--apply", TMPDIR=str(scratch), **env)

    assert result.returncode == 1
    assert reason in result.stderr, result.stderr
    assert "прежний файл и прежние значения ядра возвращены" in result.stderr
    assert "не удалось привести к чекауту: 1 из 17" in result.stderr
    assert board.arp_sysctl.read_text(encoding="utf-8") == "# прежний файл\nnet.ipv4.conf.all.arp_ignore = 0\n"
    assert (board.kernel("arp_ignore"), board.kernel("arp_announce")) == ("0", "0")
    assert board.calls("ping") == [], "шлюз не спрашивают, если настройка не встала"
    assert list(scratch.iterdir()) == [], "копия прежнего файла для возврата убрана"


def test_without_a_default_route_the_router_relearns_by_itself(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_sysctl_dir()

    result = board.run("--apply", FAKE_DEFAULT_ROUTES="")

    assert result.returncode == 0, result.stderr
    assert "маршрута по умолчанию нет — роутер переучит адрес платы при своей проверке" in result.stdout
    assert board.calls("ping") == []


def test_gateway_silent_to_ping_does_not_fail_the_sync(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_sysctl_dir()

    result = board.run("--apply", FAKE_PING_RC="1")

    assert result.returncode == 0, result.stderr
    assert "шлюз 10.1.1.1 не ответил на ping с eth0 — роутер переучит адрес платы при своей проверке" in result.stdout
    assert (board.kernel("arp_ignore"), board.kernel("arp_announce")) == ("1", "2")


# -- 13. лишние службы платы (#4533) ------------------------------------------------------------------------------


def masked_wanted() -> list[str]:
    lines = [line.split("#", 1)[0].strip() for line in VISION_MASKED.read_text(encoding="utf-8").splitlines()]
    return [line for line in lines if line]


def install_vendor_units(board: Board, units) -> None:
    """Службы пакетов Ubuntu на плате: файлы юнитов в /usr/lib/systemd/system."""
    vendor = board.root / "usr/lib/systemd/system"
    vendor.mkdir(parents=True, exist_ok=True)
    for unit in units:
        (vendor / unit).write_text("[Unit]\nDescription=пакет\n", encoding="utf-8")


def masked_on(board: Board) -> list[str]:
    return sorted(path.name for path in board.systemd.iterdir() if path.is_symlink() and os.readlink(path) == "/dev/null")


def test_vision_list_names_only_extra_services_and_never_the_stack():
    """Список — службы пакетов Ubuntu, которые плате не нужны; ничего из стека, сети, часов и доступа."""
    units = masked_wanted()
    assert units == sorted(set(units), key=units.index), "без повторов"
    assert {"ModemManager.service", "udisks2.service", "apport.service", "snapd.service", "snapd.socket"} <= set(units)
    for unit in units:
        assert re.fullmatch(r"[A-Za-z0-9@_.-]+\.(service|socket|path|timer)", unit), unit
        assert not re.search(r"docker|containerd|ssh|chrony|systemd|robbox|network|wpa|udev|dbus|hailo", unit, re.I), unit


def test_vision_show_names_the_unmasked_services_and_touches_nothing(tmp_path):
    board = Board(tmp_path, role="vision")
    board.install_agent()
    install_vendor_units(board, masked_wanted())

    result = board.run()

    assert result.returncode == 0, result.stderr
    assert "~ лишние службы платы: не замаскированы ModemManager.service" in result.stdout
    assert "Расхождений: 1" in result.stdout
    assert masked_on(board) == []
    assert board.calls("systemctl mask") == []


def test_vision_apply_masks_and_stops_them_in_one_call(tmp_path):
    board = Board(tmp_path, role="vision")
    board.install_agent()
    install_vendor_units(board, masked_wanted())

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert board.calls("systemctl mask") == ["systemctl mask --now " + " ".join(masked_wanted())]
    assert masked_on(board) == sorted(masked_wanted())
    assert "замаскированы и остановлены" in result.stdout and "контейнеры не трогались" in result.stdout
    again = board.run("--apply")
    assert f"= лишние службы платы: замаскированы ({len(masked_wanted())}" in again.stdout
    assert len(board.calls("systemctl mask")) == 1, "повторная выкатка маску не трогает"


def test_only_services_present_and_not_yet_masked_are_masked(tmp_path):
    board = Board(tmp_path, role="vision")
    board.install_agent()
    install_vendor_units(board, ["ModemManager.service", "udisks2.service", "snapd.service"])
    board.systemd.mkdir(parents=True, exist_ok=True)
    os.symlink("/dev/null", board.systemd / "udisks2.service")

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert board.calls("systemctl mask") == ["systemctl mask --now ModemManager.service snapd.service"]


def test_board_without_these_services_is_left_alone(tmp_path):
    board = Board(tmp_path, role="vision")
    board.install_agent()

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert "служб из host/vision/masked-units.txt на плате нет" in result.stdout
    assert board.calls("systemctl mask") == []


@pytest.mark.parametrize("role", ["main", "sound"])
def test_roles_without_a_list_mask_nothing(tmp_path, role):
    board = Board(tmp_path, role=role)
    board.install_unit()
    board.install_agent()
    install_vendor_units(board, masked_wanted())

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert f"в чекауте нет host/{role}/masked-units.txt — пропуск" in result.stdout
    assert board.calls("systemctl mask") == []


@pytest.mark.parametrize(
    "env, message",
    [
        ({"FAKE_MASK_FAIL": "1"}, "systemctl mask --now не удался"),
        ({"FAKE_MASK_NOOP": "1"}, "после маскировки не замаскирован"),
    ],
)
def test_failed_masking_is_an_error(tmp_path, env, message):
    board = Board(tmp_path, role="vision")
    board.install_agent()
    install_vendor_units(board, masked_wanted())

    result = board.run("--apply", **env)

    assert result.returncode == 1
    assert message in result.stderr
    assert "не удалось привести к чекауту: 1 из 17" in result.stderr


# -- 14. ключи ssh (#5400) ----------------------------------------------------------------------------------------

needs_ssh_keygen = pytest.mark.skipif(shutil.which("ssh-keygen") is None, reason="нужен ssh-keygen")


def key_with_comment(tmp_path: Path, comment: str) -> tuple[str, str]:
    """Свежий ключ с подписью ``comment``: строка для authorized_keys и отпечаток."""
    key = tmp_path / "stray_key"
    subprocess.run(
        ["ssh-keygen", "-q", "-t", "ed25519", "-N", "", "-C", comment, "-f", str(key)],
        stdin=subprocess.DEVNULL,
        timeout=30,
        check=True,
    )
    return key.with_suffix(".pub").read_text(encoding="utf-8"), fingerprint(key.with_suffix(".pub"))


def fingerprint(path: Path) -> str:
    shown = subprocess.run(
        ["ssh-keygen", "-l", "-f", str(path)], stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=30
    )
    return shown.stdout.split()[1]


def checkout_keys() -> str:
    return AUTHORIZED_KEYS_SRC.read_text(encoding="utf-8")


def checkout_keys_without(name: str) -> str:
    """Список из чекаута, каким он был до ключа ``name``."""
    kept = [line for line in checkout_keys().splitlines(keepends=True) if not line.endswith(f" {name}\n")]
    assert "".join(kept) != checkout_keys(), name
    return "".join(kept)


def test_board_without_the_ros2_home_gets_no_key_list(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert "— ключи ssh authorized_keys: на плате нет /home/ros2 — пропуск" in result.stdout
    assert not board.home.exists()


def test_matching_key_list_is_left_alone(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_home(checkout_keys())

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert "= ключи ssh authorized_keys: совпадает с чекаутом" in result.stdout
    assert "расхождений нет" in result.stdout
    assert [path.name for path in board.authorized_keys.parent.iterdir()] == ["authorized_keys"]


@needs_ssh_keygen
def test_show_names_the_new_key_and_only_the_fingerprint_of_a_removed_one(tmp_path):
    """Журнал выкатки в GitHub открыт всем, а в подписи старого ключа бывает почта."""
    stray, stray_fingerprint = key_with_comment(tmp_path, "someone@example.com")
    before = checkout_keys_without("hil-sandbox") + stray
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_home(before)

    result = board.run()

    assert result.returncode == 0, result.stderr
    assert "~ ключи ssh authorized_keys: отличается от чекаута" in result.stdout
    changes = [line.strip() for line in result.stdout.splitlines() if "SHA256:" in line]
    assert len(changes) == 2, result.stdout
    assert re.fullmatch(r"\+ SHA256:\S+ hil-sandbox", changes[0])
    assert changes[1] == f"- {stray_fingerprint}"
    assert "someone@example.com" not in result.stdout + result.stderr
    assert "Расхождений: 1" in result.stdout
    assert board.authorized_keys.read_text(encoding="utf-8") == before
    assert [path.name for path in board.authorized_keys.parent.iterdir()] == ["authorized_keys"]


@needs_ssh_keygen
def test_apply_replaces_the_key_list_without_sudo_and_keeps_the_old_one(tmp_path):
    """От root файл лёг бы с владельцем root, и sshd у ros2 его не прочитал бы: вход по ключам закрылся бы всем."""
    before = checkout_keys_without("hil-sandbox")
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_home(before)

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo")

    assert result.returncode == 0, result.stderr
    assert board.calls("sudo") == []
    assert board.authorized_keys.read_bytes() == AUTHORIZED_KEYS_SRC.read_bytes()
    assert oct(board.authorized_keys.stat().st_mode & 0o777) == "0o600"
    assert oct(board.authorized_keys.parent.stat().st_mode & 0o777) == "0o700"
    previous = board.authorized_keys.with_name("authorized_keys.prev")
    assert previous.read_text(encoding="utf-8") == before
    assert sorted(path.name for path in previous.parent.iterdir()) == ["authorized_keys", "authorized_keys.prev"]
    assert "приведено к чекауту: 1" in result.stdout
    again = board.run("--apply", SYNC_HOST_SUDO="fake-sudo")
    assert "= ключи ssh authorized_keys: совпадает с чекаутом" in again.stdout
    assert previous.read_text(encoding="utf-8") == before, "повторная выкатка прежний список не затирает"


@needs_ssh_keygen
def test_first_key_list_creates_the_ssh_directory(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_home()

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert "~ ключи ssh authorized_keys: на плате списка нет" in result.stdout
    assert board.authorized_keys.read_bytes() == AUTHORIZED_KEYS_SRC.read_bytes()
    assert [path.name for path in board.authorized_keys.parent.iterdir()] == ["authorized_keys"]


@pytest.mark.parametrize("args", [(), ("--apply",)])
def test_rejected_key_list_leaves_the_board_as_it_was(tmp_path, args):
    """Список, который ssh-keygen не читает, не ставится — и об этом видно уже в показе."""
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_home("прежний список\n")
    (board.bin / "ssh-keygen").write_text("#!/bin/sh\nexit 255\n", encoding="utf-8")
    (board.bin / "ssh-keygen").chmod(0o755)

    result = board.run(*args)

    assert result.returncode == 1
    assert "✗ ключи ssh authorized_keys: " in result.stderr
    assert "не удалось привести к чекауту: 1 из 17" in result.stderr
    assert board.authorized_keys.read_text(encoding="utf-8") == "прежний список\n"
    assert [path.name for path in board.authorized_keys.parent.iterdir()] == ["authorized_keys"]


def sudoers_board(tmp_path: Path, rule: str | None = None) -> Board:
    """Плата, на которой всё остальное уже стоит, а правило sudo — ``rule`` или его нет."""
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_sudoers(rule)
    return board


def test_sudo_rule_lets_ros2_run_any_command_without_a_password() -> None:
    """Файл с ошибкой лишил бы плату sudo, поэтому его читает настоящий visudo (#5400)."""
    code = [
        line
        for line in SUDO_RULE_SRC.read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.startswith("#")
    ]
    assert code == ["ros2 ALL=(ALL:ALL) NOPASSWD: ALL"]

    visudo = shutil.which("visudo", path=f"{os.environ.get('PATH', '')}{os.pathsep}/usr/sbin")
    if visudo is None and "GITHUB_ACTIONS" not in os.environ:
        pytest.skip("нужен visudo")
    checked = subprocess.run([str(visudo), "-cf", str(SUDO_RULE_SRC)], capture_output=True, text=True, timeout=30)
    assert checked.returncode == 0, checked.stdout + checked.stderr


@pytest.mark.parametrize("rule", [None, "ros2 ALL=(ALL) ALL\n"], ids=["missing", "changed"])
def test_sudo_rule_is_read_by_visudo_and_then_installed(tmp_path, rule):
    board = sudoers_board(tmp_path, rule)

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert board.sudo_rule.read_bytes() == SUDO_RULE_SRC.read_bytes()
    assert oct(board.sudo_rule.stat().st_mode & 0o777) == "0o440"
    assert board.calls() == [f"visudo -cf {SUDO_RULE_SRC}"]
    assert "приведено к чекауту: 1" in result.stdout


def test_sudo_rule_that_visudo_rejects_does_not_reach_the_board(tmp_path):
    """С ошибкой в /etc/sudoers.d sudo может перестать работать на всей плате, а чинить её без sudo нечем."""
    before = "ros2 ALL=(ALL) ALL\n"
    board = sudoers_board(tmp_path, before)

    result = board.run("--apply", FAKE_VISUDO_REJECTS="1")

    assert result.returncode == 1
    assert "syntax error" in result.stderr, "причину называет visudo"
    assert "правило sudo robbox-ros2: visudo не принял файл из чекаута — на плате прежнее" in result.stderr
    assert "не удалось привести к чекауту: 1 из 17" in result.stderr
    assert board.sudo_rule.read_text(encoding="utf-8") == before


def test_show_names_the_missing_sudo_rule_and_writes_nothing(tmp_path):
    board = sudoers_board(tmp_path)

    result = board.run()

    assert result.returncode == 0, result.stderr
    assert "правило sudo robbox-ros2: на плате не установлено или отличается от чекаута" in result.stdout
    assert "Расхождений: 1" in result.stdout
    assert not board.sudo_rule.exists()
    assert board.calls() == []


def test_sudo_rule_that_matches_is_only_compared(tmp_path):
    """Правило читает только root, поэтому сравнение идёт через sudo."""
    board = sudoers_board(tmp_path, SUDO_RULE_SRC.read_text(encoding="utf-8"))

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo")

    assert result.returncode == 0, result.stderr
    assert "правило sudo robbox-ros2: совпадает с чекаутом" in result.stdout
    assert board.calls() == [f"sudo cmp -s {SUDO_RULE_SRC} {board.sudo_rule}"]


def test_failed_sudo_rule_install_is_an_error(tmp_path):
    board = sudoers_board(tmp_path)

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo", FAKE_SUDO_FAIL="0440")

    assert result.returncode == 1
    assert "правило sudo robbox-ros2: установка не удалась" in result.stderr
    assert not board.sudo_rule.exists()


def test_board_without_sudoers_directory_is_left_alone(tmp_path):
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert "правило sudo robbox-ros2: на плате нет /etc/sudoers.d — пропуск" in result.stdout
    assert board.calls() == []


# --- шаг 16: чистое выключение робота --------------------------------------------------------------------------


def power_off_board(tmp_path, installed: bool = False) -> Board:
    """Плата, на которой юнит и агент стоят; юниты выключения — только с ``installed``."""
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    if not installed:
        for unit in POWER_OFF_UNITS:
            (board.systemd / unit).unlink()
    return board


def test_power_off_units_are_installed_and_start_waiting_at_once(tmp_path):
    """Ждать просьбы плата начинает сразу, а не со следующей загрузки."""
    board = power_off_board(tmp_path)

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert board.power_off_matches()
    assert board.calls() == ["systemctl daemon-reload", "systemctl enable --now robbox-power-off.path"]
    assert "robbox-power-off.path включён и ждёт просьбы робота" in result.stdout
    assert "приведено к чекауту: 1" in result.stdout


def test_show_names_the_missing_power_off_units_and_writes_nothing(tmp_path):
    board = power_off_board(tmp_path)

    result = board.run()

    assert result.returncode == 0, result.stderr
    assert "чистое выключение robbox-power-off: на плате нет" in result.stdout
    assert "Расхождений: 1" in result.stdout
    assert not any((board.systemd / unit).exists() for unit in POWER_OFF_UNITS)
    assert board.calls() == []


def test_changed_power_off_unit_is_updated_and_a_stopped_one_stays_stopped(tmp_path):
    """Юнит останавливают, чтобы проверить просьбу, не гася плату: выкатка его не запускает (``try-restart``)."""
    board = power_off_board(tmp_path, installed=True)
    (board.systemd / "robbox-power-off.service").write_text("[Service]\nExecStart=/bin/true\n", encoding="utf-8")

    result = board.run("--apply")

    assert result.returncode == 0, result.stderr
    assert "отличается от чекаута (robbox-power-off.service)" in result.stdout
    assert board.power_off_matches()
    assert board.calls() == ["systemctl daemon-reload", "systemctl try-restart robbox-power-off.path"]


def test_power_off_unit_that_does_not_start_is_an_error(tmp_path):
    # В имени теста нет слова «enable»: подменённый sudo отказывает по подстроке, а путь каталога берёт имя теста.
    board = power_off_board(tmp_path)

    result = board.run("--apply", SYNC_HOST_SUDO="fake-sudo", FAKE_SUDO_FAIL="enable")

    assert result.returncode == 1
    assert "robbox-power-off.path не запустился" in result.stderr
    assert "не удалось привести к чекауту: 1 из 17" in result.stderr


# -- 17. вход только по ключу (#5400) -------------------------------------------------------------------------------


def password_board(tmp_path: Path, keys: str | None = None) -> Board:
    """Плата, какими они были 31.12.2026: образ пускает по паролю, метка класса уже снята. ``keys`` — список ключей."""
    board = Board(tmp_path)
    board.install_unit()
    board.install_agent()
    board.install_sshd(SSHD_IPQOS_SRC.read_text(encoding="utf-8"))
    (board.sshd_ipqos.parent / "50-cloud-init.conf").write_text("PasswordAuthentication yes\n", encoding="utf-8")
    if keys is not None:
        board.install_home(keys)
    return board


def test_keys_only_file_switches_the_password_off_and_sets_nothing_else() -> None:
    code = [
        line.strip()
        for line in SSHD_KEYS_ONLY_SRC.read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.lstrip().startswith("#")
    ]
    assert code == ["PasswordAuthentication no"]
    assert SSHD_KEYS_ONLY_SRC.name < "50-cloud-init.conf", "sshd слушает первое значение, а этот файл образа пускает по паролю"


def test_password_login_is_switched_off_on_a_board_with_the_key_list(tmp_path):
    board = password_board(tmp_path, checkout_keys())

    result = board.run("--apply", FAKE_ACTIVE_UNITS="ssh")

    assert result.returncode == 0, result.stderr
    assert board.sshd_keys_only.read_bytes() == SSHD_KEYS_ONLY_SRC.read_bytes()
    assert "действует passwordauthentication no, reload сделан" in result.stdout
    assert board.calls() == [
        f"sshd -t -f {board.sshd_config}",
        f"sshd -T -f {board.sshd_config}",
        "systemctl is-active ssh",
        "systemctl reload ssh",
    ]
    again = board.run("--apply")
    assert "sshd 05-keys-only.conf: совпадает с чекаутом" in again.stdout and "расхождений нет" in again.stdout


def test_show_says_that_the_board_still_takes_a_password_and_writes_nothing(tmp_path):
    board = password_board(tmp_path, checkout_keys())

    result = board.run()

    assert result.returncode == 0, result.stderr
    assert "~ sshd 05-keys-only.conf: на плате нет — плата пускает по паролю" in result.stdout
    assert "Расхождений: 1" in result.stdout and not board.sshd_keys_only.exists() and board.calls() == []


@pytest.mark.parametrize("keys", [None, "чужой список\n"], ids=["нет списка", "другой список"])
def test_without_the_key_list_the_password_stays(tmp_path, keys):
    """Выключить и пароль, и ключи — значит закрыть плату совсем: дальше только монитор и клавиатура."""
    board = password_board(tmp_path, keys)
    (board.bin / "ssh-keygen").write_text("#!/bin/sh\nexit 255\n", encoding="utf-8")  # чужой список не заменить
    (board.bin / "ssh-keygen").chmod(0o755)

    result = board.run("--apply", FAKE_ACTIVE_UNITS="ssh")

    assert result.returncode == (0 if keys is None else 1)
    assert "вход по паролю пока остаётся" in result.stdout
    assert not board.sshd_keys_only.exists() and board.calls("sshd") == []


def test_another_file_that_lets_the_password_in_is_an_error(tmp_path):
    """Файл, который не действует, не должен выглядеть как «совпадает»: пароль по-прежнему пускал бы."""
    board = password_board(tmp_path, checkout_keys())
    (board.sshd_ipqos.parent / "01-site.conf").write_text("PasswordAuthentication yes\n", encoding="utf-8")

    result = board.run("--apply", FAKE_ACTIVE_UNITS="ssh")

    assert result.returncode == 1
    assert "действующее значение PasswordAuthentication — «yes», а не «no»" in result.stderr
    assert "на плате возвращено прежнее состояние" in result.stderr
    assert not board.sshd_keys_only.exists() and "systemctl reload ssh" not in board.calls("systemctl")
