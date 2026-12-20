"""Обработчик arm64 сборочной машины: QEMU из закреплённого образа (#6302).

19.12.2026 сборка `ceiling-camera` из `feature/lyrical` упала на распаковке архива:
``tar: ...: Cannot mkdir: Function not implemented``. Пакетный QEMU 6.2 сборочной машины не умеет то, что
нужно GNU tar из Ubuntu 26.04. Обработчик заменён на QEMU 10.2.3 из образа ``tonistiigi/binfmt``, но
регистрация в ``binfmt_misc`` живёт до перезагрузки: без ``ensure`` в cron машина после перезагрузки молча
вернётся к 6.2.

``docker/build/scripts/binfmt_qemu.sh`` идёт через bash с подставным ``docker`` и каталогом вместо
``/proc/sys/fs/binfmt_misc``. Настоящий docker и права не нужны.
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "docker" / "build" / "scripts" / "binfmt_qemu.sh"
README = ROOT / "docker" / "build" / "README.md"
pytestmark = pytest.mark.skipif(shutil.which("bash") is None, reason="нужен bash")

PINNED = "interpreter /usr/bin/qemu-aarch64\nflags: POCF\n"
PACKAGED = "interpreter /usr/libexec/qemu-binfmt/aarch64-binfmt-P\nflags: PF\n"
PROBE_IMAGE = "registry.invalid/base:arm64"

# Подставной docker. Состояние — файлы каталога $FAKE: qemu-aarch64 — «зарегистрированный» обработчик,
# version — версия QEMU, которой он отвечает, images — локальные образы, info_failures — сколько раз
# `docker info` ещё откажет, install_writes — что запишет `--install` (нет файла — ничего: отказ с кодом 0).
FAKE_DOCKER = r"""#!/usr/bin/env bash
echo "$*" >> "$FAKE/calls"
case "$1" in
    info)
        left="$(cat "$FAKE/info_failures" 2>/dev/null || echo 0)"
        if [ "$left" -gt 0 ]; then
            echo $((left - 1)) > "$FAKE/info_failures"
            exit 1
        fi
        exit 0
        ;;
    image)
        grep -qxF "$3" "$FAKE/images" 2>/dev/null
        exit $?
        ;;
    run)
        case "$*" in
            *QEMU_VERSION=1*)
                [ -e "$FAKE/qemu-aarch64" ] || { echo "exec format error" >&2; exit 1; }
                [ -e "$FAKE/version" ] || exit 0
                echo "qemu-aarch64 version $(cat "$FAKE/version") (v$(cat "$FAKE/version"))"
                echo "Copyright (c) 2003-2025 Fabrice Bellard and the QEMU Project developers"
                ;;
            *--uninstall*)
                rm -f "$FAKE/qemu-aarch64"
                ;;
            *--install*)
                if [ -e "$FAKE/install_writes" ]; then
                    cp "$FAKE/install_writes" "$FAKE/qemu-aarch64"
                    echo 10.2.3 > "$FAKE/version"
                fi
                echo "installing: arm64 OK"
                ;;
            *alpine*)
                printf 'interpreter %s\nflags: PF\n' "$ROBBOX_BINFMT_PACKAGED" > "$FAKE/qemu-aarch64"
                echo 6.2.0 > "$FAKE/version"
                ;;
        esac
        exit 0
        ;;
esac
exit 0
"""


class Machine:
    def __init__(self, root: Path):
        self.fake = root / "fake"
        self.fake.mkdir()
        self.docker = root / "docker"
        self.docker.write_text(FAKE_DOCKER, encoding="utf-8", newline="\n")
        self.docker.chmod(0o755)
        self.packaged = root / "aarch64-binfmt-P"
        self.packaged.write_text("", encoding="utf-8")
        (self.fake / "images").write_text(PROBE_IMAGE + "\n", encoding="utf-8")
        (self.fake / "install_writes").write_text(PINNED, encoding="utf-8", newline="\n")

    def register(self, handler: str, version: str | None) -> None:
        (self.fake / "qemu-aarch64").write_text(handler, encoding="utf-8", newline="\n")
        if version is not None:
            (self.fake / "version").write_text(version + "\n", encoding="utf-8")

    def handler(self) -> str:
        path = self.fake / "qemu-aarch64"
        return path.read_text(encoding="utf-8") if path.exists() else ""

    def calls(self) -> list[str]:
        path = self.fake / "calls"
        return path.read_text(encoding="utf-8").splitlines() if path.exists() else []

    def privileged_calls(self) -> list[str]:
        return [call for call in self.calls() if "--privileged" in call]

    def calls_text(self) -> str:
        return (self.fake / "calls").read_text(encoding="utf-8")

    def run(self, command: str, **env_extra: str) -> subprocess.CompletedProcess:
        env = {
            **os.environ,
            "FAKE": str(self.fake),
            "ROBBOX_DOCKER": str(self.docker),
            "ROBBOX_BINFMT_DIR": str(self.fake),
            "ROBBOX_BINFMT_ARCH": "x86_64",
            "ROBBOX_BINFMT_PROBE_IMAGES": f"registry.invalid/absent:arm64 {PROBE_IMAGE}",
            "ROBBOX_BINFMT_PACKAGED": "/usr/libexec/qemu-binfmt/aarch64-binfmt-P",
            "ROBBOX_BINFMT_WAIT_SECONDS": "2",
            "ROBBOX_BINFMT_POLL_SECONDS": "1",
            **env_extra,
        }
        return subprocess.run(
            ["bash", str(SCRIPT), command], env=env, capture_output=True, text=True, encoding="utf-8", timeout=60
        )


@pytest.fixture()
def machine(tmp_path):
    return Machine(tmp_path)


# --- status


def test_status_without_a_handler(machine):
    done = machine.run("status")

    assert done.returncode == 4, done.stdout + done.stderr
    assert "обработчика arm64 нет" in done.stdout


def test_status_names_the_packaged_emulator(machine):
    machine.register(PACKAGED, "6.2.0")

    done = machine.run("status")

    assert done.returncode == 3, done.stdout + done.stderr
    assert "пакетный qemu-user-static" in done.stdout and "Lyrical" in done.stdout


def test_status_confirms_the_pinned_version_by_asking_qemu(machine):
    machine.register(PINNED, "10.2.3")

    done = machine.run("status")

    assert done.returncode == 0, done.stdout + done.stderr
    assert "закреплённый QEMU 10.2.3" in done.stdout
    asked = [call for call in machine.calls() if "QEMU_VERSION=1" in call]
    assert len(asked) == 1 and "--platform linux/arm64" in asked[0] and asked[0].endswith(PROBE_IMAGE)


def test_status_rejects_another_version_behind_the_same_interpreter(machine):
    """Путь интерпретатора у всех версий образа binfmt один: версию называет только сам QEMU."""
    machine.register(PINNED, "9.2.0")

    done = machine.run("status")

    assert done.returncode == 3, done.stdout + done.stderr
    assert "стоит QEMU 9.2.0, закреплён 10.2.3" in done.stdout


def test_status_without_a_local_arm64_image_trusts_the_registration(machine):
    """На новой машине баз ещё нет: спросить версию не у кого, и это сказано вслух."""
    machine.register(PINNED, "10.2.3")
    (machine.fake / "images").write_text("", encoding="utf-8")

    done = machine.run("status")

    assert done.returncode == 0, done.stdout + done.stderr
    assert "версию не проверил" in done.stdout


def test_status_does_not_accept_silence_as_the_pinned_version(machine):
    machine.register(PINNED, None)

    done = machine.run("status")

    assert done.returncode == 3, done.stdout + done.stderr
    assert "версию не назвал" in done.stdout


def test_status_requires_the_fix_binary_flag(machine):
    """Без флага F ядро ищет интерпретатор внутри контейнера сборки, а его там нет."""
    machine.register("interpreter /usr/bin/qemu-aarch64\nflags: POC\n", "10.2.3")

    done = machine.run("status")

    assert done.returncode == 3, done.stdout + done.stderr
    assert "без флага F" in done.stdout


# --- install


def test_install_replaces_the_packaged_emulator_with_the_pinned_image(machine):
    machine.register(PACKAGED, "6.2.0")

    done = machine.run("install")

    assert done.returncode == 0, done.stdout + done.stderr
    assert machine.handler() == PINNED
    privileged = machine.privileged_calls()
    assert len(privileged) == 2, privileged
    assert privileged[0].endswith("--uninstall qemu-aarch64") and privileged[1].endswith("--install arm64")
    for call in privileged:
        assert re.search(r" tonistiigi/binfmt@sha256:[0-9a-f]{64} --", call), call


def test_install_on_a_machine_without_a_handler_skips_the_uninstall(machine):
    done = machine.run("install")

    assert done.returncode == 0, done.stdout + done.stderr
    assert machine.handler() == PINNED
    assert [call.split()[-2:] for call in machine.privileged_calls()] == [["--install", "arm64"]]


def test_install_fails_when_the_image_exits_zero_without_registering(machine):
    """Образ binfmt при отказе регистрации пишет причину и выходит с кодом 0."""
    machine.register(PACKAGED, "6.2.0")
    (machine.fake / "install_writes").unlink()

    done = machine.run("install")

    assert done.returncode == 1, done.stdout + done.stderr
    assert "после установки обработчик не закреплённый" in done.stdout


# --- ensure (cron @reboot)


def test_ensure_leaves_the_pinned_emulator_alone(machine):
    machine.register(PINNED, "10.2.3")

    done = machine.run("ensure")

    assert done.returncode == 0, done.stdout + done.stderr
    assert machine.privileged_calls() == [], "обработчик снимать незачем: сборки могут идти"


def test_ensure_after_reboot_replaces_the_packaged_emulator(machine):
    machine.register(PACKAGED, "6.2.0")

    done = machine.run("ensure")

    assert done.returncode == 0, done.stdout + done.stderr
    assert machine.handler() == PINNED
    assert "закреплённый QEMU 10.2.3" in done.stdout.splitlines()[-1]


def test_ensure_waits_for_docker(machine):
    """cron запускает @reboot раньше, чем docker готов."""
    machine.register(PACKAGED, "6.2.0")
    (machine.fake / "info_failures").write_text("2\n", encoding="utf-8")

    done = machine.run("ensure")

    assert done.returncode == 0, done.stdout + done.stderr
    assert machine.calls()[:3] == ["info", "info", "info"]
    assert machine.handler() == PINNED


def test_ensure_gives_up_when_docker_never_answers(machine):
    machine.register(PACKAGED, "6.2.0")
    (machine.fake / "info_failures").write_text("1000\n", encoding="utf-8")

    done = machine.run("ensure")

    assert done.returncode == 1, done.stdout + done.stderr
    assert "docker не ответил за 2 с" in done.stdout
    assert machine.handler() == PACKAGED and machine.privileged_calls() == []


# --- rollback


def test_rollback_returns_the_packaged_emulator(machine):
    machine.register(PINNED, "10.2.3")

    done = machine.run("rollback", ROBBOX_BINFMT_PACKAGED=str(machine.packaged))

    assert done.returncode == 0, done.stdout + done.stderr
    assert machine.handler() == f"interpreter {machine.packaged}\nflags: PF\n"
    assert "пакетный qemu-user-static" in done.stdout.splitlines()[-1]
    call = machine.calls_text()
    assert "-v /usr/libexec/qemu-binfmt:/usr/libexec/qemu-binfmt:ro" in call
    assert "-v /usr/bin/qemu-aarch64-static:/usr/bin/qemu-aarch64-static:ro" in call
    assert "echo -1 > /proc/sys/fs/binfmt_misc/qemu-aarch64" in call, "прежний обработчик надо снять"
    assert '":qemu-aarch64:M::${magic}:${mask}:/usr/libexec/qemu-binfmt/aarch64-binfmt-P:PF"' in call
    assert "> /proc/sys/fs/binfmt_misc/register" in call


def test_rollback_without_the_package_touches_nothing(machine):
    machine.register(PINNED, "10.2.3")

    done = machine.run("rollback", ROBBOX_BINFMT_PACKAGED=str(machine.fake / "absent"))

    assert done.returncode == 1, done.stdout + done.stderr
    assert "qemu-user-static не установлен" in done.stdout
    assert machine.handler() == PINNED and machine.privileged_calls() == []


# --- машина arm64 и вызов


@pytest.mark.parametrize("command", ["status", "install", "ensure", "rollback"])
def test_an_arm64_machine_needs_no_emulator(machine, command):
    done = machine.run(command, ROBBOX_BINFMT_ARCH="aarch64")

    assert done.returncode == 0, done.stdout + done.stderr
    assert "машина сама arm64" in done.stdout
    assert machine.calls() == []


@pytest.mark.parametrize("command", ["", "reinstall"])
def test_unknown_command_prints_usage(machine, command):
    done = machine.run(command)

    assert done.returncode == 2
    assert "status | install | ensure | rollback" in done.stderr
    assert machine.calls() == []


# --- то, что читает человек


def test_the_image_is_pinned_by_digest_and_the_version_is_named():
    text = SCRIPT.read_text(encoding="utf-8")

    assert re.search(r'^BINFMT_IMAGE="tonistiigi/binfmt@sha256:[0-9a-f]{64}"$', text, re.M)
    assert re.search(r'^BINFMT_QEMU_VERSION="\d+\.\d+\.\d+"$', text, re.M)


def test_readme_gives_the_cron_line_from_the_script_header():
    """Строка cron в README и в шапке скрипта одна: правят одну — тест напомнит про вторую."""
    line = (
        "@reboot bash $HOME/rob_box_project/docker/build/scripts/binfmt_qemu.sh ensure"
        " >> $HOME/robbox_binfmt_qemu.log 2>&1"
    )

    assert line in SCRIPT.read_text(encoding="utf-8")
    assert line in README.read_text(encoding="utf-8")
