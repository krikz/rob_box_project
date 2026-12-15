"""scripts/diagnostics/quest_mdns_alias.sh: машина отвечает по mDNS на имя консоли шлема своим адресом (#5408).

Скрипт идёт по-настоящему, через bash. ``ip`` и ``avahi-publish`` подменены в PATH и пишут свои аргументы в журнал:
avahi и сеть тесту не нужны.
"""

from __future__ import annotations

import os
import shutil
import subprocess
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[3] / "scripts" / "diagnostics" / "quest_mdns_alias.sh"
pytestmark = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

# Настоящий вывод `ip -4 route get 1.1.1.1` на сборочной машине площадки, 13.12.2026 (адрес шлюза и машины - как там).
ROUTE = "1.1.1.1 via 192.168.2.1 dev wlp59s0 src 192.168.2.122 uid 1000 \n    cache \n"
FAKES = {
    "ip": '#!/bin/bash\necho "ip $*" >> "$FAKE_LOG"\ncat "$FAKE_DIR/route.out" 2>/dev/null\n',
    "avahi-publish": '#!/bin/bash\necho "avahi-publish $*" >> "$FAKE_LOG"\n',
}


def run(tmp_path: Path, route: str | None = ROUTE, without: tuple[str, ...] = (), **env: str):
    log = tmp_path / "calls.log"
    log.write_text("", encoding="utf-8")
    if route is not None:
        (tmp_path / "route.out").write_text(route, encoding="utf-8")
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    for name, text in FAKES.items():
        if name not in without:
            (bin_dir / name).write_text(text, encoding="utf-8")
            (bin_dir / name).chmod(0o755)
    # В PATH только подмены и то, без чего bash-скрипт не идёт (sed, command): настоящего avahi-publish там нет.
    tools = tmp_path / "tools"
    tools.mkdir()
    for name in ("sed", "bash", "cat"):
        os.symlink(shutil.which(name), tools / name)
    full_env = {"PATH": f"{bin_dir}{os.pathsep}{tools}", "FAKE_LOG": str(log), "FAKE_DIR": str(tmp_path), **env}
    done = subprocess.run([shutil.which("bash"), str(SCRIPT)], env=full_env, capture_output=True, text=True, timeout=30)
    return done, log.read_text(encoding="utf-8").splitlines()


def test_name_of_the_console_is_published_with_the_address_of_the_default_route(tmp_path):
    done, calls = run(tmp_path)

    assert done.returncode == 0, done.stderr
    assert calls == ["ip -4 route get 1.1.1.1", "avahi-publish -a -R quest.rob_box.local 192.168.2.122"]
    assert done.stdout.strip() == "quest_mdns_alias: quest.rob_box.local -> 192.168.2.122"


def test_address_and_name_can_be_given(tmp_path):
    done, calls = run(tmp_path, QUEST_MDNS_ADDRESS="10.0.0.7", QUEST_MDNS_NAME="console.site.local")

    assert done.returncode == 0, done.stderr
    assert calls == ["avahi-publish -a -R console.site.local 10.0.0.7"], "названный адрес не ищут по маршруту"


@pytest.mark.parametrize(
    "route", ["", "RTNETLINK answers: Network is unreachable\n", None], ids=["empty", "error", "no-output"]
)
def test_machine_without_a_default_route_publishes_nothing_and_says_why(tmp_path, route):
    done, calls = run(tmp_path, route=route)

    assert done.returncode == 1
    assert "нет адреса по маршруту по умолчанию" in done.stderr
    assert not [call for call in calls if call.startswith("avahi-publish")]


def test_machine_without_avahi_utils_says_what_is_missing(tmp_path):
    done, calls = run(tmp_path, without=("avahi-publish",))

    assert done.returncode == 1
    assert "нет команды avahi-publish" in done.stderr
    assert calls == ["ip -4 route get 1.1.1.1"]
