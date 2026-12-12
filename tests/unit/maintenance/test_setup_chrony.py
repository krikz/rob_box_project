"""test_setup_chrony.py — контракт ``scripts/maintenance/setup_chrony.sh`` (ADR-0137 §2.1).

Без root и без изменения системы: проверяются синтаксис (bash -n, shellcheck),
генерация конфига (``--print-config``) и логика ``--check`` на поддельном
``chronyc`` (переменная CHRONYC), печатающем заранее заданный CSV.
Реальный chrony на Pi здесь НЕ проверяется — это ручной прогон (ADR-0137 §6).

Run:
  python -m pytest tests/unit/maintenance/test_setup_chrony.py -v -p no:cacheprovider --no-cov -o addopts=""
"""

from __future__ import annotations

import os
import shutil
import subprocess
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
SCRIPT = REPO_ROOT / "scripts" / "maintenance" / "setup_chrony.sh"
SYNC_TIME = REPO_ROOT / "scripts" / "maintenance" / "sync_time.sh"


def _run(args, env_extra=None):
    env = dict(os.environ)
    env.update(env_extra or {})
    return subprocess.run(
        ["bash", str(SCRIPT), *args], capture_output=True, text=True, timeout=30, env=env
    )


@pytest.mark.parametrize("script", [SCRIPT, SYNC_TIME], ids=lambda p: p.name)
def test_bash_syntax_clean(script):
    res = subprocess.run(["bash", "-n", str(script)], capture_output=True, text=True, timeout=10)
    assert res.returncode == 0, res.stderr


@pytest.mark.parametrize("script", [SCRIPT, SYNC_TIME], ids=lambda p: p.name)
def test_shellcheck_clean(script):
    shellcheck = shutil.which("shellcheck")
    if shellcheck is None:
        pytest.skip("shellcheck not installed locally")
    res = subprocess.run([shellcheck, str(script)], capture_output=True, text=True, timeout=30)
    assert res.returncode == 0, res.stdout + res.stderr


def test_sync_time_delegates_to_chrony_when_active():
    text = SYNC_TIME.read_text(encoding="utf-8")
    assert "systemctl is-active --quiet chrony" in text
    assert 'setup_chrony.sh" --check' in text


def test_print_config_vision_only_main_pi():
    res = _run(["--print-config", "--role", "vision"])
    assert res.returncode == 0, res.stderr
    lines = [ln for ln in res.stdout.splitlines() if ln and not ln.startswith("#")]
    assert "server 10.1.1.10 iburst prefer minpoll 2 maxpoll 4" in lines
    assert not any(ln.startswith("pool ") for ln in lines), "Vision Pi не должен ходить во внешний NTP"
    assert not any(ln.startswith("allow ") for ln in lines)
    assert "# role: vision" in res.stdout


def test_print_config_vision_custom_server():
    res = _run(["--print-config", "--role", "vision", "--server", "10.1.1.20"])
    assert "server 10.1.1.20 iburst prefer minpoll 2 maxpoll 4" in res.stdout


def test_print_config_main_serves_lan():
    res = _run(["--print-config", "--role", "main"])
    assert res.returncode == 0, res.stderr
    assert "allow 10.1.1.0/24" in res.stdout
    assert "local stratum 10" in res.stdout
    assert "pool ru.pool.ntp.org iburst maxsources 2" in res.stdout
    assert "\nserver " not in res.stdout


def test_print_config_sound_is_a_client_of_main_pi_like_vision():
    """ADR-0159: Sound Pi — третий узел, клиент Main Pi (как Vision), без внешних пулов."""
    sound = _run(["--print-config", "--role", "sound"])
    vision = _run(["--print-config", "--role", "vision"])
    assert sound.returncode == 0, sound.stderr
    assert "# role: sound" in sound.stdout
    assert sound.stdout.replace("# role: sound", "# role: vision") == vision.stdout
    assert not any(ln.startswith(("pool ", "allow ")) for ln in sound.stdout.splitlines())


def _settings(stdout: str) -> list[str]:
    return [ln for ln in stdout.splitlines() if ln and not ln.startswith("#")]


@pytest.mark.parametrize("role", ["vision", "sound"])
def test_print_config_client_steps_after_main_pi_every_time(role):
    """#5349, 12.12.2026: Sound Pi истратил три шага на сохранённые часы Main Pi и отставал на 23 минуты."""
    res = _run(["--print-config", "--role", role])
    assert res.returncode == 0, res.stderr
    assert [ln for ln in _settings(res.stdout) if ln.startswith("makestep")] == ["makestep 1.0 -1"]


def test_print_config_main_steps_only_at_the_first_contact_with_the_internet():
    """Main Pi шагает сам один раз; клиенты шагают за ним. Строки настроек Main Pi прежние."""
    res = _run(["--print-config", "--role", "main"])
    assert res.returncode == 0, res.stderr
    assert [ln for ln in _settings(res.stdout) if ln.startswith("makestep")] == ["makestep 1.0 3"]


@pytest.mark.parametrize(
    "sources_csv, expected_rc, expected_verdict",
    [
        ("^,*,10.1.1.10,10,2,377,1,0.000850,0.000900,0.000200", 0, "verdict=PASS"),
        ("^,*,10.1.1.10,10,2,377,1,0.008000,0.008000,0.000200", 2, "verdict=FAIL"),
        ("^,*,91.206.16.3,2,6,377,1,0.000100,0.000100,0.010000", 2, "verdict=FAIL"),
        ("^,?,10.1.1.10,0,2,0,-,0,0,0", 2, "source=none"),
    ],
    ids=["0.85ms", "8ms", "external-source", "unreachable"],
)
def test_check_sound(tmp_path, sources_csv, expected_rc, expected_verdict):
    env = {"CHRONYC": _fake_chronyc(tmp_path, sources_csv), "CHRONY_CONF": _conf(tmp_path, "sound")}
    res = _run(["--check"], env)  # роль sound берётся из маркера конфига
    assert res.returncode == expected_rc, res.stdout + res.stderr
    assert expected_verdict in res.stdout
    assert "chrony_check role=sound" in res.stdout


def test_bad_role_rejected():
    assert _run(["--print-config", "--role", "katana"]).returncode == 1
    assert _run(["--print-config"]).returncode == 1


# ── --check на поддельном chronyc ────────────────────────────────────────────

# Строка `chronyc -c tracking` с Sound Pi (12.12.2026), пятое поле — остаток поправки часов платы, с.
TRACKING_CSV = (
    "0A01010A,10.1.1.10,4,1797095473.957645724,{system_time_s},-0.000000104,0.000370359,"
    "-1.122,-0.002,0.331,0.032967608,0.003848285,8.1,Normal"
)


def _fake_chronyc(tmp_path: Path, sources_csv: str, system_time_s: str = "0.000012345") -> str:
    """``system_time_s`` — остаток поправки в ``chronyc -c tracking``; не число — «не прочитан»."""
    fake = tmp_path / "fake_chronyc"
    fake.write_text(
        "#!/bin/bash\n"
        'case "$*" in\n'
        f"  *-c\\ sources*) printf '%s\\n' '{sources_csv}' ;;\n"
        f"  *-c\\ tracking*) printf '%s\\n' '{TRACKING_CSV.format(system_time_s=system_time_s)}' ;;\n"
        "  *tracking*) echo 'Reference ID    : 0A01010A (10.1.1.10)' ;;\n"
        "  *sources*) echo '^* 10.1.1.10 (fake)' ;;\n"
        "esac\n",
        encoding="utf-8",
    )
    fake.chmod(0o755)
    return str(fake)


def _conf(tmp_path: Path, role: str, server: str = "10.1.1.10") -> str:
    res = _run(["--print-config", "--role", role, "--server", server])
    conf = tmp_path / f"chrony_{role}.conf"
    conf.write_text(res.stdout, encoding="utf-8")
    return str(conf)


@pytest.mark.parametrize(
    "sources_csv, expected_rc, expected_verdict",
    [
        ("^,*,10.1.1.10,10,2,377,1,0.000850,0.000900,0.000200", 0, "verdict=PASS"),
        ("^,*,10.1.1.10,10,2,377,1,-0.004900,-0.004900,0.000200", 0, "verdict=PASS"),
        ("^,*,10.1.1.10,10,2,377,1,0.008000,0.008000,0.000200", 2, "verdict=FAIL"),
        ("^,*,10.1.1.10,10,2,377,1,-0.012000,-0.012000,0.000200", 2, "verdict=FAIL"),
        ("^,*,91.206.16.3,2,6,377,1,0.000100,0.000100,0.010000", 2, "verdict=FAIL"),
        ("^,?,10.1.1.10,0,2,0,-,0,0,0", 2, "source=none"),
    ],
    ids=["0.85ms", "-4.9ms", "8ms", "-12ms", "external-source", "unreachable"],
)
def test_check_vision(tmp_path, sources_csv, expected_rc, expected_verdict):
    env = {"CHRONYC": _fake_chronyc(tmp_path, sources_csv), "CHRONY_CONF": _conf(tmp_path, "vision")}
    res = _run(["--check"], env)  # роль и сервер — из маркера конфига
    assert res.returncode == expected_rc, res.stdout + res.stderr
    assert expected_verdict in res.stdout
    assert "chrony_check role=vision" in res.stdout


def test_check_main_without_external_source_is_warn_not_fail(tmp_path):
    env = {
        "CHRONYC": _fake_chronyc(tmp_path, "^,?,91.206.16.3,0,6,0,-,0,0,0"),
        "CHRONY_CONF": _conf(tmp_path, "main"),
    }
    res = _run(["--check"], env)
    assert res.returncode == 0, res.stdout + res.stderr
    assert "local stratum 10" in res.stdout + res.stderr
    assert "role=main source=none" in res.stdout


def test_check_chronyd_not_answering_is_exit_3(tmp_path):
    fake = tmp_path / "dead_chronyc"
    fake.write_text("#!/bin/bash\necho '506 Cannot talk to daemon'\nexit 1\n", encoding="utf-8")
    fake.chmod(0o755)
    res = _run(["--check", "--role", "vision"], {"CHRONYC": str(fake), "CHRONY_CONF": "/nonexistent"})
    assert res.returncode == 3


# Замер на Sound Pi 12.12.2026 17:11Z: источник выбран, его смещение 1,6 мкс, а часы платы отстают на 1370 с.
SOURCE_IN_STEP_WITH_MAIN_PI = "^,*,10.1.1.10,3,2,377,3,-0.000001599,-0.000001703,0.020717000"


@pytest.mark.parametrize(
    "role, system_time_s, expected_rc, expected_fields",
    [
        ("sound", "1370.210449219", 2, "offset_ms=0.002 error_ms=20.717 system_ms=1370210.449 max_ms=5 verdict=FAIL"),
        ("vision", "-1370.210449219", 2, "system_ms=1370210.449 max_ms=5 verdict=FAIL"),
        ("sound", "0.005100000", 2, "system_ms=5.100 max_ms=5 verdict=FAIL"),
        ("sound", "-0.004900000", 0, "system_ms=4.900 max_ms=5 verdict=PASS"),
        ("vision", "0.000002000", 0, "system_ms=0.002 max_ms=5 verdict=PASS"),
    ],
    ids=["sound-23min-slow", "vision-23min-fast", "5.1ms", "-4.9ms", "2us"],
)
def test_check_client_reads_the_clock_of_the_board_and_not_only_the_source(
    tmp_path, role, system_time_s, expected_rc, expected_fields
):
    """Смещение источника chronyd считает от своего времени: пока шаг не сделан, оно около нуля (#5349)."""
    env = {
        "CHRONYC": _fake_chronyc(tmp_path, SOURCE_IN_STEP_WITH_MAIN_PI, system_time_s),
        "CHRONY_CONF": _conf(tmp_path, role),
    }
    res = _run(["--check"], env)
    assert res.returncode == expected_rc, res.stdout + res.stderr
    assert expected_fields in res.stdout
    assert ("шаг не сделан" in res.stdout + res.stderr) is (expected_rc == 2)


def test_check_client_that_cannot_read_the_clock_remainder_does_not_pass(tmp_path):
    """Проверка, которая не смогла измерить, не отвечает PASS."""
    env = {
        "CHRONYC": _fake_chronyc(tmp_path, SOURCE_IN_STEP_WITH_MAIN_PI, "506 Cannot talk to daemon"),
        "CHRONY_CONF": _conf(tmp_path, "sound"),
    }
    res = _run(["--check"], env)
    assert res.returncode == 2, res.stdout + res.stderr
    assert "system_ms=nan" in res.stdout and "verdict=FAIL" in res.stdout
    assert "не прочитан" in res.stdout + res.stderr


@pytest.mark.parametrize(
    "system_time_s, expected_rc, expected_fields",
    [
        ("1480.907696000", 2, "system_ms=1480907.696 max_ms=5 verdict=FAIL"),
        ("0.020000000", 0, "system_ms=20.000 max_ms=5 verdict=PASS"),
        ("0.999000000", 0, "system_ms=999.000 max_ms=5 verdict=PASS"),
    ],
    ids=["not-stepped", "20ms-jitter", "below-step-threshold"],
)
def test_check_main_fails_only_when_its_own_clock_was_not_stepped(
    tmp_path, system_time_s, expected_rc, expected_fields
):
    """Клиентам Main Pi раздаёт время chrony, его узлы читают часы платы: без шага эти времена расходятся.

    Миллисекунды остатка на Main Pi обычны (разброс внешних серверов) — отказ только выше порога шага, 1 с.
    """
    env = {
        "CHRONYC": _fake_chronyc(
            tmp_path, "^,*,91.209.94.10,2,6,377,10,0.000100000,0.000100000,0.010000000", system_time_s
        ),
        "CHRONY_CONF": _conf(tmp_path, "main"),
    }
    res = _run(["--check"], env)
    assert res.returncode == expected_rc, res.stdout + res.stderr
    assert "chrony_check role=main source=91.209.94.10" in res.stdout
    assert expected_fields in res.stdout


def test_apply_requires_root_when_not_root():
    if os.geteuid() == 0:
        pytest.skip("запущено от root — ветка 'нужны права root' недостижима")
    res = _run(["--role", "vision"])
    assert res.returncode == 1
    assert "root" in res.stderr
