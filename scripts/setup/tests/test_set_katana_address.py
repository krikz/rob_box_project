"""scripts/setup/set_katana_address.sh: перевод платы на новый адрес katana (#4375).

Скрипт гоняется по-настоящему, через bash, на «плате» в каталоге теста (``--root``): три файла настроек
с тем содержимым, что снято с Main Pi и Sound Pi 09.12.2026. ``systemctl``, ``docker`` и ``curl`` подменены
в PATH, каждый пишет свои аргументы в журнал:

* ``docker info`` называет реестры из того daemon.json, который docker «перечитал» последним;
* ``systemctl reload docker`` и есть это перечитывание — как у настоящего dockerd, запись файла сама
  ничего не меняет;
* ``curl`` «достучался» до любого адреса, кроме названного в ``FAKE_CURL_DEAD``.

Без сети, без root.
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
SCRIPT = REPO / "scripts" / "setup" / "set_katana_address.sh"
pytestmark = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

OLD = "10.1.1.249"
NEW = "katana.lab.in.robbox.tech"

# Как на Main Pi 09.12: реестр katana ещё и зеркало Docker Hub, apt ходит через её прокси.
MAIN_DAEMON = '{\n  "insecure-registries": ["10.1.1.249:5000"],\n  "registry-mirrors": ["http://10.1.1.249:5000"]\n}\n'
# Как на Sound Pi и Vision Pi: только insecure-registries.
SOUND_DAEMON = '{\n  "insecure-registries": ["10.1.1.249:5000"]\n}\n'
CHUANGONG_ENV = (
    "# адрес реестра площадки; до фазы A — katana 10.1.1.249\n"
    "CHUANGONG_ROBOT_ID=RBXU100001\n"
    "CHUANGONG_NODE=main\n"
    "CHUANGONG_REGISTRY=http://10.1.1.249:5000\n"
    "CHUANGONG_ZENOH=http://127.0.0.1:8000\n"
    "CHUANGONG_MODE=observe\n"
)
APT_PROXY = 'Acquire::http::Proxy "http://10.1.1.249:3142";\n'

REGISTRY_PROBE = f"curl http://{NEW}:5000/v2/"
APT_PROBE = f"curl http://{NEW}:3142"
RELOAD = "systemctl reload docker"

# systemctl reload docker: docker «перечитывает» daemon.json. С FAKE_RELOAD_RC — сбой, файл не перечитан.
FAKE_SYSTEMCTL = r"""#!/usr/bin/env bash
echo "systemctl $*" >> "$FAKE_LOG"
[ "${FAKE_RELOAD_RC:-0}" -eq 0 ] || exit "$FAKE_RELOAD_RC"
if [ "$*" = "reload docker" ]; then
    cp "$FAKE_ROOT/etc/docker/daemon.json" "$FAKE_ROOT/docker.loaded.json"
fi
"""
# curl: последний аргумент — адрес. Не отвечает тот, в котором есть FAKE_CURL_DEAD.
FAKE_CURL = r"""#!/usr/bin/env bash
url="${*: -1}"
echo "curl $url" >> "$FAKE_LOG"
if [ -n "${FAKE_CURL_DEAD:-}" ] && [[ "$url" == *"$FAKE_CURL_DEAD"* ]]; then
    echo "curl: (7) Failed to connect to host" >&2
    exit 7
fi
"""
# docker info: реестры из перечитанного daemon.json либо заранее заданный ответ.
FAKE_DOCKER = r"""#!/usr/bin/env bash
echo "docker $1" >> "$FAKE_LOG"
if [ -n "${FAKE_DOCKER_SEES:-}" ]; then
    printf '%s\n' "$FAKE_DOCKER_SEES"
    exit 0
fi
python3 - "$FAKE_ROOT/docker.loaded.json" "${FAKE_DOCKER_MORE_REGISTRIES:-0}" << 'PY'
import json, sys
cfg = json.load(open(sys.argv[1], encoding="utf-8"))
for name in cfg.get("insecure-registries", []):
    print(name, "[]")
print("docker.io", cfg.get("registry-mirrors", []))
for number in range(int(sys.argv[2])):
    print(f"registry-{number}.example:5000 []")
PY
"""
# Повышение прав, которое отказывает на файле из FAKE_SUDO_FAIL.
FAKE_SUDO = r"""#!/usr/bin/env bash
for arg in "$@"; do
    if [ -n "${FAKE_SUDO_FAIL:-}" ] && [[ "$arg" == *"$FAKE_SUDO_FAIL"* ]]; then
        echo "sudo: отказано" >&2
        exit 1
    fi
done
exec "$@"
"""
# Повышение прав, которое читает stdin до конца, как `sudo -S` читает пароль.
GREEDY_SUDO = '#!/usr/bin/env bash\ncat > /dev/null\nexec "$@"\n'
FAKES = {
    "systemctl": FAKE_SYSTEMCTL,
    "docker": FAKE_DOCKER,
    "curl": FAKE_CURL,
    "fake-sudo": FAKE_SUDO,
    "greedy-sudo": GREEDY_SUDO,
}


class Board:
    def __init__(self, tmp_path: Path, daemon: str | None = MAIN_DAEMON, apt: str | None = APT_PROXY) -> None:
        self.root = tmp_path / "board"
        self.daemon = self.root / "etc/docker/daemon.json"
        self.env = self.root / "etc/chuangong/chuangong.env"
        self.apt = self.root / "etc/apt/apt.conf.d/02proxy"
        self.log = tmp_path / "calls.log"
        self.bin = tmp_path / "bin"
        for path, text in ((self.daemon, daemon), (self.env, CHUANGONG_ENV), (self.apt, apt)):
            if text is not None:
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(text, encoding="utf-8")
        # Работающий docker знает то, что было в daemon.json при его запуске.
        (self.root / "docker.loaded.json").write_text(daemon or "{}", encoding="utf-8")
        self.bin.mkdir()
        for name, text in FAKES.items():
            (self.bin / name).write_text(text, encoding="utf-8")
            (self.bin / name).chmod(0o755)
        self.log.write_text("", encoding="utf-8")

    def files(self) -> dict[Path, bytes]:
        return {path: path.read_bytes() for path in (self.daemon, self.env, self.apt) if path.exists()}

    def run(self, *args: str, **env: str) -> subprocess.CompletedProcess:
        full_env = {
            "PATH": f"{self.bin}{os.pathsep}{os.environ.get('PATH', '/usr/bin:/bin')}",
            "FAKE_LOG": str(self.log),
            "FAKE_ROOT": str(self.root),
            "SET_KATANA_SUDO": "",
            **env,
        }
        return subprocess.run(
            ["bash", str(SCRIPT), "--root", str(self.root), *args],
            env=full_env,
            input="",  # stdin пуст: команда повышения прав, читающая пароль, не ждёт клавиатуру
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=60,
        )

    def move(self, *extra: str, **env: str) -> subprocess.CompletedProcess:
        return self.run("--from", OLD, "--to", NEW, *extra, **env)

    def calls(self, prefix: str = "") -> list[str]:
        return [call for call in self.log.read_text(encoding="utf-8").splitlines() if call.startswith(prefix)]

    def forget_calls(self) -> None:
        self.log.write_text("", encoding="utf-8")

    def docker_config(self) -> dict:
        return json.loads(self.daemon.read_text(encoding="utf-8"))


def test_without_apply_it_only_shows_what_would_change(tmp_path):
    board = Board(tmp_path)
    before = board.files()

    result = board.move()

    assert result.returncode == 0, result.stderr
    assert board.files() == before, "показ изменил файл"
    assert board.calls("systemctl") == [] and board.calls("docker") == [], "показ не трогает docker"
    assert f"+CHUANGONG_REGISTRY=http://{NEW}:5000" in result.stdout
    assert "Файлов к изменению: 3" in result.stdout and "--apply" in result.stdout


def test_show_checks_that_registry_and_apt_proxy_answer_at_the_new_address(tmp_path):
    """Показ заодно отвечает на вопрос оператора «а запись пройдёт?»: реестр и прокси apt спрошены по разу."""
    board = Board(tmp_path)

    result = board.move()

    assert sorted(board.calls()) == sorted([REGISTRY_PROBE, APT_PROBE])
    assert f"✓ отвечает http://{NEW}:5000/v2/" in result.stdout


def test_apply_moves_main_pi_and_reloads_docker_without_restart(tmp_path):
    board = Board(tmp_path)

    result = board.move("--apply")

    assert result.returncode == 0, result.stderr
    config = board.docker_config()
    # Старое имя образов ещё лежит на плате — оно остаётся допустимым, новое добавлено рядом.
    assert config["insecure-registries"] == [f"{OLD}:5000", f"{NEW}:5000"]
    # Зеркало по недоступному адресу — это ожидание до таймаута: заменяется сразу.
    assert config["registry-mirrors"] == [f"http://{NEW}:5000"]
    env_lines = board.env.read_text(encoding="utf-8").splitlines()
    assert f"CHUANGONG_REGISTRY=http://{NEW}:5000" in env_lines
    assert "CHUANGONG_ZENOH=http://127.0.0.1:8000" in env_lines
    assert env_lines[0] == "# адрес реестра площадки; до фазы A — katana 10.1.1.249", "комментарий не трогаем"
    assert board.apt.read_text(encoding="utf-8") == f'Acquire::http::Proxy "http://{NEW}:3142";\n'
    assert board.calls("systemctl") == [RELOAD]
    assert "записано файлов: 3" in result.stdout


def test_second_run_changes_nothing_and_does_not_reload(tmp_path):
    board = Board(tmp_path)
    assert board.move("--apply").returncode == 0
    board.forget_calls()
    snapshot = board.files()

    result = board.move("--apply")

    assert result.returncode == 0, result.stderr
    assert "менять нечего" in result.stdout
    assert board.files() == snapshot
    assert board.calls("systemctl") == [] and board.calls("curl") == []


def test_rerun_after_a_failed_reload_finishes_the_job(tmp_path):
    """Файл записан, docker его не перечитал. Повторный вызов не говорит «менять нечего», а перечитывает."""
    board = Board(tmp_path)
    assert board.move("--apply", FAKE_RELOAD_RC="1").returncode == 1
    board.forget_calls()

    result = board.move("--apply")

    assert result.returncode == 0, result.stderr
    assert board.calls("systemctl") == [RELOAD]
    assert "docker перечитал настройки" in result.stdout


def test_drop_old_removes_the_old_registry_name(tmp_path):
    board = Board(tmp_path)
    assert board.move("--apply").returncode == 0

    result = board.move("--apply", "--drop-old")

    assert result.returncode == 0, result.stderr
    assert board.docker_config()["insecure-registries"] == [f"{NEW}:5000"]


def test_drop_old_is_an_error_while_docker_still_names_the_old_registry(tmp_path):
    board = Board(tmp_path)
    assert board.move("--apply").returncode == 0

    result = board.move("--apply", "--drop-old", FAKE_DOCKER_SEES=f"{OLD}:5000 []\n{NEW}:5000 []")

    assert result.returncode == 1
    assert f"всё ещё называет {OLD} " in result.stderr


def test_sound_pi_has_no_mirror_and_no_apt_proxy(tmp_path):
    """На Sound Pi и Vision Pi зеркала и прокси apt нет: скрипт их не выдумывает и прокси не спрашивает."""
    board = Board(tmp_path, daemon=SOUND_DAEMON, apt=None)

    result = board.move("--apply")

    assert result.returncode == 0, result.stderr
    assert board.docker_config() == {"insecure-registries": [f"{OLD}:5000", f"{NEW}:5000"]}
    assert not board.apt.exists()
    assert "файла нет, пропуск" in result.stdout
    assert "записано файлов: 2" in result.stdout
    assert board.calls("curl") == [REGISTRY_PROBE]


def test_other_docker_settings_and_similar_addresses_survive(tmp_path):
    daemon = json.dumps(
        {
            "log-driver": "json-file",
            "mtu": 1400,
            "insecure-registries": ["10.1.1.249:5000", "110.1.1.249:5000", "10.1.1.2490:5000", "ghcr.io"],
        }
    )
    board = Board(tmp_path, daemon=daemon)

    assert board.move("--apply").returncode == 0

    config = board.docker_config()
    assert config["log-driver"] == "json-file" and config["mtu"] == 1400
    assert config["insecure-registries"] == [
        "10.1.1.249:5000",
        f"{NEW}:5000",
        "110.1.1.249:5000",
        "10.1.1.2490:5000",
        "ghcr.io",
    ]


def test_old_address_in_a_setting_the_script_does_not_own_is_named(tmp_path):
    """Адрес katana в чужом ключе daemon.json (журналы в Loki) скрипт не меняет — но и не молчит о нём."""
    loki = f"http://{OLD}:3100/loki/api/v1/push"
    daemon = json.dumps({"insecure-registries": [f"{OLD}:5000"], "log-opts": {"loki-url": loki}})
    board = Board(tmp_path, daemon=daemon)

    result = board.move("--apply")

    assert result.returncode == 0, result.stderr
    assert board.docker_config()["log-opts"] == {"loki-url": loki}
    assert f"адрес {OLD} назван и вне insecure-registries/registry-mirrors" in result.stderr


def test_same_meaning_in_other_formatting_is_not_rewritten(tmp_path):
    """daemon.json без адреса katana не переписывается ради отступов — и docker не перечитывается зря."""
    untouched = '{"insecure-registries":["registry.example:5000"]}'
    board = Board(tmp_path, daemon=untouched, apt=None)

    result = board.move("--apply")

    assert result.returncode == 0, result.stderr
    assert board.daemon.read_text(encoding="utf-8") == untouched
    assert board.calls("systemctl") == []
    assert "записано файлов: 1" in result.stdout


def test_broken_daemon_json_changes_no_file_at_all(tmp_path):
    board = Board(tmp_path, daemon='{"insecure-registries": ["10.1.1.249:5000"')
    before = board.files()

    result = board.move("--apply")

    assert result.returncode == 1
    assert board.files() == before, "плата осталась бы с наполовину заменённым адресом"
    assert "ни один файл не изменён" in result.stderr
    assert board.calls() == []


def test_address_that_does_not_answer_is_not_written(tmp_path):
    """Опечатка в --to отрезала бы плату от образов, релизов и apt: запись не начинается."""
    board = Board(tmp_path)
    before = board.files()

    result = board.move("--apply", FAKE_CURL_DEAD=":5000")

    assert result.returncode == 1
    assert board.files() == before
    assert f"не отвечает http://{NEW}:5000/v2/" in result.stderr
    assert "ни один файл не изменён" in result.stderr and "--no-probe" in result.stderr
    assert board.calls("systemctl") == [] and board.calls("docker") == []


def test_show_warns_about_a_dead_address_but_stays_a_show(tmp_path):
    board = Board(tmp_path)

    result = board.move(FAKE_CURL_DEAD=":3142")

    assert result.returncode == 0
    assert f"не отвечает http://{NEW}:3142" in result.stderr
    assert "с --apply будет отказ" in result.stderr


def test_no_probe_writes_an_address_that_does_not_answer_yet(tmp_path):
    """Плату готовят до переезда katana: оператор сказал это явно, сеть не спрашивается."""
    board = Board(tmp_path)

    result = board.move("--apply", "--no-probe", FAKE_CURL_DEAD=NEW)

    assert result.returncode == 0, result.stderr
    assert board.docker_config()["registry-mirrors"] == [f"http://{NEW}:5000"]
    assert board.calls("curl") == []


def test_docker_that_did_not_pick_up_the_new_registry_is_an_error(tmp_path):
    """Перечитывание не сработало: скрипт не рапортует успех и не перезапускает docker сам."""
    board = Board(tmp_path)

    result = board.move("--apply", FAKE_DOCKER_SEES=f"{OLD}:5000 []")

    assert result.returncode == 1
    assert f"не называет {NEW} " in result.stderr
    assert "systemctl restart docker" in result.stderr, "оператору сказано, что делать и когда"
    assert board.calls("systemctl") == [RELOAD]


def test_new_address_is_matched_as_a_whole_word_in_docker_info(tmp_path):
    """Переезд на 10.1.1.24: docker по-прежнему знает только 10.1.1.249 — это не «новый реестр виден»."""
    board = Board(tmp_path)

    result = board.run("--from", OLD, "--to", "10.1.1.24", "--apply", FAKE_DOCKER_SEES=f"{OLD}:5000 []")

    assert result.returncode == 1
    assert "не называет 10.1.1.24 " in result.stderr


def test_long_docker_info_with_the_match_in_the_first_line_is_not_an_error(tmp_path):
    """Ответ docker info длиннее буфера конвейера, совпадение в первой строке.

    Сверка через `printf | grep -q` при pipefail здесь падала бы всегда (grep выходит на первой строке,
    printf получает SIGPIPE), а на коротком ответе — изредка: успешный переезд назывался бы сбоем.
    """
    board = Board(tmp_path, daemon=SOUND_DAEMON, apt=None)
    assert board.move("--apply").returncode == 0

    result = board.move("--apply", "--drop-old", FAKE_DOCKER_MORE_REGISTRIES="4000")

    assert result.returncode == 0, result.stderr
    assert "docker перечитал настройки" in result.stdout


def test_failed_reload_is_an_error(tmp_path):
    board = Board(tmp_path)

    result = board.move("--apply", FAKE_RELOAD_RC="1")

    assert result.returncode == 1
    assert "не перечитаны" in result.stderr and "Повторите вызов" in result.stderr
    assert "systemctl restart docker" not in result.stderr, "сбой перечитывания — не повод советовать перезапуск"
    assert board.calls("docker") == ["docker info"], "после сбоя перечитывания docker второй раз не расспрашивают"


def test_failed_write_of_one_file_is_named_and_the_rerun_completes(tmp_path):
    """daemon.json записан, chuangong.env — нет: docker перечитан, итог — ошибка с числом, повтор доделывает."""
    board = Board(tmp_path)

    failed = board.move("--apply", SET_KATANA_SUDO="fake-sudo", FAKE_SUDO_FAIL="chuangong.env")

    assert failed.returncode == 1
    assert "записано файлов: 1 из 3" in failed.stderr
    assert board.calls("systemctl") == [RELOAD], "docker обязан узнать о записанном daemon.json"
    assert board.env.read_text(encoding="utf-8") == CHUANGONG_ENV

    board.forget_calls()
    rerun = board.move("--apply", SET_KATANA_SUDO="fake-sudo")

    assert rerun.returncode == 0, rerun.stderr
    assert "записано файлов: 2" in rerun.stdout
    assert board.calls("systemctl") == [], "daemon.json уже перечитан — второй раз docker не трогаем"


def test_failed_write_of_daemon_json_does_not_blame_docker(tmp_path):
    """Не записан сам daemon.json: docker не перечитывается, и ошибка говорит про запись, а не про docker."""
    board = Board(tmp_path)

    result = board.move("--apply", SET_KATANA_SUDO="fake-sudo", FAKE_SUDO_FAIL="daemon.json")

    assert result.returncode == 1
    assert "записано файлов: 0 из 3" in result.stderr
    assert "docker после перечитывания" not in result.stderr
    assert board.calls("systemctl") == []


def test_swapped_addresses_roll_the_board_back(tmp_path):
    board = Board(tmp_path)
    assert board.move("--apply").returncode == 0

    result = board.run("--from", NEW, "--to", OLD, "--apply", "--drop-old")

    assert result.returncode == 0, result.stderr
    assert board.docker_config() == json.loads(MAIN_DAEMON)
    assert board.env.read_text(encoding="utf-8") == CHUANGONG_ENV
    assert board.apt.read_text(encoding="utf-8") == APT_PROXY


def test_sudo_that_reads_the_password_from_stdin_does_not_eat_the_plan(tmp_path):
    """`sudo -S` читает stdin. План записи идёт мимо stdin, иначе после первого файла запись оборвалась бы."""
    board = Board(tmp_path)

    result = board.move("--apply", SET_KATANA_SUDO="greedy-sudo")

    assert result.returncode == 0, result.stderr
    assert "записано файлов: 3" in result.stdout
    assert board.apt.read_text(encoding="utf-8") == f'Acquire::http::Proxy "http://{NEW}:3142";\n'


def test_help_is_the_header_of_the_script(tmp_path):
    board = Board(tmp_path)

    result = board.run("--help")

    assert result.returncode == 0
    assert "--drop-old" in result.stdout and "--no-probe" in result.stdout
    assert not result.stdout.startswith("#"), "справка печатается без знаков комментария"
    assert board.calls() == []


@pytest.mark.parametrize(
    "args",
    [
        ("--from", OLD),  # нет --to
        ("--from", f"{OLD}:5000", "--to", NEW),  # порт в адресе: порты у реестра и прокси разные
        ("--from", OLD, "--to", f"http://{NEW}"),  # схема в адресе
        ("--from", OLD, "--to", OLD),  # менять нечего
        ("--from", OLD, "--to", NEW, "--restart"),  # неизвестный параметр
    ],
)
def test_bad_arguments_stop_before_reading_the_board(tmp_path, args):
    board = Board(tmp_path)
    before = board.daemon.read_bytes()

    result = board.run(*args)

    assert result.returncode == 2
    assert board.daemon.read_bytes() == before
    assert board.calls() == []
