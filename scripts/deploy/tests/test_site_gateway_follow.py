"""Шлюз площадки следует за чекаутом: scripts/deploy/site_gateway_follow.sh (#6207, ADR-0178 §2.2).

Шлюз «робот — площадка» (zenoh-site-gateway) — отдельный проект compose на Main Pi, выкатка его не поднимает. Конфиг
собирается при старте контейнера; правки белого списка 17.12 (#6172) и 18.12 (#6183) применяли руками. Скрипт
сверяет конфиг из чекаута (тем же стартовым скриптом шлюза) с собранным в контейнере и пересоздаёт шлюз, когда они
разные и в консоли площадки нет сеанса. Пересоздание рвёт связь шлема с роботом на 10–15 с.

Скрипт идёт через bash; docker подставной: «контейнер» — файлы во временном каталоге, его старт собирает конфиг
настоящим стартовым скриптом шлюза. Стартовый скрипт и конфиг — настоящие, из репозитория.
"""

from __future__ import annotations

import hashlib
import os
import shutil
import subprocess
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
SCRIPT = REPO_ROOT / "scripts" / "deploy" / "site_gateway_follow.sh"
PROJECT_DIR = REPO_ROOT / "docker" / "main"
START_SCRIPT = REPO_ROOT / "docker" / "common" / "scripts" / "zenoh-router" / "start_zenoh_site_gateway.sh"
CONFIG_SRC = PROJECT_DIR / "config" / "site_gateway" / "zenoh_site_gateway.json5"
ENDPOINT = "ws/site.example:7448"
LISTEN_IP = "10.1.1.10"
# Образ шлюза в чекауте (`compose config --images`) — как роутер платы (#6211); прежний — штатный zenoh.
IMAGE = "registry.example/krikz/rob_box:zenoh-router-1.10.2-pr2835"
STOCK_IMAGE = "eclipse/zenoh:1.10.2"

pytestmark = pytest.mark.skipif(
    os.name != "posix" or shutil.which("bash") is None or shutil.which("sh") is None,
    reason="нужны bash, sh и POSIX",
)

# Подставной docker. Состояние «контейнера» — в каталоге $FAKE_STATE:
#   status   — State.Status (файла нет — контейнера нет);
#   env      — Config.Env, строка на переменную;
#   config   — /tmp/zenoh_site_gateway.json5 в контейнере;
#   health   — State.Health.Status;
#   image    — Config.Image;
# FAKE_COMPOSE_RC — код `docker compose up`; FAKE_START_CONFIG=broken — старт кладёт в контейнер не тот конфиг;
# FAKE_COMPOSE_IMAGE — что печатает `docker compose config --images` и с каким образом встаёт контейнер (пусто — compose
# образ не назвал); FAKE_START_IMAGE — с каким образом контейнер встал на самом деле (по умолчанию — из compose).
FAKE_DOCKER = r"""#!/usr/bin/env bash
state="$FAKE_STATE"
echo "docker $* | cwd=$PWD | ZENOH_SITE_ENDPOINT=${ZENOH_SITE_ENDPOINT:-} ZENOH_LISTEN_IP=${ZENOH_LISTEN_IP:-}" >> "$FAKE_LOG"
case "$1" in
    inspect)
        [ -f "$state/status" ] || { echo "Error: No such object: $4" >&2; exit 1; }
        case "$3" in
            *State.Status*) cat "$state/status" ;;
            *Config.Env*) cat "$state/env" ;;
            *Config.Image*) cat "$state/image" ;;
            *State.Health*) cat "$state/health" 2> /dev/null || true ;;
            *) exit 1 ;;
        esac
        ;;
    exec)
        [ "$3 $4" = "cat /tmp/zenoh_site_gateway.json5" ] || exit 1
        [ -f "$state/config" ] || exit 1
        cat "$state/config"
        ;;
    compose)
        case " $* " in
            *" config --images "*)
                [ -n "$FAKE_COMPOSE_IMAGE" ] && echo "$FAKE_COMPOSE_IMAGE"
                exit 0
                ;;
        esac
        rc="${FAKE_COMPOSE_RC:-0}"
        [ "$rc" = 0 ] || exit "$rc"
        ZENOH_SITE_GATEWAY_CONFIG=config/site_gateway/zenoh_site_gateway.json5 \
            ZENOH_SITE_GATEWAY_CONFIG_OUT="$state/config" ZENOH_RENDER_ONLY=1 \
            sh ../common/scripts/zenoh-router/start_zenoh_site_gateway.sh > /dev/null || exit 1
        [ "${FAKE_START_CONFIG:-}" != broken ] || echo "// не тот конфиг" >> "$state/config"
        echo "${FAKE_START_IMAGE:-$FAKE_COMPOSE_IMAGE}" > "$state/image"
        ;;
    *)
        exit 1
        ;;
esac
"""

# Подставной curl — /healthz консоли. FAKE_SESSIONS — что она отвечает раз за разом («0 0 1», down — молчит), дальше —
# последнее; не задано — консоль молчит. Сколько раз спросили — в $FAKE_STATE/asked.
FAKE_CURL = r"""#!/usr/bin/env bash
[ -n "${FAKE_SESSIONS:-}" ] || exit 7
read -ra answers <<< "$FAKE_SESSIONS"
asked="$(cat "$FAKE_STATE/asked" 2> /dev/null || echo 0)"
echo $((asked + 1)) > "$FAKE_STATE/asked"
[ "$asked" -lt "${#answers[@]}" ] || asked=$((${#answers[@]} - 1))
[ "${answers[$asked]}" != down ] || exit 7
echo "{\"status\": \"ok\", \"sessions_active\": ${answers[$asked]}, \"robot\": {\"age_ms\": 62}}"
"""


def _render(out: Path) -> bytes:
    """Конфиг шлюза из чекаута — как его собирает контейнер при старте."""
    env = {
        **os.environ,
        "ZENOH_LISTEN_IP": LISTEN_IP,
        "ZENOH_SITE_ENDPOINT": ENDPOINT,
        "ZENOH_SITE_GATEWAY_CONFIG": str(CONFIG_SRC),
        "ZENOH_SITE_GATEWAY_CONFIG_OUT": str(out),
        "ZENOH_RENDER_ONLY": "1",
    }
    subprocess.run(["sh", str(START_SCRIPT)], env=env, check=True, capture_output=True)
    return out.read_bytes()


def _short(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()[:12]


class Gateway:
    def __init__(self, tmp_path: Path) -> None:
        self.state = tmp_path / "state"
        self.state.mkdir()
        self.log = tmp_path / "calls.log"
        bin_dir = tmp_path / "bin"
        bin_dir.mkdir()
        for name, text in (("docker", FAKE_DOCKER), ("curl", FAKE_CURL)):
            (bin_dir / name).write_text(text, encoding="utf-8")
            (bin_dir / name).chmod(0o755)
        self.env = {
            **os.environ,
            "PATH": f"{bin_dir}{os.pathsep}{os.environ.get('PATH', '/usr/bin:/bin')}",
            "FAKE_STATE": str(self.state),
            "FAKE_LOG": str(self.log),
            "SITE_GATEWAY_HEALTH_TIMEOUT_S": "0",
            "SITE_GATEWAY_POLL_S": "0",
            "SITE_SESSIONS_POLL_S": "0",
            "FAKE_COMPOSE_IMAGE": IMAGE,
        }
        self.current = _render(tmp_path / "current.json5")

    def running(
        self,
        config: bytes,
        env: str = f"ZENOH_SITE_ENDPOINT={ENDPOINT}\nZENOH_LISTEN_IP={LISTEN_IP}\nRUST_LOG=zenoh=info\n",
        image: str = IMAGE,
    ) -> None:
        (self.state / "status").write_text("running\n", encoding="utf-8")
        (self.state / "env").write_text(env, encoding="utf-8")
        (self.state / "config").write_bytes(config)
        (self.state / "health").write_text("healthy\n", encoding="utf-8")
        (self.state / "image").write_text(f"{image}\n", encoding="utf-8")

    def run(self, *args: str, **extra: str) -> tuple[int, str, list[str]]:
        done = subprocess.run(
            ["bash", str(SCRIPT), *args],
            env={**self.env, **extra},
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=60,
        )
        calls = self.log.read_text(encoding="utf-8").splitlines() if self.log.exists() else []
        return done.returncode, done.stdout + done.stderr, calls


def _compose_calls(calls: list[str]) -> list[str]:
    """Пересоздания шлюза (`docker compose ... up`); чтение образа из чекаута (`config --images`) — не они."""
    return [call for call in calls if call.startswith("docker compose") and " up " in call]


@pytest.fixture
def gateway(tmp_path: Path) -> Gateway:
    return Gateway(tmp_path)


def test_no_gateway_container_is_left_alone(gateway):
    rc, output, calls = gateway.run("follow", "--headset-sessions", "0")
    assert rc == 0, output
    assert "контейнера zenoh-site-gateway нет" in output
    assert _compose_calls(calls) == []


def test_stopped_gateway_is_left_alone(gateway):
    gateway.running(b"old")
    (gateway.state / "status").write_text("exited\n", encoding="utf-8")
    rc, output, calls = gateway.run("follow", "--headset-sessions", "0")
    assert rc == 0, output
    assert "в состоянии exited — не трогаю" in output
    assert _compose_calls(calls) == []


def test_same_config_is_left_alone(gateway):
    gateway.running(gateway.current)
    rc, output, calls = gateway.run("follow", "--headset-sessions", "0")
    assert rc == 0, output
    assert f"конфиг тот же ({_short(gateway.current)}), образ тот же ({IMAGE})" in output
    assert _compose_calls(calls) == []


def test_changed_config_without_sessions_recreates_with_the_same_environment(gateway):
    old = gateway.current.replace(b"/hil/state", b"/hil/old_state") + b"\n// old\n"
    gateway.running(old)
    rc, output, calls = gateway.run("follow", "--headset-sessions", "0")
    assert rc == 0, output
    compose = _compose_calls(calls)
    assert len(compose) == 1, calls
    assert compose[0].startswith(
        "docker compose -p site-gateway -f compose.site-gateway.yaml up -d --force-recreate --pull never | "
    )
    assert f"cwd={PROJECT_DIR}" in compose[0], "compose-файл шлюза читает относительные тома из docker/main"
    assert f"ZENOH_SITE_ENDPOINT={ENDPOINT} ZENOH_LISTEN_IP={LISTEN_IP}" in compose[0], "окружение — прежнее"
    assert f"пересоздан: конфиг {_short(old)} → {_short(gateway.current)}, healthy" in output
    assert (gateway.state / "config").read_bytes() == gateway.current
    assert "::warning" not in output


@pytest.mark.parametrize("sessions", ["1", "3"])
def test_headset_session_postpones_the_recreate(gateway, sessions):
    gateway.running(b"old\n")
    rc, output, calls = gateway.run("follow", "--headset-sessions", sessions)
    assert rc == 0, output
    assert f"::warning title=Шлюз площадки (#6207)::шлюз ждёт: в консоли площадки сеансов: {sessions}" in output
    assert _compose_calls(calls) == []


@pytest.mark.parametrize("sessions", ["unknown", "", "2x"])
def test_unknown_session_count_postpones_the_recreate(gateway, sessions):
    gateway.running(b"old\n")
    rc, output, calls = gateway.run("follow", "--headset-sessions", sessions)
    assert rc == 0, output
    assert "шлюз ждёт: число сеансов консоли площадки неизвестно" in output
    assert _compose_calls(calls) == []


def test_missing_session_argument_means_unknown(gateway):
    gateway.running(b"old\n")
    rc, output, calls = gateway.run("follow")
    assert rc == 0, output
    assert "число сеансов консоли площадки неизвестно" in output
    assert _compose_calls(calls) == []


def test_gateway_without_its_addresses_is_left_alone(gateway):
    gateway.running(b"old\n", env="RUST_LOG=zenoh=info\n")
    rc, output, calls = gateway.run("follow", "--headset-sessions", "0")
    assert rc == 0, output
    assert "нет ZENOH_SITE_ENDPOINT или ZENOH_LISTEN_IP" in output
    assert _compose_calls(calls) == []


def test_failed_recreate_is_a_warning(gateway):
    gateway.running(b"old\n")
    rc, output, calls = gateway.run("follow", "--headset-sessions", "0", FAKE_COMPOSE_RC="1")
    assert rc == 0, output
    assert len(_compose_calls(calls)) == 1
    assert "::warning title=Шлюз площадки (#6207)::пересоздание не прошло" in output


def test_unhealthy_gateway_after_recreate_is_a_warning(gateway):
    gateway.running(b"old\n")
    (gateway.state / "health").write_text("starting\n", encoding="utf-8")
    rc, output, _ = gateway.run("follow", "--headset-sessions", "0")
    assert rc == 0, output
    assert "пересоздан, но не healthy за 0 с (сейчас: starting)" in output


def test_wrong_config_after_recreate_is_a_warning(gateway):
    gateway.running(b"old\n")
    rc, output, _ = gateway.run("follow", "--headset-sessions", "0", FAKE_START_CONFIG="broken")
    assert rc == 0, output
    assert f"а из чекаута {_short(gateway.current)}" in output


@pytest.mark.parametrize(
    "args",
    [
        (),
        ("restart",),
        ("follow", "--headset-sessions"),
        ("follow", "--force"),
        ("sessions", "extra"),
    ],
)
def test_wrong_arguments_exit_2(gateway, args):
    rc, output, calls = gateway.run(*args)
    assert rc == 2, output
    assert _compose_calls(calls) == []


# /proc/net/tcp: sl, local_address, rem_address, st (01 — ESTABLISHED, 0A — LISTEN), ...
TCP_HEADER = "  sl  local_address rem_address   st tx_queue rx_queue tr tm->when retrnsmt   uid  timeout inode\n"


def _tcp_row(local: str, remote: str, state: str) -> str:
    return f"   0: {local} {remote} {state} 00000000:00000000 00:00000000 00000000  1000        0 1 1 0 20 4 30 10 -1\n"


def test_sessions_count_established_console_connections_only(tmp_path, gateway):
    tcp = tmp_path / "tcp"
    tcp.write_text(
        TCP_HEADER
        + _tcp_row("00000000:01BB", "00000000:0000", "0A")  # слушает 443 — не сеанс
        + _tcp_row("7A02A8C0:01BB", "AD02A8C0:E2FE", "01")  # шлем на 443
        + _tcp_row("7A02A8C0:20FB", "AD02A8C0:E300", "01")  # шлем на 8443
        + _tcp_row("7A02A8C0:01BB", "0100007F:9C40", "01")  # 127.0.0.1 — проверка на машине, не сеанс
        + _tcp_row("7A02A8C0:D431", "AD02A8C0:01BB", "01")  # исходящее на чужой 443 — не сеанс
        + _tcp_row("7A02A8C0:1388", "AD02A8C0:E301", "01")  # реестр 5000 — не сеанс
        + _tcp_row("7A02A8C0:01BB", "AD02A8C0:E302", "06"),  # TIME_WAIT — не сеанс
        encoding="utf-8",
    )
    tcp6 = tmp_path / "tcp6"
    tcp6.write_text(
        TCP_HEADER
        + _tcp_row("0000000000000000FFFF00007A02A8C0:01BB", "0000000000000000FFFF0000AD02A8C0:B3F2", "01")  # шлем
        + _tcp_row("0000000000000000FFFF00007A02A8C0:01BB", "0000000000000000FFFF00000100007F:B3F3", "01")
        + _tcp_row("00000000000000000000000001000000:20FB", "00000000000000000000000001000000:B3F4", "01"),  # ::1
        encoding="utf-8",
    )
    rc, output, _ = gateway.run("sessions", SITE_SESSIONS_PROC_FILES=f"{tcp} {tcp6}")
    assert rc == 0, output
    assert output.strip() == "3"


def test_no_connections_is_zero_sessions(tmp_path, gateway):
    tcp = tmp_path / "tcp"
    tcp.write_text(TCP_HEADER + _tcp_row("00000000:01BB", "00000000:0000", "0A"), encoding="utf-8")
    rc, output, _ = gateway.run("sessions", SITE_SESSIONS_PROC_FILES=f"{tcp} {tmp_path / 'missing'}")
    assert rc == 0, output
    assert output.strip() == "0"


HELMET = _tcp_row("7A02A8C0:01BB", "AD02A8C0:E2FE", "01")


@pytest.mark.parametrize(
    ("connection", "answers", "expected", "asked"),
    [
        (HELMET, "0", "0", 3),  # страница отпустила связь и сверяет сборку (#6221): соединение есть, сеанса нет
        (HELMET, "0 0 1", "1", 3),  # связь шлема оборвалась на секунды: страница вернулась — сеанс
        (HELMET, "2", "2", 1),
        (HELMET, "0 down", "1", 2),  # консоль замолчала — верим соединениям
        ("", "0", "0", 1),  # никого: переспрашивать незачем
        ("", "1", "1", 1),  # сеанс через туннель на самой машине: снаружи соединений нет
    ],
)
def test_sessions_are_what_the_console_says(tmp_path, gateway, connection, answers, expected, asked):
    tcp = tmp_path / "tcp"
    tcp.write_text(TCP_HEADER + connection, encoding="utf-8")
    rc, output, _ = gateway.run("sessions", SITE_SESSIONS_PROC_FILES=str(tcp), FAKE_SESSIONS=answers)
    assert rc == 0, output
    assert output.strip() == expected
    assert (gateway.state / "asked").read_text(encoding="utf-8").strip() == str(asked)


def test_no_proc_files_is_unknown(tmp_path, gateway):
    rc, output, _ = gateway.run("sessions", SITE_SESSIONS_PROC_FILES=str(tmp_path / "missing"))
    assert rc == 0, output
    assert output.strip() == "unknown"


def test_same_config_new_image_without_sessions_recreates(gateway):
    """Шлюз переводят на образ роутера платы (#6211): конфиг тот же, образ другой — пересоздать при 0 сеансов."""
    gateway.running(gateway.current, image=STOCK_IMAGE)
    rc, output, calls = gateway.run("follow", "--headset-sessions", "0")
    assert rc == 0, output
    assert len(_compose_calls(calls)) == 1, calls
    assert f"образ {STOCK_IMAGE} → {IMAGE}" in output
    assert "пересоздан:" in output and "::warning" not in output
    assert any("config --images" in call and f"cwd={PROJECT_DIR}" in call for call in calls), "образ — из compose чекаута"


def test_new_image_with_a_headset_session_waits(gateway):
    gateway.running(gateway.current, image=STOCK_IMAGE)
    rc, output, calls = gateway.run("follow", "--headset-sessions", "1")
    assert rc == 0, output
    assert _compose_calls(calls) == []
    assert "шлюз ждёт: в консоли площадки сеансов: 1" in output and f"образ {STOCK_IMAGE} → {IMAGE}" in output


def test_image_not_named_by_compose_checks_config_only(gateway):
    gateway.running(gateway.current, image=STOCK_IMAGE)
    rc, output, calls = gateway.run("follow", "--headset-sessions", "0", FAKE_COMPOSE_IMAGE="")
    assert rc == 0, output
    assert _compose_calls(calls) == []
    assert "образ из чекаута не прочитан, сверен только конфиг" in output


def test_recreated_with_another_image_is_a_warning(gateway):
    gateway.running(gateway.current, image=STOCK_IMAGE)
    rc, output, _calls = gateway.run("follow", "--headset-sessions", "0", FAKE_START_IMAGE=STOCK_IMAGE)
    assert rc == 0, output
    assert f"::warning title=Шлюз площадки (#6207)::пересоздан и healthy, но образ в контейнере {STOCK_IMAGE}" in output
