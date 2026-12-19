"""Последняя загруженная база rtabmap переживает перезапуск контейнера (#4346).

Строки журнала ниже — настоящие: замер 08.12.2026 на образе робота (RTAB-Map 0.25.2), узел rtabmap в
изолированном контейнере на Main Pi, и журнал боевого контейнера (префикс launch, цвет, ``\\r``).

Что держат тесты:

* ``active_db.LoadTracker`` — путь подтверждается только строкой успеха; отказ узла ничего не меняет;
* ``active_db.record`` — вывод launch проходит дальше байт в байт, файл состояния ведётся рядом;
* ``active_db.resolve`` — база из состояния берётся, только если она на томе карт и на месте;
* ``start_rtabmap.sh`` — подставляет базу в команду только в режиме localization и только проверенный путь;
  вывод launch идёт через запись, а при негодном скрипте записи launch стартует без неё.

Что узел действительно стартует с базой места после перезапуска контейнера, проверяется на образе робота
(приёмка в PR), не этими тестами.
"""

from __future__ import annotations

import importlib.util
import io
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
MAIN_SCRIPTS = ROOT / "docker" / "main" / "scripts"
COMMON = ROOT / "docker" / "common"
ACTIVE_DB = MAIN_SCRIPTS / "rtabmap" / "active_db.py"
START_SCRIPT = MAIN_SCRIPTS / "rtabmap" / "start_rtabmap.sh"

_spec = importlib.util.spec_from_file_location("rtabmap_active_db", ACTIVE_DB)
active_db = importlib.util.module_from_spec(_spec)
assert _spec is not None and _spec.loader is not None
_spec.loader.exec_module(active_db)

BASH = shutil.which("bash")
needs_bash = pytest.mark.skipif(BASH is None, reason="нет bash в PATH")

# ── строки журнала ───────────────────────────────────────────────────────────

# Боевой контейнер, старт 08.12.2026 14:32Z: префикс launch, цвет и \r в конце.
START_LINE = (
    "[rtabmap-2] \x1b[0m[INFO] [1796740349.206248252] [rtabmap.rtabmap]: rtabmap: Using database from "
    '"/maps/rtabmap.db" (13 MB).\x1b[0m\r\n'
)
# Успешное переключение на базу места (плоский путь).
SWITCH_OK = [
    "[INFO] [1796742951.918514335] [rtabmap.rtabmap]: LoadDatabase: Loading database "
    "(/maps/place-c.db, clear=true)...\n",
    "[INFO] [1796742951.918735631] [rtabmap.rtabmap]: LoadDatabase: Saving current map (/maps/rtabmap.db)...\n",
    "[INFO] [1796742951.920517701] [rtabmap.rtabmap]: LoadDatabase: Saving current map "
    "(/maps/rtabmap.db, 0 MB)... done!\n",
    "[INFO] [1796742951.920622182] [rtabmap.rtabmap]: LoadDatabase: Loading database...\n",
    "[INFO] [1796742951.943202390] [rtabmap.rtabmap]: LoadDatabase: Loading database... done!\n",
    '[INFO] [1796742951.943505463] [rtabmap.rtabmap]: LoadDatabase: Database version = "0.25.2".\n',
]
# Отказ: каталога места нет. Ответ сервиса при этом такой же пустой, как при успехе.
SWITCH_FAILED = [
    "[INFO] [1796742868.656488767] [rtabmap.rtabmap]: LoadDatabase: Loading database "
    "(/maps/place-a/rtabmap.db, clear=true)...\n",
    "[ERROR] [1796742868.656984525] [rtabmap.rtabmap]: Directory /maps/place-a/rtabmap.db doesn't exist! "
    'Cannot load database "/maps/place-a"\n',
]
BACKUP = [
    "[INFO] [1796742961.022116664] [rtabmap.rtabmap]: Backup: Saving memory...\n",
    "[INFO] [1796742961.029059518] [rtabmap.rtabmap]: Backup: Saving memory... done!\n",
    '[INFO] [1796742961.029181907] [rtabmap.rtabmap]: Backup: Saving "/maps/place-c.db" '
    'to "/maps/place-c.db.back"...\n',
    "[INFO] [1796742961.029518091] [rtabmap.rtabmap]: Backup: Reloading memory... done!\n",
]


def confirmed(lines: list[str]) -> list[str]:
    tracker = active_db.LoadTracker()
    return [path for path in (tracker.feed(line) for line in lines) if path is not None]


# ── LoadTracker ──────────────────────────────────────────────────────────────


def test_start_line_of_the_robot_log_names_the_database():
    assert confirmed([START_LINE]) == ["/maps/rtabmap.db"]


def test_switch_is_confirmed_only_by_the_success_line():
    tracker = active_db.LoadTracker()
    results = [tracker.feed(line) for line in SWITCH_OK]

    # Путь назван в первой строке, подтверждён пятой; «Saving current map … done!» — не подтверждение.
    assert results == [None, None, None, None, "/maps/place-c.db", None]


def test_refused_load_changes_nothing():
    lines = [START_LINE, *SWITCH_FAILED, *BACKUP]

    assert confirmed(lines) == ["/maps/rtabmap.db"]


def test_success_line_after_a_refusal_does_not_confirm_the_refused_path():
    # Отказ места A, затем успешная загрузка места C: подтверждается C, а не A.
    assert confirmed([*SWITCH_FAILED, *SWITCH_OK]) == ["/maps/place-c.db"]


def test_same_database_is_not_reported_twice():
    reload_same = [line.replace("/maps/place-c.db, clear=true", "/maps/place-c.db, clear=false") for line in SWITCH_OK]

    assert confirmed([*SWITCH_OK, *reload_same]) == ["/maps/place-c.db"]


# ── какие пути запоминаются ──────────────────────────────────────────────────


@pytest.mark.parametrize("path", ["/maps/rtabmap.db", "/maps/place-c.db", "/maps/masterskaja/rtabmap.db"])
def test_databases_on_the_maps_volume_are_allowed(path):
    assert active_db.is_allowed_db_path(path)


@pytest.mark.parametrize(
    "path",
    [
        "",
        None,
        "/root/.ros/rtabmap.db",
        "/maps/../etc/passwd.db",
        "/maps/a/b/c.db",
        "/maps/place c.db",
        "/maps/place-c.db.back",
        "/maps/.hidden.db",
        "/maps//rtabmap.db",
        "/maps/$(reboot).db",
        "/mapsX/rtabmap.db",
    ],
)
def test_everything_else_is_not_remembered(path):
    assert not active_db.is_allowed_db_path(path)


# ── record ───────────────────────────────────────────────────────────────────


def test_record_passes_every_byte_through_and_keeps_the_state(tmp_path):
    state = tmp_path / ".active_db"
    payload = (
        START_LINE.encode("utf-8")
        + b"\xff\xfe not utf-8 \x00\n"
        + "".join(SWITCH_OK).encode("utf-8")
        + b"last line without newline"
    )
    out = io.BytesIO()

    written = active_db.record(io.BytesIO(payload), out, str(state))

    assert out.getvalue() == payload
    assert written == 2
    assert state.read_text(encoding="utf-8") == "/maps/place-c.db\n"
    assert not (tmp_path / ".active_db.tmp").exists()


def test_record_does_not_remember_a_database_outside_the_maps_volume(tmp_path):
    state = tmp_path / ".active_db"
    line = START_LINE.replace("/maps/rtabmap.db", "/root/.ros/rtabmap.db").encode("utf-8")

    assert active_db.record(io.BytesIO(line), io.BytesIO(), str(state)) == 0
    assert not state.exists()


def test_record_keeps_the_stream_going_when_the_state_cannot_be_written(tmp_path, capsys):
    state = tmp_path / "no-such-dir" / ".active_db"
    payload = (START_LINE + "".join(SWITCH_OK)).encode("utf-8")
    out = io.BytesIO()

    assert active_db.record(io.BytesIO(payload), out, str(state)) == 0
    assert out.getvalue() == payload
    # Жалоба одна, а не на каждую строку.
    assert capsys.readouterr().err.count("не могу записать") == 1


def test_record_keeps_the_stream_going_when_parsing_breaks(tmp_path, monkeypatch, capsys):
    def broken_feed(self, line):
        raise RuntimeError("boom")

    monkeypatch.setattr(active_db.LoadTracker, "feed", broken_feed)
    payload = (START_LINE + "".join(SWITCH_OK)).encode("utf-8")
    out = io.BytesIO()

    assert active_db.record(io.BytesIO(payload), out, str(tmp_path / ".active_db")) == 0
    assert out.getvalue() == payload
    assert capsys.readouterr().err.count("разбор строки не удался") == 1


# ── resolve ──────────────────────────────────────────────────────────────────

COMPOSE_DB = "/maps/rtabmap.db"


@pytest.fixture
def maps(tmp_path, monkeypatch):
    """Том карт во временном каталоге: resolve смотрит, лежит ли база на месте."""
    root = tmp_path / "maps"
    root.mkdir()
    monkeypatch.setattr(active_db, "MAPS_ROOT", root.as_posix())
    return root


def test_resolve_without_state_is_the_compose_database(maps):
    chosen, reason = active_db.resolve(str(maps / ".active_db"), COMPOSE_DB)

    assert chosen == COMPOSE_DB and "нет" in reason


def test_resolve_takes_the_recorded_place_database_when_it_is_in_place(maps):
    place = maps / "place-c.db"
    place.write_bytes(b"sqlite")
    state = maps / ".active_db"
    state.write_text(place.as_posix() + "\n", encoding="utf-8")

    chosen, _reason = active_db.resolve(str(state), COMPOSE_DB)

    assert chosen == place.as_posix()


@pytest.mark.parametrize("content", ["", "\n", "   \n"])
def test_resolve_with_empty_state_is_the_compose_database(maps, content):
    state = maps / ".active_db"
    state.write_text(content, encoding="utf-8")

    assert active_db.resolve(str(state), COMPOSE_DB)[0] == COMPOSE_DB


def test_resolve_refuses_a_recorded_database_that_is_gone_or_empty(maps):
    state = maps / ".active_db"
    gone = maps / "gone.db"
    state.write_text(gone.as_posix() + "\n", encoding="utf-8")
    assert active_db.resolve(str(state), COMPOSE_DB)[0] == COMPOSE_DB

    gone.write_bytes(b"")
    chosen, reason = active_db.resolve(str(state), COMPOSE_DB)
    assert chosen == COMPOSE_DB and "нет на месте" in reason


@pytest.mark.parametrize("recorded", ["/etc/passwd", "{root}/../outside.db", "{root}/a/b/c.db", "{root}/place c.db"])
def test_resolve_refuses_a_recorded_path_that_is_not_a_database_on_the_maps_volume(maps, recorded):
    state = maps / ".active_db"
    state.write_text(recorded.format(root=maps.as_posix()) + "\n", encoding="utf-8")

    chosen, reason = active_db.resolve(str(state), COMPOSE_DB)

    assert chosen == COMPOSE_DB and "не база на томе карт" in reason


def test_cli_resolve_prints_only_the_path_on_stdout(maps, capsys):
    assert active_db.main(["resolve", "--state", str(maps / ".active_db"), "--default", COMPOSE_DB]) == 0
    captured = capsys.readouterr()

    assert captured.out == COMPOSE_DB + "\n"
    assert "[active_db] старт с /maps/rtabmap.db" in captured.err


def test_cli_selftest_is_zero():
    assert active_db.main(["selftest"]) == 0


# ── start_rtabmap.sh ─────────────────────────────────────────────────────────

# Подставное окружение: как в test_main_scripts_use_sim_time.py, но active_db.py здесь управляемый.
#   RESOLVE_ANSWER  — что «ответит» resolve (пусто — настоящий скрипт);
#   SELFTEST_CODE   — код selftest;
#   record          — всегда настоящий скрипт: вывод launch идёт через него.
PRELUDE = r"""
source() {
    case "$1" in
        /opt/ros/*) return 0 ;;
        /ros_scripts/*) builtin source "$REPO_COMMON/scripts/${1#/ros_scripts/}" ;;
        *) builtin source "$@" ;;
    esac
}
python3() {
    if [[ "$1" == /scripts/active_db.py ]]; then
        case "$2" in
            selftest) return "${SELFTEST_CODE:-0}" ;;
            resolve)
                echo "RESOLVE: $*" >&2
                if [ -n "${RESOLVE_ANSWER:-}" ]; then echo "$RESOLVE_ANSWER"; return 0; fi
                ;;
        esac
        shift
        "$REAL_PYTHON" "$ACTIVE_DB" "$@"
        return
    fi
    echo "RUN: python3 $*"
}
ros2() {
    echo "RUN: ros2 $*"
    if [ -n "${LAUNCH_PRINTS:-}" ]; then printf '%s' "$LAUNCH_PRINTS"; fi
}
# start_rtabmap.sh (#5312) запускает launch через env --default-signal=INT: возвращает SIGINT действие по
# умолчанию. Здесь launch — функция оболочки, env её не увидел бы: подставная обёртка просто зовёт команду.
env() {
    if [[ "$1" == --default-signal=* ]]; then shift; "$@"; else command env "$@"; fi
}
# start_rtabmap.sh (#5323) запускает сторожа позы через общий wrapper сессии zenoh. Файла /ros_scripts на стенде
# нет: подставная функция с тем же именем просто зовёт команду (bash ищет функцию и для имени с косой чертой).
/ros_scripts/ros_with_namespace.sh() { "$@"; }
sleep() { :; }
wait() { :; }
kill() { :; }
. "$SCRIPT" "$@"
"""

LAUNCH = ["ros2", "launch", "rtabmap_launch", "rtabmap.launch.py", "database_path:=/maps/rtabmap.db"]


def run_start(tmp_path: Path, env_extra: dict[str, str] | None = None, args: list[str] | None = None):
    env = {k: v for k, v in os.environ.items() if k not in ("USE_SIM_TIME", "RTABMAP_START_MODE", "RTABMAP_IMU_TOPIC")}
    env.update(
        {
            "SCRIPT": START_SCRIPT.as_posix(),
            "REPO_COMMON": COMMON.as_posix(),
            "REAL_PYTHON": sys.executable,
            "ACTIVE_DB": ACTIVE_DB.as_posix(),
            "RTABMAP_ACTIVE_DB_STATE": (tmp_path / ".active_db").as_posix(),
            "RTABMAP_MAPPING_STARTED_MARK": (tmp_path / "mapping_started").as_posix(),  # #5341: свой «контейнер» на тест
            "ROS_DISTRO": "humble",
        }
    )
    env.update(env_extra or {})
    return subprocess.run(
        [BASH, "-c", PRELUDE, "bash", *(args or LAUNCH)],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        encoding="utf-8",
        timeout=60,
    )


def launch_line(result) -> str:
    lines = [line for line in result.stdout.splitlines() if line.startswith("RUN: ros2 launch")]
    assert len(lines) == 1, result.stdout + result.stderr
    return lines[0]


@needs_bash
def test_start_script_keeps_the_compose_database_when_nothing_is_recorded(tmp_path):
    result = run_start(tmp_path)

    assert result.returncode == 0, result.stderr
    assert "database_path:=/maps/rtabmap.db" in launch_line(result)
    assert "RESOLVE: /scripts/active_db.py resolve --state" in result.stderr
    assert "--default /maps/rtabmap.db" in result.stderr


@needs_bash
def test_start_script_starts_with_the_recorded_place_database(tmp_path):
    result = run_start(tmp_path, {"RESOLVE_ANSWER": "/maps/masterskaja.db"})

    line = launch_line(result)
    assert "database_path:=/maps/masterskaja.db" in line
    assert "database_path:=/maps/rtabmap.db" not in line
    assert "база с прошлого запуска: /maps/masterskaja.db" in result.stdout
    # Остальная команда прежняя: режим и IMU дописаны после аргументов compose, за ними — сроки остановки (#5312).
    assert line.endswith(
        "imu_topic:=/camera/imu/data wait_imu_to_init:=false localization:=true"
        " sigterm_timeout:=120 sigkill_timeout:=10 odom_log_level:=warn"
    )


@needs_bash
@pytest.mark.parametrize(
    "answer",
    [
        "/etc/passwd",
        "/maps/../etc/shadow.db",
        "/maps/place c.db",
        "/maps/place.db; reboot",
        "RUN: python3 /scripts/active_db.py resolve",
        "/maps/place-c.db.back",
    ],
)
def test_start_script_takes_only_a_database_path_on_the_maps_volume(tmp_path, answer):
    result = run_start(tmp_path, {"RESOLVE_ANSWER": answer})

    assert "database_path:=/maps/rtabmap.db" in launch_line(result)
    assert "база с прошлого запуска" not in result.stdout


@needs_bash
def test_sim_mapping_start_never_substitutes_a_place_database(tmp_path):
    # mapping в симе стартует с --delete_db_on_start: подставленная база места была бы стёрта.
    result = run_start(
        tmp_path, {"RESOLVE_ANSWER": "/maps/masterskaja.db", "USE_SIM_TIME": "true", "RTABMAP_START_MODE": "mapping"}
    )

    assert result.returncode == 0, result.stderr
    line = launch_line(result)
    assert "database_path:=/maps/rtabmap.db" in line and "args:=--delete_db_on_start" in line
    assert "RESOLVE:" not in result.stderr


@needs_bash
def test_launch_output_goes_through_the_recorder_and_the_state_is_written(tmp_path):
    printed = START_LINE + "".join(SWITCH_OK)
    result = run_start(tmp_path, {"LAUNCH_PRINTS": printed})

    # Все строки launch дошли до вывода контейнера как есть.
    for line in printed.splitlines():
        assert line in result.stdout
    assert (tmp_path / ".active_db").read_text(encoding="utf-8") == "/maps/place-c.db\n"


@needs_bash
def test_launch_starts_without_the_recorder_when_the_script_is_unusable(tmp_path):
    result = run_start(tmp_path, {"SELFTEST_CODE": "1", "LAUNCH_PRINTS": START_LINE})

    assert "database_path:=/maps/rtabmap.db" in launch_line(result)
    assert "active_db.py не запускается" in result.stderr
    assert not (tmp_path / ".active_db").exists()


def test_recorder_is_not_a_pipeline_stage():
    """``$!`` должен остаться PID launch: его ждёт ``wait -n`` и ему уходит SIGTERM при остановке контейнера."""
    script = START_SCRIPT.read_text(encoding="utf-8")
    code = "\n".join(line for line in script.splitlines() if not line.lstrip().startswith("#"))

    assert "> >(python3 /scripts/active_db.py record" in code
    assert "| python3 /scripts/active_db.py" not in code
    recorder_at = code.index("> >(python3 /scripts/active_db.py record")
    assert code.index("LAUNCH_PID=$!") > recorder_at
    assert code.index("LAUNCH_PID=$!") < code.index("python3 /ros_scripts/process_guard.py run")


def test_rtabmap_service_mounts_the_script_and_a_writable_maps_volume():
    yaml = pytest.importorskip("yaml")
    compose = yaml.safe_load((ROOT / "docker/main/docker-compose.yaml").read_text(encoding="utf-8"))
    volumes = compose["services"]["rtabmap"]["volumes"]

    assert "./scripts/rtabmap:/scripts:ro" in volumes
    assert "./maps:/maps" in volumes
    assert "database_path:=/maps/rtabmap.db" in compose["services"]["rtabmap"]["command"]
