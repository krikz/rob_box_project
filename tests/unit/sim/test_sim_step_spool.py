"""Сервер шагов стенда этажа (#5317): протокол очереди и его половина на песочнице — без ROS и стенда.

На стенде каждый новый процесс ROS в контейнере сима задерживал сканы у робота на 0.2–0.75 с, и сторож локализации
(#5379, порог 0.5 с) мог ложно снять цель на старте шага. Шаги теперь исполняет один процесс на блок
(``building_step.py serve``); ему нужен ROS, поэтому здесь проверяется остальное: формат команды и разметка вывода
(``rob_box_sim.step_spool``), разбор вывода по журналам шагов (``building_remote.sh demux``) и весь путь
«push → start → очередь → сервер → журнал и код шага» с поддельными docker и сервером.
"""

from __future__ import annotations

import io
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

import pytest

from rob_box_sim import step_spool as ss

REPO = Path(__file__).resolve().parents[3]
REMOTE = REPO / "scripts" / "hil" / "building" / "building_remote.sh"
RUN_BUILDING = REPO / "scripts" / "hil" / "building" / "run_building.sh"


# ── формат команды ──────────────────────────────────────────────────────────────────────────


def test_command_round_trip_keeps_label_and_arguments():
    argv = ["mark", "SEG_START", "name=start_1", "kind=start", "x=21.26", "yaw=-24.5"]
    text = ss.command_text("007_mark", argv)
    assert ss.parse_command(text, "007_mark.cmd") == ss.Command("007_mark", tuple(argv))


def test_unfinished_command_file_is_not_read_yet():
    """docker cp пишет файл на глазах у сервера: файл без строки конца — ещё не команда."""
    text = ss.command_text("012_goto_dean", ["goto", "dean"])
    for cut in range(len(text) - 1):
        assert ss.parse_command(text[:cut], "012_goto_dean.cmd") is None


def test_command_must_match_its_file_name():
    """Метка — имя журнала: файл, переименованный руками, не пишет чужой журнал."""
    text = ss.command_text("003_probe", ["probe"])
    assert ss.parse_command(text, "004_probe.cmd") is None


@pytest.mark.parametrize("label", ["", "../steps", "a/b", "шаг", "x y", ".", ".."])
def test_label_is_a_plain_file_name(label):
    assert not ss.valid_label(label)
    with pytest.raises(ValueError):
        ss.command_text(label, ["mark", "x"])


def test_argument_with_line_break_is_refused():
    with pytest.raises(ValueError):
        ss.command_text("001_mark", ["mark", "a\nb"])
    with pytest.raises(ValueError):
        ss.command_text("001_mark", [])


def test_pending_lists_commands_in_label_order():
    names = ["010_goto_dean.cmd", ".lock", "002_mark.cmd", "notes.txt", "bad name.cmd", "001_mark.cmd"]
    assert ss.pending(names) == ["001_mark.cmd", "002_mark.cmd", "010_goto_dean.cmd"]


# ── разметка вывода ─────────────────────────────────────────────────────────────────────────


def test_step_output_tags_lines_of_the_running_step_only():
    raw = io.StringIO()
    out = ss.StepOutput(raw)
    print("TRACK между шагами", file=out, flush=True)  # таймер узла крутится и между шагами
    out.begin("005_goto_dean")
    print("GOAL_START dean", file=out, flush=True)
    out.write("хвост без перевода")
    out.end(0)
    print("TRACK снова между шагами", file=out, flush=True)
    out.server("SERVER_READY t1 pid=7")
    assert raw.getvalue().splitlines() == [
        f"{ss.TAG}\t005_goto_dean\t{ss.BEGIN}",
        f"{ss.TAG}\t005_goto_dean\tGOAL_START dean",
        f"{ss.TAG}\t005_goto_dean\tхвост без перевода",
        f"{ss.TAG}\t005_goto_dean\t{ss.RC}0",
        "SERVER_READY t1 pid=7",
    ]


def test_shell_half_uses_the_same_protocol_values():
    """building_remote.sh и step_spool.py — две половины одного протокола: значения одни и те же."""
    text = REMOTE.read_text(encoding="utf-8")
    want = {
        "SPOOL_HEADER": ss.HEADER,
        "SPOOL_END": ss.END,
        "STEP_TAG": ss.TAG,
        "STEP_BEGIN": ss.BEGIN,
        "STEP_RC": ss.RC,
    }
    for name, value in want.items():
        match = re.search(rf'^{name}="([^"]*)"', text, flags=re.MULTILINE)
        assert match, f"нет {name}= в building_remote.sh"
        assert match.group(1) == value, name
    assert '"$G:$SPOOL/$label.cmd"' in text and ss.SUFFIX == ".cmd"


def test_orchestrator_passes_the_step_mode_and_defaults_to_the_server():
    text = RUN_BUILDING.read_text(encoding="utf-8")
    assert ': "${BUILDING_STEP_MODE:=server}"' in text
    remote = next(line for line in text.splitlines() if line.startswith("remote() {"))
    assert "BUILDING_STEP_MODE=$BUILDING_STEP_MODE" in remote
    # сервер не держит подписки на робота после блока
    assert "remote maprec_stop; remote server_down; fetch" in text


def test_step_server_interrupts_a_step_without_losing_ros():
    """SIGINT прерывает шаг, а не сервер: обработчик rclpy закрыл бы контекст узла, цель Nav2 ехала бы дальше."""
    text = (REPO / "scripts" / "hil" / "video" / "building_step.py").read_text(encoding="utf-8")
    serve = text[text.index("def serve(argv):") : text.index("def main(argv=None):")]  # noqa: E203
    assert "rclpy.init(signal_handler_options=SignalHandlerOptions.NO)" in serve
    assert "signal.signal(signal.SIGINT, signal.default_int_handler)" in serve
    one = text[text.index("def serve_one(") : text.index("def serve(argv):")]  # noqa: E203
    assert one.index("except KeyboardInterrupt:") < one.index("cancel_all_goals(n)")
    assert "out.end(rc)" in one.split("finally:", 1)[1]
    # процесс на шаг — прежний путь: тот же разбор и те же шаги
    main = text[text.index("def main(argv=None):") :]  # noqa: E203
    assert "run_step(n, a, lambda: route.wait_ready(n))" in main


# ── половина на песочнице: demux и весь путь с поддельным docker ────────────────────────────


def _bash() -> str:
    """bash, который исполняет скрипты стенда. Под Windows «bash» из System32 — WSL с другой файловой системой,
    поэтому берём bash из Git for Windows."""
    if os.name != "nt":
        return "bash"
    git = Path(shutil.which("git") or "").resolve()
    for root in git.parents[1:3]:
        for relative in ("bin/bash.exe", "usr/bin/bash.exe"):
            if (root / relative).is_file():
                return str(root / relative)
    pytest.skip("рядом с git.exe нет bash из Git for Windows")


def _run(args, env, stdin=""):
    return subprocess.run(
        [_bash(), REMOTE.as_posix(), *args],
        input=stdin,
        capture_output=True,
        text=True,
        encoding="utf-8",
        env=env,
        timeout=120,
        check=False,
    )


def _env(tmp_path, **extra):
    env = dict(os.environ)
    env.update({"BUILDING_DIR": (tmp_path / "d").as_posix(), "G": "fake-gazebo", **extra})
    return env


def test_demux_splits_server_output_into_step_files(tmp_path):
    raw = io.StringIO()
    out = ss.StepOutput(raw)
    out.server("zenoh: сессия открыта")
    out.begin("001_mark")
    print("EVENT SEG_START sim=1.00 name=route", file=out)
    print("", file=out)  # пустые строки журнал шага не берёт, как grep прежнего пути
    out.end(0)
    out.begin("002_goto_dean")
    print("GOAL_START dean", file=out)
    out.end(4)
    out.begin("003_goto_canteen")
    print("GOAL_START canteen", file=out)  # сервер умер посреди шага: итога нет
    result = _run(["demux"], _env(tmp_path), stdin=raw.getvalue())
    assert result.returncode == 0, result.stderr
    steps = tmp_path / "d" / "out" / "building" / "steps"
    assert (steps / "001_mark.log").read_text(encoding="utf-8") == "EVENT SEG_START sim=1.00 name=route\n"
    assert (steps / "001_mark.rc").read_text(encoding="utf-8") == "0\n"
    assert (steps / "002_goto_dean.rc").read_text(encoding="utf-8") == "4\n"
    assert (steps / "003_goto_canteen.rc").read_text(encoding="utf-8") == "125\n"
    assert "вышел посреди шага" in (steps / "003_goto_canteen.log").read_text(encoding="utf-8")
    server_log = (tmp_path / "d" / "out" / "building" / "server.log").read_text(encoding="utf-8")
    assert "zenoh: сессия открыта" in server_log
    assert not list(steps.glob("server*")), "журнал сервера — не журнал шага: отчёт читает steps/*.log"


FAKE_DOCKER = r"""#!/usr/bin/env bash
# Поддельный docker: файлы контейнера — в $FAKE_CONTAINER, сервер шагов — fake_server.py.
echo "docker $*" >> "$FAKE_DOCKER_LOG"
case "$1" in
    cp)
        src="$2"
        dst="${3#*:}"
        mkdir -p "$(dirname "$FAKE_CONTAINER$dst")"
        cp -r "$src" "$FAKE_CONTAINER$dst"
        ;;
    exec)
        shift
        while [ $# -gt 0 ]; do
            case "$1" in
                -e) shift 2 ;;
                -d | -i) shift ;;
                *) break ;;
            esac
        done
        shift  # имя контейнера
        case "$*" in
            *"pkill -TERM -f /building_step.py serve"*) touch "$FAKE_STOP" ;;
            *"/building_step.py serve"*)
                rm -f "$FAKE_STOP"
                spool="${*: -2:1}"
                exec "$FAKE_PYTHON" "$FAKE_SERVER" "$FAKE_CONTAINER$spool" "${*: -1}"
                ;;
        esac
        exit 0
        ;;
esac
"""

FAKE_SERVER = r"""import os
import sys
import time

sys.path.insert(0, os.environ["FAKE_SRC"])
from rob_box_sim import step_spool as ss

sys.stdout.reconfigure(newline="\n")
spool, token = sys.argv[1], sys.argv[2]
os.makedirs(spool, exist_ok=True)
out = ss.StepOutput(sys.stdout)
out.server("zenoh: шум сессии")
out.server(f"SERVER_READY {token} pid={os.getpid()} truth=1 sim=0.00")
while not os.path.exists(os.environ["FAKE_STOP"]):
    names = ss.pending(os.listdir(spool))
    if not names:
        time.sleep(0.05)
        continue
    path = os.path.join(spool, names[0])
    with open(path, encoding="utf-8") as source:
        command = ss.parse_command(source.read(), names[0])
    if command is None:
        time.sleep(0.05)
        continue
    os.remove(path)
    out.begin(command.label)
    print("ARGV " + " ".join(command.argv), file=out, flush=True)
    if command.argv[0] == "die":
        os._exit(9)
    out.end(3 if command.argv[0] == "fail" else 0)
out.server(f"SERVER_STOP {token}")
"""


def _wait_rc(steps: Path, label: str, timeout_s: float = 20.0) -> str:
    path = steps / f"{label}.rc"
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        if path.is_file() and path.read_text(encoding="utf-8").strip():
            return path.read_text(encoding="utf-8").strip()
        time.sleep(0.1)
    raise AssertionError(f"нет {path.name} за {timeout_s} с")


def test_steps_go_through_one_server_and_land_in_the_old_files(tmp_path):
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    docker = bin_dir / "docker"
    docker.write_bytes(FAKE_DOCKER.encode("utf-8"))
    docker.chmod(0o755)
    server = tmp_path / "fake_server.py"
    server.write_bytes(FAKE_SERVER.encode("utf-8"))
    copy = tmp_path / "d"
    (copy / "pylib" / "rob_box_sim").mkdir(parents=True)
    (copy / "route.py").write_text("# route\n", encoding="utf-8")
    (copy / "building_step.py").write_text("# step\n", encoding="utf-8")
    container = tmp_path / "c"
    container.mkdir()
    env = _env(
        tmp_path,
        BUILDING_STEP_MODE="server",
        BUILDING_SERVER_READY_S="30",
        PATH=bin_dir.as_posix() + os.pathsep + os.environ.get("PATH", ""),
        FAKE_DOCKER_LOG=(tmp_path / "docker.log").as_posix(),
        FAKE_CONTAINER=container.as_posix(),
        FAKE_STOP=(container / "stop").as_posix(),
        FAKE_PYTHON=Path(sys.executable).as_posix(),
        FAKE_SERVER=server.as_posix(),
        FAKE_SRC=(REPO / "src" / "rob_box_sim").as_posix(),
    )
    if os.name == "nt":
        env["PATH"] = bin_dir.as_posix() + ":" + "/usr/bin:/bin"  # PATH для bash из Git for Windows
    steps = copy / "out" / "building" / "steps"
    try:
        push = _run(["push"], env)
        assert push.returncode == 0, push.stdout + push.stderr
        assert "сервер шагов готов" in push.stdout

        started = _run(["start", "001_mark", "mark", "SEG_START", "name=route", "kind=route"], env)
        assert started.returncode == 0 and "queued 001_mark" in started.stdout, started.stderr
        assert _wait_rc(steps, "001_mark") == "0"
        assert (steps / "001_mark.log").read_text(encoding="utf-8") == "ARGV mark SEG_START name=route kind=route\n"

        assert _run(["start", "002_fail", "fail", "x"], env).returncode == 0
        assert _wait_rc(steps, "002_fail") == "3"

        # сервер умер посреди шага: код 125 сразу, следующий шаг поднимает новый сервер
        assert _run(["start", "003_die", "die"], env).returncode == 0
        assert _wait_rc(steps, "003_die") == "125"
        for _ in range(100):
            if not (copy / "out" / "step_server.pid").exists():
                break
            time.sleep(0.1)
        again = _run(["start", "004_mark", "mark", "again"], env)
        assert again.returncode == 0 and "сервер шагов готов" in again.stdout, again.stdout + again.stderr
        assert _wait_rc(steps, "004_mark") == "0"
    finally:
        down = _run(["server_down"], env)
    assert down.returncode == 0, down.stderr
    log = (tmp_path / "docker.log").read_text(encoding="utf-8")
    # в контейнере шаг не стартует процесса: команда — docker cp, сервер — два запуска на весь сеанс
    assert log.count("python3 -u /building_step.py serve") == 2
    assert log.count("docker cp ") >= 4 + 3
    assert "/building_step.py mark" not in log
    server_log = (copy / "out" / "building" / "server.log").read_text(encoding="utf-8")
    assert server_log.count("SERVER_READY ") == 2
    assert "zenoh: шум сессии" in server_log
    assert not (copy / "out" / "step_server.pid").exists()


# ── метки шагов и выгрузка прогона ──────────────────────────────────────────────────────────


def test_step_labels_carry_run_and_launch_so_blocks_do_not_overwrite_each_other(tmp_path):
    """Блоки одного прогона идут отдельными запусками: номер шага начинался с 001 в каждом, и route затирал журналы map."""
    text = RUN_BUILDING.read_text(encoding="utf-8")
    start = text.index("step() {")
    function = text[start : text.index("\n}\n", start) + 3]  # noqa: E203
    calls = tmp_path / "calls.txt"
    harness = "\n".join(
        [
            "set -uo pipefail",
            f"CALLS='{calls.as_posix()}'",
            f"OUT='{tmp_path.as_posix()}' BUILDING_STEP_TIMEOUT_S=5 HIL_SANDBOX_HOST=sandbox D=/d GZ=gz LABEL_N=0",
            "remote() { echo \"$*\" >> \"$CALLS\"; }",
            "rsh() { echo 0; }",
            "log() { :; }",
            "die() { echo \"DIE $*\"; exit 3; }",
            function,
            "for RUN_STAMP in 101500 113000; do RUN_ID=building_s1 LABEL_N=0; step mark mark SEG_START; step goto_dean goto dean; done",
        ]
    )
    result = subprocess.run([_bash(), "-c", harness], capture_output=True, text=True, check=False, timeout=60)
    assert result.returncode == 0, result.stdout + result.stderr
    labels = [line.split()[1] for line in calls.read_text(encoding="utf-8").splitlines()]
    assert labels == [
        "building_s1_101500_001_mark",
        "building_s1_101500_002_goto_dean",
        "building_s1_113000_001_mark",
        "building_s1_113000_002_goto_dean",
    ]
    assert all(ss.valid_label(label) for label in labels)
    assert sorted(labels) == labels, "журналы блоков в отчёте идут в порядке запуска"


def test_run_id_comes_from_the_output_directory_and_fetch_asks_for_it():
    text = RUN_BUILDING.read_text(encoding="utf-8")
    assert "RUN_ID=$(basename \"$OUT\" | tr -c '0-9A-Za-z_.\\n-' '_')" in text
    fetch = text[text.index("fetch() {") : text.index("\n}\n", text.index("fetch() {"))]  # noqa: E203
    assert "building_remote.sh pack $RUN_ID" in fetch


def test_pack_takes_only_the_steps_of_its_run(tmp_path):
    """Каталог шагов на песочнице общий: чужие журналы прежних прогонов (своё sim-время) склеивали отрезки отчёта."""
    import tarfile

    building = tmp_path / "d" / "out" / "building"
    steps = building / "steps"
    steps.mkdir(parents=True)
    for name in ("run2_101500_001_mark.log", "run2_101500_001_mark.rc", "run1_090000_001_mark.log", "old_002_goto.log"):
        (steps / name).write_text("x\n", encoding="utf-8")
    (building / "server.log").write_text("SERVER_READY t\n", encoding="utf-8")
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    docker = bin_dir / "docker"
    docker.write_bytes(b"#!/usr/bin/env bash\nexit 1\n")
    docker.chmod(0o755)
    env = _env(tmp_path, PATH=bin_dir.as_posix() + os.pathsep + os.environ.get("PATH", ""))
    if os.name == "nt":
        env["PATH"] = bin_dir.as_posix() + ":" + "/usr/bin:/bin"
    archive = tmp_path / "pack.tar"
    with open(archive, "wb") as sink:
        result = subprocess.run(
            [_bash(), REMOTE.as_posix(), "pack", "run2"], stdout=sink, stderr=subprocess.PIPE, env=env, timeout=60, check=False
        )
    assert result.returncode == 0, result.stderr.decode("utf-8", "replace")
    with tarfile.open(archive) as tar:
        names = sorted(name.rstrip("/") for name in tar.getnames())
    assert "steps/run2_101500_001_mark.log" in names and "steps/run2_101500_001_mark.rc" in names
    assert not [name for name in names if name.startswith("steps/") and "run2_" not in name]
    assert "server.log" in names
