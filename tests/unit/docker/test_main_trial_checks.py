"""Проверки Main Pi в первом испытании Lyrical — docker/main/scripts/trial_checks.sh (#6302, раздел 4.1).

Робот не нужен: ``docker`` и ``curl`` подменены на PATH. Поддельный ``docker`` отвечает из каталога платы так, как
ответила бы Main Pi: ``inspect`` — статус и образ, ``exec`` — по подстроке команды (``list_controllers``, тема
``ros2 topic hz``, ``dpkg-query`` …), ``logs`` — журнал, ``stats`` — снимок нагрузки. Ответы строк 2 и 3 сняты с
сухого прогона на Humble 20.12.2026 09:17Z: ошибка exec у контейнера без ``dpkg-query`` идёт в stdout, а
``ros2 control list_controllers`` красит имя и состояние даже без терминала.
"""

from __future__ import annotations

import hashlib
import json
import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
SCRIPT = REPO / "docker" / "main" / "scripts" / "trial_checks.sh"
RUNBOOK = REPO / "docs" / "runbooks" / "lyrical-first-trial.md"
COMPOSE = REPO / "docker" / "main" / "docker-compose.yaml"

BASH = shutil.which("bash")
pytestmark = pytest.mark.skipif(BASH is None or os.name == "nt", reason="нужен bash Linux")

COMMIT = "0f996a7"
REGISTRY = "192.168.2.122:5000/krikz/rob_box"
IMAGES = {
    "twist-mux": "twist-mux",
    "robot-state-publisher": "robot-state-publisher",
    "rtabmap": "rtabmap",
    "imu-filter": "rtabmap",
    "ros2-control": "ros2-control",
    "lslidar": "lslidar",
    "perception": "perception",
    "nav2": "nav2",
    "teleop": "teleop",
    "proximity-guard": "teleop",
    "followpath-watchdog": "teleop",
    "health-agent": "teleop",
}
PLATFORM = {
    "zenoh-router": f"{REGISTRY}:zenoh-router-1.10.2-pr2835",
    "cadvisor": "gcr.io/cadvisor/cadvisor:v0.52.1",
    "promtail": "grafana/promtail:3.6.11",
}
NO_HEALTHCHECK = {"imu-filter", "lslidar", "robot-state-publisher", "promtail"}

FAKE_DOCKER = r"""#!/usr/bin/env python3
# Ответы Main Pi — из $FAKE_DIR (см. test_main_trial_checks.py).
import hashlib
import json
import os
import sys
from pathlib import Path

data = Path(os.environ["FAKE_DIR"])
args = sys.argv[1:]


def image_id(ref):
    # ID образа: из images.json (тест задал), иначе свой у каждого тега.
    images = data / "images.json"
    known = json.loads(images.read_text(encoding="utf-8")) if images.exists() else {}
    return known.get(ref) or "sha256:" + hashlib.sha256(ref.encode()).hexdigest()


if args[:2] == ["image", "inspect"]:
    ref = args[-1]
    images = data / "images.json"
    known = json.loads(images.read_text(encoding="utf-8")) if images.exists() else {}
    on_board = {path.read_text(encoding="utf-8").strip().split("|")[3] for path in data.glob("inspect_*")}
    if ref not in known and ref not in on_board:
        print(f"Error response from daemon: No such image: {ref}", file=sys.stderr)
        sys.exit(1)
    if "RootFS" in args[args.index("-f") + 1]:
        # Слои и конфиг: из content.json (тест задал), иначе свои у каждого ID.
        contents = data / "content.json"
        content = json.loads(contents.read_text(encoding="utf-8")) if contents.exists() else {}
        print(content.get(ref) or "layers-of-" + image_id(ref))
    else:
        print(image_id(ref))
elif args[0] == "inspect":
    path = data / f"inspect_{args[-1]}"
    if not path.exists():
        sys.exit(1)
    status, health, restarts, image = path.read_text(encoding="utf-8").strip().split("|")
    template = args[args.index("-f") + 1]
    print(f"{status}|{health}|{restarts}|{image}|{image_id(image)}" if "|" in template else health)
elif args[0] == "exec":
    rest = [arg for arg in args[1:] if arg != "-i"]
    container, command = rest[0], " ".join(rest[1:])
    for entry in json.loads((data / "exec.json").read_text(encoding="utf-8")):
        if entry["container"] in (container, "*") and entry["match"] in command:
            sys.stdout.write(entry["out"])
            sys.exit(entry.get("rc", 0))
    sys.exit(1)
elif args[0] == "logs":
    path = data / f"logs_{args[-1]}"
    if path.exists():
        sys.stdout.write(path.read_text(encoding="utf-8"))
elif args[0] == "stats":
    print("rtabmap 41.20% 256.7MiB / 15.6GiB")
    print("nav2 28.97% 391.8MiB / 15.6GiB")
elif args[0] == "top":
    path = data / f"top_{args[1]}"
    if not path.exists():
        print(f"Error response from daemon: No such container: {args[1]}", file=sys.stderr)
        sys.exit(1)
    sys.stdout.write(path.read_text(encoding="utf-8"))
"""

# Окно строки 11 (`sleep $WINDOW`): процессы «наработали» — /proc платы переходит в состояние «после окна».
FAKE_SLEEP = r"""#!/bin/bash
[ -d "$FAKE_DIR/proc_after" ] && cp -r "$FAKE_DIR/proc_after/." "$TRIAL_PROC_ROOT/"
exit 0
"""

FAKE_CURL = r"""#!/bin/bash
[ -f "$FAKE_DIR/agent.json" ] || exit 7
cat "$FAKE_DIR/agent.json"
"""

GREEN, CYAN, END = "\x1b[92m", "\x1b[96m", "\x1b[0m"


def hz(rate: float, max_gap: float = 0.021) -> str:
    return f"average rate: {rate:.3f}\n\tmin: 0.019s max: {max_gap:.3f}s std dev: 0.00050s window: 50\n"


def controllers(diff_drive: str = "active", broadcaster: str = "active", battery: str | None = "active") -> str:
    """Вывод ``ros2 control list_controllers`` Lyrical: цвета bcolors вокруг имени и состояния.

    ``battery=None`` — контроллера батареи в списке нет (набор до #6302)."""

    def line(name: str, kind: str, state: str) -> str:
        color = GREEN if state == "active" else CYAN
        return f"{color}{name:<25}{END} {kind:<47}  {color}{state:<8}{END}\n"

    listing = line("joint_state_broadcaster", "joint_state_broadcaster/JointStateBroadcaster", broadcaster) + line(
        "diff_drive_controller", "diff_drive_controller/DiffDriveController", diff_drive
    )
    if battery is not None:
        listing += line("battery_state_broadcaster", "battery_state_broadcaster/BatteryStateBroadcaster", battery)
    return listing


def joint_states(velocity: float = 0.0) -> str:
    names = "\n".join(f"- {side}_wheel_joint" for side in ("left_front", "right_front", "left_rear", "right_rear"))
    return (
        "header:\n  stamp:\n    sec: 1797760000\n    nanosec: 0\n  frame_id: ''\n"
        f"name:\n{names}\nposition:\n- 1.5\n- 2.5\n- 1.4\n- 2.6\n"
        f"velocity:\n- {velocity}\n- 0.0\n- 0.0\n- 0.0\neffort:\n- 0.0\n- 0.0\n- 0.0\n- 0.0\n---\n"
    )


def diagnostics(average: float = 49.998, deviation: float = 0.21, recent: bool = True) -> str:
    """``ros2 topic echo --once /diagnostics`` менеджера: три статуса, в «Controller Manager Activity» — частота цикла.

    ``recent=False`` — без окна ``window_duration`` (только статистика с запуска, как до #3749)."""
    cm_values = [("update_rate", "50"), ("periodicity.average", "49.912"), ("periodicity.standard_deviation", "1.874")]
    if recent:
        cm_values += [
            ("periodicity.recent.window_duration", "10.000000"),
            ("periodicity.recent.sample_count", "500"),
            ("periodicity.recent.average", f"{average:.6f}"),
            ("periodicity.recent.standard_deviation", f"{deviation:.6f}"),
        ]
    else:
        cm_values = [("update_rate", "50"), ("periodicity.average", f"{average:.6f}"),
                     ("periodicity.standard_deviation", f"{deviation:.6f}")]

    def status(name: str, message: str, values: list) -> str:
        pairs = "".join(f"  - key: {key}\n    value: '{value}'\n" for key, value in values)
        return f"- level: \"\\0\"\n  name: 'controller_manager: {name}'\n  message: {message}\n" \
               f"  hardware_id: ros2_control\n  values:\n{pairs}"

    return (
        "header:\n  stamp:\n    sec: 1797780000\n    nanosec: 0\n  frame_id: ''\nstatus:\n"
        + status("Controllers Activity", "All controllers are active",
                 [("diff_drive_controller.periodicity.average", "12.5"), ("diff_drive_controller.state", "active")])
        + status("Hardware Components Activity", "All hardware components are active",
                 [("VescSystem.read_cycle.periodicity.average", "11.0"), ("VescSystem.state", "active")])
        + status("Controller Manager Activity", "Controller Manager is running", cm_values)
        + "---\n"
    )


def hardware_status(silent: tuple = ()) -> str:
    """``ros2 topic echo --once /vescsystem/hardware_status`` (vesc_nexus 2.2.0, #6619): устройство на колесо,
    ``health_status`` 1 — OK, 4 — ERROR (статусы VESC молчат)."""
    devices = ""
    for joint, can_id in (("left_front", 49), ("right_front", 94), ("left_rear", 81), ("right_rear", 124)):
        name = f"{joint}_wheel_joint"
        bad = name in silent
        devices += (
            f"- header:\n    stamp:\n      sec: 0\n      nanosec: 0\n    frame_id: ''\n  device_id: {name}\n"
            f"  hardware_status:\n  - health_status: {4 if bad else 1}\n    error_domain: {'[2]' if bad else '[]'}\n"
            f"    operational_mode: 0\n    power_state: 0\n    connectivity_status: {2 if bad else 1}\n"
            f"    manufacturer: VESC\n    model: CAN id {can_id}\n    firmware_version: ''\n    state_details:\n"
            f"    - key: status_age_ms\n      value: '{850 if bad else 18}'\n"
            f"    - key: fail_stop\n      value: '{'true' if silent else 'false'}'\n"
            "  canopen_states: []\n  ethercat_states: []\n  vda5050_states: []\n"
        )
    return (
        "header:\n  stamp:\n    sec: 1797780000\n    nanosec: 0\n  frame_id: ''\nhardware_id: VescSystem\n"
        f"hardware_device_states:\n{devices}---\n"
    )


TF_ECHO = (
    "At time 1797760000.100000000\n"
    "- Translation: [-0.171, -0.000, 0.591]\n"
    "- Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.000, 1.000]\n"
)


def probe(ok: bool = True, p95: float = 154.1, share: dict | None = None) -> str:
    result = {
        "seconds": 1.0,
        "link_rate_hz": 20.0,
        "link_lead": {"median_ms": 100.2, "p95_ms": 101.0, "min_ms": 99.0, "max_ms": 104.0},
        "link_samples_behind_now": 0 if ok else 12,
        "odometry_rate_hz": 10.1,
        "odometry_lag": {"median_ms": 138.2, "p95_ms": p95, "min_ms": 120.0, "max_ms": max(p95, 178.7)},
        "odometry_lag_share": share if share is not None else {"over_300ms": 0.0, "over_1000ms": 0.0},
        "ok": ok,
    }
    return json.dumps(result, ensure_ascii=False) + "\n"


@pytest.fixture()
def board(tmp_path: Path):
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir()
    data = tmp_path / "board"
    data.mkdir()
    proc = tmp_path / "proc"
    proc.mkdir()
    processes: dict[str, list[str]] = {}

    def load(container: str, pid: int, args: str, before: int, after: int, rss_kb: int) -> None:
        """Процесс контейнера для строки 11: строка `docker top`, /proc/<pid> до окна (utime = before) и после."""
        processes.setdefault(container, []).append(f"{pid} {args.split()[0].rsplit('/', 1)[-1][:15]} {args}")
        (data / f"top_{container}").write_text(
            "PID COMMAND COMMAND\n" + "\n".join(processes[container]) + "\n", encoding="utf-8"
        )
        for root, ticks in ((proc, before), (data / "proc_after", after)):
            (root / str(pid)).mkdir(parents=True, exist_ok=True)
            fields = ["S", "1"] + ["0"] * 9 + [str(ticks), "0"] + ["0"] * 10
            (root / str(pid) / "stat").write_text(f"{pid} (proc name) {' '.join(fields)}\n", encoding="utf-8")
            (root / str(pid) / "status").write_text(f"Name:\tx\nVmRSS:\t{rss_kb} kB\n", encoding="utf-8")

    (fake_bin / "docker").write_text(FAKE_DOCKER, encoding="utf-8")
    (fake_bin / "curl").write_text(FAKE_CURL, encoding="utf-8")
    (fake_bin / "sleep").write_text(FAKE_SLEEP, encoding="utf-8")
    for tool in fake_bin.iterdir():
        tool.chmod(0o755)

    def inspect(name: str, image: str, status: str = "running", health: str | None = None, restarts: int = 0) -> None:
        health = health or ("none" if name in NO_HEALTHCHECK else "healthy")
        (data / f"inspect_{name}").write_text(f"{status}|{health}|{restarts}|{image}\n", encoding="utf-8")

    for name, image in IMAGES.items():
        inspect(name, f"{REGISTRY}:{image}-lyrical-test-{COMMIT}")
    for name, image in PLATFORM.items():
        inspect(name, image)

    responses: list[dict] = []

    def answer(container: str, match: str, out: str, rc: int = 0) -> None:
        """Ответ на `docker exec <container> … <match> …`; более поздний ответ перекрывает прежний."""
        responses.insert(0, {"container": container, "match": match, "out": out, "rc": rc})
        (data / "exec.json").write_text(json.dumps(responses, ensure_ascii=False), encoding="utf-8")

    answer("*", "dpkg-query", "0.10.9-1resolute.20261210.231843")
    answer("ros2-control", "/tmp/spawner.log", "0\n", rc=1)
    answer("ros2-control", "list_controllers", controllers())
    answer("ros2-control", "/diff_drive_controller/odom", hz(50.02), rc=124)
    answer("ros2-control", "/joint_states", joint_states())
    answer("ros2-control", "Controller Manager Activity", diagnostics())
    answer("ros2-control", "/controller_manager/statistics/values", hz(50.01), rc=124)
    answer("ros2-control", "/vescsystem/hardware_status", hardware_status())
    answer("ros2-control", "/battery_state_broadcaster/battery_state", "40.8\n---\n")
    answer("robot-state-publisher", "/tmp/rob_box.urdf", "4\n")
    answer("lslidar", "/scan", hz(10.03), rc=124)
    answer("robot-state-publisher", "tf2_echo", TF_ECHO, rc=124)
    answer("rtabmap", "odom_tf_ahead.py probe", probe())
    answer("rtabmap", "/rtabmap/info", hz(0.92), rc=124)
    # Коридор (#6678): ядро с правкой 0001, пороги icp_odometry подставлены.
    answer("rtabmap", "OdomF2M/ScanInitMinComplexity", "String value is: 0.02\n")
    answer("rtabmap", "Icp/PointToPlaneMinComplexity", "String value is: 0.20\n")
    # Строка 11: процессы контейнеров (`docker top`) и их /proc до и после окна (`--seconds 1`, CLK_TCK 100 — тик за
    # окно = 1 % ядра). Обёртки `ros2 run`, оболочки и сам старт процесса (большое «до») в долю не идут.
    load("nav2", 101, "/bin/bash /scripts/start_nav2_direct.sh", 5, 5, 3_000)
    load("nav2", 102, "/opt/robbox-venv/bin/python3 /opt/robbox-venv/bin/ros2 run nav2_planner planner_server", 90, 90, 60_000)
    load("nav2", 103, "/opt/robbox-venv/bin/python3 /opt/robbox-venv/bin/ros2 run nav2_controller controller_server",
         80, 81, 61_000)
    load("nav2", 104, "/opt/ros/lyrical/lib/nav2_planner/planner_server --ros-args -r __node:=planner_server",
         40_000, 40_035, 160_768)
    load("nav2", 105, "/opt/ros/lyrical/lib/nav2_controller/controller_server --ros-args", 9_000, 9_006, 120_832)
    load("rtabmap", 201, "/opt/ros/lyrical/lib/rtabmap_odom/icp_odometry --ros-args", 90_000, 90_026, 212_992)
    load("rtabmap", 202, "python3 /scripts/odom_tf_ahead.py run --guess-frame odom", 7_000, 7_014, 117_760)
    load("rtabmap", 203, "/opt/ros/lyrical/lib/rtabmap_slam/rtabmap --ros-args", 30_000, 30_010, 246_784)
    load("ros2-control", 301, "/sbin/docker-init -- /ros_entrypoint.sh /scripts/start_ros2_control.sh", 1, 1, 1_000)
    load("ros2-control", 302, "/opt/ros/lyrical/lib/controller_manager/ros2_control_node --ros-args", 50_000, 50_011,
         104_448)
    load("proximity-guard", 401, "python3 -m rob_box_teleop.proximity_guard_node --ros-args --log-level info",
         20_000, 20_016, 118_784)

    logs = {
        "ros2-control": "   CAN controller state: ERROR-ACTIVE\n",
        "lslidar": (
            "[lslidar_driver_node-1] [INFO] [lslidar_driver_node]: Lidar is N10\n"
            "[lslidar_driver_node-1] open_port /dev/ttyACM0 OK !\n"
            "[lslidar_driver_node-1] [INFO] [lslidar_driver_node]: Successfully initialize driver...\n"
        ),
        "robot-state-publisher": "URDF generated successfully (475 lines)\n",
        "rtabmap": (
            "[patch_rtabmap_launch] ✅ Patched /opt/ros/lyrical/share/rtabmap_launch/launch/rtabmap.launch.py\n"
            "[process_guard] сторож процессов: rtabmap, icp_odometry, odom_tf_ahead; сверка раз в 2 с, срок на старт 60 с\n"
            "[odom_tf_ahead] шлю icp_odom → odom со штампом «сейчас + 0.10 с»\n"
        ),
        "proximity-guard": "[INFO] [proximity_guard]: 🛡️ скан и одометрия идут — зона под контролем\n",
        "followpath-watchdog": "[INFO] [followpath_watchdog]: #5379 локализация жива: /odom ровно\n",
        "teleop": "[INFO] [joystick_control_node]: ✅ SBUS connected on /dev/ttyACM1\n",
        "perception": "[INFO] [perception]: ready\n",
    }
    for name, text in logs.items():
        (data / f"logs_{name}").write_text(text, encoding="utf-8")
    # container_agent.describe: у контейнера без healthcheck "health" — "none".
    agent = {
        "containers": [
            {"name": name, "state": "running", "health": "none" if name in NO_HEALTHCHECK else "healthy"}
            for name in [*IMAGES, *PLATFORM]
        ]
    }
    (data / "agent.json").write_text(json.dumps(agent), encoding="utf-8")

    def run(*args: str) -> subprocess.CompletedProcess:
        env = dict(os.environ, PATH=f"{fake_bin}:{os.environ['PATH']}", FAKE_DIR=str(data), TRIAL_PROC_ROOT=str(proc))
        arguments = list(args) or ["--commit", COMMIT, "--seconds", "1"]
        return subprocess.run([BASH, str(SCRIPT), *arguments], capture_output=True, text=True, env=env, timeout=60)

    def image(ref: str, same_as: str) -> None:
        """Образ под тегом ``ref`` с тем же ID, что у ``same_as`` (перетег при restart_scope=changed)."""
        images = data / "images.json"
        known = json.loads(images.read_text(encoding="utf-8")) if images.exists() else {}
        known[ref] = "sha256:" + hashlib.sha256(same_as.encode()).hexdigest()
        images.write_text(json.dumps(known), encoding="utf-8")

    def content(ref: str, same_as: str) -> None:
        """Образ под тегом ``ref`` с другим ID, но теми же слоями и конфигом, что у ``same_as`` (сборка из кэша)."""
        contents = data / "content.json"
        known = json.loads(contents.read_text(encoding="utf-8")) if contents.exists() else {}
        known[ref] = known[same_as] = "layers-of-" + same_as
        contents.write_text(json.dumps(known), encoding="utf-8")
        images = data / "images.json"
        ids = json.loads(images.read_text(encoding="utf-8")) if images.exists() else {}
        ids.setdefault(ref, "sha256:" + hashlib.sha256(("rebuilt " + ref).encode()).hexdigest())
        images.write_text(json.dumps(ids), encoding="utf-8")

    run.data = data
    run.inspect = inspect
    run.image = image
    run.content = content
    run.answer = answer
    run.load = load
    run.logs = lambda name, text: (data / f"logs_{name}").write_text(text, encoding="utf-8")
    return run


VERDICT = re.compile(r"^\[(\d+)\] .*?: (PASS|WARN|FAIL|INFO) — (.*)$")


def verdicts(result: subprocess.CompletedProcess) -> dict[str, tuple[str, str]]:
    """Строка каждой проверки: номер → (вердикт, подробности)."""
    found: dict[str, tuple[str, str]] = {}
    for line in result.stdout.splitlines():
        match = VERDICT.match(line)
        if match:
            found.setdefault(match.group(1), (match.group(2), match.group(3)))
    return found


def test_healthy_board_passes_every_row(board):
    result = board()
    found = verdicts(result)
    assert result.returncode == 0, result.stdout + result.stderr
    assert sorted(found, key=int) == [str(number) for number in range(1, 12)]
    for number in map(str, range(1, 11)):
        assert found[number][0] == "PASS", (number, result.stdout)
    assert found["11"][0] == "INFO"
    assert "Итог: FAIL — 0" in result.stdout
    assert "12 служб на *-lyrical-*-0f996a7" in found["1"][1]
    assert "0.10.9-1resolute.20261210.231843 у 12 контейнеров" in found["2"][1]
    assert "odom 50.020 Гц" in found["4"][1]
    assert "/scan 10.030 Гц" in found["6"][1]
    assert "[-0.171, -0.000, 0.591]" in found["7"][1]
    assert "p95 154.1" in found["8"][1] and "доля старше 0,3 / 1 с: 0.0 / 0.0" in found["8"][1]
    assert "коридор: пороги 0.20 / 0.02" in found["9"][1]
    assert found["11"][1].startswith("за 1 с: planner_server 35.0% 157 МБ; icp_odometry 26.0% 208 МБ;")


def test_image_of_another_commit_or_mixed_commits_fail_row_1(board):
    assert verdicts(board("--commit", "9802613", "--seconds", "1"))["1"][0] == "FAIL"
    board.inspect("nav2", f"{REGISTRY}:nav2-lyrical-test-9802613")
    level, details = verdicts(board())["1"]
    assert level == "FAIL" and "разных коммитов" in details


def test_same_image_under_the_previous_tag_passes_row_1(board):
    # restart_scope=changed (plan_recreate.py --restore-tags): под тегом набора тот же образ — службе оставлен прежний
    # тег. 4.1 набора №3 21.12: twist-mux и lslidar под test-f067df2 при наборе test-3930482 — не «разные коммиты».
    for name in ("twist-mux", "lslidar"):
        previous = f"{REGISTRY}:{name}-lyrical-test-f067df2"
        board.inspect(name, previous)
        board.image(f"{REGISTRY}:{name}-lyrical-test-{COMMIT}", same_as=previous)
    for arguments in (["--commit", COMMIT, "--seconds", "1"], ["--seconds", "1"]):
        level, details = verdicts(board(*arguments))["1"]
        assert level == "PASS", details
        assert "12 служб на *-lyrical-*-0f996a7" in details
        assert "тот же образ под прежним тегом: twist-mux:f067df2 lslidar:f067df2" in details


def test_set_with_one_changed_image_passes_row_1_without_commit(board):
    # Сменился один образ из двенадцати: одиннадцать служб под прежним тегом (тот же ID), большинство — прежний коммит.
    # Коммит набора — тот, к тегу которого сводятся все, а не самый частый.
    for name, image in IMAGES.items():
        if name == "ros2-control":
            continue
        previous = f"{REGISTRY}:{image}-lyrical-test-f067df2"
        board.inspect(name, previous)
        board.image(f"{REGISTRY}:{image}-lyrical-test-{COMMIT}", same_as=previous)
    for arguments in (["--seconds", "1"], ["--commit", COMMIT, "--seconds", "1"]):
        level, details = verdicts(board(*arguments))["1"]
        assert level == "PASS", details
        assert "12 служб на *-lyrical-*-0f996a7" in details and "twist-mux:f067df2" in details


def test_set_from_develop_with_dev_tags_passes_row_1(board):
    # Набор №6 21.12 (с develop, пины dev-398f599): сменённые службы под dev-<набор>, нетронутые — под прежними
    # test-тегами, а под dev-<набор> у них тот же образ. Раньше строка искала только test-<набор> и давала FAIL.
    for name, image in IMAGES.items():
        if image in ("rtabmap", "nav2", "lslidar", "twist-mux"):
            previous = f"{REGISTRY}:{image}-lyrical-test-f067df2"
            board.inspect(name, previous)
            board.image(f"{REGISTRY}:{image}-lyrical-dev-{COMMIT}", same_as=previous)
        else:
            board.inspect(name, f"{REGISTRY}:{image}-lyrical-dev-{COMMIT}")
    for arguments in (["--seconds", "1"], ["--commit", COMMIT, "--seconds", "1"]):
        level, details = verdicts(board(*arguments))["1"]
        assert level == "PASS", details
        assert "12 служб на *-lyrical-*-0f996a7" in details and "nav2:f067df2" in details


def test_set_that_changed_nothing_on_main_passes_row_1(board):
    # Набор №30, 26.12 (пины dev-d1c2622): на Main не сменилось ни одного образа, все службы под прежними тегами — часть
    # под dev-, часть под test-. Канал набора взять было не у кого, строка искала test-<набор> и давала FAIL.
    for name, image in IMAGES.items():
        channel = "dev" if image in ("teleop", "perception") else "test"
        previous = f"{REGISTRY}:{image}-lyrical-{channel}-f067df2"
        board.inspect(name, previous)
        board.image(f"{REGISTRY}:{image}-lyrical-dev-{COMMIT}", same_as=previous)
    level, details = verdicts(board("--commit", COMMIT, "--seconds", "1"))["1"]
    assert level == "PASS", details
    assert "12 служб на *-lyrical-*-0f996a7" in details and "rtabmap:f067df2" in details


def test_previous_tag_with_another_image_or_without_the_set_tag_fails_row_1(board):
    board.inspect("nav2", f"{REGISTRY}:nav2-lyrical-test-f067df2")
    level, details = verdicts(board())["1"]
    assert level == "FAIL" and "разных коммитов" in details, details
    board.image(f"{REGISTRY}:nav2-lyrical-test-{COMMIT}", same_as=f"{REGISTRY}:nav2-lyrical-test-9802613")
    level, details = verdicts(board())["1"]
    assert level == "FAIL" and "разных коммитов" in details, details


def test_missing_humble_and_unhealthy_containers_fail_row_1(board):
    (board.data / "inspect_lslidar").unlink()
    board.inspect("teleop", f"{REGISTRY}:teleop-humble-dev-25ad4d0")
    board.inspect("rtabmap", f"{REGISTRY}:rtabmap-lyrical-test-{COMMIT}", health="unhealthy")
    level, details = verdicts(board())["1"]
    assert level == "FAIL"
    assert "lslidar=absent" in details and "teleop:образ=teleop-humble-dev-25ad4d0" in details
    assert "rtabmap=unhealthy" in details


def test_platform_containers_keep_their_own_tags(board):
    # zenoh-router на своём теге, cadvisor и promtail — сторонние образы: это не «образ другого коммита».
    assert verdicts(board())["1"][0] == "PASS"


def test_container_without_dpkg_query_is_not_a_second_version(board):
    # Сухой прогон на Humble 09:17Z: docker пишет ошибку exec в stdout, прежний разбор принял «OCI» за версию.
    board.answer(
        "nav2",
        "dpkg-query",
        'OCI runtime exec failed: exec failed: unable to start container process: exec: "dpkg-query"\n',
        rc=126,
    )
    level, details = verdicts(board())["2"]
    assert level == "FAIL" and details == "нет ros-lyrical-rmw-zenoh-cpp: nav2"


def test_two_versions_or_humble_series_fail_row_2(board):
    board.answer("lslidar", "dpkg-query", "0.10.8-1resolute.20261101.000000")
    assert "разные версии" in verdicts(board())["2"][1]
    board.answer("*", "dpkg-query", "0.1.11-1jammy.20261106.124730")
    board.answer("lslidar", "dpkg-query", "0.1.11-1jammy.20261106.124730")
    level, details = verdicts(board())["2"]
    assert level == "FAIL" and "ждали серию 0.10.9" in details


def test_inactive_controller_fails_row_3_despite_the_word_active_inside(board):
    board.answer("ros2-control", "list_controllers", controllers(diff_drive="inactive"))
    level, details = verdicts(board())["3"]
    assert level == "FAIL" and "diff_drive_controller=inactive" in details


def test_silent_vesc_in_hardware_status_fails_row_3(board):
    """#6619: статусы VESC молчат — драйвер держит все колёса на нуле. В строке 3 — отказ и какой VESC."""
    assert "HardwareStatus: 4 VESC OK" in verdicts(board())["3"][1]
    board.answer("ros2-control", "/vescsystem/hardware_status", hardware_status(silent=("left_rear_wheel_joint",)))
    level, details = verdicts(board())["3"]
    assert level == "FAIL" and "VESC не OK (HardwareStatus): left_rear_wheel_joint" in details


def test_missing_hardware_status_only_warns(board):
    """Темы нет (драйвер старше vesc_nexus 2.2.0, в URDF нет status_publish_rate): сторожа не видно — WARN, не отказ."""
    board.answer("ros2-control", "/vescsystem/hardware_status", "", rc=124)
    level, details = verdicts(board())["3"]
    assert level == "WARN" and "HardwareStatus нет (сообщений за 12 с нет)" in details


def test_humble_list_controllers_format_is_read_too(board):
    board.answer(
        "ros2-control",
        "list_controllers",
        "diff_drive_controller[diff_drive_controller/DiffDriveController] active\n"
        "joint_state_broadcaster[joint_state_broadcaster/JointStateBroadcaster] active\n"
        "battery_state_broadcaster[battery_state_broadcaster/BatteryStateBroadcaster] active\n",
    )
    assert verdicts(board())["3"][0] == "PASS"


def test_battery_broadcaster_absent_or_inactive_only_warns(board):
    """#6302: без battery_state_broadcaster заряд «неизвестен» — видно в строке 3, но колёсам это не отказ."""
    board.answer("ros2-control", "list_controllers", controllers(battery=None))
    level, details = verdicts(board())["3"]
    assert level == "WARN" and "battery_state_broadcaster=нет" in details
    board.answer("ros2-control", "list_controllers", controllers(battery="inactive"))
    level, details = verdicts(board())["3"]
    assert level == "WARN" and "battery_state_broadcaster=inactive" in details
    board.answer("ros2-control", "list_controllers", controllers())
    level, details = verdicts(board())["3"]
    assert level == "PASS" and "battery_state_broadcaster=active" in details and "батарея 40.8 В" in details


def test_battery_voltage_missing_or_implausible_only_warns(board):
    # #6682: напряжение VESC (STATUS_5) → vesc_nexus → battery_state_broadcaster. NaN — замера нет; 0 или вне
    # 28–43 В — не та цепочка; темы нет — сообщений нет. Колёсам не отказ.
    for answer, expected in (
        ("nan\n---\n", "напряжение батареи: NaN — VESC не шлют STATUS_5?"),
        ("0.0\n---\n", "напряжение батареи: 0.0 В вне 28–43"),
        ("55.2\n---\n", "напряжение батареи: 55.2 В вне 28–43"),
        ("", "напряжение батареи: нет (сообщений за 12 с нет)"),
    ):
        board.answer("ros2-control", "/battery_state_broadcaster/battery_state", answer, rc=0 if answer else 124)
        level, details = verdicts(board())["3"]
        assert level == "WARN" and expected in details, (answer, details)


def test_bus_off_fails_and_spawner_retry_only_warns(board):
    board.answer("ros2-control", "/tmp/spawner.log", "2\n")
    level, details = verdicts(board())["3"]
    assert level == "WARN" and "«Failed» в /tmp/spawner.log: 2" in details
    board.logs("ros2-control", "CAN controller state: ERROR-ACTIVE\n[ERROR] CAN bus state BUS-OFF\n")
    assert verdicts(board())["3"][0] == "FAIL"


def test_row_4_reports_the_recent_controller_manager_cycle(board):
    """#3749: частота цикла менеджера за последние 10 с — в деталях строки 4; не та частота или дрожь — WARN."""
    level, details = verdicts(board())["4"]
    assert level == "PASS" and "цикл CM 50.0 ± 0.2 Гц из 50" in details, details
    board.answer("ros2-control", "Controller Manager Activity", diagnostics(average=41.3, deviation=2.0))
    level, details = verdicts(board())["4"]
    assert level == "WARN" and "цикл CM 41.3 ± 2.0 Гц из 50" in details, details
    board.answer("ros2-control", "Controller Manager Activity", diagnostics(average=49.9, deviation=6.1))
    assert verdicts(board())["4"][0] == "WARN"


def test_row_4_checks_that_controller_manager_statistics_flow_when_subscribed(board):
    """#6612: pal_statistics с опросом 200 Гц — статистика при подписчике идёт с частотой цикла; нет или < 40 Гц — WARN."""
    level, details = verdicts(board())["4"]
    assert level == "PASS" and "статистика CM 50.010 Гц" in details, details
    board.answer("ros2-control", "/controller_manager/statistics/values", hz(12.5), rc=124)
    level, details = verdicts(board())["4"]
    assert level == "WARN" and "статистика CM при подписчике 12.500 Гц — меньше 40" in details, details
    board.answer("ros2-control", "/controller_manager/statistics/values", "", rc=124)
    level, details = verdicts(board())["4"]
    assert level == "WARN" and "статистика CM при подписчике: сообщений за" in details, details


def test_row_4_falls_back_to_since_start_statistics_or_says_there_are_none(board):
    board.answer("ros2-control", "Controller Manager Activity", diagnostics(average=49.7, deviation=0.4, recent=False))
    level, details = verdicts(board())["4"]
    assert level == "PASS" and "цикл CM 49.7 ± 0.4 Гц из 50" in details, details
    board.answer("ros2-control", "Controller Manager Activity", "", rc=124)
    level, details = verdicts(board())["4"]
    assert level == "PASS" and "диагностики цикла CM нет" in details, details


def test_wheel_turning_in_place_or_slow_odometry_fail_row_4(board):
    board.answer("ros2-control", "/joint_states", joint_states(velocity=0.8))
    level, details = verdicts(board())["4"]
    assert level == "FAIL" and "колесо крутится на месте" in details
    board.answer("ros2-control", "/joint_states", joint_states())
    board.answer("ros2-control", "/diff_drive_controller/odom", hz(31.0), rc=124)
    assert "меньше 40" in verdicts(board())["4"][1]


def test_urdf_without_6390_fails_row_5_with_a_single_count(board):
    board.answer("robot-state-publisher", "/tmp/rob_box.urdf", "0\n", rc=1)
    level, details = verdicts(board())["5"]
    assert level == "FAIL" and details.startswith("строк max 15: 0, ждали 4")


def test_gaps_longer_than_the_blind_guard_threshold_warn_rows_4_and_6(board):
    """#6614: сторож корпуса даёт стоп, когда одометрия колёс или скан старше 0,5 с по приходу — промежуток длиннее
    на стоящем роботе записываем WARN: на ходу был бы стоп."""
    found = verdicts(board())
    assert found["4"][0] == "PASS" and "макс. промежуток odom 0.021 с" in found["4"][1]
    assert found["6"][0] == "PASS" and "макс. промежуток 0.021 с" in found["6"][1]
    board.answer("ros2-control", "/diff_drive_controller/odom", hz(49.7, max_gap=0.62), rc=124)
    board.answer("lslidar", "/scan", hz(9.9, max_gap=0.71), rc=124)
    found = verdicts(board())
    assert found["4"][0] == "WARN" and "промежуток odom колёс до 0.620 с" in found["4"][1], found["4"]
    assert found["6"][0] == "WARN" and "промежуток до 0.710 с" in found["6"][1], found["6"]


def test_lidar_port_error_fails_and_odd_rate_warns(board):
    board.answer("lslidar", "/scan", hz(7.5), rc=124)
    assert verdicts(board())["6"][0] == "WARN"
    board.logs("lslidar", "[lslidar_driver_node-1] open_port /dev/ttyACM0 ERROR !\n")
    board.answer("lslidar", "/scan", "", rc=124)
    assert verdicts(board())["6"][0] == "FAIL"


def test_missing_lidar_frame_fails_row_7(board):
    board.answer("robot-state-publisher", "tf2_echo", "Waiting for transform base_footprint -> lslidar_n10\n", rc=124)
    assert verdicts(board())["7"][0] == "FAIL"


def test_probe_not_ok_or_stale_odometry_fail_row_8(board):
    board.answer("rtabmap", "odom_tf_ahead.py probe", probe(ok=False), rc=1)
    assert verdicts(board())["8"][0] == "FAIL"
    board.answer("rtabmap", "odom_tf_ahead.py probe", probe(p95=1250.0, share={"over_300ms": 0.4, "over_1000ms": 0.1}))
    level, details = verdicts(board())["8"]
    assert level == "FAIL" and "узел будет молчать" in details and "0.4 / 0.1" in details


def test_probe_on_an_old_checkout_is_reported_not_crashed(board):
    board.answer("rtabmap", "odom_tf_ahead.py probe", "python3: can't open file '/scripts/odom_tf_ahead.py'\n", rc=2)
    level, details = verdicts(board())["8"]
    assert level == "FAIL" and "пробы нет" in details


def test_memory_refusal_of_ros_tool_is_named(board):
    board.answer("lslidar", "/scan", "ros_tool.sh: мало памяти\n", rc=3)
    assert "мало памяти в контейнере (код 3)" in verdicts(board())["6"][1]


def test_long_rtabmap_log_keeps_the_process_guard_line_found(board):
    # Журнал rtabmap за часы работы — сотни КБ, строка сторожа — в начале. `printf | grep -q` под pipefail ловил
    # SIGPIPE и давал WARN «сторож не ждёт odom_tf_ahead» (4.1 набора №3 21.12).
    head = (board.data / "logs_rtabmap").read_text(encoding="utf-8")
    tail = "".join(f"[rtabmap-2] [INFO] [rtabmap]: rtabmap (1{index:05d}): Rate=1.00s, Limit=0.000s\n" for index in range(6000))
    board.logs("rtabmap", head + tail)
    assert len((head + tail).encode()) > 4 * 65536
    level, details = verdicts(board())["9"]
    assert level == "PASS", details


def test_core_without_corridor_patch_is_named_in_row_9(board):
    # Набор №3: ядро без правки 0001 — порог 0.02 по умолчанию, это не отказ (4.1 21.12).
    message = "Parameter(s) 'OdomF2M/ScanInitMinComplexity' not available on node\n"
    board.answer("rtabmap", "OdomF2M/ScanInitMinComplexity", message, rc=1)
    board.answer("rtabmap", "Icp/PointToPlaneMinComplexity", "String value is: 0.02\n")
    level, details = verdicts(board())["9"]
    assert level == "PASS" and "коридор: ядро без правки 0001, порог совмещения 0.02" in details


def test_patched_core_without_corridor_thresholds_warns_row_9(board):
    board.answer("rtabmap", "Icp/PointToPlaneMinComplexity", "String value is: 0.02\n")
    level, details = verdicts(board())["9"]
    assert level == "WARN" and "пороги коридора 0.02 / 0.02 вместо 0.20 / 0.02" in details
    board.answer("rtabmap", "OdomF2M/ScanInitMinComplexity", "ros_tool.sh: мало памяти\n", rc=3)
    level, details = verdicts(board())["9"]
    assert level == "PASS" and "пороги icp_odometry не прочитаны" in details


def test_map_that_did_not_open_fails_row_9(board):
    board.logs("rtabmap", "[ERROR] Failed to open database /maps/rtabmap.db\n")
    assert verdicts(board())["9"][0] == "FAIL"


def test_blind_body_guard_fails_row_10_by_its_last_state(board):
    # Испытание 20.12 10:51Z: одна строка «НЕ контролируется» при старте и тишина — сторож пишет только смену
    # состояния, поэтому счёт за последние 2 минуты давал 0 и строку засчитывал как норму.
    board.logs(
        "proximity-guard",
        "[ERROR] [proximity_guard]: 🛡️ нет свежих скана или одометрии (> 0.5 с) — зона НЕ контролируется\n",
    )
    level, details = verdicts(board())["10"]
    assert level == "FAIL" and "сторож корпуса слеп" in details
    board.logs(
        "proximity-guard",
        "[ERROR] [proximity_guard]: 🛡️ нет свежих скана или одометрии (> 0.5 с) — зона НЕ контролируется\n"
        "[INFO] [proximity_guard]: 🛡️ скан и одометрия идут — зона под контролем\n",
    )
    assert verdicts(board())["10"][0] == "PASS"


def test_traces_stale_guard_and_silent_agent_fail_row_10(board):
    board.logs("teleop", "AttributeError: 'RcutilsLogger' object has no attribute 'warn'\n")
    assert "teleop=1" in verdicts(board())["10"][1]
    board.logs("teleop", "ok\n")
    agent = json.loads((board.data / "agent.json").read_text(encoding="utf-8"))
    agent["containers"][0]["health"] = "unhealthy"
    (board.data / "agent.json").write_text(json.dumps(agent), encoding="utf-8")
    level, details = verdicts(board())["10"]
    assert level == "WARN" and details.endswith("не healthy — twist-mux")
    (board.data / "agent.json").unlink()
    assert "health-agent не ответил" in verdicts(board())["10"][1]


def test_row_11_counts_the_window_not_the_life_of_the_process(board):
    """После выкатки `%cpu` из ps завышен стартом: planner_server с 400 с ЦП за жизнь, но 35 тиков за окно — 35 %."""
    found = verdicts(board())
    level, details = found["11"]
    assert level == "INFO"
    assert "planner_server 35.0% 157 МБ" in details and "controller_server 6.0% 118 МБ" in details
    # comm из docker top обрезан до 15 знаков — имя берётся из argv; модуль python — по последней части.
    assert "proximity_guard_node 16.0% 116 МБ" in details and "odom_tf_ahead 14.0% 115 МБ" in details
    assert "ros2_control_node 11.0% 102 МБ" in details
    # Обёртки `ros2 run` — одной строкой; оболочки и docker-init — не процессы узлов.
    assert "ros2 run 1.0%" in details and "start_nav2_direct" not in details and "docker-init" not in details


def test_row_11_shows_the_busiest_first_and_the_rest_below(board):
    for pid in range(501, 512):
        board.load("perception", pid, f"/opt/ros/lyrical/lib/x/node_{pid} --ros-args", 0, 1, 1_024)
    result = board()
    _, details = verdicts(result)["11"]
    assert details.count("%") == 10, details
    assert details.startswith("за 1 с: planner_server 35.0%")
    assert "    node_511 1.0% 1 МБ" in result.stdout, "всё, что не вошло в строку, — в сырьё под ней"


def test_row_11_names_a_busy_odom_tf_ahead(board):
    # Строка 8 зовёт `odom_tf_ahead.py probe` — тот же скрипт; одноимённые процессы складываются: 14 + 3 = 17 %.
    board.load("rtabmap", 204, "python3 /scripts/odom_tf_ahead.py probe --seconds 15", 0, 3, 50_000)
    result = board()
    assert "odom_tf_ahead 17.0%" in verdicts(result)["11"][1]
    assert "odom_tf_ahead больше 15 % ядра — сказать Мотору" in result.stdout


def test_row_11_without_processes_says_so(board):
    for path in board.data.glob("top_*"):
        path.unlink()
    level, details = verdicts(board())["11"]
    assert level == "INFO" and "процессов не нашёл" in details


def test_bad_arguments_print_usage(board):
    for arguments in (["--seconds", "x"], ["--commit", "zzz"], ["--what"]):
        result = board(*arguments)
        assert result.returncode == 2 and "trial_checks.sh" in result.stderr


def test_service_lists_match_compose():
    services = yaml.safe_load(COMPOSE.read_text(encoding="utf-8"))["services"]
    names = {spec.get("container_name", name): spec.get("image", "") for name, spec in services.items()}
    script = SCRIPT.read_text(encoding="utf-8")
    distro = re.search(r"DISTRO_SERVICES=\(([^)]*)\)", script).group(1).split()
    platform = re.search(r"PLATFORM_SERVICES=\(([^)]*)\)", script).group(1).split()
    with_distro = {name for name, image in names.items() if "${ROS_DISTRO" in image}
    assert set(distro) == with_distro
    assert set(platform) <= set(names) - with_distro
    assert set(distro) == set(IMAGES) and set(platform) == set(PLATFORM)


def test_runbook_points_to_the_script():
    section = RUNBOOK.read_text(encoding="utf-8").split("### 4.1.", 1)[1].split("### 4.2.", 1)[0]
    assert "docker/main/scripts/trial_checks.sh" in section


@pytest.mark.skipif(shutil.which("shellcheck") is None, reason="нет shellcheck")
def test_shellcheck_is_clean():
    result = subprocess.run(["shellcheck", "-S", "warning", str(SCRIPT)], capture_output=True, text=True)
    assert result.returncode == 0, result.stdout


def test_rebuilt_image_with_the_same_layers_under_the_previous_tag_passes_row_1(board):
    # Набор №8 22.12: выкатка оставила ros2-control под dev-7619a50 (входы образа не менялись), а под тегом набора —
    # тот же образ, пересобранный из кэша: другой ID (аттестация сборки в индексе), те же слои и конфиг.
    previous = f"{REGISTRY}:ros2-control-lyrical-test-7619a50"
    board.inspect("ros2-control", previous)
    board.content(f"{REGISTRY}:ros2-control-lyrical-test-{COMMIT}", same_as=previous)
    level, details = verdicts(board())["1"]
    assert level == "PASS", details
    assert "тот же образ под прежним тегом: ros2-control:7619a50" in details


def test_previous_tag_with_other_layers_still_fails_row_1(board):
    previous = f"{REGISTRY}:ros2-control-lyrical-test-7619a50"
    board.inspect("ros2-control", previous)
    board.image(f"{REGISTRY}:ros2-control-lyrical-test-{COMMIT}", same_as=f"{REGISTRY}:something-else")
    level, details = verdicts(board())["1"]
    assert level == "FAIL" and "разных коммитов" in details
