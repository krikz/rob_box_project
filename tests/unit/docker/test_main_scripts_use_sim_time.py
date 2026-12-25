"""Переключатель ``USE_SIM_TIME`` в боевых стартовых скриптах Main Pi (сим, шаг 2).

Профиль ``docker/sim`` поднимает в Gazebo те же узлы навигации, что на роботе,
теми же скриптами и с теми же конфигами: robot_state_publisher, twist_mux,
rtabmap, Nav2. Отличаются две переменные окружения контейнера:

* ``USE_SIM_TIME=true`` — узлы берут время из ``/clock`` (Gazebo);
* ``URDF_SIM=true`` — robot_state_publisher строит URDF с ``sim:=true``.

Главная проверка — **без флагов робот получает ровно ту же команду, что до
шага 2** (эталоны ниже сняты с develop ``662b7f6cd`` этим же стендом).

Как устроен стенд: настоящий скрипт исполняется в ``bash``, но ``exec``,
``ros2``, ``xacro``, ``python3``, ``sleep``, ``wait``, ``kill`` и ``source /opt/ros/...``
подменены функциями, которые печатают, что бы запустилось. ``exec`` ещё
печатает содержимое params-файла из ``/tmp``, если он передан. ROS и Docker
не нужны.
"""

from __future__ import annotations

import atexit
import os
import shutil
import subprocess
import tempfile
import uuid
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
MAIN_SCRIPTS = REPO_ROOT / "docker" / "main" / "scripts"
COMMON = REPO_ROOT / "docker" / "common"

BASH = shutil.which("bash")
pytestmark = pytest.mark.skipif(BASH is None, reason="нет bash в PATH")

#: Метки первого старта rtabmap в mapping (#5341): у каждого запуска стенда своя, как у нового контейнера.
MAPPING_MARKS = Path(tempfile.mkdtemp(prefix="rtabmap_marks_"))
atexit.register(shutil.rmtree, MAPPING_MARKS, ignore_errors=True)

PRELUDE = r"""
source() {
    case "$1" in
        /opt/ros/*) return 0 ;;
        /ros_scripts/*) builtin source "$REPO_COMMON/scripts/${1#/ros_scripts/}" ;;
        *) builtin source "$@" ;;
    esac
}
# Конфиги в /config на стенде нет — считаем, что они есть.
[() {
    if [[ "$1" == "!" && "$2" == "-f" && "$3" == /config/* ]]; then return 1; fi
    builtin [ "$@"
}
exec() {
    echo "EXEC: $*"
    local a
    for a in "$@"; do
        if [[ "$a" == /tmp/*.yaml && -f "$a" ]]; then cat "$a"; fi
    done
    exit 0
}
ros2() {
    echo "RUN: ros2 $*"
    if [[ "$1 $2" == "topic list" ]]; then echo /odom; fi
}
xacro() { echo "XACRO: $*" >&2; echo '<robot name="stub"/>' ; }
python3() {
    # pose_keeper.py selftest --tag-gate (#5404): TAG_GATE_SELFTEST=fail — заслонка меток в образе не запускается.
    if [[ "$1" == /scripts/pose_keeper.py && "$2" == selftest && "$3" == --tag-gate \
        && "${TAG_GATE_SELFTEST:-}" == fail ]]; then
        return 1
    fi
    # pose_keeper.py start-pose (#5323): START_POSE_ANSWER — что он ответил бы стартовому скрипту.
    if [[ "$1" == /scripts/pose_keeper.py && "$2" == start-pose && -n "${START_POSE_ANSWER:-}" ]]; then
        echo "$START_POSE_ANSWER"
        return
    fi
    # behavior_footprint.py --print (#6302): BARE_FOOTPRINT_PRINT=fail — голый контур не прочитан (код 2).
    if [[ "$1" == /scripts/behavior_footprint.py && "$2" == --print && "${BARE_FOOTPRINT_PRINT:-}" == fail ]]; then
        return 2
    fi
    echo "RUN: python3 $*"
    # active_db.py record (#4346) стоит на выводе launch и пропускает его дальше как есть.
    if [[ "$1" == /scripts/active_db.py && "$2" == record ]]; then cat; fi
}
# start_rtabmap.sh (#5312) запускает launch через env --default-signal=INT: возвращает SIGINT действие по
# умолчанию. Здесь launch — функция оболочки, env её не увидел бы: подставная обёртка просто зовёт команду.
env() {
    if [[ "$1" == --default-signal=* ]]; then shift; "$@"; else command env "$@"; fi
}
# start_rtabmap.sh (#5323) запускает сторожа позы через общий wrapper сессии zenoh. Файла /ros_scripts на стенде
# нет: подставная функция с тем же именем просто зовёт команду (bash ищет функцию и для имени с косой чертой).
/ros_scripts/ros_with_namespace.sh() { "$@"; }
# start_nav2_direct.sh (#5516) читает список тем через /ros_scripts/ros_tool.sh. Подставная функция снимает ключи
# инструмента и зовёт команду - ту же подставную ros2. Без неё чтение списка отказывает, скрипт ждёт /odom весь
# срок по часам, а подменённый sleep превращает ожидание в 30 с пустого цикла на каждый запуск nav2.
/ros_scripts/ros_tool.sh() {
    while [[ "$1" == -t || "$1" == -m ]]; do shift 2; done
    "$@"
}
sleep() { :; }
wait() { :; }
# start_rtabmap.sh (#5255) после wait гасит фоновые launch и сторожа. Здесь wait подменён и возвращается
# сразу — настоящий kill убил бы подставные команды раньше, чем они напечатают свою строку.
kill() { :; }
. "$SCRIPT" "$@"
"""

SIM_SWITCHES = (
    "USE_SIM_TIME", "URDF_SIM", "NAV2_PARAMS_OVERLAYS", "NAV2_SMOOTH_CMD_VEL", "NAV2_BEHAVIOR_BARE_FOOTPRINT",
    "NAV2_SPEED_OVERLAY", "TOF_SENSORS", "RTABMAP_START_MODE",
    "RTABMAP_SIM_TAG_LINEAR_VARIANCE",
    "RTABMAP_TAG_ANGULAR_VARIANCE",
    "RTABMAP_ODOM_LOG_LEVEL",
    "RTABMAP_TAG_GATE",
    "RTABMAP_TAG_POSE_CHECK",
    "RTABMAP_WHEEL_ODOM_TOPIC",
)

#: Срок одного запуска скрипта на стенде. Ждать стенду нечего: sleep, wait и команды ROS подменены, запуск идёт
#: доли секунды. Ожидание по часам, которое стенд не подменил, обязано дать отказ, а не тихую минуту в CI.
STAND_TIMEOUT_S = 10

RTABMAP_ARGS = ["ros2", "launch", "rtabmap_launch", "rtabmap.launch.py", "use_sim_time:=false"]
# #5255: launch идёт в фоне под сторожем процессов, а не через exec. Аргументы launch прежние.
# В этих аргументах нет icp_odometry:=true, поэтому сторож следит только за rtabmap.
RTABMAP_GUARD = "RUN: python3 /ros_scripts/process_guard.py run rtabmap"
# #4346: вывод launch идёт через запись последней загруженной базы; самой команды launch это не меняет.
RTABMAP_RECORDER = "RUN: python3 /scripts/active_db.py record --state /maps/.active_db"
# #5312: сроки штатной остановки узлов для launch — после всех остальных аргументов.
RTABMAP_STOP = " sigterm_timeout:=120 sigkill_timeout:=10"
# #5361: узел одометрии пишет в журнал от WARN — последним аргументом launch, уровень из окружения сервиса.
RTABMAP_ODOM_LOG = " odom_log_level:=warn"
# #5323: сторож позы — свой узел рядом с rtabmap; команды launch он не меняет. В RTABMAP_ARGS нет
# database_path:=, поэтому и --default-db нет. В симе узел получает то же время, что и остальные.
RTABMAP_POSE_KEEPER_KEYS = (
    "RUN: python3 /scripts/pose_keeper.py supervise --state /maps/.last_pose.json "
    "--start-mode localization --active-db-state /maps/.active_db"
)
# #5379: счисление по колёсам — тема колёсной одометрии последним ключом сторожа, перед аргументами ROS.
RTABMAP_WHEEL_KEY = " --wheel-odom-topic /diff_drive_controller/odom"
# #5379: сцепление колёс сверяется с одометрией узла — её тема (odom_topic из команды сервиса) идёт следом. В
# RTABMAP_ARGS её нет, и ключа нет: сторож берёт /odom сам.
RTABMAP_LIDAR_KEY = " --lidar-odom-topic /odom"
RTABMAP_POSE_KEEPER = RTABMAP_POSE_KEEPER_KEYS + RTABMAP_WHEEL_KEY
RTABMAP_POSE_KEEPER_SIM = RTABMAP_POSE_KEEPER + " --ros-args -p use_sim_time:=true"


def run_script(rel: str, env_extra: dict[str, str] | None = None, args: list[str] | None = None):
    env = {k: v for k, v in os.environ.items() if k not in SIM_SWITCHES}
    env.update(
        {
            "SCRIPT": (MAIN_SCRIPTS / rel).as_posix(),
            "REPO_COMMON": COMMON.as_posix(),
            "ROS_DISTRO": "humble",
            "RTABMAP_MAPPING_STARTED_MARK": (MAPPING_MARKS / uuid.uuid4().hex).as_posix(),
        }
    )
    env.update(env_extra or {})
    return subprocess.run(
        [BASH, "-c", PRELUDE, "bash", *(args or [])],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        encoding="utf-8",
        text=True,
        timeout=STAND_TIMEOUT_S,
    )


def commands(out: str) -> list[str]:
    """Строки EXEC/RUN/XACRO; порядок фоновых ``ros2 run &`` не важен — сортируем."""
    return sorted(
        line for line in out.splitlines() if line.startswith(("EXEC: ", "RUN: ", "XACRO: "))
    )


def yaml_tail(out: str) -> list[str]:
    """Строки params-файла robot_state_publisher после строки EXEC."""
    lines = out.splitlines()
    idx = next(i for i, line in enumerate(lines) if line.startswith("EXEC: "))
    return lines[idx + 1:]


# ── Эталоны «как на роботе» (develop 662b7f6cd, до шага 2) ──────────────────

NAV2_NODES = [
    ("nav2_controller controller_server", ""),
    ("nav2_planner planner_server", "-r __node:=planner_server "),
    ("nav2_bt_navigator bt_navigator", "-r __node:=bt_navigator "),
    ("nav2_behaviors behavior_server", "-r __node:=behavior_server "),
    ("nav2_waypoint_follower waypoint_follower", "-r __node:=waypoint_follower "),
    ("nav2_velocity_smoother velocity_smoother", "-r __node:=velocity_smoother "),
    ("nav2_smoother smoother_server", "-r __node:=smoother_server "),
]
PARAMS = "/config/nav2/nav2_params.yaml"


# #5242: сторож lifecycle для healthcheck — один узел на всю жизнь контейнера вместо узла на каждую
# проверку. Не узел Nav2: параметров и remap у него нет, флаг сим-времени его не касается.
NAV2_WATCH = "RUN: python3 /scripts/lifecycle_probe.py --supervise"


def nav2_node_lines(out: str) -> list[str]:
    """Команды узлов Nav2 без сторожа healthcheck."""
    return [line for line in commands(out) if line != NAV2_WATCH]


def nav2_expected(sim_args: str) -> list[str]:
    lines = [
        NAV2_WATCH,
        "RUN: ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args "
        f"--params-file {PARAMS} {sim_args}-r __node:=lifecycle_manager_navigation",
    ]
    for exe, node_remap in NAV2_NODES:
        lines.append(
            f"RUN: ros2 run {exe} --ros-args --params-file {PARAMS} {sim_args}"
            f"{node_remap}-r /tf:=tf -r /tf_static:=tf_static"
        )
    return sorted(lines)


# Lyrical (#6302): twist_mux на Twist (use_stamped:=false) и twist_stamper — штамп времени для diff_drive_controller,
# который принимает только TwistStamped. Оба — фоном под одной оболочкой.
TWIST_MUX_EXPECTED = sorted(
    [
        "RUN: ros2 run twist_mux twist_mux --ros-args --params-file "
        "/config/twist_mux/twist_mux.yaml -r cmd_vel_out:=/diff_drive_controller/cmd_vel_unstamped "
        "-p use_stamped:=false -p use_sim_time:=false",
        "RUN: ros2 run twist_stamper twist_stamper --ros-args "
        "-r cmd_vel_in:=/diff_drive_controller/cmd_vel_unstamped -r cmd_vel_out:=/diff_drive_controller/cmd_vel "
        "-p frame_id:=base_link -p use_sim_time:=false",
    ]
)

RTABMAP_EXPECTED = sorted(
    [
        "RUN: python3 /scripts/patch_rtabmap_launch.py",
        RTABMAP_GUARD,
        RTABMAP_RECORDER,
        RTABMAP_POSE_KEEPER,
        "RUN: ros2 launch rtabmap_launch rtabmap.launch.py use_sim_time:=false "
        "imu_topic:=/camera/imu/data wait_imu_to_init:=false localization:=true" + RTABMAP_STOP + RTABMAP_ODOM_LOG,
    ]
)

RSP_EXPECTED = sorted(
    [
        "XACRO: /workspace/src/rob_box_description/urdf/rob_box.xacro",
        "EXEC: ros2 run robot_state_publisher robot_state_publisher --ros-args "
        "--params-file /tmp/robot_state_publisher_params.yaml",
    ]
)
RSP_YAML_EXPECTED = [
    "robot_state_publisher:",
    "  ros__parameters:",
    "    robot_description: |",
    '      <robot name="stub"/>',
    "    use_sim_time: false",
    "    publish_frequency: 30.0",
]


# ── Без флага — как на роботе ────────────────────────────────────────────────


def test_nav2_without_flag_is_unchanged():
    r = run_script("nav2/start_nav2_direct.sh")
    assert r.returncode == 0, r.stdout
    assert commands(r.stdout) == nav2_expected("")


def test_nav2_stand_answers_the_odom_wait_at_once():
    """Стенд отвечает на ожидание /odom сразу, тем же путём, каким список тем читает скрипт.

    С 12.12.2026 (#5516) скрипт читает список через /ros_scripts/ros_tool.sh. Стенд этот путь не подменял: чтение
    отказывало, каждый запуск nav2 шёл 30 с, восемь тестов добавили прогону каталога в CI четыре минуты, и все
    остались зелёными.
    """
    r = run_script("nav2/start_nav2_direct.sh")
    assert r.returncode == 0, r.stdout
    assert "✓ /odom topic found" in r.stdout
    assert "not found after" not in r.stdout and "список тем не прочитан" not in r.stdout


def test_twist_mux_without_flag_is_unchanged():
    r = run_script("twist_mux/start_twist_mux.sh")
    assert r.returncode == 0, r.stdout
    assert commands(r.stdout) == TWIST_MUX_EXPECTED


def test_rtabmap_without_flag_is_unchanged():
    r = run_script("rtabmap/start_rtabmap.sh", args=RTABMAP_ARGS)
    assert r.returncode == 0, r.stdout
    assert commands(r.stdout) == RTABMAP_EXPECTED


def test_rtabmap_guard_watches_icp_odometry_when_launch_starts_it():
    # Команда сервиса rtabmap в docker-compose.yaml несёт icp_odometry:=true: сторож (#5255) следит за обоими узлами.
    args = RTABMAP_ARGS[:4] + ["icp_odometry:=true"] + RTABMAP_ARGS[4:]
    r = run_script("rtabmap/start_rtabmap.sh", args=args)
    assert r.returncode == 0, r.stdout
    assert "RUN: python3 /ros_scripts/process_guard.py run rtabmap icp_odometry" in commands(r.stdout)
    assert (
        "RUN: ros2 launch rtabmap_launch rtabmap.launch.py icp_odometry:=true use_sim_time:=false "
        "imu_topic:=/camera/imu/data wait_imu_to_init:=false localization:=true" + RTABMAP_STOP + RTABMAP_ODOM_LOG
    ) in commands(r.stdout)


def test_rtabmap_pose_keeper_gets_the_database_of_the_service_command():
    # Команда сервиса в docker-compose.yaml несёт database_path:=/maps/rtabmap.db: по файлу этой базы сторож
    # позы (#5323) решает, закрывался ли узел штатно.
    args = RTABMAP_ARGS + ["database_path:=/maps/rtabmap.db"]
    r = run_script("rtabmap/start_rtabmap.sh", args=args)
    assert r.returncode == 0, r.stdout
    assert RTABMAP_POSE_KEEPER_KEYS + " --default-db /maps/rtabmap.db" + RTABMAP_WHEEL_KEY in commands(r.stdout)


# ── Счисление по колёсам (#5379): тема колёсной одометрии для сторожа позы ──


def test_rtabmap_pose_keeper_gets_another_wheel_odometry_topic():
    r = run_script("rtabmap/start_rtabmap.sh", {"RTABMAP_WHEEL_ODOM_TOPIC": "/wheel/odom"}, RTABMAP_ARGS)
    assert r.returncode == 0, r.stdout
    assert RTABMAP_POSE_KEEPER_KEYS + " --wheel-odom-topic /wheel/odom" in commands(r.stdout)


def test_rtabmap_pose_keeper_runs_without_dead_reckoning_when_it_is_switched_off():
    # Запасной выход на роботе: off — ключ с пустой темой, сторож работает как до счисления.
    r = run_script("rtabmap/start_rtabmap.sh", {"RTABMAP_WHEEL_ODOM_TOPIC": "off"}, RTABMAP_ARGS)
    assert r.returncode == 0, r.stdout
    assert RTABMAP_POSE_KEEPER_KEYS + " --wheel-odom-topic " in commands(r.stdout)
    assert "/diff_drive_controller/odom" not in r.stdout


def test_rtabmap_wheel_odometry_key_stands_before_the_ros_arguments_of_the_pose_keeper():
    # Всё после --ros-args сторож отдаёт rclpy: ключ темы там пропал бы.
    r = run_script("rtabmap/start_rtabmap.sh", {"USE_SIM_TIME": "true"}, RTABMAP_ARGS)
    assert r.returncode == 0, r.stdout
    assert RTABMAP_POSE_KEEPER_KEYS + RTABMAP_WHEEL_KEY + " --ros-args -p use_sim_time:=true" in commands(r.stdout)


# ── Заслонка меток (#5404): узел слушает метки через узел сторожа ──────────
# Команда сервиса в docker-compose.yaml несёт tag_topic:=/detections и odom_topic:=/odom. В RTABMAP_ARGS их нет,
# поэтому эталон «как на роботе» выше заслонку не видит; здесь — команда с ними.

TAG_ARGS = RTABMAP_ARGS + ["tag_topic:=/detections", "odom_topic:=/odom"]
TAG_LAUNCH_TAIL = (
    " odom_topic:=/odom imu_topic:=/camera/imu/data wait_imu_to_init:=false localization:=true"
    + RTABMAP_STOP
    + RTABMAP_ODOM_LOG
)
TAG_GATE_KEYS = " --tags-in /detections --tags-out /rtabmap/apriltag/detections --tags-odom /odom"


def test_rtabmap_listens_to_the_tag_gate_and_the_pose_keeper_feeds_it():
    r = run_script("rtabmap/start_rtabmap.sh", args=TAG_ARGS)
    assert r.returncode == 0, r.stdout
    assert (
        "RUN: ros2 launch rtabmap_launch rtabmap.launch.py use_sim_time:=false tag_topic:=/rtabmap/apriltag/detections"
        + TAG_LAUNCH_TAIL
    ) in commands(r.stdout)
    assert RTABMAP_POSE_KEEPER_KEYS + TAG_GATE_KEYS + RTABMAP_WHEEL_KEY + RTABMAP_LIDAR_KEY in commands(r.stdout)
    assert "заслонка меток: узел слушает /rtabmap/apriltag/detections" in r.stdout


def test_rtabmap_tag_gate_topic_is_not_the_deprecated_input_of_the_node():
    # #5462: узел rtabmap живёт в пространстве имён /rtabmap и подписан на оба имени входа меток — новое
    # apriltag/detections (launch переназначает его на tag_topic) и устаревшее tag_detections, то есть на
    # /rtabmap/tag_detections. Заслонка, пишущая в эту тему, кормила узел дважды, и в журнале стоял WARN
    # «"tag_detections" input topic name for apriltag_msgs is deprecated» (живой робот, 11.12.2026).
    r = run_script("rtabmap/start_rtabmap.sh", args=TAG_ARGS)
    assert r.returncode == 0, r.stdout
    assert "/rtabmap/tag_detections" not in r.stdout
    assert "tag_topic:=/rtabmap/apriltag/detections" in r.stdout
    assert "--tags-out /rtabmap/apriltag/detections" in r.stdout


def test_rtabmap_tag_gate_keys_stand_before_the_ros_arguments_of_the_pose_keeper():
    # Всё после --ros-args сторож отдаёт rclpy: ключи заслонки там пропали бы.
    r = run_script("rtabmap/start_rtabmap.sh", {"USE_SIM_TIME": "true"}, TAG_ARGS)
    assert r.returncode == 0, r.stdout
    keeper = (
        RTABMAP_POSE_KEEPER_KEYS
        + TAG_GATE_KEYS
        + RTABMAP_WHEEL_KEY
        + RTABMAP_LIDAR_KEY
        + " --ros-args -p use_sim_time:=true"
    )
    assert keeper in commands(r.stdout)


@pytest.mark.parametrize(
    "env, said",
    [
        ({"RTABMAP_TAG_GATE": "off"}, "заслонка меток выключена (RTABMAP_TAG_GATE=off)"),
        ({"TAG_GATE_SELFTEST": "fail"}, "WARN: заслонка меток не запускается"),
    ],
)
def test_rtabmap_listens_to_the_detector_itself_when_the_gate_is_off_or_cannot_start(env, said):
    # Узел, подписанный на выход заслонки, которой нет, меток не увидел бы вовсе: команда остаётся прежней.
    r = run_script("rtabmap/start_rtabmap.sh", env, TAG_ARGS)
    assert r.returncode == 0, r.stdout
    assert (
        "RUN: ros2 launch rtabmap_launch rtabmap.launch.py use_sim_time:=false tag_topic:=/detections"
        + TAG_LAUNCH_TAIL
    ) in commands(r.stdout)
    assert RTABMAP_POSE_KEEPER + RTABMAP_LIDAR_KEY in commands(r.stdout)
    assert "--tags-in" not in r.stdout
    assert said in r.stdout


def test_rtabmap_without_a_tag_topic_has_no_gate():
    r = run_script("rtabmap/start_rtabmap.sh", args=RTABMAP_ARGS + ["odom_topic:=/odom"])
    assert r.returncode == 0, r.stdout
    assert RTABMAP_POSE_KEEPER + RTABMAP_LIDAR_KEY in commands(r.stdout)
    assert "--tags-" not in r.stdout


def test_rtabmap_refuses_an_unknown_tag_gate_value():
    r = run_script("rtabmap/start_rtabmap.sh", {"RTABMAP_TAG_GATE": "yes"}, TAG_ARGS)
    assert r.returncode == 1
    assert "RTABMAP_TAG_GATE='yes'" in r.stdout
    assert not any(line.startswith("RUN: ros2 launch") for line in commands(r.stdout))


def test_rtabmap_service_command_carries_the_topics_the_gate_needs():
    # Заслонка берёт вход и одометрию из команды сервиса: без tag_topic:= её просто нет (тест выше).
    import yaml

    compose = yaml.safe_load((REPO_ROOT / "docker" / "main" / "docker-compose.yaml").read_text(encoding="utf-8"))
    service = compose["services"]["rtabmap"]
    assert "tag_topic:=/detections" in service["command"]
    assert "odom_topic:=/odom" in service["command"]
    assert "RTABMAP_TAG_GATE=${RTABMAP_TAG_GATE:-on}" in service["environment"]
    assert "RTABMAP_TAG_POSE_CHECK=${RTABMAP_TAG_POSE_CHECK:-on}" in service["environment"]


# ── Проверка позы метки (#5729): выключатель в той же заслонке ──────────────
# По умолчанию включена, и команда сторожа прежняя: ключ появляется только у выключенной — сразу за ключами
# заслонки, до ключей колёс и до --ros-args.


def test_rtabmap_pose_check_of_the_tag_gate_is_on_without_a_key_and_off_by_the_switch():
    on = run_script("rtabmap/start_rtabmap.sh", {"RTABMAP_TAG_POSE_CHECK": "on"}, TAG_ARGS)
    off = run_script("rtabmap/start_rtabmap.sh", {"RTABMAP_TAG_POSE_CHECK": "off"}, TAG_ARGS)

    assert on.returncode == 0 and off.returncode == 0, on.stdout + off.stdout
    assert RTABMAP_POSE_KEEPER_KEYS + TAG_GATE_KEYS + RTABMAP_WHEEL_KEY + RTABMAP_LIDAR_KEY in commands(on.stdout)
    assert "--tags-pose-check" not in on.stdout
    assert (
        RTABMAP_POSE_KEEPER_KEYS + TAG_GATE_KEYS + " --tags-pose-check off" + RTABMAP_WHEEL_KEY + RTABMAP_LIDAR_KEY
        in commands(off.stdout)
    )
    assert "проверка позы метки выключена (RTABMAP_TAG_POSE_CHECK=off)" in off.stdout


def test_rtabmap_pose_check_key_stands_before_the_ros_arguments_of_the_pose_keeper():
    r = run_script("rtabmap/start_rtabmap.sh", {"USE_SIM_TIME": "true", "RTABMAP_TAG_POSE_CHECK": "off"}, TAG_ARGS)
    assert r.returncode == 0, r.stdout
    assert (
        RTABMAP_POSE_KEEPER_KEYS
        + TAG_GATE_KEYS
        + " --tags-pose-check off"
        + RTABMAP_WHEEL_KEY
        + RTABMAP_LIDAR_KEY
        + " --ros-args -p use_sim_time:=true"
        in commands(r.stdout)
    )


@pytest.mark.parametrize(
    "env, args",
    [
        ({"RTABMAP_TAG_GATE": "off"}, TAG_ARGS),  # заслонку выключил оператор
        ({"TAG_GATE_SELFTEST": "fail"}, TAG_ARGS),  # заслонка в образе не запускается
        ({}, RTABMAP_ARGS + ["odom_topic:=/odom"]),  # в команде узла нет темы меток
    ],
)
def test_rtabmap_pose_check_switch_means_nothing_without_the_gate(env, args):
    # Заслонки нет — проверять позу некому: узел слушает детектор сам, ключей сторожу не даём.
    r = run_script("rtabmap/start_rtabmap.sh", {**env, "RTABMAP_TAG_POSE_CHECK": "off"}, args)
    assert r.returncode == 0, r.stdout
    assert "--tags-" not in r.stdout


def test_rtabmap_refuses_an_unknown_pose_check_value():
    r = run_script("rtabmap/start_rtabmap.sh", {"RTABMAP_TAG_POSE_CHECK": "да"}, TAG_ARGS)
    assert r.returncode == 1
    assert "RTABMAP_TAG_POSE_CHECK='да'" in r.stdout
    assert not any(line.startswith("RUN: ros2 launch") for line in commands(r.stdout))


# ── Поза после обрыва питания (#5323): аргумент initial_pose ────────────────
# Без записи сторожа (или когда ей нельзя верить) start-pose молчит — команда робота прежняя (RTABMAP_EXPECTED).

TRUSTED_POSE = "4.399045 3.512977 0.000000 0.000000 0.000000 1.732121"


def test_rtabmap_trusted_pose_becomes_the_initial_pose_argument():
    r = run_script("rtabmap/start_rtabmap.sh", {"START_POSE_ANSWER": TRUSTED_POSE}, RTABMAP_ARGS)
    assert r.returncode == 0, r.stdout
    assert (
        "RUN: ros2 launch rtabmap_launch rtabmap.launch.py use_sim_time:=false "
        f"initial_pose:={TRUSTED_POSE} "
        "imu_topic:=/camera/imu/data wait_imu_to_init:=false localization:=true" + RTABMAP_STOP + RTABMAP_ODOM_LOG
    ) in commands(r.stdout)
    assert f"начальная поза из записи сторожа: {TRUSTED_POSE}" in r.stdout


@pytest.mark.parametrize(
    "answer",
    [
        "RUN: python3 /scripts/pose_keeper.py start-pose",
        "4.399045 3.512977 1.732121",
        TRUSTED_POSE + " 7.000000",
        TRUSTED_POSE + "; reboot",
        "1e3 2.0 0.0 0.0 0.0 1.0",
        "x:=1 y:=2",
    ],
)
def test_rtabmap_takes_only_six_numbers_as_the_initial_pose(answer):
    r = run_script("rtabmap/start_rtabmap.sh", {"START_POSE_ANSWER": answer}, RTABMAP_ARGS)
    assert r.returncode == 0, r.stdout
    assert commands(r.stdout) == RTABMAP_EXPECTED
    assert "initial_pose" not in r.stdout


def test_rtabmap_mapping_start_never_gets_an_initial_pose():
    env = {"USE_SIM_TIME": "true", "RTABMAP_START_MODE": "mapping", "START_POSE_ANSWER": TRUSTED_POSE}
    r = run_script("rtabmap/start_rtabmap.sh", env, RTABMAP_ARGS)
    assert r.returncode == 0, r.stdout
    assert "initial_pose" not in r.stdout


def test_robot_state_publisher_without_flag_is_unchanged():
    r = run_script("robot_state_publisher/start_robot_state_publisher.sh")
    assert r.returncode == 0, r.stdout
    assert commands(r.stdout) == RSP_EXPECTED
    assert yaml_tail(r.stdout) == RSP_YAML_EXPECTED


# Явное USE_SIM_TIME=false — тоже как на роботе.


@pytest.mark.parametrize(
    "rel,args,expected",
    [
        ("nav2/start_nav2_direct.sh", None, nav2_expected("")),
        ("twist_mux/start_twist_mux.sh", None, TWIST_MUX_EXPECTED),
        ("rtabmap/start_rtabmap.sh", RTABMAP_ARGS, RTABMAP_EXPECTED),
        ("robot_state_publisher/start_robot_state_publisher.sh", None, RSP_EXPECTED),
    ],
)
def test_explicit_false_is_same_as_robot(rel, args, expected):
    r = run_script(rel, {"USE_SIM_TIME": "false", "URDF_SIM": "false"}, args)
    assert r.returncode == 0, r.stdout
    assert commands(r.stdout) == expected


# ── USE_SIM_TIME=true — профиль docker/sim ───────────────────────────────────


def test_nav2_sim_time_overrides_every_node():
    r = run_script("nav2/start_nav2_direct.sh", {"USE_SIM_TIME": "true"})
    assert r.returncode == 0, r.stdout
    assert commands(r.stdout) == nav2_expected("-p use_sim_time:=true ")


def test_twist_mux_sim_time():
    r = run_script("twist_mux/start_twist_mux.sh", {"USE_SIM_TIME": "true"})
    assert r.returncode == 0, r.stdout
    assert commands(r.stdout) == [
        line.replace("use_sim_time:=false", "use_sim_time:=true") for line in TWIST_MUX_EXPECTED
    ]


def test_rtabmap_sim_time_goes_after_compose_args():
    r = run_script("rtabmap/start_rtabmap.sh", {"USE_SIM_TIME": "true"}, RTABMAP_ARGS)
    assert r.returncode == 0, r.stdout
    assert commands(r.stdout) == sorted(
        [
            "RUN: python3 /scripts/patch_rtabmap_launch.py",
            RTABMAP_GUARD,
            RTABMAP_RECORDER,
            RTABMAP_POSE_KEEPER_SIM,
            "RUN: ros2 launch rtabmap_launch rtabmap.launch.py use_sim_time:=false "
            "imu_topic:=/camera/imu/data wait_imu_to_init:=false localization:=true use_sim_time:=true"
            + RTABMAP_STOP + RTABMAP_ODOM_LOG,
        ]
    )


def test_robot_state_publisher_sim_time_and_sim_urdf():
    r = run_script(
        "robot_state_publisher/start_robot_state_publisher.sh",
        {"USE_SIM_TIME": "true", "URDF_SIM": "true"},
    )
    assert r.returncode == 0, r.stdout
    xacro_line = "XACRO: /workspace/src/rob_box_description/urdf/rob_box.xacro sim:=true"
    assert xacro_line in commands(r.stdout)
    assert yaml_tail(r.stdout) == [
        line.replace("use_sim_time: false", "use_sim_time: true") for line in RSP_YAML_EXPECTED
    ]


# ── Опечатка — громкое падение, а не тихий режим ─────────────────────────────


@pytest.mark.parametrize(
    "rel,args",
    [
        ("nav2/start_nav2_direct.sh", None),
        ("twist_mux/start_twist_mux.sh", None),
        ("rtabmap/start_rtabmap.sh", RTABMAP_ARGS),
        ("robot_state_publisher/start_robot_state_publisher.sh", None),
    ],
)
def test_bad_use_sim_time_fails_loudly(rel, args):
    r = run_script(rel, {"USE_SIM_TIME": "yes"}, args)
    assert r.returncode != 0
    assert "USE_SIM_TIME='yes'" in r.stdout
    # rtabmap запускает launch не через exec, а в фоне под сторожем (#5255) — его тоже быть не должно.
    assert not any(line.startswith(("EXEC: ", "RUN: ros2 launch")) for line in r.stdout.splitlines())


def test_bad_urdf_sim_fails_loudly():
    r = run_script("robot_state_publisher/start_robot_state_publisher.sh", {"URDF_SIM": "1"})
    assert r.returncode != 0
    assert "URDF_SIM='1'" in r.stdout


# ── IMU в rtabmap через imu_filter_madgwick (решение Шифу 04.11) ─────────────
# RTABMAP_IMU_TOPIC задаёт compose (по умолчанию пусто — IMU выключен; включение —
# /imu/data в .env): rtabmap получает мёртвое имя, как до 04.11, а imu-filter спит.

IMU_FILTER_EXEC = (
    "EXEC: ros2 run imu_filter_madgwick imu_filter_madgwick_node --ros-args "
    "--params-file /config/rtabmap/imu_filter_madgwick.yaml "
    "-r imu/data_raw:=/camera/camera/imu -r imu/data:=/imu/data"
)
IMU_ON = {"RTABMAP_IMU_TOPIC": "/imu/data", "IMU_FILTER_INPUT": "/camera/camera/imu"}


def test_rtabmap_reads_imu_topic_from_flag():
    r = run_script("rtabmap/start_rtabmap.sh", {"RTABMAP_IMU_TOPIC": "/imu/data"}, RTABMAP_ARGS)
    assert r.returncode == 0, r.stdout
    assert (
        "RUN: ros2 launch rtabmap_launch rtabmap.launch.py use_sim_time:=false "
        "imu_topic:=/imu/data wait_imu_to_init:=true localization:=true" + RTABMAP_STOP + RTABMAP_ODOM_LOG
    ) in commands(r.stdout)


@pytest.mark.parametrize("level", ["debug", "info", "warn", "error"])
def test_rtabmap_odometry_log_level_comes_from_the_service_environment(level):
    # #5361: по умолчанию warn (см. RTABMAP_ODOM_LOG). info возвращают, когда задержки одометрии разбирают
    # по строкам «Odom: ratio=… delay=…» в журнале (#5317).
    r = run_script("rtabmap/start_rtabmap.sh", {"RTABMAP_ODOM_LOG_LEVEL": level}, RTABMAP_ARGS)
    assert r.returncode == 0, r.stdout
    launch = [line for line in commands(r.stdout) if line.startswith("RUN: ros2 launch")]
    assert len(launch) == 1 and launch[0].endswith(RTABMAP_STOP + f" odom_log_level:={level}")


@pytest.mark.parametrize("value", ["verbose", "INFO", "warn; reboot", "1"])
def test_rtabmap_unknown_odometry_log_level_falls_back_to_warn_and_says_so(value):
    # Неизвестный уровень launch принял бы молча — узел остался бы без журнала или с чужим уровнем.
    r = run_script("rtabmap/start_rtabmap.sh", {"RTABMAP_ODOM_LOG_LEVEL": value}, RTABMAP_ARGS)
    assert r.returncode == 0, r.stdout
    launch = [line for line in commands(r.stdout) if line.startswith("RUN: ros2 launch")]
    assert len(launch) == 1 and launch[0].endswith(RTABMAP_STOP + RTABMAP_ODOM_LOG)
    assert "RTABMAP_ODOM_LOG_LEVEL=" in r.stdout and "беру warn" in r.stdout


def test_rtabmap_empty_imu_flag_is_old_dead_topic():
    r = run_script("rtabmap/start_rtabmap.sh", {"RTABMAP_IMU_TOPIC": ""}, RTABMAP_ARGS)
    assert r.returncode == 0, r.stdout
    assert commands(r.stdout) == RTABMAP_EXPECTED


def test_imu_filter_runs_madgwick_from_raw_to_flag_topic():
    r = run_script("rtabmap/start_imu_filter.sh", IMU_ON)
    assert r.returncode == 0, r.stdout
    assert commands(r.stdout) == [IMU_FILTER_EXEC]


def test_imu_filter_sim_time():
    r = run_script("rtabmap/start_imu_filter.sh", {**IMU_ON, "USE_SIM_TIME": "true"})
    assert r.returncode == 0, r.stdout
    assert commands(r.stdout) == [IMU_FILTER_EXEC + " -p use_sim_time:=true"]


def test_imu_filter_sleeps_when_imu_disabled():
    r = run_script("rtabmap/start_imu_filter.sh", {**IMU_ON, "RTABMAP_IMU_TOPIC": ""})
    assert r.returncode == 0, r.stdout
    assert commands(r.stdout) == ["EXEC: sleep infinity"]


def test_imu_filter_without_input_fails_loudly():
    r = run_script("rtabmap/start_imu_filter.sh", {**IMU_ON, "IMU_FILTER_INPUT": ""})
    assert r.returncode == 1, r.stdout
    assert not commands(r.stdout)


# ── Шаг 6 плана Gazebo: оверлеи параметров и цепочка velocity_smoother ───────
# Обе переменные ставит только docker/sim/compose.yaml; без них команды выше
# (test_nav2_without_flag_is_unchanged) — ровно как на роботе.

SIM_NAV2 = REPO_ROOT / "src" / "rob_box_sim" / "config" / "nav2"


def _nav2_cmd(out: str, exe: str) -> str:
    return next(line for line in commands(out) if f"ros2 run {exe} " in line)


def test_nav2_overlays_go_after_robot_params_on_every_node():
    a, b = (SIM_NAV2 / "global_static.yaml").as_posix(), (SIM_NAV2 / "controller_rpp.yaml").as_posix()
    r = run_script("nav2/start_nav2_direct.sh", {"NAV2_PARAMS_OVERLAYS": f"{a} {b}"})
    assert r.returncode == 0, r.stdout
    assert NAV2_WATCH in commands(r.stdout)
    lines = nav2_node_lines(r.stdout)
    assert len(lines) == len(NAV2_NODES) + 1
    for line in lines:
        assert f"--params-file {PARAMS} --params-file {a} --params-file {b} " in line, line


def test_nav2_missing_overlay_fails_loudly():
    r = run_script("nav2/start_nav2_direct.sh", {"NAV2_PARAMS_OVERLAYS": "/nonexistent/x.yaml"})
    assert r.returncode != 0
    assert "/nonexistent/x.yaml" in r.stdout
    assert not any(line.startswith("RUN: ros2 run") for line in r.stdout.splitlines())


def test_nav2_smoother_chain_remaps_everything_that_drives_and_nothing_else():
    """#5455: в сглаживатель идут контроллер и поведения (Spin, BackUp) — оба пишут cmd_vel сами."""
    r = run_script("nav2/start_nav2_direct.sh", {"NAV2_SMOOTH_CMD_VEL": "true"})
    assert r.returncode == 0, r.stdout
    assert "-r cmd_vel:=cmd_vel_nav -r /tf:=tf" in _nav2_cmd(r.stdout, "nav2_controller controller_server")
    assert "-r cmd_vel:=cmd_vel_nav -r __node:=behavior_server" in _nav2_cmd(r.stdout, "nav2_behaviors behavior_server")
    assert "-r cmd_vel:=cmd_vel_nav -r cmd_vel_smoothed:=cmd_vel -r __node:=velocity_smoother" in _nav2_cmd(
        r.stdout, "nav2_velocity_smoother velocity_smoother"
    )
    others = [
        line for line in commands(r.stdout)
        if not any(node in line for node in ("controller_server", "behavior_server", "velocity_smoother"))
    ]
    assert others and not any("cmd_vel" in line for line in others)


def test_nav2_smoother_chain_has_exactly_one_writer_into_the_mux():
    """В /cmd_vel пишет только сглаживатель: второй писатель рядом с его потоком — рывок на колёсах."""
    r = run_script("nav2/start_nav2_direct.sh", {"NAV2_SMOOTH_CMD_VEL": "true"})
    assert r.returncode == 0, r.stdout
    into_mux = [line for line in nav2_node_lines(r.stdout) if "cmd_vel_smoothed:=cmd_vel" in line]
    raw = [line for line in nav2_node_lines(r.stdout) if "-r cmd_vel:=cmd_vel_nav" in line]
    assert len(into_mux) == 1 and "velocity_smoother" in into_mux[0]
    assert len(raw) == 3  # контроллер, поведения и вход самого сглаживателя


def test_nav2_bad_smoother_switch_fails_loudly():
    r = run_script("nav2/start_nav2_direct.sh", {"NAV2_SMOOTH_CMD_VEL": "yes"})
    assert r.returncode != 0
    assert "NAV2_SMOOTH_CMD_VEL='yes'" in r.stdout


# ── Голый контур поведениям (#6302, опыт «тупик» 20.12.2026) ─────────────────
# NAV2_BEHAVIOR_BARE_FOOTPRINT ставит compose (робот и сим, по умолчанию true). Без переменной команды узлов — ровно
# как до 20.12 (test_nav2_without_flag_is_unchanged): сервер поведений на контуре карты, публикатора нет.

BARE_PUBLISHER = "RUN: python3 /scripts/behavior_footprint.py " + PARAMS
BARE_TOPIC_ARG = "-p local_footprint_topic:=behavior_footprint"


def test_nav2_bare_footprint_publisher_and_behavior_server_topic():
    r = run_script("nav2/start_nav2_direct.sh", {"NAV2_BEHAVIOR_BARE_FOOTPRINT": "true"})
    assert r.returncode == 0, r.stdout
    assert BARE_PUBLISHER + " --ros-args -r __node:=behavior_footprint" in commands(r.stdout)
    behavior = _nav2_cmd(r.stdout, "nav2_behaviors behavior_server")
    assert f"--params-file {PARAMS} {BARE_TOPIC_ARG} -r __node:=behavior_server" in behavior
    # -p после --params-file: значение из командной строки главнее файла (так же use_sim_time в симе).
    others = [line for line in nav2_node_lines(r.stdout) if "behavior_server" not in line]
    assert not any("local_footprint_topic" in line for line in others)
    assert "Поведениям — контур корпуса без footprint_padding" in r.stdout


def test_nav2_bare_footprint_reads_the_same_overlays_as_the_nodes():
    a, b = (SIM_NAV2 / "global_static.yaml").as_posix(), (SIM_NAV2 / "footprint_radius.yaml").as_posix()
    r = run_script(
        "nav2/start_nav2_direct.sh",
        {"NAV2_BEHAVIOR_BARE_FOOTPRINT": "true", "NAV2_PARAMS_OVERLAYS": f"{a} {b}", "USE_SIM_TIME": "true"},
    )
    assert r.returncode == 0, r.stdout
    assert (
        f"{BARE_PUBLISHER} {a} {b} --ros-args -p use_sim_time:=true -r __node:=behavior_footprint" in commands(r.stdout)
    )
    assert f"RUN: python3 /scripts/behavior_footprint.py --print {PARAMS} {a} {b}" in r.stdout


def test_nav2_bare_footprint_unreadable_keeps_the_map_outline():
    r = run_script(
        "nav2/start_nav2_direct.sh", {"NAV2_BEHAVIOR_BARE_FOOTPRINT": "true", "BARE_FOOTPRINT_PRINT": "fail"}
    )
    assert r.returncode == 0, r.stdout
    assert commands(r.stdout) == nav2_expected("")
    assert "голый контур поведениям не прочитан" in r.stdout


def test_nav2_bare_footprint_off_is_the_old_command():
    r = run_script("nav2/start_nav2_direct.sh", {"NAV2_BEHAVIOR_BARE_FOOTPRINT": "false"})
    assert r.returncode == 0, r.stdout
    assert commands(r.stdout) == nav2_expected("")


def test_nav2_bad_bare_footprint_switch_fails_loudly():
    r = run_script("nav2/start_nav2_direct.sh", {"NAV2_BEHAVIOR_BARE_FOOTPRINT": "yes"})
    assert r.returncode != 0
    assert "NAV2_BEHAVIOR_BARE_FOOTPRINT='yes'" in r.stdout
    assert not any(line.startswith("RUN: ros2 run") for line in r.stdout.splitlines())


# ── Оверлей скорости (вопрос владельца 20.12.2026, #6302) ─────────────────────
# NAV2_SPEED_OVERLAY ставит compose (по умолчанию пусто — команды узлов как до 20.12,
# test_nav2_without_flag_is_unchanged). Задан — его файл последним --params-file у каждого узла; файла нет — громкий
# отказ, узлы не стартуют.

SPEED_OVERLAY = "/config/nav2/speed_025.yaml"  # стенд считает /config/* существующим


def test_nav2_speed_overlay_goes_last_on_every_node():
    r = run_script("nav2/start_nav2_direct.sh", {"NAV2_SPEED_OVERLAY": SPEED_OVERLAY})
    assert r.returncode == 0, r.stdout
    lines = nav2_node_lines(r.stdout)
    assert len(lines) == len(NAV2_NODES) + 1
    for line in lines:
        assert f"--params-file {PARAMS} --params-file {SPEED_OVERLAY} " in line, line
    assert f"Скорость: оверлей '{SPEED_OVERLAY}'" in r.stdout


def test_nav2_speed_overlay_beats_sim_overlays_and_speed_zones():
    a = (SIM_NAV2 / "footprint_urdf.yaml").as_posix()
    mask = "/config/nav2/speed_mask.yaml"
    r = run_script(
        "nav2/start_nav2_direct.sh",
        {"NAV2_SPEED_OVERLAY": SPEED_OVERLAY, "NAV2_PARAMS_OVERLAYS": a, "NAV2_SPEED_MASK_YAML": mask},
    )
    assert r.returncode == 0, r.stdout
    expected = (
        f"--params-file {PARAMS} --params-file {a} --params-file /config/nav2/speed_zones.yaml "
        f"--params-file {SPEED_OVERLAY} "
    )
    for line in nav2_node_lines(r.stdout):
        if _is_speed_mask_line(line):
            continue
        assert expected in line, line


def test_nav2_missing_speed_overlay_fails_loudly():
    r = run_script("nav2/start_nav2_direct.sh", {"NAV2_SPEED_OVERLAY": "/nonexistent/speed.yaml"})
    assert r.returncode != 0
    assert "NAV2_SPEED_OVERLAY='/nonexistent/speed.yaml'" in r.stdout
    assert not any(line.startswith("RUN: ros2 run") for line in r.stdout.splitlines())


# ── Зоны скорости: SpeedFilter включается только с маской (решение Шифу 10.11) ──
# NAV2_SPEED_MASK_YAML ставит compose (по умолчанию пусто — зоны выключены, команды
# узлов ровно как на роботе). Маска есть — к оверлеям добавляется speed_zones.yaml
# и поднимаются публикаторы маски; маски нет — отказ, а не езда без ограничений.

SPEED_MASK_NODES = [
    "nav2_map_server map_server",
    "nav2_map_server costmap_filter_info_server",
    "nav2_lifecycle_manager lifecycle_manager",
]
# Имена нод в remap — отличают публикаторы маски от lifecycle_manager_navigation.
SPEED_MASK_MARKERS = [
    ("nav2_map_server map_server", "-r __node:=speed_mask_server"),
    ("nav2_map_server costmap_filter_info_server", "-r __node:=costmap_filter_info_server"),
    ("nav2_lifecycle_manager lifecycle_manager", "-r __node:=lifecycle_manager_speed_mask"),
]


def _is_speed_mask_line(line: str) -> bool:
    return any(f"ros2 run {exe} " in line and marker in line for exe, marker in SPEED_MASK_MARKERS)


def test_nav2_speed_zones_off_by_default():
    r = run_script("nav2/start_nav2_direct.sh")
    assert r.returncode == 0, r.stdout
    assert not any(_is_speed_mask_line(line) for line in commands(r.stdout))


def test_nav2_speed_zones_with_mask_adds_overlay_and_publishers():
    mask = "/config/nav2/speed_mask.yaml"  # стенд считает /config/* существующим
    r = run_script("nav2/start_nav2_direct.sh", {"NAV2_SPEED_MASK_YAML": mask})
    assert r.returncode == 0, r.stdout
    assert NAV2_WATCH in commands(r.stdout)
    lines = nav2_node_lines(r.stdout)
    assert len(lines) == len(NAV2_NODES) + 1 + len(SPEED_MASK_NODES)
    for line in lines:
        if _is_speed_mask_line(line):
            continue
        assert f"--params-file {PARAMS} --params-file /config/nav2/speed_zones.yaml " in line, line
    for exe, marker in SPEED_MASK_MARKERS:
        assert any(f"ros2 run {exe} " in line and marker in line for line in lines)


def test_nav2_speed_zones_missing_mask_fails_loudly():
    r = run_script("nav2/start_nav2_direct.sh", {"NAV2_SPEED_MASK_YAML": "/nonexistent/mask.yaml"})
    assert r.returncode != 0
    assert "NAV2_SPEED_MASK_YAML='/nonexistent/mask.yaml'" in r.stdout
    assert not any(line.startswith("RUN: ros2 run") for line in r.stdout.splitlines())


# ── Дальномеры у пола (#6972) ────────────────────────────────────────────────
# TOF_SENSORS ставит compose из docker/main/.env: 0 — датчиков нет, и команды узлов ровно прежние. 2, 4, 8 — карты
# читают облака датчиков (tof.yaml), рядом с узлами Nav2 идёт tof_forget.py: срок жизни меток в глобальной карте.

TOF_OVERLAY = "/config/nav2/tof.yaml"
TOF_FORGET = "RUN: python3 /scripts/tof_forget.py --ros-args "
RSP_SCRIPT = "robot_state_publisher/start_robot_state_publisher.sh"
RSP_XACRO = "XACRO: /workspace/src/rob_box_description/urdf/rob_box.xacro"


@pytest.mark.parametrize("value", ["", "0"])
def test_without_rangefinders_the_robot_gets_the_old_commands(value):
    nav2 = run_script("nav2/start_nav2_direct.sh", {"TOF_SENSORS": value})
    assert nav2.returncode == 0, nav2.stdout
    assert commands(nav2.stdout) == nav2_expected("")
    rsp = run_script(RSP_SCRIPT, {"TOF_SENSORS": value})
    assert rsp.returncode == 0, rsp.stdout
    assert commands(rsp.stdout) == RSP_EXPECTED


@pytest.mark.parametrize("value", ["2", "4", "8"])
@pytest.mark.parametrize("sim, sim_args", [({}, ""), ({"USE_SIM_TIME": "true"}, "-p use_sim_time:=true ")])
def test_rangefinders_add_their_overlay_to_every_node_and_the_forgetting_node(value, sim, sim_args):
    r = run_script("nav2/start_nav2_direct.sh", {"TOF_SENSORS": value, **sim})
    assert r.returncode == 0, r.stdout
    nodes = [
        line.replace(f"--params-file {PARAMS} ", f"--params-file {PARAMS} --params-file {TOF_OVERLAY} ")
        for line in nav2_expected(sim_args)
    ]
    assert commands(r.stdout) == sorted([*nodes, f"{TOF_FORGET}{sim_args}-r __node:=tof_forget"])
    assert f"Дальномеры у пола: {value}, оверлей {TOF_OVERLAY}" in r.stdout


def test_rangefinders_overlay_goes_between_the_sim_overlays_and_the_speed():
    """Список слоёв глобальной карты в оверлее датчиков полный: оверлей сима после него снял бы слой."""
    a = (SIM_NAV2 / "global_static.yaml").as_posix()
    switches = {
        "TOF_SENSORS": "4",
        "NAV2_PARAMS_OVERLAYS": a,
        "NAV2_SPEED_MASK_YAML": "/config/nav2/speed_mask.yaml",
        "NAV2_SPEED_OVERLAY": SPEED_OVERLAY,
    }
    r = run_script("nav2/start_nav2_direct.sh", switches)
    assert r.returncode == 0, r.stdout
    files = [PARAMS, a, "/config/nav2/speed_zones.yaml", TOF_OVERLAY, SPEED_OVERLAY]
    expected = "--ros-args " + "".join(f"--params-file {name} " for name in files)
    nodes = [line for line in nav2_node_lines(r.stdout) if not _is_speed_mask_line(line) and TOF_FORGET not in line]
    assert len(nodes) == len(NAV2_NODES) + 1
    for line in nodes:
        assert expected in line, line


def test_rangefinder_links_go_into_the_urdf():
    r = run_script(RSP_SCRIPT, {"TOF_SENSORS": "4"})
    assert r.returncode == 0, r.stdout
    assert f"{RSP_XACRO} tof_sensors:=4" in commands(r.stdout)
    # В симе раскладку берёт из окружения сам rob_box.xacro (SIM_TOF), аргумент робота он там не слушает.
    sim = run_script(RSP_SCRIPT, {"TOF_SENSORS": "4", "URDF_SIM": "true"})
    assert f"{RSP_XACRO} sim:=true tof_sensors:=4" in commands(sim.stdout)


@pytest.mark.parametrize("value", ["3", "four", "true", "-2"])
def test_bad_number_of_rangefinders_fails_loudly(value):
    """Без датчиков, которые заказали, молча не едем. В URDF такое значение отвергает сам xacro (test_xacro_sim_arg)."""
    r = run_script("nav2/start_nav2_direct.sh", {"TOF_SENSORS": value})
    assert r.returncode != 0
    assert f"TOF_SENSORS='{value}'" in r.stdout
    assert not any(line.startswith("RUN: ros2 run") for line in r.stdout.splitlines())


# ── Режим старта rtabmap: mapping только в симе (видео картографии) ─────────
# RTABMAP_START_MODE ставит только docker/sim/compose.yaml (SIM_RTABMAP_MODE).
# Без переменной и с localization — ровно команда робота (RTABMAP_EXPECTED).


def test_rtabmap_explicit_localization_is_robot_command():
    r = run_script("rtabmap/start_rtabmap.sh", {"RTABMAP_START_MODE": "localization"}, RTABMAP_ARGS)
    assert r.returncode == 0, r.stdout
    assert commands(r.stdout) == RTABMAP_EXPECTED


def test_rtabmap_mapping_in_sim_starts_fresh_incremental_map():
    r = run_script(
        "rtabmap/start_rtabmap.sh", {"USE_SIM_TIME": "true", "RTABMAP_START_MODE": "mapping"}, RTABMAP_ARGS
    )
    assert r.returncode == 0, r.stdout
    assert commands(r.stdout) == sorted(
        [
            "RUN: python3 /scripts/patch_rtabmap_launch.py",
            RTABMAP_GUARD,
            RTABMAP_RECORDER,
            # Сторож знает режим старта: в mapping он позу узлу не отдаёт, только пишет.
            RTABMAP_POSE_KEEPER_SIM.replace("--start-mode localization", "--start-mode mapping"),
            "RUN: ros2 launch rtabmap_launch rtabmap.launch.py use_sim_time:=false "
            "imu_topic:=/camera/imu/data wait_imu_to_init:=false "
            "localization:=false args:=--delete_db_on_start use_sim_time:=true" + RTABMAP_STOP + RTABMAP_ODOM_LOG,
        ]
    )


def test_rtabmap_restarted_mapping_container_keeps_the_map(tmp_path):
    # #5341: перезапуск того же контейнера (сторож процессов, docker start) приходит с тем же окружением.
    # Базу стирает только первый старт; второй продолжает съёмку в ту же базу.
    mark = tmp_path / "started"
    env = {"USE_SIM_TIME": "true", "RTABMAP_START_MODE": "mapping", "RTABMAP_MAPPING_STARTED_MARK": mark.as_posix()}

    first = run_script("rtabmap/start_rtabmap.sh", env, RTABMAP_ARGS)
    assert first.returncode == 0, first.stdout
    assert "localization:=false args:=--delete_db_on_start use_sim_time:=true" in first.stdout
    assert mark.exists()

    second = run_script("rtabmap/start_rtabmap.sh", env, RTABMAP_ARGS)
    assert second.returncode == 0, second.stdout
    launch = [line for line in commands(second.stdout) if line.startswith("RUN: ros2 launch")]
    assert launch == [
        "RUN: ros2 launch rtabmap_launch rtabmap.launch.py use_sim_time:=false "
        "imu_topic:=/camera/imu/data wait_imu_to_init:=false localization:=false use_sim_time:=true"
        + RTABMAP_STOP
        + RTABMAP_ODOM_LOG
    ]
    assert "база съёмки не стирается" in second.stdout


def test_rtabmap_localization_start_ignores_and_never_sets_the_mapping_mark(tmp_path):
    mark = tmp_path / "started"
    r = run_script("rtabmap/start_rtabmap.sh", {"RTABMAP_MAPPING_STARTED_MARK": mark.as_posix()}, RTABMAP_ARGS)
    assert r.returncode == 0, r.stdout
    assert commands(r.stdout) == RTABMAP_EXPECTED
    assert not mark.exists()
    mark.write_text("", encoding="utf-8")  # метка от прошлой жизни контейнера команду робота не меняет
    r = run_script("rtabmap/start_rtabmap.sh", {"RTABMAP_MAPPING_STARTED_MARK": mark.as_posix()}, RTABMAP_ARGS)
    assert commands(r.stdout) == RTABMAP_EXPECTED


def test_rtabmap_mapping_refused_on_robot_leaves_no_mark(tmp_path):
    mark = tmp_path / "started"
    r = run_script(
        "rtabmap/start_rtabmap.sh", {"RTABMAP_START_MODE": "mapping", "RTABMAP_MAPPING_STARTED_MARK": mark.as_posix()}, RTABMAP_ARGS
    )
    assert r.returncode != 0
    assert not mark.exists()


@pytest.mark.parametrize(
    "env", [{"RTABMAP_START_MODE": "mapping"}, {"USE_SIM_TIME": "false", "RTABMAP_START_MODE": "mapping"}]
)
def test_rtabmap_mapping_refused_on_robot(env):
    # Стереть боевую базу перезапуском контейнера нельзя: mapping без сима — отказ.
    r = run_script("rtabmap/start_rtabmap.sh", env, RTABMAP_ARGS)
    assert r.returncode != 0
    assert "RTABMAP_START_MODE=mapping" in r.stdout
    assert not any(line.startswith(("EXEC: ", "RUN: ros2 launch")) for line in r.stdout.splitlines())


def test_rtabmap_bad_start_mode_fails_loudly():
    r = run_script(
        "rtabmap/start_rtabmap.sh", {"USE_SIM_TIME": "true", "RTABMAP_START_MODE": "slam"}, RTABMAP_ARGS
    )
    assert r.returncode != 0
    assert "RTABMAP_START_MODE='slam'" in r.stdout
    assert not any(line.startswith(("EXEC: ", "RUN: ros2 launch")) for line in r.stdout.splitlines())


# ── Вес тега-ориентира (#4346, стенд локализации): только в симе ────────────


def test_rtabmap_sim_tag_variance_becomes_launch_arg():
    r = run_script(
        "rtabmap/start_rtabmap.sh",
        {"USE_SIM_TIME": "true", "RTABMAP_SIM_TAG_LINEAR_VARIANCE": "0.01"},
        RTABMAP_ARGS,
    )
    assert r.returncode == 0, r.stdout
    assert commands(r.stdout) == sorted(
        [
            "RUN: python3 /scripts/patch_rtabmap_launch.py",
            RTABMAP_GUARD,
            RTABMAP_RECORDER,
            RTABMAP_POSE_KEEPER_SIM,
            "RUN: ros2 launch rtabmap_launch rtabmap.launch.py use_sim_time:=false "
            "imu_topic:=/camera/imu/data wait_imu_to_init:=false "
            "localization:=true tag_linear_variance:=0.01 use_sim_time:=true" + RTABMAP_STOP + RTABMAP_ODOM_LOG,
        ]
    )


def test_rtabmap_sim_tag_variance_refused_on_robot():
    r = run_script("rtabmap/start_rtabmap.sh", {"RTABMAP_SIM_TAG_LINEAR_VARIANCE": "0.01"}, RTABMAP_ARGS)
    assert r.returncode != 0
    assert "RTABMAP_SIM_TAG_LINEAR_VARIANCE" in r.stdout
    assert not any(line.startswith(("EXEC: ", "RUN: ros2 launch")) for line in r.stdout.splitlines())


@pytest.mark.parametrize("value", ["abc", "0.01 x:=1", "-1"])
def test_rtabmap_sim_tag_variance_must_be_a_number(value):
    r = run_script(
        "rtabmap/start_rtabmap.sh",
        {"USE_SIM_TIME": "true", "RTABMAP_SIM_TAG_LINEAR_VARIANCE": value},
        RTABMAP_ARGS,
    )
    assert r.returncode != 0
    assert not any(line.startswith(("EXEC: ", "RUN: ros2 launch")) for line in r.stdout.splitlines())


# ── Вес ориентации метки (#5729): робот и сим, пусто — команда прежняя ─────


def test_rtabmap_tag_angular_variance_becomes_launch_arg_on_the_robot():
    r = run_script("rtabmap/start_rtabmap.sh", {"RTABMAP_TAG_ANGULAR_VARIANCE": "0.03"}, RTABMAP_ARGS)
    assert r.returncode == 0, r.stdout
    assert commands(r.stdout) == sorted(
        [
            "RUN: python3 /scripts/patch_rtabmap_launch.py",
            RTABMAP_GUARD,
            RTABMAP_RECORDER,
            RTABMAP_POSE_KEEPER,
            "RUN: ros2 launch rtabmap_launch rtabmap.launch.py use_sim_time:=false "
            "imu_topic:=/camera/imu/data wait_imu_to_init:=false "
            "localization:=true tag_angular_variance:=0.03" + RTABMAP_STOP + RTABMAP_ODOM_LOG,
        ]
    )
    assert "tag_linear_variance" not in r.stdout


def test_rtabmap_empty_tag_angular_variance_is_the_robot_command():
    r = run_script("rtabmap/start_rtabmap.sh", {"RTABMAP_TAG_ANGULAR_VARIANCE": ""}, RTABMAP_ARGS)
    assert r.returncode == 0, r.stdout
    assert commands(r.stdout) == RTABMAP_EXPECTED


def test_rtabmap_tag_angular_variance_goes_after_the_linear_one_in_sim():
    r = run_script(
        "rtabmap/start_rtabmap.sh",
        {"USE_SIM_TIME": "true", "RTABMAP_SIM_TAG_LINEAR_VARIANCE": "0.01", "RTABMAP_TAG_ANGULAR_VARIANCE": "3e-2"},
        RTABMAP_ARGS,
    )
    assert r.returncode == 0, r.stdout
    assert (
        "RUN: ros2 launch rtabmap_launch rtabmap.launch.py use_sim_time:=false "
        "imu_topic:=/camera/imu/data wait_imu_to_init:=false "
        "localization:=true tag_linear_variance:=0.01 tag_angular_variance:=3e-2 use_sim_time:=true"
        + RTABMAP_STOP
        + RTABMAP_ODOM_LOG
    ) in commands(r.stdout)


@pytest.mark.parametrize("value", ["abc", "0.03 x:=1", "-1", "0", "0.0", "0e3", ".5"])
def test_rtabmap_tag_angular_variance_must_be_a_number_above_zero(value):
    r = run_script("rtabmap/start_rtabmap.sh", {"RTABMAP_TAG_ANGULAR_VARIANCE": value}, RTABMAP_ARGS)
    assert r.returncode != 0
    assert "RTABMAP_TAG_ANGULAR_VARIANCE" in r.stdout
    assert not any(line.startswith(("EXEC: ", "RUN: ros2 launch")) for line in r.stdout.splitlines())
