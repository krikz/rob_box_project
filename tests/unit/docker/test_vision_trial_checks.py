"""Проверки Vision Pi в первом испытании Lyrical — docker/vision/scripts/trial_checks.sh (#6302, раздел 4.2).

Робот не нужен: ``docker``, ``hailortcli`` и ``vcgencmd`` подменены на PATH. Поддельный ``docker`` отвечает из
каталога с записями — так, как ответила бы плата: ``docker inspect`` статус и образ, ``docker exec … ros_tool.sh``
вывод ``ros2 topic hz`` / ``ros2 topic echo``, ``docker logs`` журнал.
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
from datetime import datetime, timedelta, timezone
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
SCRIPT = REPO / "docker" / "vision" / "scripts" / "trial_checks.sh"
RUNBOOK = REPO / "docs" / "runbooks" / "lyrical-first-trial.md"
COMPOSE = REPO / "docker" / "vision" / "docker-compose.yaml"

BASH = shutil.which("bash")
pytestmark = pytest.mark.skipif(BASH is None or os.name == "nt", reason="нужен bash Linux")

TAG = "192.168.2.122:5000/krikz/rob_box:{service}-lyrical-test-9802613"
SERVICES = ["oak-d", "ceiling-camera", "led-matrix", "vision-hailo", "vision-face"]

FAKE_DOCKER = r"""#!/bin/bash
# Ответы платы — из $FAKE_DIR (см. test_vision_trial_checks.py).
key() { printf '%s' "$1" | tr '/' '_'; }
case "$1" in
    image)
        # `docker image inspect -f '{{.Id}}' <образ>`: ID из $FAKE_DIR/images («образ ID» в строке), нет — нет образа.
        ref="${*: -1}"
        [ -f "$FAKE_DIR/images" ] || exit 1
        awk -v ref="$ref" '$1 == ref {print $2; found = 1} END {exit !found}' "$FAKE_DIR/images"
        ;;
    inspect)
        name="${*: -1}"
        # `docker inspect -f '{{.Id}}'`: по нему скрипт находит cgroup контейнера.
        if [[ "$*" == *'{{.Id}}'* ]]; then
            echo "id-$name"
            exit 0
        fi
        # `docker inspect -f '{{.State.StartedAt}}'`: время старта из $FAKE_DIR/started_<имя>; без файла — общий ответ
        # ниже (не время — скрипт читает журнал целиком, как раньше).
        if [[ "$*" == *StartedAt* ]] && [ -f "$FAKE_DIR/started_$name" ]; then
            cat "$FAKE_DIR/started_$name"
            exit 0
        fi
        [ -f "$FAKE_DIR/inspect_$name" ] || exit 1
        cat "$FAKE_DIR/inspect_$name"
        ;;
    exec)
        container="$2"
        topic="${*: -1}"
        file="$FAKE_DIR/ros_$(key "$container$topic")"
        [ -f "$file" ] && cat "$file"
        [ -f "$file.rc" ] && exit "$(cat "$file.rc")"
        exit 124
        ;;
    logs)
        name="${*: -1}"
        # Журнал со временем строк — $FAKE_DIR/logs_at_<имя>, строка «<RFC 3339> <текст>»: --since (время или «10m»)
        # отбирает их, как настоящий docker.
        if [ -f "$FAKE_DIR/logs_at_$name" ]; then
            since=""
            [ "$2" = "--since" ] && since="$3"
            [[ "$since" =~ ^([0-9]+)m$ ]] && since=$(date -u -d "-${BASH_REMATCH[1]} min" +%Y-%m-%dT%H:%M:%SZ)
            LC_ALL=C awk -v since="$since" '($1 "") >= since {sub(/^[^ ]+ /, ""); print}' "$FAKE_DIR/logs_at_$name"
            exit 0
        fi
        [ -f "$FAKE_DIR/logs_$name" ] || exit 0
        exec cat "$FAKE_DIR/logs_$name"  # читатель ушёл раньше конца — SIGPIPE, как у настоящего docker
        ;;
esac
"""


FAKE_SLEEP = r"""#!/bin/bash
# Пока скрипт ждёт окно нагрузки, контейнеры работают: $FAKE_DIR/cpu_after/<id>.stat ложится на место их cpu.stat.
# Само окно выдерживается, только если есть $FAKE_DIR/real_window: доля считается от прошедшего времени.
for stat in "$FAKE_DIR"/cpu_after/*.stat; do
    [ -f "$stat" ] && cp "$stat" "$CGROUP_ROOT/system.slice/docker-$(basename "$stat" .stat).scope/cpu.stat"
done
[ -f "$FAKE_DIR/real_window" ] && exec /bin/sleep "$@"
exit 0
"""


FAKE_SYSTEMCTL = r"""#!/bin/bash
# `systemctl is-enabled <служба>` — из $FAKE_DIR/unit_<служба>; без файла: служба записи загрузки — enabled, прочие — masked.
if [ "$1" = is-enabled ]; then
    if [ -f "$FAKE_DIR/unit_$2" ]; then
        cat "$FAKE_DIR/unit_$2"
    elif [ "$2" = robbox-boot-trace.service ]; then
        echo enabled
    else
        echo masked
    fi
fi
"""


def hz(rate: float) -> str:
    return f"average rate: {rate:.3f}\n\tmin: 0.190s max: 0.210s std dev: 0.00500s window: 10\n"


CAMERA_INFO = """header:
  stamp:
    sec: 1797740000
    nanosec: 0
  frame_id: camera_color_optical_frame
height: 720
width: 1280
distortion_model: rational_polynomial
---
"""

CAMERA_TOPICS = [
    "/camera/camera/color/camera_info",
    "/camera/camera/color/image_raw",
    "/camera/camera/color/image_raw/compressed",
    "/camera/camera/depth/camera_info",
    "/camera/camera/depth/image_rect_raw",
    "/camera/camera/depth/image_rect_raw/compressedDepth",
    "/camera/camera/imu",
    "/ceiling_camera/camera_info",
    "/ceiling_camera/image_raw",
    "/ceiling_camera/image_raw/compressed",
]
#: Набор до #6573: у каждой камеры все пять транспортов (робот, 20.12.2026 14:3xZ).
EXTRA_TOPICS = [
    f"{base}/{transport}"
    for base in ("/camera/camera/color/image_raw", "/camera/camera/depth/image_rect_raw", "/ceiling_camera/image_raw")
    for transport in ("compressed", "compressedDepth", "theora", "zstd")
]

OBSERVATION = """header:
  stamp:
    sec: 1797740000
    nanosec: 0
  frame_id: camera_color_optical_frame
source: oak_d
class_name: person
confidence: 0.81
distance_m: 2.08
position_valid: true
position_status: ok
---
"""


@pytest.fixture()
def board(tmp_path: Path):
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir()
    data = tmp_path / "board"
    data.mkdir()
    spi = tmp_path / "spidev0.0"
    spi.touch()
    (fake_bin / "docker").write_text(FAKE_DOCKER, encoding="utf-8")
    (fake_bin / "hailortcli").write_text("#!/bin/bash\necho 'Hailo Devices:'\necho '[-] Device: 0001:01:00.0'\n", encoding="utf-8")
    (fake_bin / "vcgencmd").write_text("#!/bin/bash\necho \"temp=61.2'C\"\n", encoding="utf-8")
    # Плата (#4533): `systemctl is-enabled <служба>` отвечает из $FAKE_DIR/unit_<служба>, без файла — masked;
    # запись загрузки — enabled. `systemd-analyze` — строка старта как на Vision 22.12.
    (fake_bin / "systemctl").write_text(FAKE_SYSTEMCTL, encoding="utf-8")
    (fake_bin / "sleep").write_text(FAKE_SLEEP, encoding="utf-8")
    (fake_bin / "systemd-analyze").write_text(
        "#!/bin/bash\necho 'Startup finished in 6.5s (kernel) + 52.1s (userspace) = 58.6s'\n", encoding="utf-8"
    )
    boot_trace = tmp_path / "boot-trace"
    boot_trace.mkdir()
    cgroup = tmp_path / "cgroup"
    (data / "cpu_after").mkdir()
    for tool in fake_bin.iterdir():
        tool.chmod(0o755)

    def ros(container: str, topic: str, text: str, rc: int = 124) -> None:
        name = "ros_" + (container + topic).replace("/", "_")
        (data / name).write_text(text, encoding="utf-8")
        (data / f"{name}.rc").write_text(str(rc), encoding="utf-8")

    def cpu(container: str, before: int, after: int) -> None:
        scope = cgroup / "system.slice" / f"docker-id-{container}.scope"
        scope.mkdir(parents=True, exist_ok=True)
        (scope / "cpu.stat").write_text(f"usage_usec {before}\nuser_usec 1\nsystem_usec 2\n", encoding="utf-8")
        (data / "cpu_after" / f"id-{container}.stat").write_text(f"usage_usec {after}\n", encoding="utf-8")

    for service in SERVICES:
        (data / f"inspect_{service}").write_text(f"running|healthy|0|{TAG.format(service=service)}\n", encoding="utf-8")
        cpu(service, 1_000_000, 1_200_000)
    for name, image in (("zenoh-router-vision", "zenoh-router-1.10.2-pr2835"), ("health-agent-vision", "led-matrix-lyrical-test-9802613")):
        (data / f"inspect_{name}").write_text(f"running|none|0|ghcr.io/krikz/rob_box:{image}\n", encoding="utf-8")
    ros("oak-d", "/camera/camera/color/image_raw", hz(5.01))
    ros("oak-d", "/camera/camera/depth/image_rect_raw", hz(4.98))
    ros("oak-d", "/camera/camera/color/camera_info", CAMERA_INFO, rc=0)
    ros("oak-d", "/camera/camera/imu", hz(398.7))
    ros("oak-d", "/detections", "")
    # с #6575 детектор меток — компонент в контейнере камеры на сыром кадре
    ros("oak-d", "image_transport", "String value is: raw\n", rc=0)
    # `ros2 topic list --no-daemon`: последний аргумент поддельного docker — ключ ответа; с #6573 — только нужное
    ros("oak-d", "--no-daemon", "\n".join(CAMERA_TOPICS) + "\n", rc=0)
    ros("vision-hailo", "/perception/observations", OBSERVATION, rc=0)
    ros("vision-hailo", "/vision/hailo/events", hz(4.9))
    ros("ceiling-camera", "/ceiling_camera/image_raw", hz(15.02))
    (data / "logs_vision-hailo").write_text(
        "[INFO] [vision_hailo]: Vision Hailo node started (mode=real, loader=HEFLoader, ...)\n", encoding="utf-8"
    )
    (data / "logs_vision-face").write_text(
        "[INFO] [vision_face]: Vision Hailo node started (mode=real, loader=RecognizingFaceLoader, ...)\n"
        "[INFO] [vision_face]: Узнавание лица включено: hef=/models/arcface.hef, режим приватности=workshop\n"
        "[INFO] [vision_face]: 👤 Встреча: … (person=p17 sim=0.81 new=False)\n",
        encoding="utf-8",
    )
    (data / "logs_led-matrix").write_text(
        "[INFO] [face]: face.metrics scene=idle_stare fps=25.1 render_ms_avg=6.2 face.peak_ma=310\n", encoding="utf-8"
    )
    (data / "logs_ceiling-camera").write_text(
        "[WARN] [camera_info_manager]: Camera calibration file /calib/ceiling.yaml not found\n", encoding="utf-8"
    )
    (data / "logs_oak-d").write_text("[INFO] [oak]: Camera ready\n", encoding="utf-8")

    def run(*args: str, home: Path | None = None) -> subprocess.CompletedProcess:
        env = dict(
            os.environ,
            PATH=f"{fake_bin}:{os.environ['PATH']}",
            FAKE_DIR=str(data),
            SPI_DEVICE=str(spi),
            BOOT_TRACE_DIR=str(boot_trace),
            CGROUP_ROOT=str(cgroup),
        )
        options = ["--seconds", "1", *args]
        if home is None:
            return subprocess.run([BASH, str(SCRIPT), *options], capture_output=True, text=True, env=env, timeout=60)
        # С ПК: скрипт приходит на вход `bash -s`, дома у платы — её чекаут.
        env["HOME"] = str(home)
        text = SCRIPT.read_text(encoding="utf-8")
        return subprocess.run(
            [BASH, "-s", "--", *options], input=text, capture_output=True, text=True, env=env, timeout=60
        )

    run.data = data
    run.boot_trace = boot_trace
    run.ros = ros
    run.cpu = cpu
    run.cgroup = cgroup
    run.spi = spi
    return run


VERDICT = re.compile(r"^\[(\S+)\] .*?: (PASS|WARN|FAIL|INFO) — ")


def lines(result: subprocess.CompletedProcess) -> dict[str, str]:
    """Первая строка каждой проверки: номер → вердикт."""
    verdicts: dict[str, str] = {}
    for line in result.stdout.splitlines():
        match = VERDICT.match(line)
        if match:
            verdicts.setdefault(match.group(1), match.group(2))
    return verdicts


def test_healthy_board_passes_every_automatic_row(board):
    result = board()
    verdicts = lines(result)
    assert result.returncode == 0, result.stdout
    for number in ("1", "2", "3", "7", "8", "10", "11"):
        assert verdicts[number] == "PASS", (number, result.stdout)
    for number in ("4", "5", "6", "9"):
        assert verdicts[number] == "INFO", (number, result.stdout)
    assert "398.700 Гц" in result.stdout
    assert "distance_m=2.08" in result.stdout
    assert "Итог: FAIL — 0" in result.stdout


def test_detector_placement_and_camera_transports_are_recorded(board):
    result = board()
    assert "детектор в контейнере камеры, кадр raw (#6575)" in result.stdout
    transports = next(line for line in result.stdout.splitlines() if "транспорты камер" in line)
    assert "цвет: raw compressed; глубина: raw compressedDepth; потолок: raw compressed; лишних 0" in transports


def test_set_before_6575_and_6573_is_named_but_does_not_fail(board):
    board.ros("oak-d", "image_transport", "String value is: compressed\n", rc=0)
    board.ros("oak-d", "--no-daemon", "\n".join(sorted(set(CAMERA_TOPICS + EXTRA_TOPICS))) + "\n", rc=0)
    result = board()
    assert "детектор — отдельный процесс на JPEG (набор до #6575)" in result.stdout
    assert "лишних 9 — цвет/compressedDepth цвет/theora цвет/zstd глубина/compressed" in result.stdout
    assert result.returncode == 0, result.stdout


TAG_LINE = "tag36h11:48: n=40 медиана 1.964 м (p10 1.964, p90 1.965) xyz +0.361/+0.212/+1.919\n"
#: Робот 21.12.2026 10:48Z: метка 48 верного размера — поза и глубина сошлись.
STEREO_OK = (
    "tape_check: 8 с\n" + TAG_LINE + "tag36h11:48 стерео: n=39 z метки 1.919 м, z глубины 1.909 м, "
    "разница -0.010 м (-0.5 %), окно ±14 точек сторона метки по глубине 0.118 м (в конфиге 0.119)\n"
)
#: Робот 21.12.2026 10:31Z: метка 21 была 16 см при 0,119 в конфиге (#6715).
STEREO_OFF = (
    "tape_check: 8 с\ntag36h11:21: n=40 медиана 1.432 м (p10 1.432, p90 1.432) xyz +0.212/+0.160/+1.407\n"
    "tag36h11:21 стерео: n=40 z метки 1.407 м, z глубины 1.896 м, разница +0.489 м (+34.7 %), окно ±19 точек "
    "сторона метки по глубине 0.160 м (в конфиге 0.119)\n"
)


def tag_depth_line(result: subprocess.CompletedProcess) -> str:
    found = [line for line in result.stdout.splitlines() if line.startswith("[6] глубина против позы метки")]
    assert len(found) == 1, result.stdout
    return found[0]


def test_tag_in_view_confirms_the_depth_scale(board):
    board.ros("oak-d", "/detections", hz(5.0))
    board.ros("vision-hailo", "none", STEREO_OK, rc=0)
    result = board()
    assert result.returncode == 0, result.stdout
    line = tag_depth_line(result)
    assert ": PASS — tag36h11:48 стерео: n=39" in line and "(-0.5 %)" in line


def test_tag_pose_far_from_the_depth_warns_and_names_the_two_suspects(board):
    board.ros("oak-d", "/detections", hz(5.0))
    board.ros("vision-hailo", "none", STEREO_OFF, rc=0)
    result = board()
    # WARN, не FAIL: виновата может быть метка, а не глубина — откатывать набор из-за этого нельзя.
    assert result.returncode == 0, result.stdout
    line = tag_depth_line(result)
    assert ": WARN — " in line and "сторона метки по глубине 0.160 м" in line
    assert "неверна глубина или размер метки в конфиге" in line and "#6715" in line


def test_tag_closer_by_the_depth_warns_too(board):
    board.ros("oak-d", "/detections", hz(5.0))
    board.ros("vision-hailo", "none", STEREO_OK.replace("(-0.5 %)", "(-40.0 %)"), rc=0)
    assert ": WARN — " in tag_depth_line(board())


def test_two_tags_are_judged_by_the_worse_one(board):
    board.ros("oak-d", "/detections", hz(5.0))
    board.ros("vision-hailo", "none", STEREO_OK + STEREO_OFF.split("\n", 1)[1], rc=0)
    line = tag_depth_line(board())
    assert ": WARN — " in line and "tag36h11:48 стерео" in line and "; tag36h11:21 стерео" in line


def test_checkout_before_6703_or_a_hole_in_the_depth_is_said_so(board):
    board.ros("oak-d", "/detections", hz(5.0))
    board.ros("vision-hailo", "none", "tape_check: 8 с\n" + TAG_LINE, rc=0)
    line = tag_depth_line(board())
    assert ": INFO — строки «стерео» нет" in line
    board.ros("vision-hailo", "none", "tape_check: 8 с\n" + TAG_LINE + "tag36h11:48 стерео: замеров нет пропущено: дыра в глубине 40\n", rc=0)
    assert ": INFO — строки «стерео» нет" in tag_depth_line(board())


def test_no_tag_in_view_does_not_ask_for_the_depth(board):
    result = board()
    assert "глубина против позы метки" not in result.stdout


def test_unreadable_detector_and_topics_are_said_so(board):
    board.ros("oak-d", "image_transport", "")
    board.ros("oak-d", "--no-daemon", "")
    result = board()
    assert "image_transport детектора не прочитан" in result.stdout
    assert "темы камер не прочитаны" in result.stdout


def test_no_oak_frames_and_xlink_error_fail_row_2(board):
    board.ros("oak-d", "/camera/camera/color/image_raw", "")
    (board.data / "logs_oak-d").write_text("[ERROR] [oak]: X_LINK_ERROR on stream rgb\n", encoding="utf-8")
    result = board()
    assert lines(result)["2"] == "FAIL"
    assert "X_LINK_ERROR" in result.stdout
    assert result.returncode == 1


def test_stub_mode_fails_hailo_row(board):
    (board.data / "logs_vision-hailo").write_text("Vision Hailo node started (mode=stub, loader=StubLoader)\n", encoding="utf-8")
    assert lines(board())["8"] == "FAIL"


def test_led_driver_in_simulation_fails_row_10(board):
    (board.data / "logs_led-matrix").write_text(
        "face.metrics scene=idle fps=25.0\nRunning in simulation mode (pi5neo not available)\n", encoding="utf-8"
    )
    assert lines(board())["10"] == "FAIL"


def test_pi5neo_spi_failure_print_fails_row_10(board):
    # pi5neo печатает это сам и не бросает: драйвер всё равно пишет «LED matrix initialized».
    (board.data / "logs_led-matrix").write_text(
        "[led_matrix_driver]: LED matrix initialized with 1000 kHz SPI speed\n"
        "face.metrics scene=idle fps=25.0\n"
        "[led_matrix_driver-1] Failed to open SPI device: [Errno 2] No such file or directory\n",
        encoding="utf-8",
    )
    result = board()
    assert lines(result)["10"] == "FAIL"
    assert "Failed to open SPI device" in result.stdout


def test_missing_spi_device_on_host_fails_row_10(board):
    board.spi.unlink()
    result = board()
    assert lines(result)["10"] == "FAIL"
    assert "spidev0.0 на хосте" in result.stdout


def test_unhealthy_container_fails_row_1(board):
    (board.data / "inspect_vision-face").write_text(f"running|unhealthy|5|{TAG.format(service='vision-face')}\n", encoding="utf-8")
    result = board()
    assert lines(result)["1"] == "FAIL"
    assert "vision-face=unhealthy" in result.stdout


def test_same_image_under_the_previous_tag_passes_row_1(board):
    # restart_scope=changed (plan_recreate.py --restore-tags): под тегом набора тот же образ — службе оставлен прежний
    # тег. 4.2 набора №3 21.12: ceiling-camera под test-f067df2 при наборе test-3930482 — не «разные коммиты».
    previous = TAG.format(service="ceiling-camera").replace("9802613", "f067df2")
    inspect = board.data / "inspect_ceiling-camera"
    inspect.write_text(f"running|healthy|0|{previous}|sha256:ceiling\n", encoding="utf-8")
    (board.data / "images").write_text(f"{TAG.format(service='ceiling-camera')} sha256:ceiling\n", encoding="utf-8")
    result = board()
    assert lines(result)["1"] == "PASS", result.stdout
    assert "*-lyrical-*-9802613; тот же образ под прежним тегом: ceiling-camera:f067df2" in result.stdout


def test_set_from_develop_with_dev_tags_passes_row_1(board):
    # Набор №6 21.12 (с develop, пины dev-398f599): сменённые службы под dev-<набор>, oak-d не пересобирался и остался
    # под test-3930482, а под dev-<набор> у него тот же образ. Раньше строка искала только test-<набор> и давала WARN.
    for service in SERVICES:
        (board.data / f"inspect_{service}").write_text(
            f"running|healthy|0|{TAG.format(service=service).replace('test-', 'dev-')}|sha256:{service}\n", encoding="utf-8"
        )
    previous = TAG.format(service="oak-d").replace("9802613", "3930482")
    (board.data / "inspect_oak-d").write_text(f"running|healthy|0|{previous}|sha256:oak\n", encoding="utf-8")
    (board.data / "images").write_text(
        f"{TAG.format(service='oak-d').replace('test-', 'dev-')} sha256:oak\n", encoding="utf-8"
    )
    result = board()
    assert lines(result)["1"] == "PASS", result.stdout
    assert "*-lyrical-*-9802613; тот же образ под прежним тегом: oak-d:3930482" in result.stdout


def test_previous_tag_with_another_image_warns_row_1(board):
    previous = TAG.format(service="ceiling-camera").replace("9802613", "f067df2")
    inspect = board.data / "inspect_ceiling-camera"
    inspect.write_text(f"running|healthy|0|{previous}|sha256:ceiling\n", encoding="utf-8")
    result = board()
    assert lines(result)["1"] == "WARN" and "разных коммитов: 9802613 f067df2" in result.stdout
    (board.data / "images").write_text(f"{TAG.format(service='ceiling-camera')} sha256:other\n", encoding="utf-8")
    result = board()
    assert lines(result)["1"] == "WARN" and "разных коммитов" in result.stdout


def test_humble_image_fails_row_1(board):
    (board.data / "inspect_oak-d").write_text("running|healthy|0|ghcr.io/krikz/rob_box:oak-d-humble-dev-1712ad1\n", encoding="utf-8")
    assert lines(board())["1"] == "FAIL"


def test_wrong_camera_info_fails_row_3(board):
    board.ros("oak-d", "/camera/camera/color/camera_info", CAMERA_INFO.replace("1280", "640").replace("720", "480"), rc=0)
    assert lines(board())["3"] == "FAIL"


def test_ros_tool_out_of_memory_is_named(board):
    board.ros("ceiling-camera", "/ceiling_camera/image_raw", "ros_tool: мало памяти\n", rc=3)
    result = board()
    assert lines(result)["7"] == "FAIL"
    assert "мало памяти в контейнере (код 3)" in result.stdout


def ceiling_tags_line(result: subprocess.CompletedProcess) -> str:
    found = [line for line in result.stdout.splitlines() if line.startswith("[7] метки потолка")]
    assert len(found) == 1, result.stdout
    return found[0]


def test_ceiling_tag_detector_off_is_only_noted(board):
    result = board()
    assert result.returncode == 0, result.stdout
    assert ": INFO — детектор выключен (CEILING_APRILTAG_ENABLED=не задан)" in ceiling_tags_line(result)


def test_ceiling_tags_seen_names_the_tags_in_view(board):
    # Робот 21.12.2026 17:42Z, опыт с детектором: строка узла ceiling_tags_seen как её печатает `ros2 topic echo`.
    board.ros("ceiling-camera", "CEILING_APRILTAG_ENABLED", "true\n", rc=0)
    board.ros("oak-d", "/ceiling_tags/seen", 'data: \'{"t":1797875011.524,"ids":[79,107]}\'\n---\n', rc=0)
    result = board()
    assert result.returncode == 0, result.stdout
    assert ": PASS — /ceiling_tags/seen: в кадре метки 79,107" in ceiling_tags_line(result)


def test_ceiling_tags_seen_without_tags_still_passes(board):
    board.ros("ceiling-camera", "CEILING_APRILTAG_ENABLED", "true\n", rc=0)
    board.ros("oak-d", "/ceiling_tags/seen", 'data: \'{"t":1797875011.524,"ids":[]}\'\n---\n', rc=0)
    assert ": PASS — /ceiling_tags/seen идёт, меток в кадре нет" in ceiling_tags_line(board())


def test_silent_ceiling_tags_with_the_detector_on_fail(board):
    board.ros("ceiling-camera", "CEILING_APRILTAG_ENABLED", "true\n", rc=0)
    result = board()
    assert result.returncode == 1, result.stdout
    line = ceiling_tags_line(result)
    assert ": FAIL — детектор включён, а /ceiling_tags/seen за 1 с молчит" in line
    assert lines(result)["7"] == "PASS", "строка камеры от детектора не зависит"


def host_line(result: subprocess.CompletedProcess) -> str:
    return next(line for line in result.stdout.splitlines() if line.startswith("[11] "))


def test_board_row_records_the_startup_and_the_latest_boot_trace(board):
    """#4533: время последнего старта и последняя запись загрузки — в строке 11; службы замаскированы — PASS."""
    (board.boot_trace / "20261222T0400Z_aaa.csv").write_text("t\n", encoding="utf-8")
    (board.boot_trace / "20261223T0700Z_bbb.csv").write_text("t\n", encoding="utf-8")
    line = host_line(board())
    assert ": PASS — старт 6.5s (kernel) + 52.1s (userspace) = 58.6s; запись загрузки enabled" in line
    assert "последняя 20261223T0700Z_bbb.csv" in line


def test_unmasked_extra_service_or_disabled_boot_trace_warn_but_do_not_fail(board):
    """Перепрошитая карта или снятая маска: холодный старт снова долгий — WARN с подсказкой, не FAIL."""
    (board.data / "unit_snapd.service").write_text("enabled\n", encoding="utf-8")
    result = board()
    assert result.returncode == 0, result.stdout
    line = host_line(result)
    assert ": WARN — не замаскированы snapd.service=enabled — sync_host_files.sh --role vision --apply" in line
    (board.data / "unit_snapd.service").unlink()
    (board.data / "unit_robbox-boot-trace.service").write_text("disabled\n", encoding="utf-8")
    line = host_line(board())
    assert ": WARN — " in line and "запись загрузки disabled, последняя —" in line


def test_script_piped_from_a_pc_reads_the_list_of_the_board_checkout(board, tmp_path):
    """`ssh … 'bash -s' < trial_checks.sh`: места скрипта нет — список из чекаута платы; нет и его — WARN, не PASS."""
    result = board(home=tmp_path)
    assert "unbound variable" not in result.stderr
    assert ": WARN — списка лишних служб нет" in host_line(result)
    checkout = tmp_path / "rob_box_project"
    (checkout / "docker" / "vision" / "scripts").mkdir(parents=True)
    (checkout / "host" / "vision").mkdir(parents=True)
    (checkout / "host" / "vision" / "masked-units.txt").write_text("snapd.service  # не нужен\n", encoding="utf-8")
    assert ": PASS — " in host_line(board(home=tmp_path))
    (board.data / "unit_snapd.service").write_text("enabled\n", encoding="utf-8")
    assert "не замаскированы snapd.service=enabled" in host_line(board(home=tmp_path))


def test_board_row_reads_the_same_list_the_deploy_masks():
    """Строка 11 и шаг 13 выкатки берут один список служб — host/vision/masked-units.txt."""
    script = SCRIPT.read_text(encoding="utf-8")
    deploy = (REPO / "scripts" / "deploy" / "sync_host_files.sh").read_text(encoding="utf-8")
    assert "host/vision/masked-units.txt" in script
    assert 'MASKED_UNITS_SRC="$REPO/host/$role/masked-units.txt"' in deploy


def load_line(result: subprocess.CompletedProcess) -> str:
    return next(line for line in result.stdout.splitlines() if "нагрузка (записать)" in line)


def test_load_is_the_share_spent_inside_the_window(board):
    """Нагрузка — прирост процессорного времени за окно, а не секундный снимок `docker stats`."""
    (board.data / "real_window").touch()
    board.cpu("oak-d", 5_000_000_000, 5_000_400_000)
    line = load_line(board())
    shares = {name: int(share) for name, share in re.findall(r"([a-z-]+) (\d+) %", line)}
    assert set(shares) >= set(SERVICES), line
    # Окно 1 с плюс запуск самого sleep: доля чуть меньше 40 и 20 %.
    assert 30 <= shares["oak-d"] <= 40, line
    assert 15 <= shares["vision-face"] <= 20, line
    assert "temp=61.2'C" in line


def test_load_of_a_restarted_or_missing_container_is_unknown(board):
    """Контейнер перезапустился в окне (счётчик пошёл сначала) или его cgroup нет — «?», не выдуманное число."""
    board.cpu("vision-hailo", 9_000_000, 40_000)
    shutil.rmtree(board.cgroup / "system.slice" / "docker-id-led-matrix.scope")
    (board.data / "cpu_after" / "id-led-matrix.stat").unlink()
    line = load_line(board())
    assert "vision-hailo ?," in line and "led-matrix ?," in line, line
    assert re.search(r"oak-d \d+ %", line), line


def test_bad_argument_prints_usage():
    result = subprocess.run([BASH, str(SCRIPT), "--bogus"], capture_output=True, text=True, timeout=30)
    assert result.returncode == 2
    assert "trial_checks.sh" in result.stderr


def test_names_match_compose_and_runbook():
    compose = COMPOSE.read_text(encoding="utf-8")
    for name in SERVICES + ["zenoh-router-vision", "health-agent-vision"]:
        assert f"container_name: {name}" in compose, name
    assert "docker/vision/scripts/trial_checks.sh" in RUNBOOK.read_text(encoding="utf-8")


@pytest.mark.skipif(shutil.which("shellcheck") is None, reason="нет shellcheck")
def test_shellcheck_clean():
    result = subprocess.run(["shellcheck", "-S", "warning", str(SCRIPT)], capture_output=True, text=True)
    assert result.returncode == 0, result.stdout


#: Стенд HIL делает stop/start контейнеров зрения без пересоздания (22.12.2026, №10–№11): журнал контейнера несёт
#: строки остановки прошлого запуска. Проверки должны судить текущий запуск (с State.StartedAt).
PREVIOUS_RUN_CEILING = (
    "[ERROR] [1797948242.217674832] [rmw_zenoh_cpp]: Failed to publish to CPU-group endpoint '0/ceiling_camera/image_raw'\n"
    "[ERROR] [python3-3]: process has died [pid 60, exit code 1, cmd 'python3 /scripts/ceiling_tags_seen.py']\n"
)


def restarted(board, name: str, previous: str, current: str) -> None:
    """Контейнер перезапущен минуту назад (stop/start): в журнале строки прошлого запуска и текущего."""
    started = datetime.now(timezone.utc) - timedelta(minutes=1)

    def stamp(moment: datetime) -> str:
        return moment.strftime("%Y-%m-%dT%H:%M:%S.%f000Z")

    def stamped(text: str, moment: datetime) -> str:
        return "".join(f"{stamp(moment)} {line}\n" for line in text.splitlines())

    (board.data / f"started_{name}").write_text(stamp(started) + "\n", encoding="utf-8")
    (board.data / f"logs_at_{name}").write_text(
        stamped(previous, started - timedelta(seconds=20)) + stamped(current, started + timedelta(seconds=20)),
        encoding="utf-8",
    )


def test_errors_of_the_previous_run_are_not_reported_as_current(board):
    face = (board.data / "logs_vision-face").read_text(encoding="utf-8")
    restarted(board, "ceiling-camera", PREVIOUS_RUN_CEILING, "[INFO] [usb_cam]: camera ready\n")
    restarted(
        board, "vision-face", "[ERROR] [vision_face]: HEF loader failed: RuntimeError('hailort_service gone')\n", face
    )
    result = board()
    verdicts = lines(result)
    ceiling = next(line for line in result.stdout.splitlines() if line.startswith("[7] потолочная камера"))
    assert "process has died" not in ceiling and "Failed to publish" not in ceiling, ceiling
    assert verdicts["8"] == "PASS", result.stdout
    assert result.returncode == 0, result.stdout


def test_the_ten_minute_window_does_not_reach_into_the_previous_run(board):
    """Окно «за 10 минут» сразу после перезапуска захватывало остановку: кабель камеры, «process has died», старый fps."""
    face = (board.data / "logs_vision-face").read_text(encoding="utf-8")
    restarted(board, "oak-d", "[ERROR] [oak]: X_LINK_ERROR on stream rgb\n", "[INFO] [oak]: Camera ready\n")
    restarted(
        board, "vision-face", "[vision_face]: 👤 Встреча: прошлая\n[ERROR] [vision_face-1]: process has died\n", face
    )
    restarted(board, "led-matrix", "face.metrics scene=sleep fps=3.0\n", "face.metrics scene=idle fps=25.1\n")
    result = board()
    verdicts = lines(result)
    assert (verdicts["2"], verdicts["9"], verdicts["10"]) == ("PASS", "INFO", "PASS"), result.stdout
    assert "person=p17" in result.stdout and "Встреча: прошлая" not in result.stdout
    assert result.returncode == 0, result.stdout


def test_errors_of_the_current_run_fail_right_after_a_restart(board):
    restarted(board, "oak-d", "[INFO] [oak]: Camera ready\n", "[ERROR] [oak]: X_LINK_ERROR on stream rgb\n")
    restarted(board, "vision-face", "", "[ERROR] [vision_face-1]: process has died\n")
    restarted(
        board, "led-matrix", "face.metrics scene=idle fps=25.1\n", "[led_matrix_driver]: LED matrix initialized\n"
    )
    result = board()
    verdicts = lines(result)
    assert (verdicts["2"], verdicts["9"], verdicts["10"]) == ("FAIL", "FAIL", "FAIL"), result.stdout


def test_an_error_at_the_start_of_a_long_log_is_not_lost(board):
    """``docker logs | grep -q`` под pipefail: grep выходит на первой строке, и найденная ошибка читалась как «нет»."""
    noise = "[INFO] [vision]: кадр обработан, детекций нет\n" * 20_000
    for name, error in (("vision-hailo", "HEF loader failed: RuntimeError('x')"), ("vision-face", "process has died")):
        journal = board.data / f"logs_{name}"
        journal.write_text(f"[ERROR] {error}\n{noise}{journal.read_text(encoding='utf-8')}", encoding="utf-8")
    result = board()
    verdicts = lines(result)
    assert (verdicts["8"], verdicts["9"]) == ("FAIL", "FAIL"), result.stdout


def test_without_start_time_the_whole_log_is_read_as_before(board):
    (board.data / "logs_vision-face").write_text(
        "[ERROR] [vision_face]: HEF loader failed: RuntimeError('x')\n"
        + (board.data / "logs_vision-face").read_text(encoding="utf-8"),
        encoding="utf-8",
    )
    result = board()
    assert lines(result)["8"] == "FAIL", result.stdout
