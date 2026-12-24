"""Проверки Sound Pi в первом испытании Lyrical — docker/sound/scripts/trial_checks.sh (#6302, раздел 4.3).

Робот не нужен: ``docker`` подменён на PATH. Поддельный ``docker`` отвечает из каталога с записями так, как ответила
бы плата: ``docker inspect`` — статус, здоровье, образ, время старта, ``docker logs`` — журнал, ``docker exec … bash -c``
— строка версий контейнера, ``docker exec … ros_tool.sh`` — список тем и узлов.
"""

from __future__ import annotations

import datetime as dt
import json
import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
SCRIPT = REPO / "docker" / "sound" / "scripts" / "trial_checks.sh"
RUNBOOK = REPO / "docs" / "runbooks" / "lyrical-first-trial.md"
COMPOSE = REPO / "docker" / "sound" / "docker-compose.yaml"
VOICE_CONFIG = REPO / "docker" / "sound" / "config" / "voice_assistant"

BASH = shutil.which("bash")
pytestmark = pytest.mark.skipif(BASH is None or os.name == "nt", reason="нужен bash Linux")

SET = "lyrical-test-0f996a7"
IMAGES = {
    "zenoh-router-sound": "zenoh-router-1.10.2-pr2835",
    "supercollider": "supercollider-test",
    "voice-assistant": f"voice-assistant-{SET}",
    "avatar-supervisor": f"supervisor-{SET}",
    "avatar-arbiter": f"supervisor-{SET}",
    "telegram-bot": f"telegram-bot-{SET}",
    "health-agent-sound": f"telegram-bot-{SET}",
    "health-alert": f"telegram-bot-{SET}",
    "sensor-bridge": f"perception-{SET}",
    "cadvisor-sound": "v0.60.6",
    "promtail-sound": "3.6.11",
}
VERSION = "lyrical rmw_zenoh_cpp Python 3.14.4 0.10.9-1resolute.20261210.231843"

FAKE_DOCKER = r"""#!/bin/bash
# Ответы платы — из $FAKE_DIR (см. test_sound_trial_checks.py). Читает stdin, если он есть: скрипт, пришедший через
# `bash -s`, не должен отдать docker своё продолжение.
[ -t 0 ] || cat >/dev/null
name="${*: -1}"
case "$1" in
    image)
        # `docker image inspect -f '{{.Id}}' <образ>`: ID из $FAKE_DIR/images («образ ID» в строке), нет — нет образа.
        [ -f "$FAKE_DIR/images" ] || exit 1
        awk -v ref="$name" '$1 == ref {print $2; found = 1} END {exit !found}' "$FAKE_DIR/images"
        ;;
    inspect)
        [ -f "$FAKE_DIR/inspect_$name" ] || exit 1
        case "$3" in
            *StartedAt*) sed -n 2p "$FAKE_DIR/inspect_$name" ;;
            *OOMKilled*) sed -n 3p "$FAKE_DIR/inspect_$name" ;;
            '{{.Config.Image}}') sed -n 1p "$FAKE_DIR/inspect_$name" | cut -d'|' -f4 ;;
            *) sed -n 1p "$FAKE_DIR/inspect_$name" ;;
        esac
        ;;
    logs)
        # `docker logs [--timestamps] [--tail N] <контейнер>`: отметки времени уже лежат в записи журнала.
        lines=""
        while [ $# -gt 1 ]; do
            [ "$1" = --tail ] && lines="$2"
            shift
        done
        if [ -n "$lines" ]; then
            tail -n "$lines" "$FAKE_DIR/logs_$name" 2>/dev/null
        else
            cat "$FAKE_DIR/logs_$name" 2>/dev/null
        fi
        ;;
    stats)
        printf 'sensor-bridge=94MiB / 128MiB\nhealth-alert=15MiB / 64MiB\nhealth-agent-sound=10MiB / 64MiB\n'
        ;;
    exec)
        container="$2"
        if [ "$3" = bash ]; then
            cat "$FAKE_DIR/version_$container"
            exit 0
        fi
        case "$*" in
            *find_spec*) cat "$FAKE_DIR/voice_image" ;;
            *readable_title*) cat "$FAKE_DIR/score_names" 2>/dev/null ;;
            *"topic list"*) seq 1 "$(cat "$FAKE_DIR/topics")" | sed 's#^#/topic_#' ;;
            *"node list"*) seq 1 62 | sed 's#^#/node_#' ;;
        esac
        ;;
esac
"""


def _wanted_voice_model() -> str:
    """Модель голоса, которую просит конфиг узла в репозитории (строка 13)."""
    node = yaml.safe_load((VOICE_CONFIG / "speaker_id_node.yaml").read_text(encoding="utf-8"))
    profile = next(iter(node.values()))["ros__parameters"].get("voice_model_profile")
    if not profile:
        return "resemblyzer"
    return json.loads((VOICE_CONFIG / Path(profile).name).read_text(encoding="utf-8"))["name"]


VOICE_MODEL = _wanted_voice_model()
VOICE_MODEL_LINE = (
    "[INFO] [speaker_id_node]: ✅ SpeakerDatabase opened: /data/speakers.db voice_model={} identify_threshold=0.72"
)
STAMP = "2026-12-20T10:40:00.000000000Z "
LOGS = {
    "voice-assistant": [
        "[INFO] [voice_assistant]: ✓ ReSpeaker найден",
        "[INFO] [led_node]: ✓ ReSpeaker LED подключен",
        "[INFO] [sound_node]: ✅ Sound playback: ALSA default device → dmix_respeaker",
        "[INFO] [audio_node]: ✓ ReSpeaker USB подключен для VAD/DoA",
        "[INFO] [audio_node]: ✓ Используется аудио устройство index=0",
        VOICE_MODEL_LINE.format(VOICE_MODEL),
        "[INFO] [tts_node]: ✅ TTS playback: plughw → dmix_respeaker",
    ],
    "supercollider": [
        "JACK running on dummy",
        "SC_AudioDriver: sample rate = 16000.000000, driver's block size = 1024",
        "SuperCollider 3 server ready.",
        "Connected jack:out_1 -> system:playback_1",
        "Connected jack:out_2 -> system:playback_2",
    ],
    "avatar-supervisor": ["[INFO] [avatar_supervisor]: avatar_supervisor started: mode=active, zenoh=<unset>"],
    "avatar-arbiter": [
        "[INFO] [avatar_arbiter]: avatar_arbiter started: mode=active, zenoh=<unset>, typed_services=True",
    ],
    "telegram-bot": [
        "[INFO] [telegram_node]: TelegramNode: thin ROS 2 bridge (W8), supervisor_mode=active (AV-10)",
        "[INFO] [telegram_node]: 📊 Telegram metrics server listening on :9101/metrics",
        "[INFO] [telegram_node]: 📨 [tg-in] chat_id=1 coordinator=false text=это не печатается",
    ],
    "sensor-bridge": [
        "[INFO] [perception_bridge]: perception_bridge up (port=/dev/sensor_hub baud=115200 stub=False)",
        "[INFO] [perception_bridge]: sensor hub: firmware 3.1.0, protocol 1, board 1",
        "[INFO] [perception_bridge]: sensor hub reports real sensors",
    ],
}
HEALTH_ALERT = "container_alert: жив — узлов отвечает 4 из 4, контейнеров 39, красных сейчас 0"
SHA = "18bdd6197de24d0995e5cb57dd4ec996a64a60bebac5e5f8a499833f288db375"
CORE = "0.7.191"
PIN_LINE = 'RUN pip3 install --no-cache-dir \\\n    "rob-box-dialog-core @ git+https://github.com/krikz/rob_box_dialog_core@v{}"\n'


def _started(minutes_ago: int) -> str:
    moment = dt.datetime.now(dt.timezone.utc) - dt.timedelta(minutes=minutes_ago)
    return moment.strftime("%Y-%m-%dT%H:%M:%S.123456789Z")


@pytest.fixture()
def board(tmp_path: Path):
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir()
    data = tmp_path / "board"
    data.mkdir()
    (fake_bin / "docker").write_text(FAKE_DOCKER, encoding="utf-8")
    (fake_bin / "docker").chmod(0o755)
    repo = tmp_path / "rob_box_project"
    lock = repo / "docker" / "vision" / "scripts" / "resource_pack" / "score_library.lock.json"
    lock.parent.mkdir(parents=True)
    lock.write_text(f'{{"version": "2026.12.20.1", "sha256": "{SHA}"}}\n', encoding="utf-8")
    voice_dockerfile = repo / "docker" / "sound" / "voice_assistant" / "Dockerfile"
    voice_dockerfile.parent.mkdir(parents=True)
    voice_dockerfile.write_text(PIN_LINE.format(CORE), encoding="utf-8")
    voice_config = repo / VOICE_CONFIG.relative_to(REPO)
    voice_config.mkdir(parents=True)
    for source in (VOICE_CONFIG / "speaker_id_node.yaml", *VOICE_CONFIG.glob("voice_model_*.json")):
        shutil.copy(source, voice_config)
    scores = tmp_path / "scores"
    scores.mkdir()
    hub_device = tmp_path / "sensor_hub"
    hub_device.write_text("", encoding="utf-8")
    (scores / ".complete").write_text(f"{SHA}\nversion 2026.12.20.1\nscores 138627\n", encoding="utf-8")

    def container(
        name: str, *, status="running", health=None, restarts=0, oom="false", age=60, image=None, image_id=None
    ):
        health = health or ("none" if name == "promtail-sound" else "healthy")
        image = image or f"192.168.2.122:5000/krikz/rob_box:{IMAGES[name]}"
        first = f"{status}|{health}|{restarts}|{image}" + (f"|{image_id}" if image_id else "")
        (data / f"inspect_{name}").write_text(f"{first}\n{_started(age)}\n{restarts} {oom}\n", encoding="utf-8")

    def logs(name: str, lines: list[str]) -> None:
        (data / f"logs_{name}").write_text("".join(STAMP + line + "\n" for line in lines), encoding="utf-8")

    for name in IMAGES:
        container(name)
        (data / f"version_{name}").write_text(VERSION + "\n", encoding="utf-8")
    for name, lines in LOGS.items():
        logs(name, lines)
    (data / "logs_health-alert").write_text(HEALTH_ALERT + "\n", encoding="utf-8")
    (data / "topics").write_text("241", encoding="utf-8")
    (data / "voice_image").write_text(f"/opt/ros/lyrical/lib/python3.14/site-packages False {CORE}\n", encoding="utf-8")
    (data / "score_names").write_text("17 0 138627\n", encoding="utf-8")

    def run(*args: str, via_stdin: bool = False) -> subprocess.CompletedProcess:
        env = dict(
            os.environ,
            PATH=f"{fake_bin}:{os.environ['PATH']}",
            FAKE_DIR=str(data),
            ROB_BOX_REPO=str(repo),
            SCORES_DIR=str(scores),
            SENSOR_HUB_DEVICE=str(hub_device),
        )
        if via_stdin:
            command = [BASH, "-s", "--", *args]
            return subprocess.run(
                command, input=SCRIPT.read_text(encoding="utf-8"), capture_output=True, text=True, env=env, timeout=60
            )
        return subprocess.run(
            [BASH, str(SCRIPT), *args], stdin=subprocess.DEVNULL, capture_output=True, text=True, env=env, timeout=60
        )

    run.container = container
    run.logs = logs
    run.data = data
    run.scores = scores
    run.repo = repo
    run.hub_device = hub_device
    return run


VERDICT = re.compile(r"^\[(\d+)\] .*?: (PASS|WARN|FAIL|INFO) — ")


def verdicts(result: subprocess.CompletedProcess) -> dict[str, str]:
    found: dict[str, str] = {}
    for line in result.stdout.splitlines():
        match = VERDICT.match(line)
        if match:
            found.setdefault(match.group(1), match.group(2))
    return found


def test_healthy_lyrical_board_passes_every_row(board):
    result = board()
    found = verdicts(result)
    assert result.returncode == 0, result.stdout + result.stderr
    for number in ("1", "2", "3", "4", "5", "6", "7", "8", "10", "12", "13"):
        assert found[number] == "PASS", (number, result.stdout)
    assert found["9"] == "INFO" and "тем 241, узлов 62" in result.stdout
    assert found["11"] == "INFO" and "version 2026.12.20.1" in result.stdout
    assert "*-lyrical-*-0f996a7" in result.stdout
    assert "итог: FAIL 0" in result.stdout


def test_chat_text_is_never_printed(board):
    result = board()
    assert "это не печатается" not in result.stdout
    assert re.search(r"последний \[tg-in\]: 2026-12-20T10:40:00", result.stdout)


def test_script_read_from_stdin_is_not_eaten_by_docker(board):
    """`ssh … 'bash -s' < trial_checks.sh`: поддельный docker читает stdin — все тринадцать строк всё равно есть."""
    result = board(via_stdin=True)
    assert sorted(verdicts(result), key=int) == [str(number) for number in range(1, 14)], result.stdout
    assert result.returncode == 0, result.stdout + result.stderr


def test_service_left_on_humble_image_fails_row_1(board):
    board.container("sensor-bridge", image="192.168.2.122:5000/krikz/rob_box:perception-humble-dev-a2c6e05")
    result = board()
    assert verdicts(result)["1"] == "FAIL"
    assert "sensor-bridge=perception-humble-dev-a2c6e05" in result.stdout
    assert result.returncode == 1


def test_set_images_from_two_commits_fail_row_1(board):
    board.container("telegram-bot", image="reg/rob_box:telegram-bot-lyrical-test-9802613")
    result = board()
    assert verdicts(result)["1"] == "FAIL"
    assert "0f996a7 9802613" in result.stdout


def test_same_image_under_the_previous_tag_passes_row_1(board):
    # restart_scope=changed (plan_recreate.py --restore-tags): под тегом набора тот же образ — службе оставлен прежний
    # тег (Main и Vision в наборе №3 21.12). Три контейнера на образе telegram-bot — под прежним тегом.
    for name in ("telegram-bot", "health-agent-sound", "health-alert"):
        board.container(name, image="reg/rob_box:telegram-bot-lyrical-test-f067df2", image_id="sha256:bot")
    (board.data / "images").write_text("reg/rob_box:telegram-bot-lyrical-test-0f996a7 sha256:bot\n", encoding="utf-8")
    result = board()
    assert verdicts(result)["1"] == "PASS", result.stdout
    assert "*-lyrical-*-0f996a7" in result.stdout
    retagged = "telegram-bot:f067df2 health-agent-sound:f067df2 health-alert:f067df2"
    assert f"тот же образ под прежним тегом: {retagged}" in result.stdout


def test_previous_tag_with_another_image_fails_row_1(board):
    board.container("telegram-bot", image="reg/rob_box:telegram-bot-lyrical-test-f067df2", image_id="sha256:bot")
    (board.data / "images").write_text("reg/rob_box:telegram-bot-lyrical-test-0f996a7 sha256:new\n", encoding="utf-8")
    result = board()
    assert verdicts(result)["1"] == "FAIL"
    assert "0f996a7 f067df2" in result.stdout


def test_unhealthy_and_late_starting_fail_row_1_young_starting_warns(board):
    board.container("voice-assistant", health="starting", age=1)
    assert verdicts(board())["1"] == "WARN"
    board.container("voice-assistant", health="starting", age=5)
    assert verdicts(board())["1"] == "FAIL"
    board.container("voice-assistant", health="unhealthy")
    assert verdicts(board())["1"] == "FAIL"


def test_restart_or_oom_fails_row_2_and_young_stack_is_info(board):
    board.container("health-alert", restarts=1)
    assert verdicts(board())["2"] == "FAIL"
    board.container("health-alert")
    board.container("sensor-bridge", oom="true")
    assert verdicts(board())["2"] == "FAIL"
    board.container("sensor-bridge", age=4)
    result = board()
    assert verdicts(result)["2"] == "INFO" and "младшему контейнеру 4 мин" in result.stdout


def test_mixed_distro_or_python_fails_row_3(board):
    (board.data / "version_sensor-bridge").write_text(
        "humble rmw_zenoh_cpp Python 3.10.12 0.1.11-1jammy\n", encoding="utf-8"
    )
    result = board()
    assert verdicts(result)["3"] == "FAIL"
    assert "строки разные" in result.stdout


def test_dry_run_on_humble_expects_humble(board):
    for name in IMAGES:
        (board.data / f"version_{name}").write_text(
            "humble rmw_zenoh_cpp Python 3.10.12 0.1.11-1jammy.20261106.124730\n", encoding="utf-8"
        )
        if "-lyrical-" in IMAGES[name]:
            board.container(
                name, image="reg/rob_box:" + IMAGES[name].replace("lyrical-test-0f996a7", "humble-dev-1712ad1")
            )
    assert verdicts(board())["3"] == "FAIL"
    result = board("--distro", "humble")
    assert verdicts(result)["1"] == "PASS" and verdicts(result)["3"] == "PASS", result.stdout


def test_missing_respeaker_line_or_audio_error_fails_row_4(board):
    board.logs("voice-assistant", LOGS["voice-assistant"][:-1])
    result = board()
    assert verdicts(result)["4"] == "FAIL" and "tts_node" in result.stdout
    board.logs("voice-assistant", LOGS["voice-assistant"] + ["sounddevice.PortAudioError: Error querying device -1"])
    result = board()
    assert verdicts(result)["4"] == "FAIL" and "NoBackendError: 1" in result.stdout


def test_startup_lines_found_in_a_long_journal(board):
    """`docker logs | grep -q` под pipefail дал бы ложный «нет строки»: grep выходит рано, писатель ловит SIGPIPE."""
    board.logs("voice-assistant", LOGS["voice-assistant"] + [f"[INFO] [dialog_node]: шум {n}" for n in range(60000)])
    result = board()
    assert verdicts(result)["4"] == "PASS", result.stdout


def test_jack_not_connected_fails_row_5(board):
    board.logs("supercollider", LOGS["supercollider"][:-1])
    assert verdicts(board())["5"] == "FAIL"


def test_traceback_in_supervisor_fails_row_6(board):
    board.logs("avatar-supervisor", LOGS["avatar-supervisor"] + ["Traceback (most recent call last):"])
    result = board()
    assert verdicts(result)["6"] == "FAIL" and "трасс 1" in result.stdout


def test_radio_switched_off_fails_row_7(board):
    """#6408: образ telegram-bot без audio_common_msgs — узел жив, а рация /radio выключена; строка 7 это видит."""
    radio_off = (
        "[WARN] [telegram_node]: audio_common_msgs недоступен — /radio выключен, голосовые из Telegram публиковаться "
        "не будут"
    )
    board.logs("telegram-bot", LOGS["telegram-bot"] + [radio_off])
    result = board()
    assert verdicts(result)["7"] == "FAIL" and "рация /radio выключена" in result.stdout and "#6408" in result.stdout
    assert result.returncode == 1


def test_healthy_bot_says_radio_is_on_row_7(board):
    result = board()
    assert verdicts(result)["7"] == "PASS" and "рация /radio не выключена" in result.stdout


def test_stub_sensor_hub_fails_row_8(board):
    board.logs("sensor-bridge", [line.replace("stub=False", "stub=True") for line in LOGS["sensor-bridge"]])
    assert verdicts(board())["8"] == "FAIL"


# Журнал sensor-bridge копится с создания контейнера. 21.12.2026 плату датчиков вынули из USB (11:00:48Z), после
# включения питания её на шине не было, а строка 8 давала PASS по «sensor hub: firmware» прошлого подключения.
HUB_GONE = "[ERROR] [perception_bridge]: Sensor UART /dev/sensor_hub is gone; waiting for the sensor hub to come back"
HUB_NOT_YET = "[WARN] [perception_bridge]: Sensor UART /dev/sensor_hub is not there yet; waiting for the sensor hub"
HUB_OPENED = "[INFO] [perception_bridge]: Sensor UART /dev/sensor_hub opened; talking to the sensor hub"
HUB_UP, HUB_FIRMWARE, HUB_REAL = LOGS["sensor-bridge"]


def _row_8(result: subprocess.CompletedProcess) -> str:
    return next(line for line in result.stdout.splitlines() if line.startswith("[8] "))


def test_sensor_hub_pulled_out_fails_row_8(board):
    board.logs("sensor-bridge", [HUB_UP, HUB_FIRMWARE, HUB_REAL, HUB_GONE])
    board.hub_device.unlink()
    result = board()
    row = _row_8(result)
    assert verdicts(result)["8"] == "FAIL", row
    assert "платы нет" in row and "is gone" in row and "на Sound Pi нет" in row
    assert "итог: FAIL 1" in result.stdout


def test_sensor_hub_absent_after_power_on_fails_row_8_despite_old_firmware_line(board):
    board.logs("sensor-bridge", [HUB_UP, HUB_FIRMWARE, HUB_REAL, HUB_GONE, HUB_NOT_YET, HUB_UP])
    board.hub_device.unlink()
    row = _row_8(board())
    assert row.startswith("[8] плата датчиков: FAIL"), row
    assert "is not there yet" in row and "firmware 3.1.0" not in row


def test_sensor_hub_plugged_back_passes_row_8(board):
    board.logs("sensor-bridge", [HUB_UP, HUB_FIRMWARE, HUB_REAL, HUB_GONE, HUB_OPENED, HUB_FIRMWARE, HUB_REAL])
    assert verdicts(board())["8"] == "PASS"


def test_sensor_hub_reopened_but_silent_fails_row_8(board):
    board.logs("sensor-bridge", [HUB_UP, HUB_FIRMWARE, HUB_REAL, HUB_GONE, HUB_OPENED])
    row = _row_8(board())
    assert row.startswith("[8] плата датчиков: FAIL"), row
    assert "firmware нет" in row and "на Sound Pi есть" in row


def test_sensor_hub_present_at_restart_after_a_start_without_it_passes_row_8(board):
    board.logs("sensor-bridge", [HUB_NOT_YET, HUB_UP, HUB_UP, HUB_FIRMWARE, HUB_REAL])
    assert verdicts(board())["8"] == "PASS"


def test_sensor_hub_found_after_a_start_without_it_passes_row_8(board):
    board.logs("sensor-bridge", [HUB_NOT_YET, HUB_UP, HUB_OPENED, HUB_FIRMWARE, HUB_REAL])
    assert verdicts(board())["8"] == "PASS"


def test_sensor_hub_back_in_simulation_only_warns_row_8(board):
    simulation = "[WARN] [perception_bridge]: sensor hub is in SIMULATION mode: /sensors/data carries synthetic values"
    board.logs("sensor-bridge", [HUB_UP, HUB_FIRMWARE, HUB_REAL, HUB_GONE, HUB_OPENED, HUB_FIRMWARE, simulation])
    assert verdicts(board())["8"] == "WARN"


def test_sound_sees_only_itself_fails_row_9(board):
    (board.data / "topics").write_text("40", encoding="utf-8")
    assert verdicts(board())["9"] == "FAIL"


def test_health_alert_red_fails_row_10(board):
    (board.data / "logs_health-alert").write_text(
        "container_alert: жив — узлов отвечает 2 из 3, контейнеров 30, красных сейчас 1\n", encoding="utf-8"
    )
    assert verdicts(board())["10"] == "FAIL"


@pytest.mark.parametrize(
    "line, verdict",
    [
        # Площадка (#6302) молчит — сторож не видит одного узла из четырёх: это не норма.
        ("container_alert: жив — узлов отвечает 3 из 4, контейнеров 35, красных сейчас 0", "FAIL"),
        # Сторож до выкатки со строкой площадки — три узла из трёх: норма, как прежде.
        ("container_alert: жив — узлов отвечает 3 из 3, контейнеров 35, красных сейчас 0", "PASS"),
        ("container_alert: жив — узлов отвечает 14 из 4, контейнеров 35, красных сейчас 0", "FAIL"),
    ],
)
def test_row_10_wants_every_node_to_answer(board, line, verdict):
    _alert_line(board, line, minutes_ago=3)
    assert verdicts(board())["10"] == verdict


RED_AT_START = (
    "container_alert: жив — узлов отвечает 3 из 3, контейнеров 35, красных сейчас 4: "
    "sound/avatar-arbiter, sound/avatar-supervisor, sound/telegram-bot, sound/voice-assistant"
)


def _alert_line(board, text: str, minutes_ago: int) -> str:
    """Последняя строка журнала сторожа с отметкой времени; возвращает, когда ждать следующую «жив»."""
    written = dt.datetime.now(dt.timezone.utc).replace(microsecond=0) - dt.timedelta(minutes=minutes_ago)
    stamp = written.strftime("%Y-%m-%dT%H:%M:%S.006190143Z")
    (board.data / "logs_health-alert").write_text(f"{stamp} {text}\n", encoding="utf-8")
    return (written + dt.timedelta(minutes=10)).strftime("%H:%M:%SZ")


def test_first_alert_line_after_cold_start_is_info_row_10(board):
    """Холодный старт Sound 21.12.2026: первая «жив» легла через секунду после старта сторожа, стек ещё поднимался."""
    board.container("health-alert", age=1)
    following = _alert_line(board, RED_AT_START, minutes_ago=1)
    result = board()
    assert verdicts(result)["10"] == "INFO", result.stdout
    row = next(line for line in result.stdout.splitlines() if line.startswith("[10]"))
    assert f"следующая около {following}" in row and "красных сейчас 4" in row
    assert result.returncode == 0 and "итог: FAIL 0" in result.stdout, result.stdout


def test_red_alert_line_of_an_old_watchdog_fails_row_10_with_the_next_time(board):
    board.container("health-alert", age=15)
    following = _alert_line(board, RED_AT_START, minutes_ago=5)
    result = board()
    assert verdicts(result)["10"] == "FAIL", result.stdout
    row = next(line for line in result.stdout.splitlines() if line.startswith("[10]"))
    assert f"следующая около {following}" in row and "раз в 10 мин" in row


def test_sent_message_as_the_last_line_of_a_young_watchdog_still_fails_row_10(board):
    board.container("health-alert", age=1)
    _alert_line(board, "Красный дольше 5 минут: sound/voice-assistant", minutes_ago=0)
    assert verdicts(board())["10"] == "FAIL"


def test_green_alert_line_with_a_stamp_passes_row_10(board):
    _alert_line(board, HEALTH_ALERT, minutes_ago=3)
    result = board()
    row = next(line for line in result.stdout.splitlines() if line.startswith("[10]"))
    assert verdicts(result)["10"] == "PASS" and row.endswith("PASS — " + HEALTH_ALERT.split("container_alert: ")[1])


def test_old_score_pack_only_warns(board):
    (board.scores / ".complete").write_text("0" * 64 + "\nversion 2026.10.08.1\n", encoding="utf-8")
    result = board()
    assert verdicts(result)["11"] == "WARN"
    assert result.returncode == 0, result.stdout


def _row_11(result) -> str:
    return next(line for line in result.stdout.splitlines() if line.startswith("[11]"))


def test_row_11_counts_names_the_voice_cannot_read(board):
    """#6855: в индексе пака — названия и авторы с кракозябрами PDMX.csv; строка 11 называет их число."""
    assert "нечитаемых названий 17, авторов 0 из 138627" in _row_11(board())
    (board.data / "score_names").write_text("229 152 138627\n", encoding="utf-8")
    assert "нечитаемых названий 229, авторов 152 из 138627" in _row_11(board())


@pytest.mark.parametrize("answer", ["", "Traceback (most recent call last):\n", "ImportError: cannot import name\n"])
def test_row_11_without_an_answer_says_names_are_not_checked_and_does_not_fail(board, answer):
    (board.data / "score_names").write_text(answer, encoding="utf-8")
    result = board()
    assert "имена не проверены" in _row_11(result) and verdicts(result)["11"] == "INFO"
    assert result.returncode == 0, result.stdout


def test_container_list_matches_compose():
    compose = yaml.safe_load(COMPOSE.read_text(encoding="utf-8"))
    names = {service["container_name"] for service in compose["services"].values()}
    listed = re.search(r"CONTAINERS=\(([^)]*)\)", SCRIPT.read_text(encoding="utf-8")).group(1).split()
    assert sorted(listed) == sorted(names)
    assert sorted(listed) == sorted(IMAGES)


def test_runbook_names_the_one_command():
    text = RUNBOOK.read_text(encoding="utf-8")
    section = text[text.index("#### Образы и службы (Зуб)") : text.index("#### Ход диалога (Баюн)")]
    assert "docker/sound/scripts/trial_checks.sh" in section


def test_bad_argument_prints_usage():
    result = subprocess.run([BASH, str(SCRIPT), "--bogus"], capture_output=True, text=True, timeout=30)
    assert result.returncode == 2
    assert "trial_checks.sh" in result.stderr


@pytest.mark.skipif(shutil.which("shellcheck") is None, reason="нет shellcheck")
def test_shellcheck_clean():
    result = subprocess.run(["shellcheck", "-S", "warning", str(SCRIPT)], capture_output=True, text=True)
    assert result.returncode == 0, result.stdout



def test_voice_image_before_next_set_warns_row_12(board):
    """Образ испытания 20.12 (`test-f067df2`, прогон на роботе 18:22:28Z): audio_common_msgs собран из исходников,
    pixel_ring стоит — это не откат, а «набор ещё не приехал»."""
    (board.data / "voice_image").write_text(
        "/ws/install/audio_common_msgs/lib/python3.14/site-packages True 0.7.189\n", encoding="utf-8"
    )
    (board.repo / "docker" / "sound" / "voice_assistant" / "Dockerfile").write_text(
        PIN_LINE.format("0.7.189"), encoding="utf-8"
    )
    result = board()
    assert verdicts(result)["12"] == "WARN", result.stdout
    assert "образ до #6596" in result.stdout and "до #6609" in result.stdout and "пин" not in result.stdout
    assert result.returncode == 0, result.stdout


def test_core_other_than_checkout_pin_warns_row_12(board):
    (board.data / "voice_image").write_text("/opt/ros/lyrical/lib/python3.14/site-packages False 0.7.190\n", encoding="utf-8")
    result = board()
    assert verdicts(result)["12"] == "WARN"
    assert "ядро 0.7.190, а пин чекаута 0.7.191" in result.stdout


def test_silent_probe_or_missing_messages_fail_row_12(board):
    (board.data / "voice_image").write_text("", encoding="utf-8")
    result = board()
    assert verdicts(result)["12"] == "FAIL" and result.returncode == 1
    (board.data / "voice_image").write_text("нет False 0.7.191\n", encoding="utf-8")
    assert verdicts(board())["12"] == "FAIL"


def _row_13(result: subprocess.CompletedProcess) -> str:
    return next(line for line in result.stdout.splitlines() if line.startswith("[13] "))


def _voice_log(*lines: str) -> list[str]:
    """Журнал voice-assistant здоровой платы, где строку о модели голоса заменяют ``lines``."""
    healthy = LOGS["voice-assistant"]
    place = next(number for number, line in enumerate(healthy) if "voice_model=" in line)
    return [*healthy[:place], *lines, *healthy[place + 1 :]]


FALLEN_BACK = [
    "[ERROR] [speaker_id_node]: ❌ [issue #3999] модель голоса /config/voice_assistant/voice_model_x.json "
    "не включилась, голоса узнаёт resemblyzer: нет файла весов /models/x.onnx",
    VOICE_MODEL_LINE.format("resemblyzer"),
]


def test_configured_voice_model_passes_row_13(board):
    row = _row_13(board())
    assert row == f"[13] модель голоса: PASS — {VOICE_MODEL}"


def test_fallback_to_the_old_voice_model_fails_row_13_with_the_reason(board):
    """Файл весов не доехал: узел молча работает на resemblyzer, и новые голоса ему незнакомы."""
    (board.repo / "docker/sound/config/voice_assistant/speaker_id_node.yaml").write_text(
        'speaker_id_node:\n  ros__parameters:\n    voice_model_profile: "/config/voice_assistant/voice_model_x.json"\n',
        encoding="utf-8",
    )
    (board.repo / "docker/sound/config/voice_assistant/voice_model_x.json").write_text(
        '{\n  "name": "x-model",\n  "weights": "/models/x.onnx"\n}\n', encoding="utf-8"
    )
    board.logs("voice-assistant", _voice_log(*FALLEN_BACK))
    result = board()
    row = _row_13(result)
    assert row.startswith("[13] модель голоса: FAIL"), row
    assert "работает resemblyzer, а конфиг чекаута просит x-model" in row
    assert "нет файла весов /models/x.onnx" in row
    assert result.returncode == 1


def test_no_voice_model_line_fails_row_13(board):
    board.logs("voice-assistant", _voice_log())
    assert "нет voice_model=" in _row_13(board())
    assert verdicts(board())["13"] == "FAIL"


def test_row_13_judges_by_the_last_start(board):
    """Журнал копится с создания контейнера: после перезапуска верна последняя строка, а не первая."""
    now_on = VOICE_MODEL_LINE.format(VOICE_MODEL)
    board.logs("voice-assistant", _voice_log(VOICE_MODEL_LINE.format("other-model"), now_on))
    assert verdicts(board())["13"] == "PASS"
    board.logs("voice-assistant", _voice_log(now_on, VOICE_MODEL_LINE.format("other-model")))
    assert "работает other-model" in _row_13(board())


def test_row_13_without_a_profile_expects_resemblyzer(board):
    """Откат модели — пустая строка параметра; тогда resemblyzer и есть норма."""
    (board.repo / "docker/sound/config/voice_assistant/speaker_id_node.yaml").write_text(
        'speaker_id_node:\n  ros__parameters:\n    voice_model_profile: ""\n', encoding="utf-8"
    )
    board.logs("voice-assistant", _voice_log(VOICE_MODEL_LINE.format("resemblyzer")))
    assert _row_13(board()) == "[13] модель голоса: PASS — resemblyzer"
