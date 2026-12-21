"""scripts/robot_dev/say.sh — фраза голосом робота напрямую, мимо диалога.

21.12.2026 объявление перед разворотом («возьмите провод питания») искали на ходу: готового способа сказать фразу
динамиком робота не было, а через диалог нельзя — слова «разворот» и «проехать» модель превращает в ход (#6742).
Скрипт публикует SpeechRequest владельцу речи и ждёт его SpeechEvent.

Тесты исполняют настоящий скрипт. Плата — эта же машина: подменный ``ssh`` исполняет команду локально, подменный
``docker`` запоминает публикацию и отдаёт журнал voice-assistant по сценарию.
"""

from __future__ import annotations

import os
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "scripts" / "robot_dev" / "say.sh"
BASH = shutil.which("bash")

pytestmark = [
    pytest.mark.skipif(BASH is None, reason="нет bash"),
    pytest.mark.skipif(not Path("/proc/sys/kernel/random/uuid").exists(), reason="плата в тесте — Linux"),
]

FAKE_SSH = r"""#!/bin/bash
# Подмена ssh: «плата» — эта же машина. Опции и адрес запоминаются, команда исполняется локально.
printf '%s\n' "$*" >> "$FAKE_DIR/ssh_calls"
while [ $# -gt 0 ]; do
    case "$1" in
        -o) shift 2 ;;
        *@*) shift; break ;;
        *) break ;;
    esac
done
exec bash -c "$*"
"""

FAKE_DOCKER = r"""#!/bin/bash
# Подмена docker на «плате». Читает stdin, если он есть: сценарий, пришедший через `bash -s`, не должен отдать
# docker своё продолжение.
[ -t 0 ] || cat >/dev/null
case "$1" in
    exec)
        printf '%s\n' "$@" > "$FAKE_DIR/exec_args"
        while [ $# -gt 0 ]; do
            if [ "$1" = -e ]; then
                case "$2" in
                    SID=*) printf '%s' "${2#SID=}" > "$FAKE_DIR/sid" ;;
                    T=*) printf '%s' "${2#T=}" > "$FAKE_DIR/spoken_text" ;;
                esac
                shift 2
            else
                shift
            fi
        done
        exit "${FAKE_PUB_RC:-0}"
        ;;
    logs)
        echo logs >> "$FAKE_DIR/logs_calls"
        sid="$(cat "$FAKE_DIR/sid" 2>/dev/null)"
        sed "s/<SID>/${sid:0:8}/g" "$FAKE_DIR/events" 2>/dev/null
        ;;
esac
"""

STAMP = "[tts_node-4] [INFO] [1797864037.081754619] [tts_node]: 🗣️ SpeechEvent"
QUEUED = f"2026-12-21T14:40:37.084939184Z {STAMP} queued speech_id=<SID> agent=system epoch=0 text_len=47 "
SYNTHESIZED = (
    f"2026-12-21T14:40:38.540348537Z {STAMP} synthesized speech_id=<SID> agent=system epoch=0 text_len=47 "
    "duration_ms=0 provider=minimax"
)
STARTED = f"2026-12-21T14:40:38.542719765Z {STAMP} started speech_id=<SID> agent=system epoch=0 text_len=47 duration_ms=0"
PROGRESS = f"2026-12-21T14:40:42.540952669Z {STAMP} progress speech_id=<SID> agent=system epoch=0 text_len=47 spoken_chars=20"
FINISHED = f"2026-12-21T14:40:44.091971115Z {STAMP} finished speech_id=<SID> agent=system epoch=0 text_len=47 spoken_chars=47"
REJECTED = f"2026-12-21T14:40:37.184939184Z {STAMP} rejected speech_id=<SID> agent=system epoch=0 text_len=0 reason=sink_unsupported"
CANCELLED = f"2026-12-21T14:40:40.184939184Z {STAMP} cancelled speech_id=<SID> agent=system epoch=0 text_len=47 spoken_chars=12"
# Реплика самого робота в те же секунды: чужой speech_id, в отчёт не идёт и итогом не считается.
FOREIGN = f"2026-12-21T14:40:39.000000000Z {STAMP} finished speech_id=c81281b4 agent=personality epoch=0 text_len=52 spoken_chars=52"

PHRASE = "Начинаю тест разворота. Возьмите провод питания."


@pytest.fixture()
def robot(tmp_path: Path):
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir()
    data = tmp_path / "board"
    data.mkdir()
    for name, body in (("ssh", FAKE_SSH), ("docker", FAKE_DOCKER)):
        (fake_bin / name).write_text(body, encoding="utf-8", newline="\n")
        (fake_bin / name).chmod(0o755)

    def say(*args: str, events: list[str] | None = None, **env: str) -> subprocess.CompletedProcess:
        if events is not None:
            (data / "events").write_text("".join(line + "\n" for line in events), encoding="utf-8")
        full_env = dict(os.environ, PATH=f"{fake_bin}:{os.environ['PATH']}", FAKE_DIR=str(data), **env)
        return subprocess.run(
            [BASH, str(SCRIPT), *args], stdin=subprocess.DEVNULL, capture_output=True, text=True, encoding="utf-8",
            env=full_env, timeout=60,
        )

    say.data = data
    return say


def _ssh_calls(robot) -> list[str]:
    calls = robot.data / "ssh_calls"
    return calls.read_text(encoding="utf-8").splitlines() if calls.exists() else []


def test_phrase_is_published_to_the_speech_owner_as_a_system_line_and_reported_as_heard(robot):
    result = robot(PHRASE, events=[QUEUED, SYNTHESIZED, STARTED, FOREIGN, PROGRESS, FINISHED])
    assert result.returncode == 0, result.stdout + result.stderr
    sid = (robot.data / "sid").read_text(encoding="utf-8")
    assert len(sid) == 36, sid

    # Кириллица дошла до «платы» целой — фраза ехала файлом, а не аргументом ssh.
    assert (robot.data / "spoken_text").read_text(encoding="utf-8") == PHRASE

    exec_args = (robot.data / "exec_args").read_text(encoding="utf-8").splitlines()
    assert exec_args[exec_args.index("voice-assistant") + 1:][:3] == ["/ros_scripts/ros_tool.sh", "-t", "15"]
    command = exec_args[-1]
    assert "ros2 topic pub --once /voice/speech/request rob_box_dialog_msgs/msg/SpeechRequest" in command
    for field in ('speech_id: \\"$SID\\"', "agent: system", 'text: \\"$T\\"', "interruptible: true", "commit: true"):
        assert field in command, field
    assert "/voice/stt/utterance" not in command, "фраза не должна идти в диалог"

    lines = result.stdout.splitlines()
    assert f"speech_id={sid[:8]}" in lines
    assert "  2026-12-21T14:40:37Z queued text_len=47 " in lines
    assert "  2026-12-21T14:40:38Z started text_len=47 duration_ms=0" in lines
    assert "  2026-12-21T14:40:44Z finished text_len=47 spoken_chars=47" in lines
    assert lines[-1] == "✅ прозвучало"
    assert "progress" not in result.stdout and "c81281b4" not in result.stdout


def test_phrase_file_goes_to_the_robot_first_and_is_removed_there(robot):
    result = robot(PHRASE, events=[QUEUED, STARTED, FINISHED])
    assert result.returncode == 0, result.stdout + result.stderr
    first, second = _ssh_calls(robot)
    assert first.startswith("-o BatchMode=yes -o ConnectTimeout=10 ros2@10.1.1.22 cat > /tmp/robot_say_")
    phrase_file = first.rsplit("> ", 1)[1]
    assert second == f"-o BatchMode=yes -o ConnectTimeout=10 ros2@10.1.1.22 bash -s -- voice-assistant 90 {phrase_file}"
    assert not Path(phrase_file).exists()


def test_robot_container_and_wait_can_be_set(robot):
    result = robot(PHRASE, "7", events=[QUEUED, STARTED, FINISHED], ROBOT="ros2@10.1.1.12", CONTAINER="voice-test")
    assert result.returncode == 0, result.stdout + result.stderr
    second = _ssh_calls(robot)[1]
    assert " ros2@10.1.1.12 bash -s -- voice-test 7 /tmp/robot_say_" in second
    assert "voice-test" in (robot.data / "exec_args").read_text(encoding="utf-8").splitlines()


@pytest.mark.parametrize(
    ("events", "words"),
    [
        ([QUEUED, REJECTED], ["не прозвучало: rejected", "reason=sink_unsupported"]),
        ([QUEUED, STARTED, CANCELLED], ["не прозвучало: cancelled", "spoken_chars=12"]),
    ],
    ids=["rejected", "cancelled"],
)
def test_refused_or_cancelled_line_is_not_reported_as_heard(robot, events, words):
    result = robot(PHRASE, events=events)
    assert result.returncode == 1, result.stdout + result.stderr
    for word in words:
        assert word in result.stderr, result.stderr
    assert "прозвучало" not in result.stdout


def test_silence_of_the_speech_owner_is_a_failure_after_the_wait(robot):
    result = robot(PHRASE, "2", events=[FOREIGN])
    assert result.returncode == 1, result.stdout + result.stderr
    assert "за 2 с владелец речи не ответил" in result.stderr
    assert "прозвучало" not in result.stdout


def test_line_that_started_but_did_not_finish_in_time_is_a_failure(robot):
    result = robot(PHRASE, "2", events=[QUEUED, STARTED, PROGRESS])
    assert result.returncode == 1, result.stdout + result.stderr
    assert "за 2 с реплика не закончилась" in result.stderr
    assert "started" in result.stdout and "прозвучало" not in result.stdout


def test_failed_publication_is_reported_and_the_journal_is_not_read(robot):
    result = robot(PHRASE, events=[QUEUED, STARTED, FINISHED], FAKE_PUB_RC="124")
    assert result.returncode == 2, result.stdout + result.stderr
    assert "публикация не прошла (код 124)" in result.stderr
    assert not (robot.data / "logs_calls").exists()
    assert "прозвучало" not in result.stdout


@pytest.mark.parametrize(
    "phrase",
    ["", 'Скажи "привет"', "путь C:\\tmp", "первая строка\nвторая"],
    ids=["empty", "quote", "backslash", "newline"],
)
def test_phrase_that_would_break_the_message_never_leaves_the_pc(robot, phrase):
    result = robot(phrase)
    assert result.returncode == 2, result.stdout + result.stderr
    assert "❌" in result.stderr
    assert _ssh_calls(robot) == []


def test_wait_must_be_whole_seconds(robot):
    result = robot(PHRASE, "1.5")
    assert result.returncode == 2
    assert "срок ожидания" in result.stderr
    assert _ssh_calls(robot) == []


def test_without_arguments_prints_usage(robot):
    result = robot()
    assert result.returncode == 2
    assert 'scripts/robot_dev/say.sh "<фраза>" [СРОК_С]' in result.stdout
    assert _ssh_calls(robot) == []


@pytest.mark.skipif(shutil.which("shellcheck") is None, reason="нет shellcheck")
def test_shellcheck_clean():
    result = subprocess.run(["shellcheck", "-S", "warning", str(SCRIPT)], capture_output=True, text=True)
    assert result.returncode == 0, result.stdout
