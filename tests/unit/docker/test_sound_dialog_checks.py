"""Проверки хода диалога на Sound Pi в первом испытании Lyrical — docker/sound/scripts/trial_dialog_checks.sh (#6302,
раздел 4.3 «Ход диалога»).

Робот не нужен: ``docker`` подменён на PATH. Поддельный ``docker`` отвечает из каталога с записями так, как ответила
бы плата: ``docker inspect`` — состояние контейнера и пробы здоровья, ``docker logs`` — журнал (``--since`` со временем
отбрасывает строки до старта, как настоящий) или окно действия (``--since`` с длительностью), ``docker stats`` — ЦП и
память. Строки журнала — как у робота 19–20.12.2026 (Loki), вместе с остановкой 19.12 14:39Z, где четыре узла
упали на ``pa_jack.c:820`` с кодом −6.
"""

from __future__ import annotations

import datetime as dt
import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
SCRIPT = REPO / "docker" / "sound" / "scripts" / "trial_dialog_checks.sh"
RUNBOOK = REPO / "docs" / "runbooks" / "lyrical-first-trial.md"

BASH = shutil.which("bash")
pytestmark = pytest.mark.skipif(BASH is None or os.name == "nt", reason="нужен bash Linux")

IMAGE = "192.168.2.122:5000/krikz/rob_box:voice-assistant-lyrical-test-0f996a7"
NODES = (
    "audio_node",
    "led_node",
    "dialog_node",
    "tts_node",
    "stt_node",
    "sound_node",
    "command_node",
    "speaker_id_node",
    "mcp_server",
    "face_sightings_node",
)
#: Слова людей и аргументы: ни одно не должно попасть в вывод.
SECRETS = ("секретная фраза человека", "секрет из чата", "секрет аргумента", "секрет исключения")

FAKE_DOCKER = r"""#!/bin/bash
# Ответы платы — из $FAKE_DIR (см. test_sound_dialog_checks.py). Читает stdin, если он есть: скрипт, пришедший через
# `bash -s`, не должен отдать docker своё продолжение.
[ -t 0 ] || cat >/dev/null
case "$1" in
    inspect)
        case "$3" in
            *.Log*) cat "$FAKE_DIR/probe" 2>/dev/null ;;
            *) [ -f "$FAKE_DIR/state" ] || exit 1; cat "$FAKE_DIR/state" ;;
        esac
        ;;
    logs)
        stamps=0
        since=""
        shift
        while [ $# -gt 1 ]; do
            case "$1" in
                --timestamps) stamps=1; shift ;;
                --since) since="$2"; shift 2 ;;
                *) shift ;;
            esac
        done
        if [[ "$since" =~ ^[0-9]+[smh]$ ]]; then
            source_file="$FAKE_DIR/window"
        elif [[ -z "$since" || "$since" =~ ^[0-9]{4}- ]]; then
            source_file="$FAKE_DIR/journal"
        else
            echo "invalid value for \"since\": failed to parse value as time or duration: \"$since\"" >&2
            exit 1
        fi
        awk -v since="$since" -v stamps="$stamps" '
            since ~ /[smh]$/ || $1 >= since {
                if (!stamps) sub(/^[^ ]+ /, "")
                print
            }' "$source_file"
        ;;
    stats)
        cat "$FAKE_DIR/stats"
        ;;
esac
"""


def _stamp(seconds_ago: float) -> str:
    moment = dt.datetime.now(dt.timezone.utc) - dt.timedelta(seconds=seconds_ago)
    return moment.strftime("%Y-%m-%dT%H:%M:%S.%f") + "000Z"


def _started_lines() -> list[str]:
    return [
        f"[INFO] [{name}-{number}]: process started with pid [{100 + 2 * number}]"
        for number, name in enumerate(NODES, 1)
    ]


STARTUP = [
    "[speaker_id_node-8] [INFO] [1797739776.441074981] [speaker_id_node]: 🎙️ speaker_id_node ready",
    "[dialog_node-3] [INFO] [1797739780.519616401] [dialog_node]: 🔐 /mcp/execute: аутентификация включена "
    "(секрет: file /data/.mcp_token)",
    "[dialog_node-3] [INFO] [1797739780.854419443] [dialog_node]: ✅ dialog_node v2: personality, "
    "wake=['роб бокс', 'роббокс', 'робокос']…, e2e=off",
    "[audio_node-1] [INFO] [1797739781.385615101] [audio_node]: ▶ Захват аудио запущен",
    "[tts_node-4] [INFO] [1797739781.473329932] [tts_node]: 🎙️ [issue 1229] TTS provider_state → 'minimax' "
    "(voice: English_Jovialman, reason: voice_changed)",
    "[tts_node-4] [INFO] [1797739781.478709198] [tts_node]: 🎙️ [issue 1229] TTS provider_state → 'minimax' "
    "(voice: English_Jovialman, reason: startup)",
]
#: Прошлый запуск того же контейнера и его остановка (`docker restart` 19.12 14:39Z): до StartedAt.
PREVIOUS_RUN = _started_lines() + [
    "[WARNING] [launch]: user interrupted with ctrl-c (SIGINT)",
    "[sound_node-6] python3: src/hostapi/jack/pa_jack.c:820: Terminate: Assertion `err == 0' failed.",
    "[ERROR] [sound_node-6]: process has died [pid 114, exit code -6, cmd '/ws/install/rob_box_voice/lib/"
    "rob_box_voice/sound_node --ros-args']",
    "[ERROR] [tts_node-4]: process has died [pid 110, exit code -6, cmd '/ws/install/rob_box_voice/lib/"
    "rob_box_voice/tts_node --ros-args']",
    "[INFO] [dialog_node-3]: process has finished cleanly [pid 108]",
]


def _speech(kind: str, speech_id: str, text_len: int, tail: str = "", agent: str = "personality") -> str:
    return (
        f"[tts_node-4] [INFO] [1797755691.583962904] [tts_node]: 🗣️ SpeechEvent {kind} speech_id={speech_id} "
        f"agent={agent} epoch=0 text_len={text_len} {tail}"
    )


def _turn(status: str = "finished", stage: str = "done", calls: int = 1, reason: str = "-") -> str:
    return (
        f"[dialog_node-3] [INFO] [1797755691.584920014] [dialog_node]: 📊 [turn] turn_id=ddd3a697bba1 epoch=0 "
        f"agent=personality stage={stage} status={status} latency_ms=2000 llm_calls={calls} "
        f"llm_provider=deepseek tokens=12531 reason={reason}"
    )


STT = f"[dialog_node-3] [INFO] [1797755689.575989503] [dialog_node]: 🎤 STT: {SECRETS[0]}"
CHAT_STT = f"[dialog_node-3] [INFO] [1797755201.355985817] [dialog_node]: 🎤 STT: [TG:495039871] {SECRETS[1]}"
NOT_ADDRESSED = (
    "[dialog_node-3] [INFO] [1797755201.356937870] [dialog_node]: 💬 [tg-agent] telegram:495039871 "
    "decision=NotAddressed reason=coordinator"
)
#: «Роббокс, привет»: STT → ход → реплика (queued → synthesized → started → progress → finished), секунды назад.
HELLO = [
    (40, STT),
    (39, _speech("queued", "01af77b0", 68)),
    (38, _turn()),
    (37, _speech("synthesized", "01af77b0", 68, "duration_ms=0 provider=minimax")),
    (37, _speech("started", "01af77b0", 68, "duration_ms=0")),
    (35, _speech("progress", "01af77b0", 68, "spoken_chars=12")),
    (30, _speech("finished", "01af77b0", 68, "spoken_chars=68")),
]
MCP = "[mcp_server-9] [INFO] [1797676026.252518804] [mcp_server]: "
#: «Роббокс, который час?»: запрос тула → результат → ход с двумя вызовами модели.
TIME = [
    (60, STT),
    (59, MCP + f"📥 Запрос выполнения: get_current_time с параметрами {{'note': '{SECRETS[2]}'}}"),
    (59, MCP + "📤 Публикую результат для get_current_time (request_id: d0d3a154)"),
    (59, MCP + "✅ Результат опубликован на /mcp/result"),
    (59, MCP + "✅ Инструмент get_current_time выполнен успешно"),
    (57, _turn(calls=2)),
    (56, _speech("synthesized", "62f3b1cb", 32, "duration_ms=0 provider=minimax")),
    (56, _speech("started", "62f3b1cb", 32, "duration_ms=0")),
    (50, _speech("finished", "62f3b1cb", 32, "spoken_chars=32")),
]
CHAT_TURN = (
    "[dialog_node-3] [INFO] [1797676027.105507198] [dialog_node]: 💬 [tg-agent] telegram:1 turn=51e8684ddb8a "
    "stage=done status=finished reason=- llm_calls=2 provider=deepseek"
)


@pytest.fixture()
def board(tmp_path: Path):
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir()
    data = tmp_path / "board"
    data.mkdir()
    (fake_bin / "docker").write_text(FAKE_DOCKER, encoding="utf-8")
    (fake_bin / "docker").chmod(0o755)

    def state(*, status="running", health="healthy", age_s=3600, restarts=0, image=IMAGE):
        (data / "state").write_text(f"{status}|{health}|{_stamp(age_s)}|{restarts}|{image}\n", encoding="utf-8")
        state.age_s = age_s

    def journal(lines: list[str] | None = None, *, extra: list[str] = (), previous: list[str] = PREVIOUS_RUN):
        lines = _started_lines() + STARTUP if lines is None else lines
        start = state.age_s
        rows = [f"{_stamp(start + 60)} {line}" for line in previous]
        rows += [f"{_stamp(start - 1 - index * 0.001)} {line}" for index, line in enumerate([*lines, *extra])]
        (data / "journal").write_text("\n".join(rows) + "\n", encoding="utf-8")

    def window(events: list[tuple[float, str]]):
        rows = [f"{_stamp(ago)} {line}" for ago, line in events]
        (data / "window").write_text("\n".join(rows) + "\n", encoding="utf-8")

    def stats(line: str = "46.12%|1.77GiB / 5GiB"):
        (data / "stats").write_text(line + "\n", encoding="utf-8")

    state()
    journal()
    window([])
    stats()
    (data / "probe").write_text("0 \n1 [healthcheck_audio] FAIL: heartbeat старше 31s (порог 15s)\n", encoding="utf-8")

    def run(*args: str, via_stdin: bool = False) -> subprocess.CompletedProcess:
        env = dict(os.environ, PATH=f"{fake_bin}:{os.environ['PATH']}", FAKE_DIR=str(data))
        if via_stdin:
            return subprocess.run(
                [BASH, "-s", "--", *args],
                input=SCRIPT.read_text(encoding="utf-8"),
                capture_output=True,
                text=True,
                env=env,
                timeout=60,
            )
        return subprocess.run(
            [BASH, str(SCRIPT), *args], stdin=subprocess.DEVNULL, capture_output=True, text=True, env=env, timeout=60
        )

    run.state = state
    run.journal = journal
    run.window = window
    run.stats = stats
    return run


VERDICT = re.compile(r"^\[(\d+)\] .*?: (PASS|WARN|FAIL|INFO) — ")


def verdicts(result: subprocess.CompletedProcess) -> dict[str, str]:
    found: dict[str, str] = {}
    for line in result.stdout.splitlines():
        match = VERDICT.match(line)
        if match:
            found.setdefault(match.group(1), match.group(2))
    return found


def row(result: subprocess.CompletedProcess, number: int) -> str:
    return next(line for line in result.stdout.splitlines() if line.startswith(f"[{number}] "))


def test_ready_board_passes_rows_1_to_4_and_8(board):
    result = board()
    assert result.returncode == 0, result.stdout + result.stderr
    assert verdicts(result) == {"1": "PASS", "2": "PASS", "3": "PASS", "4": "PASS", "8": "PASS"}, result.stdout
    assert "10 стартов по одному разу, смертей 0" in row(result, 2)
    assert "voice-assistant-lyrical-test-0f996a7" in row(result, 1)
    assert "ЦП 46.12 % одного ядра, память 1.77GiB / 5GiB" in row(result, 8)
    assert "итог: FAIL 0" in result.stdout


def test_script_read_from_stdin_is_not_eaten_by_docker(board):
    """`ssh … 'bash -s -- --since 2m' < trial_dialog_checks.sh`: поддельный docker читает stdin — строки всё равно есть."""
    board.window(HELLO)
    result = board("--since", "2m", via_stdin=True)
    assert sorted(verdicts(result), key=int) == [str(number) for number in range(1, 10)], result.stdout
    assert result.returncode == 0, result.stdout + result.stderr


def test_previous_run_and_its_stop_are_not_counted(board):
    """Журнал после `docker restart` хранит прошлый запуск и смерти его остановки — строка 2 считает с StartedAt."""
    board.journal(previous=PREVIOUS_RUN + PREVIOUS_RUN)
    assert verdicts(board())["2"] == "PASS"


@pytest.mark.parametrize(
    ("extra", "expected"),
    [
        (["[ERROR] [tts_node-4]: process has died [pid 118, exit code -6, cmd 'tts_node']"], "tts_node(-6)"),
        (["[INFO] [stt_node-5]: process has finished cleanly [pid 112]"], "вышли сами: stt_node"),
        (["[INFO] [tts_node-11]: process started with pid [140]"], "стартов 11, ждём 10; повторно: tts_node"),
    ],
)
def test_node_death_exit_or_respawn_after_start_fails_row_2(board, extra, expected):
    board.journal(extra=extra)
    result = board()
    assert verdicts(result)["2"] == "FAIL" and expected in row(result, 2), result.stdout
    assert result.returncode == 1


def test_rotated_journal_of_old_container_only_warns(board):
    board.state(age_s=4 * 3600)
    board.journal(lines=STARTUP)
    assert verdicts(board())["2"] == "WARN"


@pytest.mark.parametrize(
    ("health", "age_s", "expected"),
    [("unhealthy", 600, "FAIL"), ("starting", 60, "WARN"), ("starting", 180, "FAIL")],
)
def test_health_row_1(board, health, age_s, expected):
    board.state(health=health, age_s=age_s)
    board.journal()
    result = board()
    assert verdicts(result)["1"] == expected, result.stdout
    if expected == "FAIL":
        assert "heartbeat старше 31s" in row(result, 1)


def test_stopped_container_fails_once_and_stops(board):
    board.state(status="exited")
    result = board("--since", "2m")
    assert verdicts(result) == {"1": "FAIL"}, result.stdout
    assert "контейнер exited" in row(result, 1) and result.returncode == 1


def test_traceback_names_node_file_and_class_but_not_message(board):
    board.journal(
        extra=[
            "[dialog_node-3] Traceback (most recent call last):",
            '[dialog_node-3]   File "/ws/install/rob_box_dialog/lib/python3.14/site-packages/rob_box_dialog/turn.py", '
            "line 3811, in run",
            "[dialog_node-3]     await self._turn(turn)",
            f"[dialog_node-3] ValueError: {SECRETS[3]}",
        ]
    )
    result = board()
    assert verdicts(result)["3"] == "FAIL"
    assert "1: dialog_node turn.py:3811 ValueError" in row(result, 3), result.stdout
    assert SECRETS[3] not in result.stdout


@pytest.mark.parametrize(
    ("drop", "age_s", "expected"),
    [("speaker_id_node ready", 3600, "FAIL"), ("speaker_id_node ready", 60, "WARN"), ("reason: startup", 3600, "FAIL")],
)
def test_missing_startup_line_row_4(board, drop, age_s, expected):
    board.state(age_s=age_s)
    board.journal(lines=_started_lines() + [line for line in STARTUP if drop not in line])
    assert verdicts(board())["4"] == expected


def test_unavailable_provider_fails_and_startup_on_yandex_warns(board):
    board.journal(
        extra=[
            "[dialog_node-3] [ERROR] [1.0] [dialog_node]: [assembly] llm: provider 'deepseek' "
            "unavailable: DEEPSEEK_API_KEY не задан"
        ]
    )
    result = board()
    assert verdicts(result)["4"] == "FAIL" and "llm:deepseek" in row(result, 4), result.stdout
    board.journal(lines=_started_lines() + [line.replace("'minimax'", "'yandex'") for line in STARTUP])
    assert verdicts(board())["4"] == "WARN"


@pytest.mark.parametrize(
    ("stats", "age_s", "extra", "expected"),
    [
        ("312.5%|4.5GiB / 5GiB", 3600, [], "FAIL"),
        ("35.0%|3.1GiB / 5GiB", 3600, [], "WARN"),
        ("95.0%|1.2GiB / 5GiB", 3600, [], "WARN"),
        ("95.0%|1.2GiB / 5GiB", 120, [], "INFO"),
        (
            "20.0%|900MiB / 5GiB",
            3600,
            ["[ERROR] [stt_node-5]: process has died [pid 9, exit code -9, cmd 'x']"],
            "FAIL",
        ),
    ],
)
def test_memory_and_cpu_row_8(board, stats, age_s, extra, expected):
    board.state(age_s=age_s)
    board.journal(extra=extra)
    board.stats(stats)
    assert verdicts(board())["8"] == expected


def test_hello_window_passes_rows_5_and_7(board):
    board.window([(70, CHAT_STT), (70, NOT_ADDRESSED), *HELLO])
    result = board("--since", "2m")
    found = verdicts(result)
    assert result.returncode == 0, result.stdout + result.stderr
    assert (found["5"], found["6"], found["7"], found["9"]) == ("PASS", "INFO", "PASS", "INFO"), result.stdout
    assert "STT 1 → ходов Личности 1 (finished 1, deepseek, 2000 мс) → реплик 1, finished 1" in row(result, 5)
    assert "от фразы до речи ≈ 3.0 с (последний ход)" in row(result, 5)
    assert "synthesized: minimax×1" in row(result, 7)
    assert "сообщений агентам, не роботу: 1" in row(result, 9)


def test_window_never_prints_what_people_said_or_tool_arguments(board):
    board.window([(70, CHAT_STT), (70, NOT_ADDRESSED), *TIME, *HELLO, (20, CHAT_TURN)])
    result = board("--since", "2m")
    for secret in SECRETS:
        assert secret not in result.stdout + result.stderr
    assert "495039871" not in result.stdout


def test_time_question_passes_row_6(board):
    board.window(TIME)
    result = board("--since", "2m")
    assert verdicts(result)["6"] == "PASS", result.stdout
    assert "выполнен успешно: get_current_time; ход llm_calls=2" in row(result, 6)


@pytest.mark.parametrize(
    ("drop", "add", "expected"),
    [
        ("выполнен успешно", [], "запрос без исхода: get_current_time"),
        (
            "выполнен успешно",
            [MCP + "❌ Инструмент get_current_time завершился с ошибкой: секрет исключения"],
            "get_current_time не выполнен",
        ),
        (
            "",
            [MCP + "🚫 Отклонён неаутентифицированный /mcp/execute 'get_current_time': bad signature"],
            "отклонено без подписи: 1",
        ),
    ],
)
def test_tool_without_answer_or_signature_fails_row_6(board, drop, add, expected):
    events = [(ago, line) for ago, line in TIME if not drop or drop not in line]
    board.window(events + [(58, line) for line in add])
    result = board("--since", "2m")
    assert verdicts(result)["6"] == "FAIL" and expected in row(result, 6), result.stdout


@pytest.mark.parametrize(
    ("events", "expected"),
    [
        ([(40, STT), (30, _turn(status="failed", stage="failed", reason="deadline"))], "ход не кончился ответом"),
        (
            [(40, STT), (38, _turn()), (37, _speech("rejected", "01af77b0", 68, "spoken_chars=0 reason=error"))],
            "rejected 1",
        ),
        (
            [(40, STT), (38, _turn()), (30, _speech("synthesized", "01af77b0", 68, "provider=minimax"))],
            "synthesized без started дольше 5 с: 1",
        ),
        ([(90, STT), (88, _turn()), (87, _speech("started", "01af77b0", 68))], "started без конца дольше 30 с: 1"),
        ([(40, STT), (38, _turn())], "ход finished, а речи нет"),
    ],
)
def test_broken_voice_turn_fails_row_5(board, events, expected):
    board.window(events)
    result = board("--since", "2m")
    assert verdicts(result)["5"] == "FAIL" and expected in row(result, 5), result.stdout


@pytest.mark.parametrize(
    ("events", "expected"),
    [
        ([], "INFO"),
        ([(40, STT)], "WARN"),
        ([(40, STT), (38, _turn(stage="addressed"))], "WARN"),
        ([(40, STT), (38, _turn()), (5, _speech("started", "01af77b0", 68))], "WARN"),
    ],
)
def test_quiet_or_unfinished_window_row_5(board, events, expected):
    board.window(events)
    assert verdicts(board("--since", "2m"))["5"] == expected


def test_provider_dead_by_code_fails_row_7_network_only_warns(board):
    dead = "[tts_node-4] [WARN] [1797677740.633301225] [tts_node]: 💀 minimax помечен мёртвым на 30s ({kind}: {text})"
    yandex = [(ago, line.replace("provider=minimax", "provider=yandex")) for ago, line in HELLO]
    board.window([(41, dead.format(kind="NoFirstAudio", text="MiniMax stream: нет звука")), *yandex])
    result = board("--since", "2m")
    assert verdicts(result)["7"] == "WARN" and "minimax:NoFirstAudio×1" in row(result, 7), result.stdout
    board.window([(41, dead.format(kind="TypeError", text=SECRETS[3])), *yandex])
    result = board("--since", "2m")
    assert verdicts(result)["7"] == "FAIL" and SECRETS[3] not in result.stdout


@pytest.mark.parametrize(
    ("line", "expected"),
    [
        (CHAT_TURN, "PASS"),
        (
            CHAT_TURN.replace("stage=done status=finished reason=-", "stage=timeout status=timeout reason=deadline"),
            "FAIL",
        ),
        (
            CHAT_TURN.replace("status=finished reason=-", "status=done reason=query_fallback:single_action_class"),
            "WARN",
        ),
        (
            "[dialog_node-3] [INFO] [1.0] [dialog_node]: 💬 [tg-agent] telegram:1 ход упал: RuntimeError: секрет из чата",
            "FAIL",
        ),
    ],
)
def test_chat_turn_row_9(board, line, expected):
    board.window([(30, CHAT_STT), (20, line)])
    result = board("--since", "2m")
    assert verdicts(result)["9"] == expected, result.stdout
    assert SECRETS[1] not in result.stdout


def test_bad_since_value_fails_and_keeps_ready_rows(board):
    result = board("--since", "вчера")
    found = verdicts(result)
    assert found["5"] == "FAIL" and "docker logs --since вчера" in row(result, 5), result.stdout
    assert {found[number] for number in ("1", "2", "3", "4", "8")} == {"PASS"}
    assert "9" not in found


def test_runbook_points_to_the_script_and_reads_tools_from_the_journal():
    text = RUNBOOK.read_text(encoding="utf-8")
    section = text[text.index("#### Ход диалога (Баюн)") : text.index("### 4.4.")]
    assert "docker/sound/scripts/trial_dialog_checks.sh" in section
    assert "--since 2m" in section
    # stage=executing — стадия темы /dialog/turn_event, в журнал не пишется: пункт 6 смотрит строки mcp_server.
    assert "stage=executing" not in section
    assert "📥 Запрос выполнения: get_current_time" in section


def test_code_turn_and_start_greeting_do_not_skew_the_voice_row(board):
    """Робот 20.12 13:38–13:40Z: приветствие старта до фразы и ход кодом («не узнаю по голосу», ``llm_provider=-``)
    — строка 5 не ругает модель и меряет речь от последнего хода, а не от первой STT."""
    greeting = [
        (60, _speech("synthesized", "bf945668", 47, "duration_ms=0 provider=minimax")),
        (60, _speech("started", "bf945668", 47, "duration_ms=0")),
        (55, _speech("finished", "bf945668", 47, "spoken_chars=47")),
    ]
    code_turn = _turn().replace("llm_calls=1 llm_provider=deepseek", "llm_calls=0 llm_provider=-")
    board.window([(62, STT), *greeting, (50, STT), (50, code_turn), *HELLO])
    result = board("--since", "2m")
    assert verdicts(result)["5"] == "PASS", result.stdout
    assert "(finished 2, deepseek, 2000 мс)" in row(result, 5)
    assert "от фразы до речи ≈ 3.0 с (последний ход)" in row(result, 5)
