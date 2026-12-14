"""Отметка тихого старта (#5725): ``scripts/deploy/quiet_start_marker.sh``.

Что защищает. Деплой с ключом ``quiet_start_minutes`` обещает узлам голоса файл ``/data/quiet_start.json`` с двумя
полями, по которым они решают, молчать ли на старте: ``until_epoch`` и ``boot_id``. Скрипт пишет файл на Sound Pi
до остановки контейнеров. Каталог данных там принадлежит root, поэтому путей записи три: работающий контейнер,
прямая запись, sudo. Отказ записи деплой не останавливает, но в отчёте виден.

Приветствие при старте - требование владельца (14.12.2026): по фразе видно и слышно, что робот загрузился. Отметку
ставят только по его слову о тишине, поэтому ``check`` не пропускает запрос отметки, если причина запуска владельца
не называет. 14.12.2026 тихую выкатку едва не запустили ради проверки ключа.

Тесты исполняют настоящий скрипт через bash. ``docker`` и ``sudo`` - подставные, в PATH; время и boot_id заданы
окружением. Плата и сеть не нужны.
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "scripts" / "deploy" / "quiet_start_marker.sh"

pytestmark = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

NOW = 1_797_250_200  # 2026-12-14T12:10:00Z
BOOT = "b2cecf69-0000-4000-8000-000000000001"
MARKER = "quiet_start.json"
OWNER_WORD = "владелец 14.12 10:50 МСК: с 12:00 до моего слова робот молчит"

# Подставной docker: «работают» контейнеры из FAKE_RUNNING; exec исполняет команду, подменив /data на каталог теста.
FAKE_DOCKER = r"""#!/usr/bin/env bash
echo "docker $*" >> "$FAKE_LOG"
case "$1" in
    inspect)
        name="${@: -1}"
        case " ${FAKE_RUNNING:-} " in *" $name "*) echo true ;; *) echo false ;; esac
        ;;
    exec)
        name="$3"
        case " ${FAKE_EXEC_BROKEN:-} " in *" $name "*) exit 126 ;; esac
        command="${@: -1}"
        sh -c "${command//\/data\//$FAKE_DATA_DIR/}"
        ;;
    *)
        exit 64
        ;;
esac
"""

# Подставной sudo: понимает только «install -m 0644 <откуда> <куда>». С -S читает пароль из stdin и пишет его в журнал.
FAKE_SUDO = r"""#!/usr/bin/env bash
echo "sudo $*" >> "$FAKE_LOG"
if [ "${FAKE_SUDO_OK:-0}" != "1" ]; then
    echo "sudo: a password is required" >&2
    exit 1
fi
if [ "$1" = "-S" ]; then
    IFS= read -r password
    echo "sudo-password $password" >> "$FAKE_LOG"
fi
while [ "$#" -gt 0 ] && [ "$1" != "install" ]; do shift; done
[ "$#" -eq 5 ] || exit 64
cp "$4" "$5"
"""


class Board:
    """Каталог данных голоса, подставные docker и sudo, журнал их вызовов."""

    def __init__(self, root: Path) -> None:
        self.root = root
        self.data = root / "voice"
        self.data.mkdir()
        self.bin = root / "bin"
        self.bin.mkdir()
        for name, body in (("docker", FAKE_DOCKER), ("sudo", FAKE_SUDO)):
            (self.bin / name).write_bytes(body.encode("utf-8"))
            (self.bin / name).chmod(0o755)
        self.log = root / "calls.log"
        self.log.write_text("", encoding="utf-8")
        self.boot_file = root / "boot_id"
        self.boot_file.write_text(BOOT + "\n", encoding="utf-8")
        self.marker = self.data / MARKER

    def run(self, *arguments: str, stdin: str | None = None, **env: str) -> subprocess.CompletedProcess:
        full_env = {
            "PATH": f"{self.bin}{os.pathsep}{os.environ.get('PATH', '/usr/bin:/bin')}",
            "QUIET_START_DIR": str(self.data),
            "QUIET_START_NOW": str(NOW),
            "QUIET_START_BOOT_ID_FILE": str(self.boot_file),
            "FAKE_LOG": str(self.log),
            "FAKE_DATA_DIR": str(self.data),
            **env,
        }
        return subprocess.run(
            ["bash", str(SCRIPT), *arguments],
            input=stdin,
            env=full_env,
            cwd=self.root,
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=60,
        )

    def calls(self) -> list[str]:
        return self.log.read_text(encoding="utf-8").splitlines()

    def stored(self) -> dict:
        return json.loads(self.marker.read_text(encoding="utf-8"))

    def block_direct_write(self) -> None:
        """Прямая запись отказывает и у root: на месте временного файла стоит каталог."""
        (self.data / f"{MARKER}.tmp").mkdir()


@pytest.fixture
def board(tmp_path: Path) -> Board:
    return Board(tmp_path)


def result_of(done: subprocess.CompletedProcess, key: str = "QUIET_START_RESULT") -> str:
    values = [line.split("=", 1)[1] for line in done.stdout.splitlines() if line.startswith(f"{key}=")]
    assert len(values) == 1, f"строк {key}: {len(values)}\n{done.stdout}{done.stderr}"
    return values[0]


@pytest.mark.parametrize("minutes", ["0", ""])
def test_zero_or_empty_minutes_puts_no_marker_and_calls_nothing(board: Board, minutes: str) -> None:
    done = board.run("set", QUIET_START_MINUTES=minutes, FAKE_RUNNING="voice-assistant")

    assert done.returncode == 0, done.stderr
    assert result_of(done) == "off"
    assert not board.marker.exists()
    assert board.calls() == []


def test_zero_minutes_leaves_an_existing_marker_alone(board: Board) -> None:
    board.marker.write_text('{"until_epoch": 1, "boot_id": "x"}', encoding="utf-8")

    done = board.run("set", QUIET_START_MINUTES="0", FAKE_RUNNING="voice-assistant")

    assert result_of(done) == "off"
    assert board.stored() == {"until_epoch": 1, "boot_id": "x"}


@pytest.mark.parametrize("minutes", ["abc", "-5", "1.5", "241", "99999", "007", "5; touch pwned", " 5"])
def test_bad_minutes_are_refused_before_anything_is_touched(board: Board, minutes: str) -> None:
    done = board.run("set", QUIET_START_MINUTES=minutes, FAKE_RUNNING="voice-assistant")

    assert done.returncode == 2, done.stdout + done.stderr
    assert "QUIET_START_RESULT" not in done.stdout
    assert not board.marker.exists()
    assert board.calls() == []
    assert not (board.root / "pwned").exists()


def test_marker_goes_through_the_running_voice_container(board: Board) -> None:
    done = board.run(
        "set",
        QUIET_START_MINUTES="20",
        QUIET_START_SET_BY="vector2",
        QUIET_START_REASON="созвон владельца",
        QUIET_START_RUN_ID="49168745207",
        FAKE_RUNNING="voice-assistant avatar-supervisor",
    )

    assert done.returncode == 0, done.stderr
    assert result_of(done) == "set"
    assert result_of(done, "QUIET_START_UNTIL_EPOCH") == str(NOW + 20 * 60), "срок - отдельной строкой для шагов деплоя"
    assert board.stored() == {
        "until_epoch": NOW + 20 * 60,
        "boot_id": BOOT,
        "until_utc": "2026-12-14T12:30:00Z",
        "set_at_utc": "2026-12-14T12:10:00Z",
        "minutes": 20,
        "set_by": "vector2",
        "reason": "созвон владельца",
        "run_id": "49168745207",
    }
    text = result_of(done, "QUIET_START_TEXT")
    assert text == (
        "Тихий старт: до 2026-12-14T12:30:00Z (20 мин), поставил vector2, причина: созвон владельца; "
        "записано через: контейнер voice-assistant"
    )
    assert [call.split()[1] for call in board.calls()] == ["inspect", "exec"], board.calls()
    assert not (board.data / f"{MARKER}.tmp").exists(), "временный файл переименован, а не оставлен"


def test_reader_contract_two_fields_decide(board: Board) -> None:
    """Узлам голоса обещаны ``until_epoch`` (число секунд UTC) и ``boot_id`` (строка), см. #5725."""
    board.run("set", QUIET_START_MINUTES="240", FAKE_RUNNING="voice-assistant")

    stored = board.stored()
    assert type(stored["until_epoch"]) is int and stored["until_epoch"] == NOW + 240 * 60
    assert stored["boot_id"] == BOOT
    assert stored["set_by"] == "unknown", "кто поставил - не пусто и без подстановок"


def test_stopped_first_container_hands_over_to_the_second(board: Board) -> None:
    done = board.run("set", QUIET_START_MINUTES="10", FAKE_RUNNING="avatar-supervisor")

    assert result_of(done) == "set"
    assert result_of(done, "QUIET_START_TEXT").endswith("записано через: контейнер avatar-supervisor")
    assert [call.split()[1:3] for call in board.calls() if " exec " in call] == [["exec", "-i"]]
    assert board.stored()["until_epoch"] == NOW + 600


def test_failed_exec_hands_over_to_the_second_container(board: Board) -> None:
    done = board.run(
        "set",
        QUIET_START_MINUTES="10",
        FAKE_RUNNING="voice-assistant avatar-supervisor",
        FAKE_EXEC_BROKEN="voice-assistant",
    )

    assert result_of(done, "QUIET_START_TEXT").endswith("записано через: контейнер avatar-supervisor")
    assert board.stored()["minutes"] == 10


def test_direct_write_when_no_container_runs(board: Board) -> None:
    done = board.run("set", QUIET_START_MINUTES="5", FAKE_RUNNING="")

    assert result_of(done) == "set"
    assert result_of(done, "QUIET_START_TEXT").endswith("записано через: прямая запись")
    assert board.stored()["until_utc"] == "2026-12-14T12:15:00Z"
    assert not any(call.startswith("sudo") for call in board.calls())


def test_sudo_is_the_last_way_and_gets_the_password_on_stdin(board: Board) -> None:
    board.block_direct_write()

    done = board.run("set", QUIET_START_MINUTES="5", FAKE_RUNNING="", FAKE_SUDO_OK="1", SUDO_PASSWORD="s3cret")

    assert result_of(done) == "set", done.stdout + done.stderr
    assert result_of(done, "QUIET_START_TEXT").endswith("записано через: sudo")
    assert board.stored()["boot_id"] == BOOT
    calls = board.calls()
    assert "sudo-password s3cret" in calls
    assert not any("s3cret" in call for call in calls if call.startswith("sudo -")), "пароль не в аргументах sudo"
    assert "s3cret" not in done.stdout + done.stderr


def test_sudo_without_password_is_non_interactive(board: Board) -> None:
    board.block_direct_write()

    done = board.run("set", QUIET_START_MINUTES="5", FAKE_RUNNING="", FAKE_SUDO_OK="1")

    assert result_of(done) == "set"
    assert [call.split()[1] for call in board.calls() if call.startswith("sudo -")] == ["-n"]


def test_when_every_way_fails_the_deploy_goes_on_and_the_report_says_so(board: Board) -> None:
    board.block_direct_write()

    done = board.run("set", QUIET_START_MINUTES="5", FAKE_RUNNING="", FAKE_SUDO_OK="0")

    assert done.returncode == 0, "отказ отметки не останавливает деплой"
    assert result_of(done) == "not_set"
    assert "QUIET_START_UNTIL_EPOCH" not in done.stdout
    assert result_of(done, "QUIET_START_TEXT").startswith("Тихий старт НЕ поставлен: ")
    assert not board.marker.exists()


def test_unreadable_boot_id_means_no_marker(board: Board) -> None:
    board.boot_file.unlink()

    done = board.run("set", QUIET_START_MINUTES="5", FAKE_RUNNING="voice-assistant")

    assert done.returncode == 0
    assert result_of(done) == "not_set"
    assert "boot_id" in result_of(done, "QUIET_START_TEXT")
    assert not board.marker.exists()
    assert board.calls() == []


def test_values_from_stdin_stay_data(board: Board) -> None:
    """Причина - свободный текст из формы запуска: кавычки и точки с запятой в команду не попадают."""
    reason = "созвон'; touch pwned; echo \"$(touch pwned2)\" `touch pwned3`"

    done = board.run("set", "--stdin", stdin=f"15\nvector2\n{reason}\n777\n", FAKE_RUNNING="voice-assistant")

    assert result_of(done) == "set", done.stdout + done.stderr
    stored = board.stored()
    assert stored["reason"] == reason
    assert (stored["minutes"], stored["set_by"], stored["run_id"]) == (15, "vector2", "777")
    assert sorted(path.name for path in board.root.iterdir() if path.name.startswith("pwned")) == []


def test_stdin_values_win_over_environment(board: Board) -> None:
    done = board.run(
        "set", "--stdin", stdin="0\nкто-то\nпричина\n1\n", QUIET_START_MINUTES="30", FAKE_RUNNING="voice-assistant"
    )

    assert result_of(done) == "off"
    assert not board.marker.exists()


def test_long_text_is_cut_by_characters_and_stays_one_line(board: Board) -> None:
    reason = "длинная причина\tс табуляцией и   пробелами " + "ё" * 300

    done = board.run(
        "set",
        QUIET_START_MINUTES="5",
        QUIET_START_SET_BY="  vector2\r\n",
        QUIET_START_REASON=reason,
        FAKE_RUNNING="voice-assistant",
    )

    stored = board.stored()
    assert stored["set_by"] == "vector2"
    assert len(stored["reason"]) == 160
    assert stored["reason"].startswith("длинная причина с табуляцией и пробелами ёёё")
    assert len(result_of(done, "QUIET_START_TEXT").splitlines()) == 1


def test_new_marker_replaces_the_old_one(board: Board) -> None:
    board.marker.write_text('{"until_epoch": 1, "boot_id": "old"}', encoding="utf-8")

    board.run("set", QUIET_START_MINUTES="7", FAKE_RUNNING="voice-assistant")

    assert board.stored()["boot_id"] == BOOT
    assert sorted(path.name for path in board.data.iterdir()) == [MARKER]


def test_unknown_mode_and_extra_argument_are_usage_errors(board: Board) -> None:
    assert board.run().returncode == 2
    assert board.run("drop").returncode == 2
    assert board.run("set", "--now", QUIET_START_MINUTES="5").returncode == 2
    assert not board.marker.exists()


@pytest.mark.parametrize("minutes, code", [("", 0), ("0", 0), ("1", 0), ("240", 0), ("241", 2), ("x", 2), ("05", 2)])
def test_check_validates_the_key(board: Board, minutes: str, code: int) -> None:
    """Деплой зовёт ``check`` до первого шага на роботе: неверный ключ останавливает его, пока стек цел."""
    done = board.run(
        "check", QUIET_START_MINUTES=minutes, QUIET_START_REASON=OWNER_WORD, FAKE_RUNNING="voice-assistant"
    )

    assert done.returncode == code, done.stdout + done.stderr
    assert ("QUIET_START_CHECK=ok" in done.stdout) is (code == 0)
    assert board.calls() == []
    assert not board.marker.exists()


@pytest.mark.parametrize("reason", [None, "", "   ", "живая проверка #5725", "ночь, рядом с роботом никого нет"])
def test_check_refuses_a_quiet_start_the_owner_did_not_ask_for(board: Board, reason: str | None) -> None:
    """Робот при старте здоровается по требованию владельца: без его слова о тишине отметку не запросить."""
    env = {} if reason is None else {"QUIET_START_REASON": reason}

    done = board.run("check", QUIET_START_MINUTES="30", FAKE_RUNNING="voice-assistant", **env)

    assert done.returncode == 2, done.stdout + done.stderr
    assert "QUIET_START_CHECK=ok" not in done.stdout
    assert "только по слову владельца о тишине" in done.stderr
    assert "без quiet_start_minutes" in done.stderr, "отказ говорит, что делать, если тишины не просили"
    assert board.calls() == []
    assert not board.marker.exists()


@pytest.mark.parametrize(
    "reason",
    [OWNER_WORD, "Владелец просил тишины до 15:00 МСК", "слово Шифу 12:00: созвон, тихо", "ВЛАДЕЛЕЦ НА СОЗВОНЕ"],
)
def test_check_passes_a_quiet_start_with_the_owner_word(board: Board, reason: str) -> None:
    done = board.run("check", QUIET_START_MINUTES="30", QUIET_START_REASON=reason)

    assert done.returncode == 0, done.stdout + done.stderr
    assert "QUIET_START_CHECK=ok minutes=30" in done.stdout
    assert done.stderr == ""


@pytest.mark.parametrize("minutes", ["", "0"])
@pytest.mark.parametrize("reason", ["", "плановая выкатка develop"])
def test_check_asks_for_no_owner_word_when_quiet_start_is_off(board: Board, minutes: str, reason: str) -> None:
    """Обычный деплой причину может не называть: робот здоровается, как раньше (#1003)."""
    done = board.run("check", QUIET_START_MINUTES=minutes, QUIET_START_REASON=reason)

    assert done.returncode == 0, done.stdout + done.stderr
    assert "QUIET_START_CHECK=ok" in done.stdout


def test_bad_minutes_are_reported_before_the_missing_owner_word(board: Board) -> None:
    done = board.run("check", QUIET_START_MINUTES="241")

    assert done.returncode == 2
    assert "предел 240 минут" in done.stderr
    assert "слову владельца" not in done.stderr


SHOW_CASES = {
    "alive": ({"until_epoch": NOW + 601, "boot_id": BOOT, "until_utc": "2026-12-14T12:20:01Z", "set_by": "vector2"}, "alive"),
    "expired": ({"until_epoch": NOW, "boot_id": BOOT, "set_by": "vector2"}, "expired"),
    "other-boot": ({"until_epoch": NOW + 601, "boot_id": "another", "set_by": "vector2"}, "other_boot"),
    "no-boot-id": ({"until_epoch": NOW + 601}, "broken"),
    "until-is-text": ({"until_epoch": "скоро", "boot_id": BOOT}, "broken"),
    "until-is-true": ({"until_epoch": True, "boot_id": BOOT}, "broken"),
    "not-an-object": ([1, 2], "broken"),
}


@pytest.mark.parametrize("name", sorted(SHOW_CASES))
def test_show_tells_what_the_nodes_will_see(board: Board, name: str) -> None:
    content, expected = SHOW_CASES[name]
    board.marker.write_text(json.dumps(content, ensure_ascii=False), encoding="utf-8")

    done = board.run("show")

    assert done.returncode == 0, done.stderr
    assert result_of(done, "QUIET_START_STATE") == expected
    assert len(result_of(done, "QUIET_START_TEXT")) > 10


def test_show_alive_names_the_term_and_the_author(board: Board) -> None:
    board.run("set", QUIET_START_MINUTES="20", QUIET_START_SET_BY="vector2", FAKE_RUNNING="voice-assistant")

    done = board.run("show", QUIET_START_NOW=str(NOW + 5 * 60))

    assert result_of(done, "QUIET_START_STATE") == "alive"
    assert result_of(done, "QUIET_START_TEXT") == (
        "Тихий старт действует до 2026-12-14T12:30:00Z, ещё 15 мин (поставил vector2)"
    )


def test_show_without_marker_and_with_garbage(board: Board) -> None:
    assert result_of(board.run("show"), "QUIET_START_STATE") == "absent"
    board.marker.write_text("это не JSON", encoding="utf-8")
    assert result_of(board.run("show"), "QUIET_START_STATE") == "broken"


def test_marker_set_before_reboot_is_dead_after_it(board: Board) -> None:
    """Плату выключили и включили внутри окна: срок ещё не вышел, но загрузка другая - робот здоровается (#1003)."""
    board.run("set", QUIET_START_MINUTES="240", FAKE_RUNNING="voice-assistant")
    board.boot_file.write_text("11111111-2222-4333-8444-555555555555\n", encoding="utf-8")

    done = board.run("show", QUIET_START_NOW=str(NOW + 60))

    assert result_of(done, "QUIET_START_STATE") == "other_boot"
