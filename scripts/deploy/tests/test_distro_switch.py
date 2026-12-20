"""Смена дистрибутива ROS: три платы переводятся одним шагом (#6302).

Плата берёт дистрибутив из чекаута, так что выкатка с ветки Lyrical и есть переключение. Узлы Humble и Lyrical
друг друга не слышат (ключ темы несёт хеш типа), а обычная выкатка переводит платы по очереди. В прогоне
49896574508 (``restart_scope=all``) Vision поднялась в 20:26:16, Main — в 20:26:52: 36 с граф был бы смешанным.

``scripts/deploy/distro_switch.sh`` идёт через bash. Команда до платы и ``docker`` на «плате» — подставные:
команда платы исполняется здесь же, у каждой платы свой каталог состояния.
"""

from __future__ import annotations

import os
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "scripts" / "deploy" / "distro_switch.sh"
pytestmark = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

BOARDS = {"main": "ros2@10.1.1.10", "sound": "ros2@10.1.1.12", "vision": "ros2@10.1.1.11"}
ORDER = [f"{role}={address}" for role, address in BOARDS.items()]

# Команда до платы: <настройки> <адрес> <команда>. Команда исполняется здесь же, «плата» — каталог по адресу.
FAKE_SSH = r"""#!/usr/bin/env bash
address="${@: -2:1}"
command="${@: -1}"
board="$FAKE_ROOT/$address"
echo "ssh $address" >> "$FAKE_LOG"
echo "stdin $(wc -c)" >> "$FAKE_LOG.stdin"
if [ -e "$board/unreachable" ]; then
    echo "ssh: connect to host: Connection timed out" >&2
    exit 255
fi
HOME="$board/home" FAKE_BOARD="$board" exec bash -c "$command"
"""
# docker на плате: ids — работающие контейнеры стека, profile_ids — контейнеры сервисов профилей (их `compose
# down` не снимает), env — окружение контейнеров; down_fails и rm_fails — команда отказывает.
FAKE_DOCKER = r"""#!/usr/bin/env bash
echo "docker[${FAKE_BOARD##*/}] $*" >> "$FAKE_LOG"
case "$1 $2" in
    "ps -q" | "ps -aq") cat "$FAKE_BOARD/ids" "$FAKE_BOARD/profile_ids" 2>/dev/null ;;
    "inspect -f") cat "$FAKE_BOARD/env" 2>/dev/null ;;
    "compose down")
        [ ! -e "$FAKE_BOARD/down_fails" ] || exit 1
        : > "$FAKE_BOARD/ids"
        ;;
    "rm -f")
        [ ! -e "$FAKE_BOARD/rm_fails" ] || exit 1
        : > "$FAKE_BOARD/ids"
        : > "$FAKE_BOARD/profile_ids"
        ;;
esac
exit 0
"""
# stop_report.sh на плате: зовёт команду после слова run, как настоящий.
FAKE_STOP_REPORT = r"""#!/usr/bin/env bash
echo "stop_report[${FAKE_BOARD##*/}] $*" >> "$FAKE_LOG"
while [ "$#" -gt 0 ] && [ "$1" != run ]; do shift; done
shift
"$@"
"""
# data_snapshot.sh на плате: dirs печатает файл data_dirs; take пишет, с чем его позвали, и отказывает
# при файле snapshot_fails.
FAKE_DATA_SNAPSHOT = r"""#!/usr/bin/env bash
case "$1" in
    dirs)
        echo "data_snapshot[${FAKE_BOARD##*/}] dirs $2" >> "$FAKE_LOG"
        cat "$FAKE_BOARD/data_dirs" 2>/dev/null
        ;;
    take)
        left="$(cat "$FAKE_BOARD/ids" "$FAKE_BOARD/profile_ids" 2>/dev/null | wc -w)"
        dirs="$(echo $DATA_SNAPSHOT_DIRS)"
        board="${FAKE_BOARD##*/}"
        echo "data_snapshot[$board] take $2 $3 dirs=[$dirs] sudo=$SUDO_PASSWORD работает=$left" >> "$FAKE_LOG"
        [ ! -e "$FAKE_BOARD/snapshot_fails" ] || exit 1
        ;;
esac
exit 0
"""


class Robot:
    def __init__(self, root: Path):
        self.root = root
        self.checkout = root / "checkout"
        self.state = root / "boards"
        self.log = root / "calls.log"
        self.output = root / "github_output"
        bin_dir = root / "bin"
        bin_dir.mkdir()
        for name, body in (("fake_ssh", FAKE_SSH), ("docker", FAKE_DOCKER)):
            (bin_dir / name).write_text(body, encoding="utf-8", newline="\n")
            (bin_dir / name).chmod(0o755)
        self.bin = bin_dir
        for role, address in BOARDS.items():
            deploy = self.state / address / "home" / "rob_box_project" / "scripts" / "deploy"
            deploy.mkdir(parents=True)
            (deploy / "stop_report.sh").write_text(FAKE_STOP_REPORT, encoding="utf-8", newline="\n")
            (deploy / "data_snapshot.sh").write_text(FAKE_DATA_SNAPSHOT, encoding="utf-8", newline="\n")
            (self.state / address / "home" / "rob_box_project" / "docker" / role).mkdir(parents=True)
            self.runs(role, "humble")
            self.targets(role, "humble")

    def board(self, role: str) -> Path:
        return self.state / BOARDS[role]

    def runs(self, role: str, *distros: str, foreign: int = 2) -> None:
        """Стек платы работает на этих дистрибутивах; foreign — контейнеры без ROS_DISTRO (роутер, мониторинг)."""
        lines = [f"ROS_DISTRO={distro}\nPATH=/usr/bin\n" for distro in distros] + ["PATH=/usr/bin\n"] * foreign
        (self.board(role) / "env").write_text("\n".join(lines), encoding="utf-8", newline="\n")
        ids = [f"{role}{number:02d}" for number in range(len(lines))]
        (self.board(role) / "ids").write_text("\n".join(ids) + ("\n" if ids else ""), encoding="utf-8", newline="\n")

    def is_down(self, role: str) -> None:
        (self.board(role) / "ids").write_text("", encoding="utf-8")
        (self.board(role) / "env").write_text("", encoding="utf-8")

    def targets(self, role: str, distro: str | None) -> None:
        env_file = self.checkout / "docker" / role / ".env"
        env_file.parent.mkdir(parents=True, exist_ok=True)
        text = "IMAGE_TAG=dev\n" + (f"ROS_DISTRO={distro}\n" if distro else "")
        env_file.write_text(text, encoding="utf-8", newline="\n")

    def keeps_profile_containers(self, role: str, *names: str) -> None:
        (self.board(role) / "profile_ids").write_text("\n".join(names) + "\n", encoding="utf-8", newline="\n")

    def writes(self, role: str, *directories: str) -> None:
        (self.board(role) / "data_dirs").write_text("\n".join(directories) + "\n", encoding="utf-8", newline="\n")

    def running_ids(self, role: str) -> list[str]:
        found = []
        for name in ("ids", "profile_ids"):
            path = self.board(role) / name
            found += path.read_text(encoding="utf-8").split() if path.exists() else []
        return found

    def calls(self) -> list[str]:
        return self.log.read_text(encoding="utf-8").splitlines() if self.log.exists() else []

    def outputs(self) -> dict[str, str]:
        if not self.output.exists():
            return {}
        return dict(line.split("=", 1) for line in self.output.read_text(encoding="utf-8").splitlines())

    def run(self, *arguments: str, stdin: str = "", **extra: str) -> subprocess.CompletedProcess:
        env = {
            **os.environ,
            "PATH": f"{self.bin}{os.pathsep}{os.environ.get('PATH', '/usr/bin:/bin')}",
            "DISTRO_SWITCH_SSH": f"{self.bin / 'fake_ssh'} -o ConnectTimeout=10",
            "DISTRO_SWITCH_ROOT": str(self.checkout),
            "FAKE_ROOT": str(self.state),
            "FAKE_LOG": str(self.log),
            "GITHUB_OUTPUT": str(self.output),
            **extra,
        }
        return subprocess.run(
            ["bash", str(SCRIPT), *arguments],
            env=env,
            input=stdin,
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=60,
        )


@pytest.fixture()
def robot(tmp_path):
    return Robot(tmp_path)


def lyrical_checkout(robot: Robot) -> None:
    for role in BOARDS:
        robot.targets(role, "lyrical")


# --- check: обычная выкатка


@pytest.mark.parametrize("scope", ["changed", "all"])
def test_same_distro_is_an_ordinary_deploy(robot, scope):
    done = robot.run("check", scope, *ORDER)

    assert done.returncode == 0, done.stdout + done.stderr
    assert "Смены дистрибутива нет." in done.stdout
    assert done.stdout.count("совпадает") == 3
    assert robot.outputs() == {"switching": "false", "from": "", "to": ""}


def test_check_only_reads(robot):
    robot.run("check", "changed", *ORDER)

    docker_calls = [call for call in robot.calls() if call.startswith("docker[")]
    assert len(docker_calls) == 6, docker_calls
    assert all(" ps -q " in call or " inspect -f " in call for call in docker_calls), docker_calls


def test_containers_without_ros_distro_do_not_count(robot):
    """Роутер zenoh, cadvisor и promtail переменной ROS_DISTRO не несут: дистрибутив стека называют узлы ROS."""
    robot.runs("main", "humble", "humble", foreign=5)

    done = robot.run("check", "changed", *ORDER)

    assert done.returncode == 0, done.stdout + done.stderr
    assert "работает: humble " in done.stdout


def test_ssh_does_not_eat_the_callers_input(robot):
    """20.12.2026: скрипт шёл через `bash -s`, и первый же ssh забрал остаток скрипта из stdin."""
    robot.run("check", "changed", *ORDER, stdin="следующие команды вызывающего\n")

    seen = Path(str(robot.log) + ".stdin").read_text(encoding="utf-8").splitlines()
    assert seen == ["stdin 0", "stdin 0", "stdin 0"]


# --- check: смена дистрибутива


def test_switch_with_all_scope_is_announced(robot):
    lyrical_checkout(robot)

    done = robot.run("check", "all", *ORDER)

    assert done.returncode == 0, done.stdout + done.stderr
    assert done.stdout.count("СМЕНА") == 3
    assert "Смена дистрибутива: humble → lyrical." in done.stdout
    assert robot.outputs() == {"switching": "true", "from": "humble", "to": "lyrical"}


def test_switch_with_changed_scope_is_refused_before_anything_is_touched(robot):
    """С changed платы пересоздавали бы контейнеры по одной: смешанный граф на всё время выкатки."""
    lyrical_checkout(robot)

    done = robot.run("check", "changed", *ORDER)

    assert done.returncode == 1, done.stdout + done.stderr
    assert "::error title=Смена дистрибутива ROS (#6302)::" in done.stdout
    assert "humble → lyrical" in done.stdout and "restart_scope=all" in done.stdout
    assert "На роботе ничего не тронуто" in done.stdout
    assert not [call for call in robot.calls() if "compose down" in call]
    assert robot.outputs()["switching"] == "true", "итог записан и при отказе"


def test_rollback_is_a_switch_too(robot):
    for role in BOARDS:
        robot.runs(role, "lyrical")

    done = robot.run("check", "all", *ORDER)

    assert done.returncode == 0, done.stdout + done.stderr
    assert robot.outputs() == {"switching": "true", "from": "lyrical", "to": "humble"}


def test_one_board_left_on_the_old_distro_is_a_switch(robot):
    """Выкатка оборвалась на середине: Vision уже на Lyrical, Sound и Main ещё на Humble."""
    lyrical_checkout(robot)
    robot.runs("vision", "lyrical")

    done = robot.run("check", "changed", *ORDER)

    assert done.returncode == 1, done.stdout + done.stderr
    assert done.stdout.count("СМЕНА") == 2 and done.stdout.count("совпадает") == 1


def test_a_stack_running_two_distros_is_a_switch(robot):
    robot.runs("main", "humble", "lyrical")

    done = robot.run("check", "changed", *ORDER)

    assert done.returncode == 1, done.stdout + done.stderr
    assert "humble,lyrical → humble" in done.stdout


def test_a_stack_that_is_down_has_nothing_to_mix(robot):
    lyrical_checkout(robot)
    for role in BOARDS:
        robot.is_down(role)

    done = robot.run("check", "changed", *ORDER)

    assert done.returncode == 0, done.stdout + done.stderr
    assert done.stdout.count("стек не работает") == 3
    assert robot.outputs()["switching"] == "false"


def test_a_stack_with_only_foreign_containers_has_nothing_to_mix(robot):
    lyrical_checkout(robot)
    for role in BOARDS:
        robot.runs(role, foreign=3)

    done = robot.run("check", "changed", *ORDER)

    assert done.returncode == 0, done.stdout + done.stderr
    assert done.stdout.count("стек не работает") == 3


# --- check: решать не по чему


def test_silent_board_stops_the_deploy(robot):
    """Плата молчит — её дистрибутив неизвестен. «Смены нет» по двум платам из трёх не говорим."""
    (robot.board("sound") / "unreachable").write_text("", encoding="utf-8")

    done = robot.run("check", "all", *ORDER)

    assert done.returncode == 1, done.stdout + done.stderr
    assert "Sound Pi не назвала дистрибутив" in done.stdout and "На роботе ничего не тронуто" in done.stdout


def test_checkout_without_ros_distro_stops_the_deploy(robot):
    robot.targets("vision", None)

    done = robot.run("check", "all", *ORDER)

    assert done.returncode == 1, done.stdout + done.stderr
    assert "в docker/vision/.env чекаута выкатки нет ROS_DISTRO" in done.stdout


# --- stop


def test_stop_takes_the_stacks_down_in_the_given_order(robot):
    done = robot.run("stop", *ORDER)

    assert done.returncode == 0, done.stdout + done.stderr
    reports = [call for call in robot.calls() if call.startswith("stop_report[")]
    assert reports == [
        f"stop_report[{BOARDS[role]}] --label {label} run docker compose down --remove-orphans --timeout 20"
        for role, label in (("main", "Main Pi"), ("sound", "Sound Pi"), ("vision", "Vision Pi"))
    ], "тот же вызов, что в шаге Stop Containers; Main первой — на ней моторы"
    assert [robot.running_ids(role) for role in BOARDS] == [[], [], []]
    assert "Стеки сняты: main sound vision." in done.stdout


def test_stop_works_from_the_role_directory(robot):
    """`docker compose down` находит проект по каталогу: вызов обязан идти из docker/<плата>."""
    (robot.board("main") / "home" / "rob_box_project" / "docker" / "main").rmdir()

    done = robot.run("stop", *ORDER)

    assert done.returncode == 1, done.stdout + done.stderr
    assert "Main Pi не сняла стек" in done.stdout
    assert not [call for call in robot.calls() if call.startswith("stop_report[")]


def test_stop_removes_what_compose_down_leaves(robot):
    """`compose down` не снимает сервисы профилей. На Sound Pi среди них sensor-bridge — узел ROS."""
    robot.keeps_profile_containers("sound", "cadvisor", "promtail", "sensor-bridge")

    done = robot.run("stop", *ORDER)

    assert done.returncode == 0, done.stdout + done.stderr
    assert "Sound Pi: вне профилей compose по умолчанию сняты по метке проекта: 3" in done.stdout
    assert robot.running_ids("sound") == []
    removals = [call for call in robot.calls() if " rm -f " in call]
    assert removals == [f"docker[{BOARDS['sound']}] rm -f cadvisor promtail sensor-bridge"]


def test_failed_compose_down_is_finished_by_label(robot):
    (robot.board("main") / "down_fails").write_text("", encoding="utf-8")

    done = robot.run("stop", *ORDER)

    assert done.returncode == 0, done.stdout + done.stderr
    assert [robot.running_ids(role) for role in BOARDS] == [[], [], []]


def test_a_board_that_keeps_its_stack_stops_the_switch_there(robot):
    """Main не сняла стек — Sound и Vision не трогаем: на новом дистрибутиве их всё равно не поднять."""
    (robot.board("main") / "down_fails").write_text("", encoding="utf-8")
    (robot.board("main") / "rm_fails").write_text("", encoding="utf-8")

    done = robot.run("stop", *ORDER)

    assert done.returncode == 1, done.stdout + done.stderr
    assert "Main Pi не сняла стек (контейнеров осталось: 3)" in done.stdout
    assert "платы на новом дистрибутиве не подняты" in done.stdout
    assert robot.running_ids("sound") and robot.running_ids("vision")
    assert [call for call in robot.calls() if call.startswith("ssh ")] == [f"ssh {BOARDS['main']}"]


def test_a_silent_board_stops_the_switch(robot):
    (robot.board("sound") / "unreachable").write_text("", encoding="utf-8")

    done = robot.run("stop", *ORDER)

    assert done.returncode == 1, done.stdout + done.stderr
    assert "Sound Pi не сняла стек (контейнеров осталось: плата не ответила)" in done.stdout
    assert robot.running_ids("main") == [] and robot.running_ids("vision")


# --- stop --snapshot: снимок данных при снятом стеке


def test_snapshot_is_taken_after_the_stack_is_down_from_directories_named_before(robot):
    """Каталоги называют контейнеры, поэтому спрашиваем до остановки; копируем после — файлы никто не пишет."""
    robot.writes("main", "maps")
    robot.writes("sound", "cache/tts", "data/voice")
    robot.writes("vision", "data/faces", "data/observations")

    done = robot.run("stop", "--snapshot", "switch-humble-to-lyrical-777", *ORDER, DISTRO_SWITCH_SUDO_PASSWORD="open")

    assert done.returncode == 0, done.stdout + done.stderr
    main = [call for call in robot.calls() if f"[{BOARDS['main']}]" in call and not call.startswith("docker[")]
    assert main == [
        f"data_snapshot[{BOARDS['main']}] dirs main",
        f"stop_report[{BOARDS['main']}] --label Main Pi run docker compose down --remove-orphans --timeout 20",
        f"data_snapshot[{BOARDS['main']}] take switch-humble-to-lyrical-777 main dirs=[maps] sudo=open работает=0",
    ]
    takes = [call for call in robot.calls() if " take " in call]
    assert [call.split(" dirs=")[1] for call in takes] == [
        "[maps] sudo=open работает=0",
        "[cache/tts data/voice] sudo=open работает=0",
        "[data/faces data/observations] sudo=open работает=0",
    ]
    assert done.stdout.count("снят при остановленном стеке") == 3


def test_a_stack_without_data_directories_needs_no_snapshot(robot):
    robot.writes("main", "maps")

    done = robot.run("stop", "--snapshot", "switch-humble-to-lyrical-777", *ORDER)

    assert done.returncode == 0, done.stdout + done.stderr
    assert len([call for call in robot.calls() if " take " in call]) == 1
    assert done.stdout.count("снимать нечего") == 2


def test_failed_snapshot_stops_the_switch_on_that_board(robot):
    """Без снимка откат не вернёт данные: Sound и Vision не трогаем, новый дистрибутив не поднимаем."""
    for role in BOARDS:
        robot.writes(role, "data")
    (robot.board("main") / "snapshot_fails").write_text("", encoding="utf-8")

    done = robot.run("stop", "--snapshot", "switch-humble-to-lyrical-777", *ORDER)

    assert done.returncode == 1, done.stdout + done.stderr
    assert "Main Pi: снимок данных switch-humble-to-lyrical-777/main не снят (failed)" in done.stdout
    assert robot.running_ids("main") == [] and robot.running_ids("sound") and robot.running_ids("vision")


def test_a_checkout_without_the_snapshot_script_stops_before_the_stack_is_touched(robot):
    deploy = robot.board("main") / "home" / "rob_box_project" / "scripts" / "deploy"
    (deploy / "data_snapshot.sh").unlink()

    done = robot.run("stop", "--snapshot", "switch-humble-to-lyrical-777", *ORDER)

    assert done.returncode == 1, done.stdout + done.stderr
    assert "в чекауте платы нет scripts/deploy/data_snapshot.sh" in done.stdout
    assert "Стек Main Pi не тронут" in done.stdout
    assert robot.running_ids("main"), "стек не снят"
    assert not [call for call in robot.calls() if call.startswith("stop_report[")]


def test_snapshot_name_is_made_safe_for_the_board(robot):
    """Стек на двух дистрибутивах даёт запятую в имени («humble,lyrical»): в имя каталога она не идёт."""
    robot.writes("main", "maps")

    done = robot.run("stop", "--snapshot", "Switch-humble,lyrical-to-humble-777", f"main={BOARDS['main']}")

    assert done.returncode == 0, done.stdout + done.stderr
    assert [call for call in robot.calls() if " take " in call] == [
        f"data_snapshot[{BOARDS['main']}] take switch-humble-lyrical-to-humble-777 main dirs=[maps] sudo= работает=0"
    ]


def test_stop_without_the_key_takes_no_snapshot(robot):
    robot.writes("main", "maps")

    done = robot.run("stop", *ORDER)

    assert done.returncode == 0, done.stdout + done.stderr
    assert not [call for call in robot.calls() if call.startswith("data_snapshot[")]


# --- вызов


@pytest.mark.parametrize(
    "arguments",
    [
        [],
        ["restart"],
        ["check"],
        ["check", "all"],
        ["stop"],
        ["check", "all", "main"],
        ["check", "all", "bridge=ros2@10.1.1.10"],
        ["stop", "main="],
        ["stop", "--snapshot"],
        ["stop", "--snapshot", "-leading-dash", "main=ros2@10.1.1.10"],
        ["stop", "--snapshot", "switch-1"],
    ],
)
def test_wrong_call_is_not_a_silent_pass(robot, arguments):
    done = robot.run(*arguments)

    assert done.returncode == 2, done.stdout + done.stderr
    assert "distro_switch.sh check <restart_scope>" in done.stderr
    assert robot.calls() == []
