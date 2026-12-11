"""Инструменты замеров пробы Э1 Quest (docs/runbooks/quest-site-probe.md, раздел 4; issue #5408).

Три части:
  * разбор записи scripts/quest/probe_stop_times.py — на записях, собранных здесь же по известному расписанию;
  * привязка к роботу: темы, срок входа консоли и имена колёс в инструменте те же, что в конфигурации twist_mux
    и контроллера шасси. Переименование в конфигурации без правки инструмента дало бы пустую запись;
  * рекордер без ROS: разбор сообщений в строки и команды обёртки probe_record.sh на подставном docker.
"""

from __future__ import annotations

import csv
import json
import os
import shutil
import stat
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
TOOLS = REPO / "scripts" / "quest"
sys.path.insert(0, str(TOOLS))

import probe_recorder  # noqa: E402
import probe_stop_times as stop  # noqa: E402

CUT = 1_796_972_400.0
WHEEL_SPEED = 0.3 / 0.1143  # рад/с при 0,3 м/с


def stream(topic: str, start: float, end: float, rate_hz: float, first: float, second: float = 0.0) -> list[tuple]:
    """Сообщения темы с постоянным значением на отрезке [start, end) с шагом 1/rate_hz."""
    count = int(round((end - start) * rate_hz))
    return [(start + index / rate_hz, topic, first, second) for index in range(count)]


def wheels(start: float, brake_at: float, stopped_at: float, end: float) -> list[tuple]:
    """Колёса 50 Гц: полная скорость до brake_at, линейный спад до нуля к stopped_at, дальше ноль."""
    rows = []
    for index in range(int(round((end - start) * 50))):
        moment = start + index / 50
        if moment < brake_at:
            speed = WHEEL_SPEED
        elif moment < stopped_at:
            speed = WHEEL_SPEED * (stopped_at - moment) / (stopped_at - brake_at)
        else:
            speed = 0.0
        rows.append((moment, stop.WHEELS, speed, speed))
    return rows


def write_record(path: Path, rows: list[tuple]) -> Path:
    with path.open("w", encoding="utf-8", newline="") as output:
        writer = csv.writer(output)
        writer.writerow(stop.HEADER)
        for moment, topic, first, second in sorted(rows):
            writer.writerow((f"{moment:.6f}", topic, f"{first:.5f}", f"{second:.5f}"))
    return path


def silent_cut_rows() -> list[tuple]:
    """Обрыв связи с площадкой: команды консоли и выход twist_mux кончаются в момент обрыва, нуля никто не шлёт."""
    return (
        stream(stop.QUEST, CUT - 5.0, CUT, 30, 0.3)
        + stream(stop.MUX_OUT, CUT - 5.0, CUT, 30, 0.3)
        + wheels(CUT - 5.0, brake_at=CUT + 0.5, stopped_at=CUT + 0.8, end=CUT + 4.0)
    )


# --- разбор записи -----------------------------------------------------------------------------------------


def test_silent_cut_wheels_stop_by_controller_timeout():
    result = stop.stop_times(silent_cut_rows(), CUT)

    assert result["reference"] == "cut"
    assert result["wheels_moved_before"] is True
    assert result["last_quest_s"] == pytest.approx(-1 / 30, abs=0.002)
    assert result["mux_last_command_s"] == pytest.approx(-1 / 30, abs=0.002)
    assert result["mux_zero_after_s"] is None
    assert result["wheels_stopped_s"] == pytest.approx(0.8, abs=0.025)
    assert result["first_emergency_s"] is None
    assert result["emergency_messages"] == 0
    assert result["mux_commands_after_quest_expired"] == 0
    assert "нет: колёса останавливает срок контроллера" in stop.describe(result)


def test_headset_lost_is_measured_from_last_quest_command():
    """Раздел 4.3: отметки обрыва нет. По коду quest_node: команда, затем нули, затем одно сообщение стопа."""
    last_command = CUT
    rows = (
        stream(stop.QUEST, CUT - 5.0, last_command + 1 / 30, 30, 0.3)
        + stream(stop.QUEST, last_command + 1 / 30, last_command + 0.15, 30, 0.0)
        + [(last_command + 0.15, stop.EMERGENCY, 0.0, 0.0)]
        + stream(stop.MUX_OUT, CUT - 5.0, last_command + 1 / 30, 30, 0.3)
        + stream(stop.MUX_OUT, last_command + 1 / 30, last_command + 0.15, 30, 0.0)
        + wheels(CUT - 5.0, brake_at=last_command + 1 / 30, stopped_at=last_command + 0.33, end=CUT + 4.0)
    )

    result = stop.stop_times(rows)

    assert result["reference"] == "last_quest_command"
    assert result["reference_s"] == pytest.approx(last_command, abs=0.002)
    assert result["last_quest_command_s"] == 0.0
    assert result["last_quest_s"] == pytest.approx(0.133, abs=0.035)
    assert result["mux_zero_after_s"] == pytest.approx(1 / 30, abs=0.002)
    assert result["first_emergency_s"] == pytest.approx(0.15, abs=0.002)
    assert result["emergency_messages"] == 1
    assert result["emergency_rate_hz"] is None
    assert result["wheels_stopped_s"] == pytest.approx(0.33, abs=0.025)


def test_navigation_takes_over_after_quest_input_expires():
    """Раздел 4.2, строка «активная цель Nav2»: после срока входа консоли twist_mux отдаёт выход навигации."""
    rows = (
        stream(stop.QUEST, CUT - 5.0, CUT, 30, 0.3)
        + stream(stop.NAVIGATION, CUT - 5.0, CUT + 4.0, 20, 0.15)
        + stream(stop.MUX_OUT, CUT - 5.0, CUT, 30, 0.3)
        + stream(stop.MUX_OUT, CUT + 0.5, CUT + 4.0, 20, 0.15)
        + stream(stop.WHEELS, CUT - 5.0, CUT + 4.0, 50, WHEEL_SPEED, WHEEL_SPEED)
    )

    result = stop.stop_times(rows, CUT)
    text = stop.describe(result)

    assert result["mux_commands_after_quest_expired"] == 70
    assert result["navigation_commands_after_quest_expired"] == 70
    assert result["wheels_stopped_s"] is None
    assert "ДРУГОЙ ВХОД ВЗЯЛ УПРАВЛЕНИЕ" in text
    assert "Колёса не встали до конца записи" in text


def test_emergency_stream_reports_rate():
    rows = silent_cut_rows() + stream(stop.EMERGENCY, CUT + 0.2, CUT + 1.7, 20, 0.0)

    result = stop.stop_times(rows, CUT)

    assert result["first_emergency_s"] == pytest.approx(0.2, abs=0.002)
    assert result["emergency_messages"] == 30
    assert result["emergency_rate_hz"] == pytest.approx(20.0, abs=0.5)


def test_emergency_before_reference_is_not_counted():
    rows = silent_cut_rows() + [(CUT - 2.0, stop.EMERGENCY, 0.0, 0.0)]

    assert stop.stop_times(rows, CUT)["emergency_messages"] == 0


def test_short_zero_gap_is_not_a_stop():
    """Нулевая скорость короче SETTLE_S — не остановка: колесо дёрнулось и поехало дальше."""
    rows = (
        stream(stop.QUEST, CUT - 5.0, CUT, 30, 0.3)
        + stream(stop.WHEELS, CUT - 5.0, CUT + 0.4, 50, WHEEL_SPEED, WHEEL_SPEED)
        + stream(stop.WHEELS, CUT + 0.4, CUT + 0.6, 50, 0.0)
        + stream(stop.WHEELS, CUT + 0.6, CUT + 1.0, 50, 0.5, 0.5)
        + stream(stop.WHEELS, CUT + 1.0, CUT + 3.0, 50, 0.0)
    )

    assert stop.stop_times(rows, CUT)["wheels_stopped_s"] == pytest.approx(1.0, abs=0.025)


def test_one_side_still_turning_is_not_a_stop():
    rows = (
        stream(stop.QUEST, CUT - 5.0, CUT, 30, 0.3)
        + stream(stop.WHEELS, CUT - 5.0, CUT + 0.5, 50, WHEEL_SPEED, WHEEL_SPEED)
        + stream(stop.WHEELS, CUT + 0.5, CUT + 1.5, 50, 0.0, 0.4)
        + stream(stop.WHEELS, CUT + 1.5, CUT + 3.0, 50, 0.0, 0.0)
    )

    assert stop.stop_times(rows, CUT)["wheels_stopped_s"] == pytest.approx(1.5, abs=0.025)


def test_stop_without_enough_tail_is_not_reported():
    """Запись кончилась раньше, чем ноль продержался SETTLE_S: остановка не доказана."""
    rows = (
        stream(stop.QUEST, CUT - 5.0, CUT, 30, 0.3)
        + stream(stop.WHEELS, CUT - 5.0, CUT + 0.5, 50, WHEEL_SPEED, WHEEL_SPEED)
        + stream(stop.WHEELS, CUT + 0.5, CUT + 0.5 + stop.SETTLE_S - 0.1, 50, 0.0)
    )

    assert stop.stop_times(rows, CUT)["wheels_stopped_s"] is None


# --- код возврата и вывод ----------------------------------------------------------------------------------


def test_main_prints_table_and_json(tmp_path, capsys):
    record = write_record(tmp_path / "record.csv", silent_cut_rows())

    assert stop.main([str(record), "--cut", str(CUT), "--json"]) == 0

    lines = capsys.readouterr().out.strip().splitlines()
    assert lines[0].startswith("точка отсчёта:")
    assert json.loads(lines[-1])["wheels_stopped_s"] == pytest.approx(0.8, abs=0.025)


def test_standing_robot_is_not_a_measurement(tmp_path, capsys):
    rows = stream(stop.QUEST, CUT - 5.0, CUT, 30, 0.3) + stream(stop.WHEELS, CUT - 5.0, CUT + 3.0, 50, 0.0)
    record = write_record(tmp_path / "record.csv", rows)

    assert stop.main([str(record), "--cut", str(CUT)]) == 1
    assert "ЗАМЕР НЕ ГОДЕН: за 1 с до точки отсчёта колёса не вращались" in capsys.readouterr().out


def test_record_without_wheels_is_not_a_measurement(tmp_path, capsys):
    record = write_record(tmp_path / "record.csv", stream(stop.QUEST, CUT - 5.0, CUT, 30, 0.3))

    assert stop.main([str(record), "--cut", str(CUT)]) == 1
    assert f"ЗАМЕР НЕ ГОДЕН: в записи нет {stop.WHEELS}" in capsys.readouterr().out


def test_no_cut_and_no_quest_command_is_an_error(tmp_path, capsys):
    record = write_record(tmp_path / "record.csv", stream(stop.WHEELS, CUT - 5.0, CUT, 50, WHEEL_SPEED))

    assert stop.main([str(record)]) == 2
    assert "точку отсчёта задайте через --cut" in capsys.readouterr().err


def test_truncated_last_line_is_ignored(tmp_path):
    record = write_record(tmp_path / "record.csv", silent_cut_rows())
    with record.open("a", encoding="utf-8", newline="") as output:
        output.write("1796972404.5,/joint_st")

    assert len(stop.read_rows(record)) == len(silent_cut_rows())


@pytest.mark.parametrize(
    ("text", "message"),
    [
        ("time,topic,a,b\n", "первая строка"),
        ("wall_s,topic,v1,v2\n1.0,/cmd_vel_quest,0.3\n2.0,/cmd_vel_quest,0.3,0.0\n", "строка 2: полей 3"),
        ("wall_s,topic,v1,v2\n1.0,/cmd_vel_quest,быстро,0.0\n2.0,/cmd_vel_quest,0.3,0.0\n", "строка 2"),
        ("wall_s,topic,v1,v2\n1.0,/joint_states,nan,0.0\n2.0,/joint_states,0.3,0.0\n", "строка 2: не число"),
    ],
)
def test_broken_record_is_an_error(tmp_path, capsys, text, message):
    record = tmp_path / "record.csv"
    record.write_text(text, encoding="utf-8")

    assert stop.main([str(record), "--cut", "1.5"]) == 2
    assert message in capsys.readouterr().err


def test_missing_record_is_an_error(tmp_path, capsys):
    assert stop.main([str(tmp_path / "нет.csv"), "--cut", "1.5"]) == 2
    assert "probe_stop_times:" in capsys.readouterr().err


# --- привязка к конфигурации робота ------------------------------------------------------------------------


def test_topics_and_quest_timeout_match_twist_mux_config():
    config = yaml.safe_load((REPO / "docker/main/config/twist_mux/twist_mux.yaml").read_text(encoding="utf-8"))
    inputs = config["twist_mux"]["ros__parameters"]["topics"]

    assert stop.QUEST == "/" + inputs["quest"]["topic"]
    assert stop.EMERGENCY == "/" + inputs["emergency_stop"]["topic"]
    assert stop.NAVIGATION == "/" + inputs["navigation"]["topic"]
    assert stop.QUEST_TIMEOUT_S == inputs["quest"]["timeout"]


def test_mux_output_topic_matches_start_script():
    script = (REPO / "docker/main/scripts/twist_mux/start_twist_mux.sh").read_text(encoding="utf-8")

    assert f"-r cmd_vel_out:={stop.MUX_OUT} " in script


def test_wheel_joints_match_controller_config():
    config = yaml.safe_load(
        (REPO / "docker/main/config/controllers/controller_manager.yaml").read_text(encoding="utf-8")
    )
    drive = config["diff_drive_controller"]["ros__parameters"]

    assert list(stop.LEFT_WHEELS) == drive["left_wheel_names"]
    assert list(stop.RIGHT_WHEELS) == drive["right_wheel_names"]


def test_every_topic_has_a_known_kind():
    assert {kind for kind, _ in stop.TOPICS.values()} == {stop.TWIST, stop.JOINTS}
    assert [topic for topic, (kind, _) in stop.TOPICS.items() if kind == stop.JOINTS] == [stop.WHEELS]


# --- рекордер без ROS --------------------------------------------------------------------------------------


def joint_state(names, velocities):
    return SimpleNamespace(name=list(names), velocity=list(velocities))


def test_twist_values():
    message = SimpleNamespace(linear=SimpleNamespace(x=0.25), angular=SimpleNamespace(z=-0.5))

    assert probe_recorder.twist_values(message) == (0.25, -0.5)


def test_joints_values_take_the_faster_wheel_of_each_side():
    message = joint_state(
        [
            "left_front_wheel_joint",
            "left_rear_wheel_joint",
            "right_front_wheel_joint",
            "right_rear_wheel_joint",
            "head",
        ],
        [0.1, -2.5, 1.5, 0.0, 9.0],
    )

    assert probe_recorder.joints_values(message) == (-2.5, 1.5)


def test_joints_values_skip_messages_without_wheel_speeds():
    assert probe_recorder.joints_values(joint_state(["head_pan"], [0.3])) is None
    assert probe_recorder.joints_values(joint_state(stop.LEFT_WHEELS + stop.RIGHT_WHEELS, [])) is None


def test_recorder_row_is_readable_by_the_analysis(tmp_path):
    record = tmp_path / "record.csv"
    with record.open("w", encoding="utf-8", newline="") as output:
        writer = csv.writer(output)
        writer.writerow(stop.HEADER)
        writer.writerow(probe_recorder.format_row(CUT + 0.1234567, stop.WHEELS, (-2.5, 1.5)))

    assert stop.read_rows(record) == [(pytest.approx(CUT + 0.123457, abs=1e-6), stop.WHEELS, -2.5, 1.5)]


# --- обёртка probe_record.sh на подставном docker ----------------------------------------------------------

FAKE_DOCKER = """#!/usr/bin/env bash
# Подставной docker: пишет свои аргументы в журнал, файл со stdin — рядом; запись «идёт» сразу.
printf '%s\\n' "$*" >>"$FAKE_DOCKER_LOG"
case "$*" in
    *"cat > "*) cat >"$FAKE_DOCKER_DIR/$(basename "${*##*cat > }")" ;;
    *"grep -q 'RECORDER пишет'"*) exit 0 ;;
    *"grep RECORDER"*) echo "RECORDER пишет /tmp/quest_probe/record.csv" ;;
    *"cat /tmp/quest_probe/record.csv"*) printf 'wall_s,topic,v1,v2\\n1.0,/cmd_vel_quest,0.3,0.0\\n' ;;
esac
exit 0
"""

needs_bash = pytest.mark.skipif(shutil.which("bash") is None or os.name == "nt", reason="нужен bash из Linux")


@pytest.fixture
def fake_docker(tmp_path):
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    docker = bin_dir / "docker"
    docker.write_text(FAKE_DOCKER, encoding="utf-8")
    docker.chmod(docker.stat().st_mode | stat.S_IXUSR)
    log = tmp_path / "docker.log"
    log.touch()
    environment = dict(os.environ, PATH=f"{bin_dir}{os.pathsep}{os.environ['PATH']}")
    environment.update(FAKE_DOCKER_LOG=str(log), FAKE_DOCKER_DIR=str(tmp_path))
    environment.pop("PROBE_CONTAINER", None)

    def run(*arguments, **extra):
        return subprocess.run(
            ["bash", str(TOOLS / "probe_record.sh"), *arguments],
            capture_output=True,
            text=True,
            encoding="utf-8",
            env=dict(environment, **extra),
            cwd=tmp_path,
            timeout=60,
        )

    return SimpleNamespace(run=run, log=log, directory=tmp_path)


@needs_bash
def test_wrapper_start_uploads_tools_and_starts_recorder_detached(fake_docker):
    result = fake_docker.run("start", "30")

    assert result.returncode == 0, result.stderr
    assert "RECORDER пишет" in result.stdout
    calls = fake_docker.log.read_text(encoding="utf-8").splitlines()
    for name in ("probe_recorder.py", "probe_stop_times.py"):
        assert f"exec -i nav2 bash -c cat > /tmp/quest_probe/{name}" in calls
        assert (fake_docker.directory / name).read_bytes() == (TOOLS / name).read_bytes()
    detached = [call for call in calls if call.startswith("exec -d ")]
    assert len(detached) == 1
    assert detached[0].startswith(
        "exec -d -e ZENOH_SESSION_CONFIG_OUT=/tmp/quest_probe/session.json5 nav2 /ros_scripts/ros_with_namespace.sh bash -c "
    )
    assert (
        "exec timeout -s INT 45 python3 /tmp/quest_probe/probe_recorder.py /tmp/quest_probe/record.csv 30 "
        ">/tmp/quest_probe/recorder.log 2>&1"
    ) in detached[0]


@needs_bash
def test_wrapper_uses_the_container_from_environment(fake_docker):
    assert fake_docker.run("start", "5", PROBE_CONTAINER="teleop").returncode == 0

    calls = fake_docker.log.read_text(encoding="utf-8").splitlines()
    assert all(" teleop " in call for call in calls)


@needs_bash
@pytest.mark.parametrize("arguments", [("start",), ("start", "долго"), ("start", "1.5"), ("fetch",), (), ("взлёт",)])
def test_wrapper_rejects_bad_arguments_without_touching_docker(fake_docker, arguments):
    result = fake_docker.run(*arguments)

    assert result.returncode == 2
    assert fake_docker.log.read_text(encoding="utf-8") == ""


@needs_bash
def test_wrapper_fetch_writes_the_record(fake_docker):
    result = fake_docker.run("fetch", "запись.csv")

    assert result.returncode == 0, result.stderr
    assert (fake_docker.directory / "запись.csv").read_text(encoding="utf-8").startswith("wall_s,topic,v1,v2\n")
    assert "строк 2" in result.stdout


@needs_bash
def test_wrapper_stop_removes_recorder_files(fake_docker):
    assert fake_docker.run("stop").returncode == 0

    (call,) = fake_docker.log.read_text(encoding="utf-8").splitlines()
    assert "pkill -INT -f '/tmp/quest_probe/[p]robe_recorder.py'" in call
    assert call.endswith("rm -rf /tmp/quest_probe")
