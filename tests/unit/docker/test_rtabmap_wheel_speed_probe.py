"""Скорость колёс против тахометра VESC на подставке (#6750) — план, разбор и шина ``wheel_speed_probe.py`` без ROS.

Главное — тот случай, ради которого скрипт написан: ``/joint_states`` показывает команду, а колесо крутится быстрее.
Числа колёс (id, полюса, редуктор) сверяются с URDF: разойдутся — скрипт станет врать молча.
"""

from __future__ import annotations

import math
import random
import re
import struct
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
SCRIPTS = ROOT / "docker" / "main" / "scripts" / "rtabmap"
XACRO = ROOT / "src" / "rob_box_description" / "urdf" / "rob_box_ros2_control.xacro"
RADIUS = 0.1143
STARTED = 1000.0


@pytest.fixture(scope="module")
def tool():
    sys.path.insert(0, str(SCRIPTS))  # соседний drive_calibration.py он берёт из своей папки, как в контейнере
    try:
        import wheel_speed_probe

        yield wheel_speed_probe
    finally:
        sys.path.remove(str(SCRIPTS))


def tacho_series(tool, speed: float, stage, seed: int = 0):
    """Кадры статуса 5 за ступень: 5 в секунду, целые шаги, приём с дрожанием до 20 мс."""
    rng = random.Random(seed)
    per_second = speed / (2.0 * math.pi * RADIUS) * tool.STEPS_PER_TURN
    moments = [STARTED + stage.begin + 0.2 * index for index in range(int((stage.end - stage.begin) / 0.2))]
    return [(t + rng.uniform(0.0, 0.02), float(math.floor(7000 + per_second * (t - STARTED)))) for t in moments]


def recording(tool, stage, real, reported):
    """Записи тахометра и ``/joint_states`` одной ступени; ``real`` и ``reported`` — м/с по подписи колеса."""
    tacho, joints = {}, {}
    for wheel, (label, can_id) in tool.WHEELS.items():
        tacho[can_id] = tacho_series(tool, real.get(label, stage.speed), stage)
        rate = reported.get(label, stage.speed) / RADIUS
        joints[wheel] = [(STARTED + stage.begin + 0.02 * index, rate) for index in range(400)]
    return tacho, joints


def test_wheel_numbers_are_the_ones_in_the_urdf(tool):
    text = re.sub(r"<!--.*?-->", "", XACRO.read_text(encoding="utf-8"), flags=re.S)
    vesc = text.split('<ros2_control name="VescSystem"')[1].split("</ros2_control>")[0]
    gear = float(re.search(r'name="gear_ratio">([\d.]+)<', vesc)[1])
    joints = dict(re.findall(r'<joint name="(\w+)">(.*?)</joint>', vesc, flags=re.S))

    def param(body: str, name: str) -> int:
        return int(re.search(rf'name="{name}">(\d+)<', body)[1])

    assert {wheel: can_id for wheel, (_, can_id) in tool.WHEELS.items()} == {
        wheel: param(body, "can_id") for wheel, body in joints.items()
    }
    for body in joints.values():
        assert tool.STEPS_PER_TURN == pytest.approx(6 * param(body, "poles") / 2 * gear)


def test_wheel_that_runs_fast_is_caught_though_joint_states_agree_with_the_command(tool):
    """Замер 22.12.2026: 0,05 м/с, ПЗ настоящая +13,8 %, ЛП +6,4 %, а ``/joint_states`` — команда."""
    stage = tool.build_plan([0.05], 8.0, 1.5)[0]
    tacho, joints = recording(tool, stage, real={"ПЗ": 0.0569, "ЛП": 0.0532}, reported={})

    results = {tool.WHEELS[r.wheel][0]: r for r in tool.judge(stage, STARTED, tacho, joints, RADIUS)}
    assert results["ПЗ"].error == pytest.approx(0.138, abs=0.012)
    assert results["ЛП"].error == pytest.approx(0.064, abs=0.012)
    assert results["ПЗ"].reported == pytest.approx(0.05)

    text, code = tool.format_report(list(results.values()), 0.05)
    assert code == 1
    verdict = text.splitlines()[-1]
    assert "ПЗ" in verdict and "ЛП" in verdict and "ПП" not in verdict and "ЛЗ" not in verdict


@pytest.mark.parametrize("speed", [0.05, -0.05, 0.03, 0.2])
def test_whole_steps_and_late_frames_do_not_spoil_the_speed(tool, speed):
    stage = tool.Stage(speed, 1.5, 9.5)
    for seed in range(20):
        steps = tool.slope([s for s in tacho_series(tool, speed, stage, seed) if s[0] >= STARTED + 2.5])
        measured = steps / tool.STEPS_PER_TURN * 2.0 * math.pi * RADIUS
        assert measured == pytest.approx(speed, rel=0.02)


def test_run_up_and_tail_are_not_counted(tool):
    stage = tool.build_plan([0.1], 8.0, 1.5)[0]
    tacho, joints = recording(tool, stage, real={}, reported={})
    joints = {
        wheel: [(t, rate if STARTED + stage.begin + 0.9 < t < STARTED + stage.end - 0.1 else 0.0) for t, rate in series]
        for wheel, series in joints.items()
    }
    for result in tool.judge(stage, STARTED, tacho, joints, RADIUS):
        assert result.reported == pytest.approx(0.1)


def test_vesc_without_frames_is_not_a_pass(tool):
    stage = tool.build_plan([0.1], 8.0, 1.5)[0]
    tacho, joints = recording(tool, stage, real={}, reported={})
    del tacho[81]
    text, code = tool.format_report(tool.judge(stage, STARTED, tacho, joints, RADIUS), 0.05)
    assert code == 1
    assert "ЛЗ на +0.10 — нет кадров тахометра" in text


def report_of(tool, *stages):
    """Отчёт по ступеням ``(команда, настоящая скорость, /joint_states)``; скорости — м/с по подписи колеса."""
    results = []
    for command, real, reported in stages:
        stage = tool.Stage(command, 1.5, 9.5)
        results += tool.judge(stage, STARTED, *recording(tool, stage, real, reported), RADIUS)
    return tool.format_report(results, 0.05)


def every_wheel(tool, speed: float):
    return {label: speed for label, _ in tool.WHEELS.values()}


def test_all_wheels_on_the_command_pass(tool):
    text, code = report_of(tool, *((command, {}, {}) for command in (0.05, -0.05, 0.2, -0.2)))
    assert code == 0 and len(text.splitlines()) == 1 + 16 + 1
    assert text.splitlines()[-1] == "все колёса в пределах ±5% от команды"


@pytest.mark.parametrize(
    "command, real, reported",
    [(0.05, 0.0, 0.0), (0.10, 0.007, 0.0175), (-0.10, -0.007, -0.0175), (0.20, 0.14, 0.15)],
    ids=["стояли", "дёрнулись", "дёрнулись назад", "ехали с перерывами"],
)
def test_stage_cut_by_the_guard_is_not_a_fault_of_the_wheels(tool, command, real, reported):
    """23.12.2026: куртка в 12 см от корпуса, сторож близости не пустил две ступени — вышло «−100 %» у всех колёс."""
    cut = (command, every_wheel(tool, real), every_wheel(tool, reported))
    text, code = report_of(tool, (0.03, {}, {}), cut)
    assert code == 2
    assert text.splitlines()[-1].startswith(f"не состоялись ступени {command:+.2f}: команда до колёс не дошла")
    assert "за пределом" not in text and "все колёса" not in text


def test_faulty_wheel_is_named_next_to_a_stage_that_did_not_happen(tool):
    cut = (0.05, every_wheel(tool, 0.0), every_wheel(tool, 0.0))
    text, code = report_of(tool, (0.03, {"ПЗ": 0.027}, {}), cut)
    assert code == 1
    fault, skipped = text.splitlines()[-2:]
    assert "ПЗ на +0.03" in fault and "+0.05" not in fault
    assert skipped.startswith("не состоялись ступени +0.05:")


@pytest.mark.parametrize(
    "standing, reported",
    [({"ЛЗ": 0.0}, {"ЛЗ": 0.0}), ({"ЛП": 0.0, "ПП": 0.0, "ЛЗ": 0.0, "ПЗ": 0.0}, {})],
    ids=["стоит одно колесо", "стоят все, а /joint_states показывает команду"],
)
def test_wheels_that_stand_under_the_command_are_a_fault(tool, standing, reported):
    text, code = report_of(tool, (0.10, standing, reported))
    assert code == 1
    assert "ЛЗ на +0.10 — -100.0%" in text and "не состоялись" not in text


def test_plan_goes_there_and_back_and_stands_between(tool):
    plan = tool.build_plan([0.05, 0.1], duration=4.0, settle=1.0)
    commands = []
    moment = 0.0
    while (command := tool.command_at(plan, moment, 1.0)) is not None:
        commands.append(command)
        moment += 0.5
    runs = [command for index, command in enumerate(commands) if index == 0 or commands[index - 1] != command]
    assert runs == [0.0, 0.05, 0.0, -0.05, 0.0, 0.1, 0.0, -0.1, 0.0]
    assert moment == pytest.approx(4 * (4.0 + 1.0) + 1.0)


@pytest.mark.parametrize(
    "last, moves",
    [
        ((10.0, 1.01, 2.0, 3.13), False),
        ((10.0, 1.05, 2.0, 3.13), True),
        ((10.0, 1.0, 2.0, 3.23), True),
        ((10.0, 1.0, 2.0, -3.15), False),  # курс перешёл через ±180°, робот стоит
        ((9.4, 1.0, 2.0, 3.13), True),
        ((10.0, float("nan"), 2.0, 3.13), True),
    ],
    ids=["стоит", "сдвинулся", "повернулся", "через ±180°", "поза старая", "не число"],
)
def test_guard_stops_when_the_robot_is_not_on_the_stand(tool, last, moves):
    assert bool(tool.stand_verdict((5.0, 1.0, 2.0, 3.13), last, 10.1)) is moves


def frame(can_id: int, steps: int, packet: int = 27, length: int = 6) -> bytes:
    data = struct.pack(">ih", steps, 411).ljust(8, b"\0")
    return struct.pack("=IB3x8s", 0x80000000 | (packet << 8) | can_id, length, data)


class Bus:
    """Шина на приём без ожидания: кадры кончились — BlockingIOError, как у ядра."""

    def __init__(self, frames):
        self.frames = list(frames)

    def recv(self, _size):
        if not self.frames:
            raise BlockingIOError
        return self.frames.pop(0)


def test_only_tachometer_frames_are_taken_and_all_that_are_waiting(tool):
    tacho = {}
    tool.drain_tacho(Bus([frame(49, 700), frame(124, -5), frame(49, 1, packet=9), frame(49, 703)]), 12.5, tacho)
    assert tacho == {49: [(12.5, 700.0), (12.5, 703.0)], 124: [(12.5, -5.0)]}


def test_kernel_filter_passes_data_frames(tool, monkeypatch):
    """Бит ошибок (0x20000000) в маске превращает фильтр в «только кадры ошибок»: на живой шине — ни одного кадра."""
    options = {}

    class KernelSocket:
        def setsockopt(self, _level, option, value):
            options[option] = struct.unpack("=II", value)

        def bind(self, address):
            options["bind"] = address

        def setblocking(self, flag):
            options["blocking"] = flag

    for name in ("AF_CAN", "SOL_CAN_RAW", "CAN_RAW", "CAN_RAW_FILTER"):
        monkeypatch.setattr(tool.socket, name, name, raising=False)
    monkeypatch.setattr(tool.socket, "socket", lambda *_: KernelSocket())
    tool.open_bus("can0")

    wanted, mask = options["CAN_RAW_FILTER"]
    assert options["bind"] == ("can0",) and options["blocking"] is False
    assert not mask & 0x20000000
    assert (0x80000000 | (27 << 8) | 94) & mask == wanted & mask
    assert (0x80000000 | (9 << 8) | 94) & mask != wanted & mask


@pytest.mark.parametrize("arguments", [["--speeds", "0.9"], ["--speeds", "0"], ["--duration", "1"], ["--spin", "1"]])
def test_dangerous_and_unknown_keys_are_refused_before_ros(tool, arguments):
    with pytest.raises(SystemExit) as refused:
        tool.parse_args(arguments)
    assert refused.value.code == 2


def test_dead_bus_is_not_a_verdict_about_wheels(tool, monkeypatch):
    """Код 1 — «колесо едет не так»; упавшая шина — код 2."""

    def dead(_arguments):
        raise OSError(100, "Network is down")

    monkeypatch.setattr(tool, "run", dead)
    assert tool.main([]) == 2
