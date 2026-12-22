"""Заслонка меток: стоянка в виду метки не плодит узлы карты (#5404).

В режиме съёмки rtabmap оставляет в карте каждый узел, в кадре которого была метка, как бы мало робот ни
сдвинулся (``Rtabmap.cpp``, условие ``landmarksDetected.empty()``). Живой робот 10.12.2026: 223 узла за 243 с
стоянки у метки 21, шаг между соседними — 2.2 мм при пороге узла 100 мм.

``docker/main/scripts/rtabmap/tag_gate.py``: ``TagGate`` — расчёт, ``Relay`` — обвязка в узле сторожа позы.
ROS здесь не нужен: узел, типы сообщений и ответ сервиса параметров — подставные.
"""

from __future__ import annotations

import importlib.util
import math
import subprocess
import sys
import types
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
SCRIPTS = REPO_ROOT / "docker" / "main" / "scripts" / "rtabmap"
GATE_PATH = SCRIPTS / "tag_gate.py"
KEEPER_PATH = SCRIPTS / "pose_keeper.py"

_spec = importlib.util.spec_from_file_location("tag_gate", GATE_PATH)
tag_gate = importlib.util.module_from_spec(_spec)
sys.modules["tag_gate"] = tag_gate
_spec.loader.exec_module(tag_gate)

TAG = 21
#: Темп детектора на роботе (замер 11.12.2026: 27 сообщений за 6 с) и период обновления узла rtabmap.
DETECTOR_PERIOD_S = 1.0 / 4.5
UPDATE_PERIOD_S = 1.0
ODOM_PERIOD_S = 0.1


def mapping_gate() -> "tag_gate.TagGate":
    gate = tag_gate.TagGate()
    gate.set_mode(True)
    return gate


def drive(
    gate, seconds: float, speed_m_s: float = 0.0, turn_rad_s: float = 0.0, start=(0.0, 0.0, 0.0), offset_s: float = 0.0
):
    """Съёмка: одометрия 10 Гц, детектор 4.5 Гц. Возвращает времена пропущенных обнаружений."""
    passed = []
    next_detection = offset_s
    steps = int(round(seconds / ODOM_PERIOD_S))
    for step in range(steps + 1):
        now = offset_s + step * ODOM_PERIOD_S
        travelled = speed_m_s * (now - offset_s)
        gate.on_pose(start[0] + travelled, start[1], start[2] + turn_rad_s * (now - offset_s), now)
        while next_detection <= now:
            if gate.allow(TAG, next_detection):
                passed.append(next_detection)
            next_detection += DETECTOR_PERIOD_S
    return passed


def updates_with_tag(passed, seconds: float, offset_s: float = 0.0) -> int:
    """В скольких обновлениях узла (раз в секунду) метка была: rtabmap держит обнаружение до ближайшего обновления."""
    return len({math.floor((moment - offset_s) / UPDATE_PERIOD_S) for moment in passed if moment - offset_s < seconds})


# ── Расчёт ─────────────────────────────────────────────────────────────────


def test_standing_robot_gives_the_node_one_window_not_a_tag_every_second() -> None:
    # Живой робот 10.12.2026: 243 с стоянки у метки — 223 узла. С заслонкой метка попадает в одно обновление,
    # редко в два (окно легло на границу обновлений).
    gate = mapping_gate()
    passed = drive(gate, seconds=243.0)

    assert 1 <= updates_with_tag(passed, 243.0) <= 2
    assert passed[-1] - passed[0] <= tag_gate.WINDOW_S
    assert gate.windows == 1


def test_trembling_odometry_of_a_standing_robot_opens_no_new_window() -> None:
    # Тот же замер: шаг между соседними узлами — до 8.8 мм, поворот — до 0.72°. Порог узла — 0.1 м и 0.1 рад.
    gate = mapping_gate()
    passed = []
    for step in range(2400):
        now = step * ODOM_PERIOD_S
        gate.on_pose(0.0088 * math.sin(step), 0.0088 * math.cos(step), math.radians(0.72) * math.sin(step * 0.7), now)
        if gate.allow(TAG, now):
            passed.append(now)

    assert gate.windows == 1
    assert passed[-1] <= tag_gate.WINDOW_S


def test_driving_robot_gets_the_tag_into_every_update() -> None:
    # 0.15 м/с — боевая скорость: порог узла 0.1 м проходится за 0.67 с, окна идут подряд.
    gate = mapping_gate()
    passed = drive(gate, seconds=20.0, speed_m_s=0.15)

    assert updates_with_tag(passed, 20.0) == 20


def test_slow_robot_gets_a_window_per_node_step() -> None:
    # 0.02 м/с: узел rtabmap оставляет раз в 5 с (0.1 м), метка нужна так же часто, не каждую секунду.
    # Окно открывает первое обнаружение после порога, поэтому шаг окон чуть больше 0.1 м: на 1.2 м пути — 11 или 12.
    gate = mapping_gate()
    passed = drive(gate, seconds=60.0, speed_m_s=0.02)

    assert 1 + 11 <= gate.windows <= 1 + 12
    assert updates_with_tag(passed, 60.0) <= 2 * gate.windows


def test_turning_in_place_opens_a_window_per_angular_step() -> None:
    gate = mapping_gate()
    drive(gate, seconds=10.0, turn_rad_s=0.05)

    assert 1 + 4 <= gate.windows <= 1 + 5  # 0.5 рад поворота, порог 0.1 рад


def test_heading_step_is_measured_across_the_180_degree_seam() -> None:
    gate = mapping_gate()
    gate.on_pose(0.0, 0.0, math.radians(179.0), 0.0)
    assert gate.allow(TAG, 0.0)
    gate.on_pose(0.0, 0.0, math.radians(-179.0), 5.0)  # 2° через шов, порог 5.7°

    assert not gate.allow(TAG, 5.0)


def test_localization_passes_every_detection() -> None:
    # В localization узлы в базу не пишутся, а метка правит позу и стоя (#4346).
    gate = tag_gate.TagGate()
    gate.set_mode(False)
    passed = drive(gate, seconds=30.0)

    assert len(passed) == gate.seen
    assert gate.windows == 0


def test_unknown_mode_passes_every_detection() -> None:
    gate = tag_gate.TagGate()
    passed = drive(gate, seconds=10.0)

    assert len(passed) == gate.seen


def test_mapping_without_odometry_passes_every_detection() -> None:
    # Нет одометрии — не знаем, стоит ли робот. rtabmap без неё кадры не обрабатывает, узлов не прибавится.
    gate = mapping_gate()

    assert all(gate.allow(TAG, 0.2 * step) for step in range(50))


def test_stale_odometry_passes_and_fresh_one_closes_again() -> None:
    gate = mapping_gate()
    gate.on_pose(0.0, 0.0, 0.0, 0.0)
    assert gate.allow(TAG, 0.0)
    assert not gate.allow(TAG, 0.9)
    assert gate.allow(TAG, tag_gate.POSE_FRESH_S + 0.5)  # одометрия замолчала

    gate.on_pose(0.0, 0.0, 0.0, tag_gate.POSE_FRESH_S + 1.0)
    assert not gate.allow(TAG, tag_gate.POSE_FRESH_S + 1.0)


def test_one_stalled_step_of_the_keeper_loop_does_not_let_a_detection_through() -> None:
    # Песочница 11.12.2026: цикл узла сторожа пропустил пробуждение и простоял шаг ожидания (секунду); после него
    # обнаружение метки обработалось раньше накопившейся одометрии. Одометрия при этом шла — просто не прочитана.
    gate = mapping_gate()
    gate.on_pose(0.0, 0.0, 0.0, 0.0)
    assert gate.allow(TAG, 0.0)
    gate.on_pose(0.0, 0.0, 0.0, 10.0)

    assert not gate.allow(TAG, 11.3)  # поза «старше» шага ожидания, но робот никуда не делся
    assert tag_gate.POSE_FRESH_S > 2.0


def test_nan_odometry_is_not_a_pose() -> None:
    gate = mapping_gate()
    gate.on_pose(float("nan"), 0.0, 0.0, 0.0)

    assert gate.allow(TAG, 0.0)
    assert gate.windows == 0


def test_each_tag_has_its_own_window() -> None:
    gate = mapping_gate()
    gate.on_pose(0.0, 0.0, 0.0, 0.0)
    assert gate.allow(21, 0.0)
    gate.on_pose(0.0, 0.0, 0.0, 10.0)
    assert not gate.allow(21, 10.0)

    assert gate.allow(7, 10.0)  # вторую метку робот увидел позже, стоя на месте
    assert not gate.allow(21, 10.1)


def test_new_survey_starts_with_a_clean_slate() -> None:
    # Съёмку закончили и начали новую у той же метки: в новой карте метка обязана появиться.
    gate = mapping_gate()
    gate.on_pose(0.0, 0.0, 0.0, 0.0)
    assert gate.allow(TAG, 0.0)
    gate.on_pose(0.0, 0.0, 0.0, 5.0)
    assert not gate.allow(TAG, 5.0)

    assert gate.set_mode(False)
    assert gate.set_mode(True)
    gate.on_pose(0.0, 0.0, 0.0, 10.0)
    assert gate.allow(TAG, 10.0)


def test_set_mode_reports_only_a_change() -> None:
    gate = tag_gate.TagGate()

    assert not gate.set_mode(None)
    assert gate.set_mode(False)
    assert not gate.set_mode(False)
    assert gate.set_mode(True)
    assert gate.set_mode(None)


def test_zero_node_step_means_the_node_drops_nothing_and_the_gate_passes_all() -> None:
    gate = mapping_gate()
    gate.set_steps(0.0, 0.0)

    assert len(drive(gate, seconds=5.0)) == gate.seen


def test_window_is_shorter_than_the_node_update_and_longer_than_the_detector_period() -> None:
    assert DETECTOR_PERIOD_S < tag_gate.WINDOW_S < UPDATE_PERIOD_S
    assert tag_gate.POSE_FRESH_S >= 5 * ODOM_PERIOD_S


@pytest.mark.parametrize(
    "text, expected",
    [("true", True), ("True", True), (" false ", False), ("", None), (None, None), ("1", None)],
)
def test_mode_is_read_from_the_node_parameter(text, expected) -> None:
    assert tag_gate.mode_from_parameter(text) is expected


@pytest.mark.parametrize(
    "text, expected",
    [("0.1", 0.1), ("0.3", 0.3), ("0", 0.0), ("", 0.1), (None, 0.1), ("nan", 0.1), ("-1", 0.1), ("мало", 0.1)],
)
def test_node_step_is_read_from_the_parameter_or_the_rtabmap_default(text, expected) -> None:
    assert tag_gate.step_from_parameter(text, 0.1) == pytest.approx(expected)


def test_counts_are_handed_out_once() -> None:
    gate = mapping_gate()
    drive(gate, seconds=10.0)
    seen, passed, windows = gate.take_counts()

    assert seen > passed >= 1 and windows == 1
    assert gate.take_counts() == (0, 0, 0)


# ── Обвязка в узле сторожа ─────────────────────────────────────────────────


class Array:
    def __init__(self, ids=(), stamp=0.0):
        self.header = types.SimpleNamespace(stamp=stamp, frame_id="camera_color_optical_frame")
        self.detections = [types.SimpleNamespace(id=tag_id, family="tag36h11") for tag_id in ids]


class Odometry:
    pass


class GetParameters:
    class Request:
        def __init__(self):
            self.names = []


class Future:
    def __init__(self, values=None, error=None):
        self._values = values
        self._error = error
        self.finished = values is not None or error is not None

    def done(self):
        return self.finished

    def result(self):
        if self._error is not None:
            raise self._error
        return types.SimpleNamespace(
            values=[types.SimpleNamespace(type=4, string_value=value) for value in self._values]
        )


class Client:
    def __init__(self):
        self.ready = True
        self.answer = ("false", "0.1", "0.1")
        self.asked = []
        self.removed = []

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.asked.append(list(request.names))
        return Future(self.answer) if self.answer is not None else Future()

    def remove_pending_request(self, future):
        self.removed.append(future)


class Node:
    def __init__(self):
        self.published = []
        self.subscriptions = {}
        self.destroyed = []
        self.client = Client()
        self.service = None

    def create_publisher(self, _type, topic, _depth):
        return types.SimpleNamespace(publish=lambda message: self.published.append((topic, message)))

    def create_subscription(self, _type, topic, callback, _depth):
        self.subscriptions[topic] = callback
        return topic

    def destroy_subscription(self, subscription):
        self.destroyed.append(subscription)
        self.subscriptions.pop(subscription, None)

    def create_client(self, _type, name):
        self.service = name
        return self.client


class Clock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now


@pytest.fixture()
def rig():
    node, clock, lines = Node(), Clock(), []
    relay = tag_gate.Relay(
        node,
        "/detections",
        "/rtabmap/apriltag/detections",
        "/odom",
        "/rtabmap/rtabmap",
        lines.append,
        types=(Array, Odometry, GetParameters),
        clock=clock,
        pose_check=False,  # проверка позы метки (#5729) — в test_rtabmap_tag_pose_check.py
    )
    return types.SimpleNamespace(node=node, clock=clock, lines=lines, relay=relay)


def odom_message(x=0.0, y=0.0, yaw=0.0):
    orientation = types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))
    return types.SimpleNamespace(
        pose=types.SimpleNamespace(
            pose=types.SimpleNamespace(position=types.SimpleNamespace(x=x, y=y, z=0.0), orientation=orientation)
        )
    )


def step(rig, seconds: float) -> None:
    rig.clock.now += seconds
    rig.relay.tick()


def test_relay_asks_the_rtabmap_node_for_its_mode_and_node_steps(rig) -> None:
    rig.relay.tick()

    assert rig.node.service == "/rtabmap/rtabmap/get_parameters"
    assert rig.node.client.asked == [["Mem/IncrementalMemory", "RGBD/LinearUpdate", "RGBD/AngularUpdate"]]


def test_relay_in_localization_forwards_the_detector_message_untouched_and_does_not_listen_to_odometry(rig) -> None:
    rig.relay.tick()
    step(rig, 0.1)
    message = Array([21])
    for _ in range(20):
        rig.node.subscriptions["/detections"](message)

    assert rig.node.published == [("/rtabmap/apriltag/detections", message)] * 20
    assert "/odom" not in rig.node.subscriptions
    assert any("localization" in line for line in rig.lines)


def test_relay_in_mapping_listens_to_odometry_and_lets_one_window_through_while_the_robot_stands(rig) -> None:
    rig.node.client.answer = ("true", "0.1", "0.1")
    rig.relay.tick()
    step(rig, 0.1)
    assert "/odom" in rig.node.subscriptions

    for tick in range(600):  # минута: одометрия 10 Гц, детектор на каждом втором такте
        rig.node.subscriptions["/odom"](odom_message())
        if tick % 2 == 0:
            rig.node.subscriptions["/detections"](Array([21], stamp=rig.clock.now))
        step(rig, 0.1)

    stamps = [message.header.stamp for _topic, message in rig.node.published]
    assert 1 <= len(stamps) <= 4
    assert stamps[-1] - stamps[0] <= tag_gate.WINDOW_S
    assert any("снимает карту" in line for line in rig.lines)


def test_relay_reports_what_the_gate_held_back_once_a_minute_of_survey(rig) -> None:
    rig.node.client.answer = ("true", "0.1", "0.1")
    rig.relay.tick()
    step(rig, 0.1)
    for _ in range(620):
        rig.node.subscriptions["/odom"](odom_message())
        rig.node.subscriptions["/detections"](Array([21]))
        step(rig, 0.1)

    reports = [line for line in rig.lines if "обнаружений" in line]
    assert len(reports) == 1
    assert "окон 1" in reports[0]


def test_relay_drops_only_the_held_back_tag_from_a_message_with_two(rig) -> None:
    rig.node.client.answer = ("true", "0.1", "0.1")
    rig.relay.tick()
    step(rig, 0.1)
    rig.node.subscriptions["/odom"](odom_message())
    rig.node.subscriptions["/detections"](Array([21]))
    step(rig, 5.0)
    rig.node.subscriptions["/odom"](odom_message())
    rig.node.published.clear()

    both = Array([21, 7], stamp=42.0)
    rig.node.subscriptions["/detections"](both)

    ((_topic, sent),) = rig.node.published
    assert [detection.id for detection in sent.detections] == [7]
    assert sent.header is both.header
    assert [detection.id for detection in both.detections] == [21, 7]  # сообщение детектора не тронуто


def test_relay_publishes_nothing_for_an_empty_or_fully_held_back_message(rig) -> None:
    rig.node.client.answer = ("true", "0.1", "0.1")
    rig.relay.tick()
    step(rig, 0.1)
    rig.node.subscriptions["/odom"](odom_message())
    rig.node.subscriptions["/detections"](Array([21]))
    step(rig, 5.0)
    rig.node.subscriptions["/odom"](odom_message())
    rig.node.published.clear()

    rig.node.subscriptions["/detections"](Array([]))
    rig.node.subscriptions["/detections"](Array([21]))

    assert rig.node.published == []


def test_relay_follows_the_node_step_the_survey_was_started_with(rig) -> None:
    # Съёмка этажа шла с шагом узлов 0.3 м (сеансы 09–10.12): окно должно ждать те же 0.3 м.
    rig.node.client.answer = ("true", "0.3", "0.1")
    rig.relay.tick()
    step(rig, 0.1)
    rig.node.subscriptions["/odom"](odom_message(0.0))
    rig.node.subscriptions["/detections"](Array([21]))
    step(rig, 5.0)
    rig.node.published.clear()

    rig.node.subscriptions["/odom"](odom_message(0.2))
    rig.node.subscriptions["/detections"](Array([21]))
    assert rig.node.published == []

    rig.node.subscriptions["/odom"](odom_message(0.31))
    rig.node.subscriptions["/detections"](Array([21]))
    assert len(rig.node.published) == 1


def test_relay_leaving_the_survey_stops_listening_to_odometry_and_passes_everything(rig) -> None:
    rig.node.client.answer = ("true", "0.1", "0.1")
    rig.relay.tick()
    step(rig, 0.1)
    rig.node.subscriptions["/odom"](odom_message())
    rig.node.subscriptions["/detections"](Array([21]))

    rig.node.client.answer = ("false", "0.1", "0.1")
    step(rig, tag_gate.MODE_POLL_S)
    step(rig, 0.1)
    rig.node.published.clear()
    for _ in range(10):
        rig.node.subscriptions["/detections"](Array([21]))

    assert rig.node.destroyed == ["/odom"]
    assert len(rig.node.published) == 10


def test_relay_without_the_rtabmap_service_passes_everything(rig) -> None:
    rig.node.client.ready = False
    for _ in range(5):
        step(rig, tag_gate.MODE_POLL_S)
        rig.node.subscriptions["/detections"](Array([21]))

    assert rig.node.client.asked == []
    assert len(rig.node.published) == 5


def test_relay_forgets_the_mode_when_the_node_stops_answering(rig) -> None:
    rig.node.client.answer = ("true", "0.1", "0.1")
    rig.relay.tick()
    step(rig, 0.1)
    assert rig.relay.gate.mapping is True

    rig.node.client.answer = None  # запрос ушёл, ответа нет
    step(rig, tag_gate.MODE_POLL_S)
    step(rig, tag_gate.MODE_ANSWER_S + 0.1)

    assert rig.relay.gate.mapping is None
    assert len(rig.node.client.removed) == 1
    assert rig.node.destroyed == ["/odom"]


def test_relay_treats_a_failed_answer_as_unknown_mode(rig) -> None:
    rig.node.client.answer = ("true", "0.1", "0.1")
    rig.relay.tick()
    step(rig, 0.1)

    rig.node.client.call_async = lambda request: Future(error=RuntimeError("узел исчез"))
    step(rig, tag_gate.MODE_POLL_S)
    step(rig, 0.1)

    assert rig.relay.gate.mapping is None
    assert any("не ответил" in line for line in rig.lines)


def test_parameter_value_is_read_whatever_type_the_build_declares() -> None:
    assert tag_gate.parameter_text(types.SimpleNamespace(type=4, string_value="true")) == "true"
    assert tag_gate.parameter_text(types.SimpleNamespace(type=1, bool_value=True)) == "true"
    assert tag_gate.parameter_text(types.SimpleNamespace(type=3, double_value=0.3)) == "0.3"


def test_heading_is_read_from_the_odometry_quaternion() -> None:
    for degrees in (-170.0, -90.0, 0.0, 45.0, 179.0):
        yaw = math.radians(degrees)
        orientation = types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))

        assert tag_gate.yaw_of(orientation) == pytest.approx(yaw)


# ── Узел сторожа и его команды ──────────────────────────────────────────────


def _keeper():
    spec = importlib.util.spec_from_file_location("pose_keeper_for_tag_gate", KEEPER_PATH)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module  # dataclass ищет модуль класса по имени
    spec.loader.exec_module(module)
    return module


def test_keeper_node_gets_the_gate_only_with_both_topics(monkeypatch) -> None:
    keeper = _keeper()
    seen = []
    monkeypatch.setattr(keeper, "run_node", lambda arguments, ros_arguments: seen.append(arguments) or 0)

    assert keeper.main(["run", "--boot", "b1"]) == 0
    assert (
        keeper.main(
            [
                "run",
                "--boot",
                "b1",
                "--tags-in",
                "/detections",
                "--tags-out",
                "/rtabmap/apriltag/detections",
                "--tags-odom",
                "/odom",
            ]
        )
        == 0
    )

    assert (seen[0].tags_in, seen[0].tags_out) == ("", "")
    assert (seen[1].tags_in, seen[1].tags_out, seen[1].tags_odom, seen[1].tags_node) == (
        "/detections",
        "/rtabmap/apriltag/detections",
        "/odom",
        "/rtabmap/rtabmap",
    )
    assert seen[1].tags_pose_check == "on"  # проверка позы метки (#5729) включена, пока её не выключили ключом


def test_keeper_node_takes_the_pose_check_switch_and_refuses_anything_but_on_and_off(monkeypatch, capsys) -> None:
    keeper = _keeper()
    seen = []
    monkeypatch.setattr(keeper, "run_node", lambda arguments, ros_arguments: seen.append(arguments) or 0)
    keys = ["run", "--boot", "b1", "--tags-in", "/detections", "--tags-out", "/rtabmap/apriltag/detections"]

    assert keeper.main(keys + ["--tags-pose-check", "off"]) == 0
    assert seen[0].tags_pose_check == "off"
    with pytest.raises(SystemExit):
        keeper.main(keys + ["--tags-pose-check", "да"])
    assert "--tags-pose-check" in capsys.readouterr().err


def test_supervise_hands_the_gate_topics_to_the_node(monkeypatch) -> None:
    keeper = _keeper()
    commands = []
    monkeypatch.setattr(keeper, "supervise", lambda command: commands.append(command) or 0)

    keeper.main(
        [
            "supervise",
            "--state",
            "/maps/.last_pose.json",
            "--tags-in",
            "/detections",
            "--tags-out",
            "/rtabmap/apriltag/detections",
            "--ros-args",
            "-p",
            "use_sim_time:=true",
        ]
    )

    (command,) = commands
    assert command[2] == "run"
    assert command[command.index("--tags-in") + 1] == "/detections"
    assert command[command.index("--tags-out") + 1] == "/rtabmap/apriltag/detections"
    assert command[-3:] == ["--ros-args", "-p", "use_sim_time:=true"]


def test_start_pose_command_does_not_know_the_gate_keys() -> None:
    # start_rtabmap.sh зовёт start-pose до заслонки; её ключи понимают только supervise и run.
    result = subprocess.run(
        [sys.executable, str(KEEPER_PATH), "start-pose", "--tags-in", "/detections"],
        capture_output=True,
        text=True,
        timeout=30,
    )

    assert result.returncode == 2


def test_selftest_of_the_gate_fails_without_its_message_types() -> None:
    # На машине тестов apriltag_msgs нет — как в образе без заслонки: стартовый скрипт оставит узлу детектор.
    result = subprocess.run(
        [sys.executable, str(KEEPER_PATH), "selftest", "--tag-gate"],
        capture_output=True,
        text=True,
        timeout=30,
    )
    plain = subprocess.run([sys.executable, str(KEEPER_PATH), "selftest"], capture_output=True, text=True, timeout=30)

    try:
        import apriltag_msgs  # noqa: F401
    except ImportError:
        assert result.returncode == 1
        assert "заслонка меток не запустится" in result.stderr
    else:
        assert result.returncode == 0
    assert plain.returncode == 0


def test_keeper_node_wires_the_gate_and_steps_it_in_its_loop() -> None:
    import inspect

    code = inspect.getsource(_keeper().run_node)

    assert "tag_gate.Relay(" in code
    assert 'pose_check=arguments.tags_pose_check == "on"' in code
    assert code.index("tags.tick()") > code.index("executor.spin_once")
    # С заслонкой цикл просыпается чаще: пропущенное пробуждение задерживает метку не больше чем на этот шаг.
    assert "spin_step_s = SPIN_STEP_S if tags is None else TAGS_SPIN_STEP_S" in code
    assert "if arguments.tags_in and arguments.tags_out:" in code


# ── Ориентиры графа: потолочные метки в rtabmap не идут (#6760) ──────────────


@pytest.mark.parametrize(
    "text, inside, outside",
    [
        ("0-99", [0, 21, 48, 99], [100, 107, 150]),
        ("0-99,150", [0, 99, 150], [100, 149, 151]),
        (" 7 ", [7], [6, 8]),
        ("all", [0, 100, 107, 5000], []),
        ("", [0, 100, 5000], []),
        (None, [0, 100], []),
    ],
)
def test_tag_ids_are_parsed_from_ranges_and_single_numbers(text, inside, outside) -> None:
    ids = tag_gate.parse_tag_ids(text)
    assert all(tag_id in ids for tag_id in inside)
    assert not any(tag_id in ids for tag_id in outside)


@pytest.mark.parametrize("text", ["0-", "-5", "99-0", "стены", "0-99,,", "1.5"])
def test_a_wrong_tag_id_record_is_an_error_not_a_silent_all(text) -> None:
    with pytest.raises(ValueError):
        tag_gate.parse_tag_ids(text)


def test_landmarks_by_default_are_the_wall_tags_and_not_the_ceiling_ones() -> None:
    ids = tag_gate.parse_tag_ids(tag_gate.LANDMARK_TAG_IDS)
    assert 21 in ids and 48 in ids and 79 in ids  # стены мастерской и метка 79
    assert not any(tag_id in ids for tag_id in range(100, 108))  # листы потолка 100–107


def test_relay_never_sends_a_ceiling_tag_to_rtabmap_and_says_so_once(rig) -> None:
    rig.relay.tick()
    step(rig, 0.1)

    for _ in range(5):
        rig.node.subscriptions["/detections"](Array([104]))
    mixed = Array([21, 104], stamp=7.0)
    rig.node.subscriptions["/detections"](mixed)

    ((topic, sent),) = rig.node.published
    assert topic == "/rtabmap/apriltag/detections"
    assert [detection.id for detection in sent.detections] == [21]
    assert sent.header is mixed.header
    assert [detection.id for detection in mixed.detections] == [21, 104]  # сообщение детектора не тронуто
    assert len([line for line in rig.lines if "метка 104" in line]) == 1
    assert any("ориентиры карты — метки 0–99" in line for line in rig.lines)


def test_relay_with_all_tags_passes_the_ceiling_ones_too() -> None:
    node, clock, lines = Node(), Clock(), []
    relay = tag_gate.Relay(
        node,
        "/detections",
        "/rtabmap/apriltag/detections",
        "/odom",
        "/rtabmap/rtabmap",
        lines.append,
        types=(Array, Odometry, GetParameters),
        clock=clock,
        pose_check=False,
        tag_ids=tag_gate.parse_tag_ids("all"),
    )
    relay.tick()
    clock.now += 0.1
    relay.tick()
    message = Array([104])
    node.subscriptions["/detections"](message)

    assert node.published == [("/rtabmap/apriltag/detections", message)]
