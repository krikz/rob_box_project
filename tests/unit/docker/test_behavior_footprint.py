"""Голый контур поведениям Nav2 (#6302, опыт «тупик» 20.12.2026): ``docker/main/scripts/nav2/behavior_footprint.py``.

Поведения (Spin, BackUp, DriveOnHeading) проверяют столкновение по контуру из ``local_footprint_topic``. Штатно это
контур карты — с ``footprint_padding`` 0.03; в тупике такая проверка на клетках 5 см запирает все отъезды. Скрипт
публикует контур корпуса без запаса из тех же файлов параметров, что у узлов Nav2.

Здесь — разбор файлов параметров (боевой ``nav2_params.yaml`` и оверлеи сима), круг ``robot_radius`` как в Nav2,
режим ``--print`` стартового скрипта и сам узел на подменном rclpy: сообщение, период и тихая штатная остановка.
ROS не нужен.
"""

from __future__ import annotations

import math
import re
import sys
import types
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
NAV2_SCRIPTS = REPO / "docker" / "main" / "scripts" / "nav2"
PARAMS = REPO / "docker" / "main" / "config" / "nav2" / "nav2_params.yaml"
SIM_NAV2 = REPO / "src" / "rob_box_sim" / "config" / "nav2"
START = NAV2_SCRIPTS / "start_nav2_direct.sh"

sys.path.insert(0, str(NAV2_SCRIPTS))
import behavior_footprint  # noqa: E402
from behavior_footprint import (  # noqa: E402
    FootprintNotFound,
    bare_footprint,
    circle_footprint,
    footprint_from_files,
    merged_costmap_params,
    parse_footprint_string,
    split_ros_args,
)


def _robot_local_costmap() -> dict:
    document = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))
    return document["local_costmap"]["local_costmap"]["ros__parameters"]


# ── Контур из файлов параметров ───────────────────────────────────────────────


def test_robot_params_give_the_body_outline_without_padding():
    robot = _robot_local_costmap()
    points, frame = footprint_from_files([str(PARAMS)])
    assert points == [tuple(point) for point in yaml.safe_load(robot["footprint"])]
    assert frame == robot["robot_base_frame"] == "base_footprint"
    # Запас у карты есть и остаётся там: голый контур уже карты ровно на footprint_padding с каждой стороны.
    padding = robot["footprint_padding"]
    assert padding == pytest.approx(0.03)
    assert max(abs(x_value) for x_value, _ in points) == pytest.approx(0.3064)
    assert max(abs(y_value) for _, y_value in points) == pytest.approx(0.3025)


def test_sim_urdf_overlay_gives_the_same_outline_as_the_robot():
    robot_points, _ = footprint_from_files([str(PARAMS)])
    sim_points, sim_frame = footprint_from_files([str(PARAMS), str(SIM_NAV2 / "footprint_urdf.yaml")])
    assert sim_points == robot_points
    assert sim_frame == "base_footprint"


def test_sim_radius_overlay_gives_the_nav2_circle():
    """``footprint: "[]"`` + ``robot_radius`` — круг из 16 точек, как ``makeFootprintFromRadius``."""
    points, _ = footprint_from_files([str(PARAMS), str(SIM_NAV2 / "footprint_radius.yaml")])
    assert len(points) == 16
    assert points[0] == pytest.approx((0.45, 0.0))
    assert points[4] == pytest.approx((0.0, 0.45), abs=1e-12)
    assert all(math.hypot(x_value, y_value) == pytest.approx(0.45) for x_value, y_value in points)


def test_later_file_wins_like_params_file_order():
    first = {"local_costmap": {"local_costmap": {"ros__parameters": {"footprint": "[[1, 1], [1, -1], [-1, -1]]"}}}}
    second = {"local_costmap": {"local_costmap": {"ros__parameters": {"footprint": "[[2, 2], [2, -2], [-2, -2]]"}}}}
    unrelated = {"behavior_server": {"ros__parameters": {"footprint": "[[9, 9], [9, -9], [-9, -9]]"}}}
    merged = merged_costmap_params([first, second, unrelated, None])
    assert parse_footprint_string(merged["footprint"]) == [(2.0, 2.0), (2.0, -2.0), (-2.0, -2.0)]


def test_footprint_wins_over_radius_and_defaults_are_nav2_ones():
    points, frame = bare_footprint({"footprint": "[[0.1, 0.1], [0.1, -0.1], [-0.1, 0.0]]", "robot_radius": 5.0})
    assert points == [(0.1, 0.1), (0.1, -0.1), (-0.1, 0.0)]
    assert frame == "base_link"  # умолчание Costmap2DROS
    circle, _ = bare_footprint({})
    assert circle == circle_footprint(0.1)  # умолчание robot_radius Costmap2DROS


@pytest.mark.parametrize(
    "value",
    [
        "[[0.1, 0.1], [0.1, -0.1]]",  # меньше трёх точек
        "[[0.1, 0.1, 0.0], [0.1, -0.1], [0, 0]]",  # не пара
        "[[0.1, 0.1], [0.1, -0.1], [true, 0]]",  # не число
        "[[0.1, 0.1], [0.1, -0.1], [0, 0]",  # не разбирается
        "0.45",  # не список
    ],
)
def test_bad_footprint_is_refused_not_guessed(value):
    with pytest.raises(FootprintNotFound):
        parse_footprint_string(value)


@pytest.mark.parametrize("radius", [0.0, -0.3, "0.45", True])
def test_bad_radius_is_refused(radius):
    with pytest.raises(FootprintNotFound):
        bare_footprint({"footprint": "[]", "robot_radius": radius})


def test_missing_file_is_refused(tmp_path):
    with pytest.raises(FootprintNotFound):
        footprint_from_files([str(tmp_path / "nope.yaml")])
    with pytest.raises(FootprintNotFound):
        footprint_from_files([])


# ── Режим --print для start_nav2_direct.sh ──────────────────────────────────


def test_print_mode_prints_one_line_and_exits_zero(capsys):
    code = behavior_footprint.main(["--print", str(PARAMS), str(SIM_NAV2 / "footprint_urdf.yaml")])
    out = capsys.readouterr().out.strip().splitlines()
    assert code == 0
    points = "[[0.3064, 0.3025], [0.3064, -0.3025], [-0.3036, -0.3025], [-0.3036, 0.3025]]"
    assert out == [f"кадр base_footprint, 4 точек: {points}"]


def test_print_mode_refusal_has_code_two_and_no_deploy_alarm_words(capsys, tmp_path):
    broken = tmp_path / "broken.yaml"
    broken.write_text(
        'local_costmap:\n  local_costmap:\n    ros__parameters:\n      footprint: "[[1, 1]"\n',
        encoding="utf-8",
    )
    code = behavior_footprint.main(["--print", str(broken)])
    captured = capsys.readouterr()
    assert code == behavior_footprint.EXIT_NO_FOOTPRINT == 2
    assert captured.out == ""
    assert "голый контур поведениям не прочитан" in captured.err
    # Проверка журналов деплоя (scripts/ci/deployment_issue_dedup.py) считает эти слова отказом; отказ здесь не
    # авария — поведения остаются на контуре карты.
    assert not re.search(r"\b(critical|fatal|error|exception|traceback|failure)\b|failed to", captured.err, re.I)


def test_ros_args_are_split_off():
    assert split_ros_args(["a.yaml", "b.yaml", "--ros-args", "-p", "use_sim_time:=true"]) == (
        ["a.yaml", "b.yaml"],
        ["--ros-args", "-p", "use_sim_time:=true"],
    )
    assert split_ros_args(["a.yaml"]) == (["a.yaml"], [])


# ── Узел на подменном rclpy ──────────────────────────────────────────────────


class _ExternalShutdown(Exception):
    pass


def _fake_ros(monkeypatch, spin_raises):
    calls = {"timers": [], "published": [], "init_args": None, "destroyed": False, "shutdown": 0}

    class Stamp:
        def to_msg(self):
            return "stamp"

    class Clock:
        def now(self):
            return Stamp()

    class Logger:
        def info(self, text):
            calls["log"] = text

    class Publisher:
        def publish(self, message):
            calls["published"].append((message.header.frame_id, list(message.polygon.points), message.header.stamp))

    class Node:
        def create_publisher(self, msg_type, topic, depth):
            calls["publisher"] = (msg_type.__name__, topic, depth)
            return Publisher()

        def get_logger(self):
            return Logger()

        def get_clock(self):
            return Clock()

        def create_timer(self, period, callback):
            calls["timers"].append(period)
            callback()

        def destroy_node(self):
            calls["destroyed"] = True

    def init(args=None):
        calls["init_args"] = args

    def create_node(name):
        calls["node_name"] = name
        return Node()

    def spin(node):
        raise spin_raises()

    def try_shutdown():
        calls["shutdown"] += 1

    rclpy = types.ModuleType("rclpy")
    rclpy.init = init
    rclpy.create_node = create_node
    rclpy.spin = spin
    rclpy.try_shutdown = try_shutdown
    executors = types.ModuleType("rclpy.executors")
    executors.ExternalShutdownException = _ExternalShutdown

    class Header:
        def __init__(self):
            self.frame_id = ""
            self.stamp = None

    class Polygon:
        def __init__(self):
            self.points = []

    class PolygonStamped:
        def __init__(self):
            self.header = Header()
            self.polygon = Polygon()

    class Point32:
        def __init__(self, x=0.0, y=0.0, z=0.0):
            self.x, self.y, self.z = x, y, z

        def __eq__(self, other):
            return (self.x, self.y, self.z) == (other.x, other.y, other.z)

    geometry_msgs = types.ModuleType("geometry_msgs")
    geometry_msgs_msg = types.ModuleType("geometry_msgs.msg")
    geometry_msgs_msg.PolygonStamped = PolygonStamped
    geometry_msgs_msg.Point32 = Point32
    geometry_msgs.msg = geometry_msgs_msg
    monkeypatch.setitem(sys.modules, "rclpy", rclpy)
    monkeypatch.setitem(sys.modules, "rclpy.executors", executors)
    monkeypatch.setitem(sys.modules, "geometry_msgs", geometry_msgs)
    monkeypatch.setitem(sys.modules, "geometry_msgs.msg", geometry_msgs_msg)
    return calls, Point32


@pytest.mark.parametrize("stop", [_ExternalShutdown, KeyboardInterrupt])
def test_node_publishes_bare_outline_and_stops_quietly(monkeypatch, stop):
    """SIGTERM от stop_nodes под rmw_zenoh — ExternalShutdownException из spin: код 0, узел убран, без трассы."""
    calls, point = _fake_ros(monkeypatch, stop)
    ros_args = ["--ros-args", "-p", "use_sim_time:=true", "-r", "__node:=behavior_footprint"]
    code = behavior_footprint.main([str(PARAMS), *ros_args])
    assert code == 0
    assert calls["init_args"] == ["behavior_footprint", *ros_args]
    assert calls["node_name"] == behavior_footprint.NODE_NAME
    assert calls["publisher"] == ("PolygonStamped", behavior_footprint.TOPIC, 1)
    assert calls["timers"] == [behavior_footprint.PERIOD_S]
    # Первое сообщение — сразу, второе — от таймера; в обоих голый контур корпуса в base_footprint со штампом.
    assert len(calls["published"]) == 2
    body = [point(0.3064, 0.3025), point(0.3064, -0.3025), point(-0.3036, -0.3025), point(-0.3036, 0.3025)]
    for frame, points, stamp in calls["published"]:
        assert frame == "base_footprint"
        assert stamp == "stamp"
        assert points == body
    assert calls["destroyed"] and calls["shutdown"] == 1
    assert "голый контур поведениям" in calls["log"]


# ── Связка со стартовым скриптом и параметрами ───────────────────────────────


def test_start_script_gives_behavior_server_the_same_topic():
    text = START.read_text(encoding="utf-8")
    assert f"-p local_footprint_topic:={behavior_footprint.TOPIC}" in text
    assert f"-r __node:={behavior_footprint.NODE_NAME}" in text


def test_publisher_starts_before_behavior_server():
    text = START.read_text(encoding="utf-8")
    publisher = text.index('python3 /scripts/behavior_footprint.py "$PARAMS"')
    server = text.index("ros2 run nav2_behaviors behavior_server")
    assert publisher < server


def test_params_keep_the_map_outline_for_the_switch_off():
    document = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))
    behavior_server = document["behavior_server"]["ros__parameters"]
    assert behavior_server["local_footprint_topic"] == "local_costmap/published_footprint"
