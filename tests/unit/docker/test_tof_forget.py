"""Срок жизни меток дальномеров в глобальной карте (#6972): ``docker/main/scripts/nav2/tof_forget.py``.

Метку дальномера стирает только его же луч, а робот, объехавший поддон, туда больше не смотрит. Узел раз в
``PERIOD_S`` просит глобальную карту забыть слой дальномеров вдали от робота. Здесь — имена слоя и сервиса, размер
квадрата против того, что датчики видят, и сам узел на подменном rclpy. ROS не нужен; с настоящим Nav2 узел проверен
в симе, команда запуска — в test_main_scripts_use_sim_time.py.
"""

from __future__ import annotations

import re
import sys
import types
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
OVERLAY = REPO / "docker" / "main" / "config" / "nav2" / "tof.yaml"
XACRO = REPO / "src" / "rob_box_description" / "urdf" / "rob_box.xacro"

sys.path.insert(0, str(REPO / "docker" / "main" / "scripts" / "nav2"))
sys.path.insert(0, str(REPO / "scripts" / "ci"))
sys.path.insert(0, str(REPO / "src" / "rob_box_nav_common"))

import tof_forget  # noqa: E402
from deployment_issue_dedup import CRITICAL_MATCH_RE  # noqa: E402
from rob_box_nav_common import tof_zones  # noqa: E402

ROS_ARGS = ["--ros-args", "-p", "use_sim_time:=true", "-r", "__node:=tof_forget"]


# ── Слой, сервис и квадрат ───────────────────────────────────────────────────


def test_forgets_the_layer_that_reads_the_sensors_and_no_other():
    layers = yaml.safe_load(OVERLAY.read_text(encoding="utf-8"))["global_costmap"]["global_costmap"]["ros__parameters"]
    reading = [name for name, layer in layers.items() if tof_zones.POINTS_TOPIC in str(layer)]
    assert reading == [tof_forget.LAYER]
    assert tof_forget.LAYER in layers["plugins"]


def test_keeps_everything_the_sensors_can_still_check():
    """Сторона квадрата — ``reset_distance``: внутри лежит всё, до чего датчики достают, при любом повороте робота."""
    mounts = re.findall(r'<xacro:tof_sensor name="\w+" x="([-\d.]+)" y="([-\d.]+)"', XACRO.read_text(encoding="utf-8"))
    assert len(mounts) == len(tof_zones.SENSORS)
    outermost = max(abs(float(offset)) for mount in mounts for offset in mount)
    assert outermost + tof_zones.DEFAULT_RANGE_M < tof_forget.KEEP_M / 2


# ── Узел на подменном rclpy ──────────────────────────────────────────────────


class _ExternalShutdown(Exception):
    pass


class _Answer:
    """Ответ сервиса: готов сразу."""

    def __init__(self, success, broken):
        self._success, self._broken = success, broken

    def exception(self):
        return self._broken

    def result(self):
        return types.SimpleNamespace(success=self._success)

    def add_done_callback(self, callback):
        callback(self)


def _run(monkeypatch, *, ready=True, success=True, broken=None, stop=KeyboardInterrupt):
    """Прогнать узел: один такт таймера, затем остановка ``stop``. Отдаёт всё, что узел сделал."""
    calls = {"requests": [], "info": [], "warnings": [], "destroyed": 0, "shutdown": 0}
    timers = []

    class Client:
        def service_is_ready(self):
            return ready

        def call_async(self, request):
            calls["requests"].append(request)
            return _Answer(success, broken)

    class Node:
        def create_client(self, srv_type, name):
            calls["service"] = (srv_type.__name__, name)
            return Client()

        def create_timer(self, period, callback):
            calls["period"] = period
            timers.append(callback)

        def get_logger(self):
            return types.SimpleNamespace(info=calls["info"].append, warning=calls["warnings"].append)

        def destroy_node(self):
            calls["destroyed"] += 1

    class ClearCostmapExceptRegion:
        class Request(types.SimpleNamespace):
            pass

    def spin(node):
        for tick in timers:
            tick()
        raise stop()

    def try_shutdown():
        calls["shutdown"] += 1

    rclpy = types.ModuleType("rclpy")
    rclpy.init = lambda args=None: calls.update(init_args=args)
    rclpy.create_node = lambda name: calls.update(node=name) or Node()
    rclpy.spin = spin
    rclpy.try_shutdown = try_shutdown
    executors = types.ModuleType("rclpy.executors")
    executors.ExternalShutdownException = _ExternalShutdown
    services = types.ModuleType("nav2_msgs.srv")
    services.ClearCostmapExceptRegion = ClearCostmapExceptRegion
    modules = {
        "rclpy": rclpy,
        "rclpy.executors": executors,
        "nav2_msgs": types.ModuleType("nav2_msgs"),
        "nav2_msgs.srv": services,
    }
    for name, module in modules.items():
        monkeypatch.setitem(sys.modules, name, module)
    calls["code"] = tof_forget.main(ROS_ARGS)
    return calls


def test_asks_the_global_map_once_per_period(monkeypatch):
    calls = _run(monkeypatch)
    assert calls["service"] == ("ClearCostmapExceptRegion", "/global_costmap/clear_except_global_costmap")
    assert calls["period"] == tof_forget.PERIOD_S == 180.0
    assert [vars(request) for request in calls["requests"]] == [
        {"reset_distance": tof_forget.KEEP_M, "plugins": ["tof_layer"]}
    ]
    assert calls["warnings"] == []
    assert calls["info"] == ["раз в 180 с забываю tof_layer дальше квадрата 3.3 м вокруг робота"]


@pytest.mark.parametrize(
    "answer, reason",
    [
        ({"ready": False}, "нет сервиса /global_costmap/clear_except_global_costmap"),
        ({"success": False}, "карта отказала, причина — в журнале global_costmap"),
        ({"broken": RuntimeError("связь потеряна")}, "clear_except_global_costmap не ответил (связь потеряна)"),
    ],
)
def test_refusal_is_one_warning_and_the_node_lives_on(monkeypatch, answer, reason):
    calls = _run(monkeypatch, **answer)
    assert len(calls["warnings"]) == 1
    assert reason in calls["warnings"][0]
    assert calls["warnings"][0].endswith("повтор через 180 с")
    assert calls["code"] == 0
    # Проверка журналов выкатки считает эти слова аварией, а здесь робот едет как ехал.
    assert not CRITICAL_MATCH_RE.search(calls["warnings"][0])


@pytest.mark.parametrize("stop", [_ExternalShutdown, KeyboardInterrupt])
def test_stops_quietly_with_the_nav2_nodes(monkeypatch, stop):
    """SIGTERM от stop_nodes под rmw_zenoh — ExternalShutdownException из spin: код 0, без трассы."""
    calls = _run(monkeypatch, stop=stop)
    assert calls["code"] == 0
    assert calls["init_args"] == ["tof_forget", *ROS_ARGS]
    assert calls["node"] == tof_forget.NODE_NAME
    assert (calls["destroyed"], calls["shutdown"]) == (1, 1)
