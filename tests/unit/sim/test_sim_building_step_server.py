"""Сервер шагов стенда этажа (#5317): исход шага и очередь — без ROS.

``building_step.py`` тянет rclpy, Nav2 и ``route.py`` из контейнера сима — здесь они заглушки. Проверяется то, что
решает сам сервер: шаг всегда кончается строкой итога (оркестр ждёт ``.rc``), ошибка шага не роняет сервер, SIGINT
прерывает шаг и снимает цели, SIGTERM — выход; из очереди берётся только дописанная команда.
"""

from __future__ import annotations

import importlib
import io
import os
import sys
import time
import types
from pathlib import Path

import pytest

from rob_box_sim import step_spool as ss

VIDEO_DIR = Path(__file__).resolve().parents[3] / "scripts" / "hil" / "video"


@pytest.fixture
def step(monkeypatch):
    stubs = {
        "rclpy": types.ModuleType("rclpy"),
        "rclpy.action": types.ModuleType("rclpy.action"),
        "rclpy.signals": types.ModuleType("rclpy.signals"),
        "geometry_msgs": types.ModuleType("geometry_msgs"),
        "geometry_msgs.msg": types.ModuleType("geometry_msgs.msg"),
        "nav2_msgs": types.ModuleType("nav2_msgs"),
        "nav2_msgs.action": types.ModuleType("nav2_msgs.action"),
        "route": types.ModuleType("route"),
    }
    stubs["rclpy"].spin_once = lambda *a, **k: None
    stubs["rclpy"].spin_until_future_complete = lambda *a, **k: None
    stubs["rclpy.action"].ActionClient = object
    stubs["rclpy.signals"].SignalHandlerOptions = types.SimpleNamespace(NO="NO")
    stubs["geometry_msgs.msg"].PoseWithCovarianceStamped = object
    stubs["geometry_msgs.msg"].Twist = object
    stubs["nav2_msgs.action"].NavigateToPose = object
    stubs["route"].NAV_NODE = "bt_navigator"
    stubs["route"].TIMEOUT = 200.0
    try:
        import fcntl  # noqa: F401 — замок очереди; под Windows модуля нет, а здесь он не нужен
    except ImportError:
        stubs["fcntl"] = types.ModuleType("fcntl")
    for name, module in stubs.items():
        monkeypatch.setitem(sys.modules, name, module)
    monkeypatch.syspath_prepend(str(VIDEO_DIR))
    monkeypatch.delitem(sys.modules, "building_step", raising=False)
    module = importlib.import_module("building_step")
    yield module
    sys.modules.pop("building_step", None)


def _serve(step, monkeypatch, argv, run_step=None, cancel=None):
    raw = io.StringIO()
    out = ss.StepOutput(raw)
    monkeypatch.setattr(sys, "stdout", out)
    if run_step is not None:
        monkeypatch.setattr(step, "run_step", run_step)
    if cancel is not None:
        monkeypatch.setattr(step, "cancel_all_goals", cancel)
    command = ss.Command("007_step", tuple(argv))
    error = None
    try:
        step.serve_one(object(), types.SimpleNamespace(ready=lambda: None), out, command)
    except BaseException as exc:  # noqa: BLE001 — проверяем, что именно вылетело
        error = exc
    lines = raw.getvalue().splitlines()
    body = [line.split("\t", 2)[2] for line in lines if line.startswith(ss.TAG + "\t007_step\t")]
    return body, error


def test_finished_step_is_framed_by_begin_and_its_code(step, monkeypatch):
    def run_step(n, a, nav):
        print(f"EVENT MARK sim=1.0 name={a.args[0]}", flush=True)
        return 0

    body, error = _serve(step, monkeypatch, ["mark", "here"], run_step=run_step)
    assert error is None
    assert body == [ss.BEGIN, "EVENT MARK sim=1.0 name=here", f"{ss.RC}0"]


def test_bad_arguments_end_the_step_with_code_2_and_the_reason_in_its_log(step, monkeypatch):
    body, error = _serve(step, monkeypatch, ["nosuchstep"])
    assert error is None
    assert body[0] == ss.BEGIN and body[-1] == f"{ss.RC}2"
    assert any("invalid choice" in line for line in body), "причина — в журнале шага, а не сервера"


def test_failed_step_does_not_bring_the_server_down(step, monkeypatch):
    def run_step(n, a, nav):
        raise AssertionError("нет /navigate_to_pose")

    body, error = _serve(step, monkeypatch, ["goto", "hall"], run_step=run_step)
    assert error is None
    assert body[-1] == f"{ss.RC}1"
    assert any("нет /navigate_to_pose" in line for line in body)


def test_sigint_aborts_the_step_and_cancels_nav2_goals(step, monkeypatch):
    cancelled = []

    def run_step(n, a, nav):
        raise KeyboardInterrupt

    body, error = _serve(step, monkeypatch, ["goto", "hall"], run_step=run_step, cancel=cancelled.append)
    assert error is None, "SIGINT прерывает шаг, сервер живёт дальше"
    assert len(cancelled) == 1
    assert any("STEP_ABORTED SIGINT" in line for line in body)
    assert body[-1] == f"{ss.RC}130"


def test_sigterm_still_writes_the_code_and_stops_the_server(step, monkeypatch):
    def run_step(n, a, nav):
        raise step.ServerStop()

    body, error = _serve(step, monkeypatch, ["probe"], run_step=run_step)
    assert isinstance(error, step.ServerStop)
    assert body[-1] == f"{ss.RC}143"


def test_queue_gives_only_finished_commands_and_drops_abandoned_ones(step, tmp_path):
    spool = tmp_path / "spool"
    spool.mkdir()
    (spool / "002_mark.cmd").write_text(ss.command_text("002_mark", ["mark", "b"]), encoding="utf-8")
    (spool / "001_mark.cmd").write_text(ss.command_text("001_mark", ["mark", "a"]), encoding="utf-8")
    fresh = spool / "003_mark.cmd"
    fresh.write_text(ss.command_text("003_mark", ["mark", "c"])[:20], encoding="utf-8")  # ещё пишется
    stale = spool / "000_old.cmd"
    stale.write_text("building-step/1\n000_old\nmark\n", encoding="utf-8")  # бросили на полпути
    old = time.time() - ss.PARTIAL_GRACE_S - 5
    os.utime(stale, (old, old))
    (spool / ".lock").write_text("", encoding="utf-8")

    first = step.next_command(str(spool))
    second = step.next_command(str(spool))
    third = step.next_command(str(spool))
    assert (first.label, first.argv) == ("001_mark", ("mark", "a"))
    assert (second.label, second.argv) == ("002_mark", ("mark", "b"))
    assert third is None, "недописанную команду сервер не берёт"
    assert sorted(p.name for p in spool.iterdir()) == [".lock", "003_mark.cmd"], "взятые и брошенные — убраны"
