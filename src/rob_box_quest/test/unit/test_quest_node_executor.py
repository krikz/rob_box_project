"""Исполнитель узла консоли не ждёт тяжёлой работы, и сам он — на событиях (#2618).

Зачем. ``rclpy.spin`` на каждое пробуждение пересобирает набор ожидания из всех подписок узла (их около пятидесяти):
консоль площадки без единого оператора занимала 40 % ядра. ``EventsExecutor`` занимает 3 %, но очередь у него одна:
таймеры — тик руля 30 Гц и сторож тишины — стоят в ней вместе с сообщениями. Поэтому кодирование кадров и карты ушло
в ``FrameWorker``: в колбэке остаётся только «отдать кадр в работу».

Здесь проверяется договор узла, без ROS (заглушки — в ``conftest.py``). Настоящий процесс под настоящим исполнителем
запускает и останавливает ``test_quest_node_constructs.py``.
"""

from __future__ import annotations

import ast
import logging
import threading
from pathlib import Path
from types import SimpleNamespace

import pytest

from conftest import quest_node_mod  # noqa: F401  — фикстура ставит ROS-stub

from rob_box_quest.streams.frame_worker import FrameWorker

PACKAGE = Path(__file__).resolve().parents[2] / "rob_box_quest"
LOG_LEVELS = {"debug", "info", "warning", "warn", "error", "fatal"}
JPEG = b"\xff\xd8\xff\xd9"
PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"
DEPTH_HEADER = b"\x00" * 12
MAP_POSE = (1.0, 2.0, 0.5)


class _Bridge:
    """Мост, который только запоминает, что через него ушло."""

    def __init__(self) -> None:
        self.sent: list[tuple] = []

    def publish_frame(self, name: str, payload: bytes) -> None:
        self.sent.append((name, payload))

    def on_map(self, message, pose) -> None:
        self.sent.append(("map_2d", pose))


class _Queue:
    """Рабочий поток, который ничего не делает сам: тест видит, что ему отдали."""

    def __init__(self) -> None:
        self.jobs: list[tuple] = []

    def submit(self, stream: str, job) -> None:
        self.jobs.append((stream, job))


def _host(worker) -> SimpleNamespace:
    return SimpleNamespace(
        bridge=_Bridge(),
        _frame_worker=worker,
        _map_fetcher=SimpleNamespace(note_map=lambda: None),
        _map_pose=lambda: MAP_POSE,
    )


def _image(data: bytes, image_format: str = "bgr8; jpeg compressed") -> SimpleNamespace:
    return SimpleNamespace(
        data=data, format=image_format, header=SimpleNamespace(stamp=SimpleNamespace(sec=5, nanosec=0))
    )


@pytest.mark.parametrize(
    ("callback", "stream", "data"),
    [
        ("_on_camera_image", "camera_rear", JPEG),
        ("_on_ceiling_image", "camera_ceiling", JPEG),
        ("_on_depth_image", "camera_oak_depth", DEPTH_HEADER + PNG_SIGNATURE),
        ("_on_map", "map_2d", b"\x00"),
    ],
)
def test_callback_hands_the_frame_over_and_returns(quest_node_mod, monkeypatch, callback, stream, data):  # noqa: F811
    """Колбэк ничего не кодирует и не отправляет: этим займётся рабочий поток."""
    monkeypatch.setattr(quest_node_mod, "depth_compressed_to_jpeg", lambda png: JPEG)
    queue = _Queue()
    host = _host(queue)

    getattr(quest_node_mod.QuestNode, callback)(host, _image(data))

    assert host.bridge.sent == [], "кадр отправлен прямо из колбэка — исполнитель ждал кодирования"
    assert [name for name, _job in queue.jobs] == [stream]
    queue.jobs[0][1]()
    assert [name for name, _payload in host.bridge.sent] == [stream]


@pytest.mark.parametrize("callback", ["_on_camera_image", "_on_ceiling_image", "_on_depth_image"])
def test_empty_frame_is_not_handed_over(quest_node_mod, callback):  # noqa: F811
    queue = _Queue()

    getattr(quest_node_mod.QuestNode, callback)(_host(queue), _image(b""))

    assert queue.jobs == []


def test_depth_without_png_is_skipped_with_a_line_in_the_journal(quest_node_mod, caplog):  # noqa: F811
    """Глубина в RVL: раньше предупреждение падало с TypeError и роняло весь узел, теперь кадр просто пропущен."""
    worker = FrameWorker()
    host = _host(worker)

    with caplog.at_level(logging.WARNING, logger="rob_box_quest.streams.frame_worker"):
        quest_node_mod.QuestNode._on_depth_image(host, _image(DEPTH_HEADER + b"RVL" * 20, "16UC1; compressedDepth rvl"))
        done = threading.Event()
        worker.submit("drain", done.set)
        assert done.wait(5.0)
    worker.stop()

    assert host.bridge.sent == []
    messages = [record.getMessage() for record in caplog.records]
    assert len(messages) == 1
    assert "camera_oak_depth" in messages[0]
    assert "нет PNG" in messages[0]
    assert "compressedDepth rvl" in messages[0]


def _main_calls() -> list[str]:
    tree = ast.parse((PACKAGE / "quest_node.py").read_text(encoding="utf-8"))
    main = next(node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "main")
    return [ast.unparse(node) for node in ast.walk(main) if isinstance(node, ast.Call)]


def test_main_spins_the_node_on_the_events_executor():
    calls = _main_calls()

    assert "EventsExecutor()" in calls
    assert "executor.add_node(node)" in calls
    assert "executor.spin()" in calls
    assert not [call for call in calls if call.startswith("rclpy.spin")], "rclpy.spin — это прежние 40 % ядра в покое"


def test_ros_logger_gets_one_ready_message():
    """Логгер rclpy — не logging: ``warning("… %s", x)`` у него падает с TypeError и роняет узел вместе с колбэком."""
    wrong = []
    for path in sorted(PACKAGE.rglob("*.py")):
        for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
            if not (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)):
                continue
            logger = node.func.value
            is_ros_logger = (
                isinstance(logger, ast.Call)
                and isinstance(logger.func, ast.Attribute)
                and logger.func.attr == "get_logger"
            )
            if is_ros_logger and node.func.attr in LOG_LEVELS and len(node.args) > 1:
                wrong.append(f"{path.relative_to(PACKAGE).as_posix()}:{node.lineno} {ast.unparse(node)[:100]}")

    assert not wrong, f"подставьте значения в строку сами (f-строка): {wrong}"
