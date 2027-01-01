"""Узел зрения выходит, когда работавший инференс не возвращается (issue #5365).

Замер 10.12.2026, Vision Pi: служба ``hailort_service`` перезапустилась под
работающими ``vision-hailo`` и ``vision-face``. Оба узла остались в degraded,
звали мёртвый конвейер дважды в секунду, набирали 2-4 МБ/с и через 4 и 8
минут были убиты по OOM; только после этого docker поднял их заново.

Контракт:
  * инференс на реальном кадре уже проходил и не проходит
    ``infer_failure_exit_sec`` секунд подряд — процесс выходит с кодом 1;
  * инференс не прошёл ни разу (нет HEF, устройство занято) — узел не
    выходит, иначе контейнер перезапускался бы по кругу;
  * тики без нового кадра «работавшим инференсом» не считаются: лоадер на
    них не вызывается.

Нода собирается через ``__new__``, минуя ``__init__`` (тот же приём, что в
``test_vision_heartbeat.py``); часы и выход из процесса подменены.

Запуск:
    python -m pytest src/rob_box_perception/test/unit/test_vision_infer_lost_exit.py -v -o addopts=""
"""

from __future__ import annotations

import importlib
import sys
import types
from pathlib import Path

import numpy as np
import pytest

_HERE = Path(__file__).resolve()
_PKG_ROOT = _HERE.parents[2]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

heartbeat_mod = importlib.import_module('rob_box_perception.utils.heartbeat')

pytest.importorskip('rclpy')

from rob_box_perception.vision_hailo_node import (  # noqa: E402
    DEFAULT_INFER_FAILURE_EXIT_SEC,
    VisionHailoNode,
)

#: Ошибка из журнала vision-hailo 10.12.2026 03:30:58Z, как её видит нода.
SERVICE_LOST = RuntimeError(
    "HailoRT run() failed: HailoRTException('libhailort failed with error: 77 (HAILO_RPC_FAILED)')"
)


class _Exited(Exception):
    """Вместо настоящего os._exit: после выхода процесс дальше не идёт."""

    def __init__(self, code: int) -> None:
        super().__init__(f'exit {code}')
        self.code = code


class _Clock:
    def __init__(self) -> None:
        self.now = 1000.0

    def __call__(self) -> float:
        return self.now


class _Logger:
    def __init__(self) -> None:
        self.fatal_lines: list = []

    def fatal(self, text: str) -> None:
        self.fatal_lines.append(text)

    def error(self, *_a, **_kw) -> None:
        pass

    def warning(self, *_a, **_kw) -> None:
        pass

    def info(self, *_a, **_kw) -> None:
        pass


class _Loader:
    """Лоадер, который проходит или падает по команде теста."""

    def __init__(self) -> None:
        self.failure: Exception | None = None
        self.images: list = []

    def infer(self, frame_id, image):  # noqa: D401 — duck-typed HEFLoader API
        self.images.append(image)
        if self.failure is not None:
            raise self.failure
        return []


class _Gaze:
    """Источник кадра: живая камера на каждый вопрос даёт новый кадр, без камеры — None."""

    def __init__(self, alive: bool) -> None:
        self.alive = alive
        self._stamp = 0.0

    def poll_latest(self):
        if not self.alive:
            return None
        self._stamp += 0.5
        return types.SimpleNamespace(
            rgb=np.zeros((8, 8, 3), np.uint8),
            stamp=self._stamp,
            source_name='oak_d',
            frame_id='oak_rgb_camera_optical_frame',
        )


class _Publisher:
    def publish(self, _msg) -> None:
        pass


class _RosClock:
    def now(self):
        return types.SimpleNamespace(to_msg=lambda: types.SimpleNamespace(sec=0, nanosec=0))


def _node(tmp_path, *, real_mode: bool = True, with_frame: bool = True):
    node = VisionHailoNode.__new__(VisionHailoNode)
    node._publisher = _Publisher()
    node.publish_when_no_input = False
    node.gaze_source_name = 'oak_d'
    node._gaze = _Gaze(alive=with_frame)
    node._has_received_frame = True
    node._last_frame_id = 'cam'
    node._is_real_mode = real_mode
    node._loader = _Loader()
    node.confidence_threshold = 0.5
    node._consecutive_failures = 0
    node._degraded_logged = False
    node._max_logged_failures = 3
    node._heartbeat = heartbeat_mod.FileHeartbeat(str(tmp_path / 'heartbeat'))
    logger = _Logger()
    clock = _Clock()
    exits: list = []

    def fake_exit(code: int) -> None:
        exits.append(code)
        raise _Exited(code)

    node.get_logger = lambda: logger  # type: ignore[method-assign]
    node.get_clock = lambda: _RosClock()  # type: ignore[method-assign]
    node._monotonic = clock
    node._exit_process = fake_exit
    return node, clock, logger, exits


def _tick_for(node, clock, seconds: float, step: float = 0.5) -> None:
    """Тики раз в ``step`` секунд на протяжении ``seconds`` — как таймер ноды."""
    ticks = int(round(seconds / step))
    for _ in range(ticks):
        clock.now += step
        node._tick()


def test_default_gives_the_node_twenty_seconds():
    assert DEFAULT_INFER_FAILURE_EXIT_SEC == 20.0
    assert VisionHailoNode.infer_failure_exit_sec == DEFAULT_INFER_FAILURE_EXIT_SEC


def test_working_inference_that_is_lost_makes_the_process_exit(tmp_path):
    """Случай 10.12.2026: работало, служба перезапустилась, инференс больше не проходит."""
    node, clock, logger, exits = _node(tmp_path)
    _tick_for(node, clock, 5.0)
    assert node._had_real_infer

    node._loader.failure = SERVICE_LOST
    _tick_for(node, clock, 19.5)
    assert exits == [], 'до срока узел ждёт: отказ может быть временным'

    with pytest.raises(_Exited) as caught:
        _tick_for(node, clock, 2.0)

    assert caught.value.code == 1
    assert exits == [1], 'выход один раз, с ненулевым кодом'
    assert len(logger.fatal_lines) == 1
    assert 'HAILO_RPC_FAILED' in logger.fatal_lines[0], 'в журнале есть причина'
    assert 'issue #5365' in logger.fatal_lines[0]


def test_node_that_never_inferred_stays_degraded(tmp_path):
    """Нет HEF или устройство занято: перезапуск не лечит, контейнер не должен ходить по кругу."""
    node, clock, logger, exits = _node(tmp_path)
    node._loader.failure = FileNotFoundError('/opt/rob_box/models/yolov8n.hef')

    _tick_for(node, clock, 600.0)

    assert exits == []
    assert logger.fatal_lines == []
    assert not node._had_real_infer


def test_ticks_without_a_frame_do_not_count_as_working_inference(tmp_path):
    """Кадра нет — лоадер не вызывается, о службе HailoRT это ничего не говорит."""
    node, clock, _logger, exits = _node(tmp_path, with_frame=False)
    _tick_for(node, clock, 5.0)
    assert node._loader.images == []
    assert not node._had_real_infer

    node._gaze.alive = True
    node._loader.failure = SERVICE_LOST
    _tick_for(node, clock, 120.0)

    assert exits == [], 'первый же настоящий инференс не прошёл — это отказ инициализации, не потеря'


def test_stub_mode_never_exits(tmp_path):
    node, clock, _logger, exits = _node(tmp_path, real_mode=False)
    _tick_for(node, clock, 5.0)
    node._loader.failure = RuntimeError('stub failure')

    _tick_for(node, clock, 120.0)

    assert exits == []


def test_recovery_starts_the_count_again(tmp_path):
    """Сосед по устройству перезапустился: лоадер переподнял конвейер за секунды — выходить незачем."""
    node, clock, _logger, exits = _node(tmp_path)
    _tick_for(node, clock, 5.0)

    for _ in range(3):
        node._loader.failure = SERVICE_LOST
        _tick_for(node, clock, 15.0)
        node._loader.failure = None
        _tick_for(node, clock, 1.0)

    assert exits == [], 'три серии по 15 с с восстановлением между ними — не 45 с подряд'
    assert node._failing_since is None


def test_zero_limit_turns_the_exit_off(tmp_path):
    node, clock, _logger, exits = _node(tmp_path)
    node.infer_failure_exit_sec = 0.0
    _tick_for(node, clock, 5.0)
    node._loader.failure = SERVICE_LOST

    _tick_for(node, clock, 600.0)

    assert exits == []


def test_face_node_shares_the_rule():
    """vision-face — сабкласс: тот же ``_tick`` и то же правило, отдельной копии нет."""
    face = pytest.importorskip('rob_box_perception.vision_face_node')
    assert face.VisionFaceNode._tick is VisionHailoNode._tick
    assert face.VisionFaceNode._exit_if_inference_is_lost is VisionHailoNode._exit_if_inference_is_lost
