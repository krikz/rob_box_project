"""#6576: клок Renardo опрашивает очередь раз в 10 мс, а не 0,1 мс — сервер тулов не ест ядро Sound Pi без музыки.

Робот на Lyrical 20.12.2026 (``docker top voice-assistant``): ``mcp_server`` — 31,4 % ядра, две трети голоса. На ПК в
покое поток ``Thread-2 (run)`` (``TempoClock.run``) — 16,3 % из 20,2 % процесса: ``CPU_USAGE = 2`` по умолчанию даёт
``sleep(0.0001)`` в цикле клока. ``RenardoRuntime.boot`` после импорта Renardo ставит ``set_cpu_usage(0)``.
"""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from rob_box_mcp_tools.engine import renardo_adapter
from rob_box_mcp_tools.engine.renardo_runtime import CLOCK_CPU_USAGE, quiet_clock

from .test_engine_renardo_runtime import _fake_renardo, _runtime

pytestmark = pytest.mark.unit

#: ``TempoClock.sleep_values`` Renardo: индекс — ``CPU_USAGE`` (0 — low, 2 — high).
SLEEP_VALUES = [0.01, 0.001, 0.0001]


class _Clock:
    """Клок Renardo: ``sleep_time`` по ``CPU_USAGE``, как ``TempoClock.__init__`` и ``set_cpu_usage``."""

    def __init__(self, cpu_usage=2):
        self.sleep_time = SLEEP_VALUES[cpu_usage]
        self.calls = []

    def set_cpu_usage(self, value):
        assert 0 <= value <= 2
        self.calls.append(value)
        self.sleep_time = SLEEP_VALUES[value]


def test_quiet_clock_polls_every_ten_milliseconds():
    rt = SimpleNamespace(Clock=_Clock())
    quiet_clock(rt)
    assert rt.Clock.calls == [CLOCK_CPU_USAGE] == [0]
    assert rt.Clock.sleep_time == 0.01


def test_ten_milliseconds_fit_the_clock_latency_with_room():
    """Опоздавший блок Renardo шлёт с меткой «доля + задержка» за вычетом опоздания: опрос должен быть много меньше
    задержки клока v2, иначе бандл уйдёт в прошлое scsynth."""
    assert SLEEP_VALUES[CLOCK_CPU_USAGE] * 10 <= renardo_adapter.V2_CLOCK_LATENCY_S


@pytest.mark.parametrize("rt", [SimpleNamespace(), SimpleNamespace(Clock=None), SimpleNamespace(Clock=object())])
def test_a_runtime_without_a_tunable_clock_is_left_alone(rt):
    quiet_clock(rt)  # без исключения: подъём музыки из-за скорости опроса не падает


def test_boot_quiets_the_clock_right_after_the_import(monkeypatch, tmp_path):
    """Подъём Renardo (тот же поддельный рантайм, что в ``test_engine_renardo_runtime.py``) ставит опрос клока."""
    rt = _fake_renardo(monkeypatch, tmp_path, {"pluck": SimpleNamespace(add=Mock())})
    rt.Clock = _Clock()
    runtime, _ = _runtime(sclang_log_path=str(tmp_path / "absent.log"))
    assert runtime.boot() is True
    assert rt.Clock.calls == [0] and rt.Clock.sleep_time == 0.01
