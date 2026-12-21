"""#6604: таймер выступления в ``dialog_node`` тикает, только пока идёт выступление.

Проба на ПК (образ голоса Lyrical, счёт пробуждений исполнителя по сущностям): в покое ``dialog_node`` просыпается 139
раз за 10 с, из них 100 — таймер выступления (``TICK_S`` = 0,1 с), хотя без выступления ``PerformHost.tick`` сразу
возвращается. Контракт:

  1. ``DemandTimer``: без дела таймер стоит (``cancel``), :meth:`wake` с делом запускает (``reset``), тик без дела
     останавливает; ``wake`` без дела и при идущем таймере ничего не трогает; без таймера — ничего не делает;
  2. ``make_tool_executor``: таймер выступления сразу стоит; старт выступления его запускает; конец выступления
     («стой») — таймер встаёт на следующем тике; новое выступление снова запускает.
"""

from __future__ import annotations

from rob_box_dialog.command import Performance

from rob_box_voice.core import plan_host
from rob_box_voice.core.demand_timer import DemandTimer
from rob_box_voice.core.perform_host import TICK_S

from .test_plan_tools import _HostNode, _Underlying


class _Timer:
    """rclpy ``Timer``: ``cancel``/``reset``/``is_canceled``."""

    def __init__(self):
        self.canceled = False
        self.resets = 0

    def cancel(self):
        self.canceled = True

    def reset(self):
        self.canceled = False
        self.resets += 1

    def is_canceled(self):
        return self.canceled


def test_demand_timer_rests_without_work_and_wakes_with_it():
    work = {"busy": False}
    ticks = []
    demand = DemandTimer(lambda: ticks.append(1), busy=lambda: work["busy"])
    timer = _Timer()
    demand.bind(timer)
    assert timer.canceled, "дела нет — таймер стоит сразу"

    demand.wake()
    assert timer.canceled and timer.resets == 0, "wake без дела таймер не трогает"
    work["busy"] = True
    demand.wake()
    assert not timer.canceled and timer.resets == 1
    demand.wake()
    assert timer.resets == 1, "идущий таймер не перезапускается"

    demand.tick()
    assert ticks == [1] and not timer.canceled, "дело есть — тикает дальше"
    work["busy"] = False
    demand.tick()
    assert ticks == [1, 1] and timer.canceled, "тик без дела останавливает таймер"


def test_demand_timer_without_a_timer_only_ticks():
    ticks = []
    demand = DemandTimer(lambda: ticks.append(1), busy=lambda: False)
    demand.bind(None)
    demand.wake()
    demand.tick()
    assert ticks == [1]


class _TimerNode(_HostNode):
    def create_timer(self, period, callback):
        super().create_timer(period, callback)
        self.timer = _Timer()
        return self.timer


def test_performance_timer_runs_only_while_a_performance_goes():
    node = _TimerNode()
    executor = plan_host.make_tool_executor(node, _Underlying(), on_tool=None)
    node._tool_executor = executor
    ((period, tick),) = node.timers
    assert period == TICK_S and node.timer.canceled, "выступления нет — таймер стоит"

    host = executor.performer
    host.start(Performance(kind="tale", segments=("Жил-был кот.", "И ушёл.")), "t1")
    assert not node.timer.canceled and node.timer.resets == 1 and plan_host.performing(host)
    tick()
    assert not node.timer.canceled, "выступление идёт — тикает"

    host.halt()
    assert not plan_host.performing(host)
    tick()
    assert node.timer.canceled, "выступление кончилось — таймер встал на следующем тике"

    host.start(Performance(kind="tale", segments=("Снова кот.",)), "t2")
    assert not node.timer.canceled and node.timer.resets == 2
