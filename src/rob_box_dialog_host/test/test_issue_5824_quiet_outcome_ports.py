"""Порты хода v2: поздний итог, о котором не говорят, хост получает отдельно - журналу хода (rob_box_project#5824)."""

import asyncio
import logging
from types import SimpleNamespace

from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import ToolCall
from rob_box_dialog.session import Session
from rob_box_dialog_host.dialog_v2_ports import V2Ports

TRIP = ToolCall("navigate_to_waypoint", {"waypoint": "кухня"})


class _Driving:
    """Тулы робота: поездка едет, пока тест её не отпустит."""

    def __init__(self):
        self.arrived = asyncio.Event()

    async def execute(self, call):
        await self.arrived.wait()
        return SimpleNamespace(data={"outcome": "succeeded", "arrival": kn.NAV_ARRIVED}, is_error=False, content="")


def _trip(epoch_after, wired=True):
    """Поездка под обещанием; к приезду эпоха сессии - ``epoch_after``. Что получил хост и что ушло в лог портов."""

    async def scenario():
        tools, late, quiet, lines, epoch = _Driving(), [], [], [], [0]
        ports = V2Ports(None, None, None, tools, log=lines.append, epoch=lambda: epoch[0])
        ports.on_late = late.append
        if wired:
            ports.on_quiet = quiet.append
        await ports.execute([TRIP], Session("personality").snapshot, "t1")
        epoch[0] = epoch_after
        tools.arrived.set()
        for _ in range(200):
            if not ports.trips_in_flight():
                break
            await asyncio.sleep(0.005)
        await asyncio.sleep(0.01)
        return late, quiet, lines

    return asyncio.run(scenario())


def test_outcome_of_a_past_epoch_reaches_the_host_as_a_quiet_one(monkeypatch):
    monkeypatch.setattr(kn, "TRIP_START_WINDOW_S", 0.03)
    late, quiet, lines = _trip(epoch_after=1)
    assert late == []
    assert [(result.turn_id, result.status, result.data["waypoint"]) for result in quiet] == [("t1/0", "done", "кухня")]
    [line] = [line for line in lines if "без слов" in line]
    assert "navigate_to_waypoint t1/0: done" in line and "журналу хода" in line


def test_outcome_of_the_same_epoch_is_a_late_one_and_not_a_quiet_one(monkeypatch):
    monkeypatch.setattr(kn, "TRIP_START_WINDOW_S", 0.03)
    late, quiet, lines = _trip(epoch_after=0)
    assert [result.status for result in late] == ["done"] and quiet == []
    assert not [line for line in lines if "без слов" in line]


def test_host_that_does_not_take_quiet_outcomes_is_not_broken(monkeypatch, caplog):
    monkeypatch.setattr(kn, "TRIP_START_WINDOW_S", 0.03)
    with caplog.at_level(logging.WARNING):
        late, quiet, lines = _trip(epoch_after=1, wired=False)
    assert late == [] and quiet == []
    assert [line for line in lines if "без слов" in line], "строка лога есть и без приёмника: итог виден в журнале узла"
    assert "запрос не отправлен" not in caplog.text, "итог некому отдать - это не сбой отправки"
