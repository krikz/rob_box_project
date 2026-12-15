"""Запись поездки в окне хода остаётся «идёт» после «стой» и после смены эпохи (rob_box_project#5824).

Поездка к цели закрывает ход обещанием (``pending``, «Еду к точке …»), итог приходит поздним исходом. Итог, о
котором не говорят, исполнитель не отдавал никому: поездку остановил свой стоп (о нём уже сказал стоп, #5524) или
исход пришёл в новой эпохе (слова ушли бы после «стоп»). Вместе с фразой пропадала и запись - в окне хода поездка
«шла», пока ход из него не выпадал, а раздел снимка «еду» уже говорил, что робот стоит. Проба на движке ядра 0.7.69:

    ===== поездку остановили словом
    окно: [..., "{'tool': 'navigate_to_waypoint', 'status': 'pending', 'data': {'waypoint': 'аудитория 212'}}", ...]
    ===== эпоха сменилась, поездка доехала
    ⚠️ [execute] stale_epoch navigate_to_waypoint t1/0 epoch=0 now=1 status=done
    окно: [..., "{'tool': 'navigate_to_waypoint', 'status': 'pending', 'data': {'waypoint': 'аудитория 212'}}", ...]

Теперь такой итог идёт в ``on_quiet``: хост пишет его в журнал хода, слов нет.
"""

import asyncio
import logging

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import ToolCall
from rob_box_dialog.execute import Executor, OwnerEvent
from rob_box_dialog.session import Session
from rob_box_dialog.turn import outcome_phrase, say_late
from rob_box_dialog.turn_log import TOOL
from test_issue_5632_long_trips import ARRIVED, CANCELED, POINT, SNAP, TRIP, WINDOW_S, Ports, Trips, _answer, _engine, _texts

STOP = ToolCall(kn.STOP_TOOL, {})
STOPPED = ("done", {kn.NAV_OUTCOME_FIELD: kn.STOP_CONFIRMED})


@pytest.fixture(autouse=True)
def short_window(monkeypatch):
    monkeypatch.setattr(kn, "TRIP_START_WINDOW_S", WINDOW_S)


def _trips(outcomes=None, quiet=True):
    """Владелец поездок с исполнителем, у которого есть (или нет) приёмник итогов без слов."""
    trips = Trips(outcomes)
    trips.quiet = []
    trips.executor = Executor(trips.send, on_late=trips.late.append, epoch=lambda: trips.epoch(),
                              on_quiet=trips.quiet.append if quiet else None)
    return trips


async def _ended(trips):
    await asyncio.sleep(WINDOW_S * 2)
    return trips


def _kinds(results):
    return [(result.turn_id, result.status, result.data.get(kn.NAV_OUTCOME_FIELD)) for result in results]


# --- исполнитель: кому уходит поздний итог --------------------------------------------------------------------------


def test_trip_stopped_by_the_agents_own_stop_is_told_to_the_journal_without_words():
    async def scenario():
        trips = _trips({"navigate_to_waypoint": ("rejected", CANCELED), kn.STOP_TOOL: STOPPED})
        await trips.executor.run([TRIP], SNAP, "t1")
        await trips.executor.run([STOP], SNAP, "t2")
        trips.release()
        return await _ended(trips)

    trips = asyncio.run(scenario())
    assert trips.late == [], "о стопе сказал стоп: «Не доехал…» по-прежнему не звучит"
    assert _kinds(trips.quiet) == [("t1/0", "rejected", kn.NAV_CANCELED)]
    assert trips.quiet[0].data["waypoint"] == POINT, "журналу нужны и слова вызова: что именно кончилось"


def test_trip_that_arrives_in_a_later_epoch_is_told_to_the_journal_without_words(caplog):
    async def scenario():
        trips = _trips()
        await trips.executor.run([TRIP], SNAP, "t1")
        trips.epoch = lambda: 1  # «хватит говорить» в пути
        trips.release()
        return await _ended(trips)

    with caplog.at_level(logging.WARNING):
        trips = asyncio.run(scenario())
    assert trips.late == [], "итог прошлой эпохи до фразы не дошёл - как и раньше"
    assert _kinds(trips.quiet) == [("t1/0", "done", "succeeded")]
    assert "stale_epoch navigate_to_waypoint t1/0" in caplog.text, "строка журнала о прошлой эпохе осталась"


def test_trip_nobody_touched_is_said_late_and_not_told_twice():
    async def scenario():
        trips = _trips()
        await trips.executor.run([TRIP], SNAP, "t1")
        trips.release()
        return await _ended(trips)

    trips = asyncio.run(scenario())
    assert _kinds(trips.late) == [("t1/0", "done", "succeeded")] and trips.quiet == []


def test_trip_cancelled_by_someone_else_is_still_said_late():
    """Цель сняли с мостика: стопа этого агента не было - робот говорит, почему встал; журнал узнаёт от той же фразы."""
    async def scenario():
        trips = _trips({"navigate_to_waypoint": ("rejected", CANCELED)})
        await trips.executor.run([TRIP], SNAP, "t1")
        trips.release()
        return await _ended(trips)

    trips = asyncio.run(scenario())
    assert _kinds(trips.late) == [("t1/0", "rejected", kn.NAV_CANCELED)] and trips.quiet == []


def test_host_without_a_quiet_receiver_drops_the_outcome_as_before(caplog):
    async def scenario():
        trips = _trips(quiet=False)
        await trips.executor.run([TRIP], SNAP, "t1")
        trips.epoch = lambda: 1
        trips.release()
        return await _ended(trips)

    with caplog.at_level(logging.WARNING):
        trips = asyncio.run(scenario())
    assert trips.late == [] and trips.quiet == []
    assert "запрос не отправлен" not in caplog.text, "итог некому отдать - это не сбой отправки"


def _promise(late, quiet, epoch):
    """Обещание владельца с ``event_ref`` (озвучка из чата): срок ему ставит хост."""
    executor = Executor(lambda r: executor.on_event(OwnerEvent(r.turn_id, "pending", event_ref="speech-1")),
                        on_late=late.append, epoch=epoch, on_quiet=quiet.append)
    return executor


@pytest.mark.parametrize("now,said,noted", [(0, ["timeout"], []), (1, [], ["timeout"])],
                         ids=["same_epoch", "later_epoch"])
def test_promise_that_ran_out_of_time_follows_the_same_rule(now, said, noted):
    """Срок обещания вышел: в своей эпохе - поздний ``timeout`` словами («Не знаю, договорил ли»), в новой - журналу."""
    async def scenario():
        late, quiet, epoch = [], [], [0]
        executor = _promise(late, quiet, lambda: epoch[0])
        await executor.run([ToolCall("say_aloud", {"text": "привет"})], Session("telegram").snapshot, "t5")
        epoch[0] = now
        executor.expire("speech-1")
        await asyncio.sleep(0.01)
        return late, quiet

    late, quiet = asyncio.run(scenario())
    assert [result.status for result in late] == said and [result.status for result in quiet] == noted


def test_final_event_of_a_promise_in_a_later_epoch_goes_to_the_journal():
    async def scenario():
        late, quiet, epoch = [], [], [0]
        executor = _promise(late, quiet, lambda: epoch[0])
        await executor.run([ToolCall("say_aloud", {"text": "привет"})], Session("telegram").snapshot, "t5")
        epoch[0] = 1
        executor.on_event(OwnerEvent("speech-1", "done", None, {"seconds": 12}))
        await asyncio.sleep(0.01)
        return late, quiet

    late, quiet = asyncio.run(scenario())
    assert late == [] and [(result.status, result.data["seconds"]) for result in quiet] == [("done", 12)]


# --- ход: окно говорит, чем кончилась поездка, а слов не прибавилось ------------------------------------------------


class _HostPorts(Ports):
    """Порты хода, как у хоста робота: поздний итог - журналу и фразой (``dialog_node.late_outcome``), итог без слов -
    только журналу."""

    def __init__(self, answers, trips_outcomes=None):
        super().__init__(answers, trips_outcomes)
        self.trips.executor = Executor(self.trips.send, on_late=self._late, epoch=lambda: self.trips.epoch(),
                                       on_quiet=self._quiet)
        self.noted = []

    def _note(self, result):
        self.engine.log.late(result, lambda before: outcome_phrase([before]))

    def _late(self, result):
        self.trips.late.append(result)
        self._note(result)
        say_late(self.engine, result)

    def _quiet(self, result):
        self.noted.append(result)
        self._note(result)


def _trip_record(engine):
    [record] = [entry.content for entry in engine.log.window()
                if entry.role == TOOL and entry.content["tool"] == "navigate_to_waypoint"]
    return record


def test_window_says_the_trip_was_cancelled_after_stop_on_the_way():
    async def scenario():
        ports = _HostPorts([_answer(TRIP)])
        engine = _engine(ports)
        await engine.run(Addressed("Робот, поезжай в аудиторию 212", VOICE))
        on_the_way = _trip_record(engine)["status"]
        await engine.run(Addressed("Робот, стой", VOICE))
        await asyncio.sleep(0.05)
        return ports, engine, on_the_way

    ports, engine, on_the_way = asyncio.run(scenario())
    assert on_the_way == "pending"
    record = _trip_record(engine)
    assert (record["status"], record["data"][kn.NAV_OUTCOME_FIELD]) == ("rejected", kn.NAV_CANCELED)
    assert record["data"]["waypoint"] == POINT
    assert _texts(ports) == [f"Еду к точке {POINT}."], "слов не прибавилось: ни «Не доехал…», ни «Приехал…»"
    assert ports.trips.late == [] and len(ports.noted) == 1


def test_window_says_the_trip_arrived_though_the_epoch_has_changed():
    async def scenario():
        ports = _HostPorts([_answer(TRIP)])
        engine = _engine(ports)
        await engine.run(Addressed("Робот, поезжай в аудиторию 212", VOICE))
        engine.session.replace_epoch()  # перебивание в пути: речь прошлой эпохи больше не звучит
        ports.trips.release()
        await asyncio.sleep(0.05)
        return ports, engine

    ports, engine = asyncio.run(scenario())
    record = _trip_record(engine)
    assert (record["status"], record["data"]["arrival"]) == ("done", ARRIVED["arrival"])
    assert _texts(ports) == [f"Еду к точке {POINT}."], "«Приехал на точку …» в новой эпохе не звучит - как и раньше"


def test_window_of_an_untouched_trip_is_as_before():
    async def scenario():
        ports = _HostPorts([_answer(TRIP)])
        engine = _engine(ports)
        await engine.run(Addressed("Робот, поезжай в аудиторию 212", VOICE))
        ports.trips.release()
        await asyncio.sleep(0.05)
        return ports, engine

    ports, engine = asyncio.run(scenario())
    assert _trip_record(engine)["status"] == "done" and ports.noted == []
    assert _texts(ports) == [f"Еду к точке {POINT}.", f"Приехал на точку {POINT}."]
