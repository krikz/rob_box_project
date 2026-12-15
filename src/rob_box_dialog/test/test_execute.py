"""Исполнитель: успех — только событие владельца, нет события к дедлайну — timeout (ADR-0150 §5.2-5.3)."""

import asyncio
import logging
import threading

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog import respond
from rob_box_dialog.command import ToolCall
from rob_box_dialog.execute import Executor, OwnerEvent, deadline_s
from rob_box_dialog.session import Session, SpeakerRef

_SESSION = Session("personality")
_SESSION.set_speaker(SpeakerRef(person_ref="spk-sasha", name="Саша", name_state="confirmed"))
SNAP = _SESSION.snapshot  # собеседник в снимке есть: тулы памяти без него не идут (test_memory.py)


def _run(coro):
    return asyncio.run(coro)


class Owner:
    """Владелец-заглушка: отвечает событием на запрос (или молчит), запоминает запросы."""

    def __init__(self, answer=None):
        self.requests = []
        self.answer = answer
        self.executor = None

    def __call__(self, request):
        self.requests.append(request)
        if self.answer is not None:
            asyncio.get_running_loop().call_soon(self.executor.on_event, self.answer(request))


def _executor(owner, **kw):
    ex = Executor(owner, **kw)
    owner.executor = ex
    return ex


def test_done_only_by_owner_event_and_phrase_from_it():
    owner = Owner(lambda r: OwnerEvent(r.turn_id, "done", data={"fact": "Саша любит зелёный чай", "fact_id": 7}))
    ex = _executor(owner)
    [res] = _run(ex.run([ToolCall("memory_save", {"fact": "Саша любит зелёный чай"})], SNAP, "t1"))
    req = owner.requests[0]
    assert (req.turn_id, req.tool, req.cls, req.timeout_s) == ("t1/0", "memory_save", "action.local", 3.0)
    assert (res.status, res.cls, res.turn_id) == ("done", "action.local", "t1/0")
    assert respond.phrase_from_result(res).text == "Запомнил: Саша любит зелёный чай."


def test_no_event_until_class_deadline_is_honest_timeout(monkeypatch, caplog):
    owner = Owner()  # молчит
    ex = _executor(owner)
    monkeypatch.setattr("rob_box_dialog.execute.deadline_s", lambda cls: 0.05)
    with caplog.at_level(logging.WARNING):
        [res] = _run(ex.run([ToolCall("set_voice", {"voice": "alena"})], SNAP, "t2"))
    assert res.status == "timeout"
    assert respond.phrase_from_result(res).text == "Не дождался подтверждения смены голоса, не знаю, какой сейчас."
    assert "нет события" in caplog.text


def test_rejected_with_reason_reaches_phrase():
    owner = Owner(lambda r: OwnerEvent(r.turn_id, "rejected", "busy", data={"sound": "robot_happy"}))
    ex = _executor(owner)
    [res] = _run(ex.run([ToolCall("play_sound", {"sound": "robot_happy"})], SNAP, "t3"))
    assert (res.status, res.reason, res.cls) == ("rejected", "busy", "action.media")
    assert respond.phrase_from_result(res).emotion == "sad"


def test_unknown_event_is_stale_and_ignored(caplog):
    owner = Owner(lambda r: OwnerEvent(r.turn_id, "done"))
    ex = _executor(owner)

    async def scenario():
        out = await ex.run([ToolCall("get_current_time", {})], SNAP, "t4")
        ex.on_event(OwnerEvent("t4/0", "done"))  # повтор после закрытия ожидания
        ex.on_event(OwnerEvent("чужой", "done"))
        return out

    with caplog.at_level(logging.WARNING):
        [res] = _run(scenario())
    assert res.status == "done"
    assert caplog.text.count("stale_event") == 2


def test_late_event_after_timeout_is_stale_not_success(monkeypatch, caplog):
    monkeypatch.setattr("rob_box_dialog.execute.deadline_s", lambda cls: 0.02)
    owner = Owner()
    ex = _executor(owner)

    async def scenario():
        out = await ex.run([ToolCall("memory_save", {"fact": "x"})], SNAP, "t5")
        ex.on_event(OwnerEvent("t5/0", "done"))
        return out

    with caplog.at_level(logging.WARNING):
        [res] = _run(scenario())
    assert res.status == "timeout"
    assert "stale_event ref=t5/0" in caplog.text


def test_actions_run_in_command_order_one_request_each():
    owner = Owner(lambda r: OwnerEvent(r.turn_id, "done", data={**r.args, "fact_id": 1}))
    ex = _executor(owner)
    calls = [ToolCall("get_current_time", {}), ToolCall("memory_save", {"fact": "a"})]
    res = _run(ex.run(calls, SNAP, "t6"))
    assert [r.turn_id for r in owner.requests] == ["t6/0", "t6/1"]
    assert [r.tool for r in res] == ["get_current_time", "memory_save"]
    assert respond.join(res).text == "Запомнил: a."  # query.done — речь LLM по данным, шаблона нет


def test_pending_promise_then_final_by_event_ref():
    late = []
    owner = Owner(lambda r: OwnerEvent(r.turn_id, "pending", data={"target": "кухня"}, event_ref="goal-1"))
    ex = _executor(owner, on_late=late.append)

    async def scenario():
        out = await ex.run([ToolCall("navigate_to_waypoint", {"name": "кухня"})], SNAP, "t7")
        ex.on_event(OwnerEvent("goal-1", "done"))
        await asyncio.sleep(0)
        return out

    [res] = _run(scenario())
    assert (res.status, res.event_ref) == ("pending", "goal-1")
    assert respond.phrase_from_result(res).text == "Еду к кухня."
    assert [(r.status, r.tool) for r in late] == [("done", "navigate_to_waypoint")]


def test_event_from_other_thread_is_delivered_to_loop():
    ex = None

    def send(request):
        threading.Timer(0.01, ex.on_event, args=(OwnerEvent(request.turn_id, "done"),)).start()

    ex = Executor(send)
    [res] = _run(ex.run([ToolCall("set_volume", {"level": 50})], SNAP, "t8"))
    assert res.status == "done"


def test_send_failure_is_rejected_not_crash():
    def send(request):
        raise OSError("нет транспорта")

    [res] = _run(Executor(send).run([ToolCall("memory_save", {"fact": "x"})], SNAP, "t9"))
    assert (res.status, res.reason) == ("rejected", "error")


def test_unknown_status_from_owner_is_not_success():
    owner = Owner(lambda r: OwnerEvent(r.turn_id, "started"))
    [res] = _run(_executor(owner).run([ToolCall("memory_save", {"fact": "x"})], SNAP, "t10"))
    assert (res.status, res.reason) == ("rejected", "bad_event")


@pytest.mark.parametrize("cls", sorted(kn.ACTION_CLASSES))
def test_every_class_has_finite_deadline(cls):
    assert 0 < deadline_s(cls) <= 120


# -- эпоха и перебивание (PR-9 #3703, ADR-0150 §6.2) ---------------------------------------------------------------


def test_owner_event_of_old_epoch_is_dropped_as_stale_epoch(caplog):
    epoch = [0]

    def answer(request):
        epoch[0] = 1  # пока владелец исполнял, человек сказал «стой»: эпоха +1
        return OwnerEvent(request.turn_id, "done")

    owner = Owner(answer)
    ex = _executor(owner, epoch=lambda: epoch[0])
    with caplog.at_level(logging.WARNING):
        [res] = _run(ex.run([ToolCall("memory_save", {"fact": "x"})], SNAP, "t20"))
    assert (res.status, res.reason) == ("cancelled", "stale_epoch")
    assert "stale_epoch memory_save t20/0 epoch=0 now=1" in caplog.text


def test_late_result_of_old_epoch_does_not_reach_on_late(caplog):
    late, epoch = [], [0]
    owner = Owner(lambda r: OwnerEvent(r.turn_id, "pending", event_ref="goal-9"))
    ex = _executor(owner, on_late=late.append, epoch=lambda: epoch[0])

    async def scenario():
        out = await ex.run([ToolCall("navigate_to_waypoint", {"name": "кухня"})], SNAP, "t21")
        epoch[0] = 1
        ex.on_event(OwnerEvent("goal-9", "done"))
        return out

    with caplog.at_level(logging.WARNING):
        [res] = _run(scenario())
    assert res.status == "pending" and late == []
    assert "stale_epoch navigate_to_waypoint" in caplog.text


def test_turn_cancel_cuts_interruptible_request_but_motion_send_survives(caplog):
    """Отмена хода (перебивание): ``query`` рвётся вместе с ходом, отправка движения доживает до события владельца —
    его исход старой эпохи уходит строкой ``stale_epoch``, а не в ход (§5.1: motion непрерываем)."""
    epoch, sent = [0], []

    async def send(request):
        await asyncio.sleep(0.05)  # владелец исполняет
        sent.append(request.tool)
        ex.on_event(OwnerEvent(request.turn_id, "done"))

    ex = Executor(send, epoch=lambda: epoch[0])

    async def scenario():
        turn = asyncio.ensure_future(ex.run([ToolCall("get_current_time", {}),
                                             ToolCall("navigate_to_waypoint", {"name": "кухня"})], SNAP, "t22"))
        await asyncio.sleep(0.01)
        turn.cancel()
        epoch[0] = 1
        with pytest.raises(asyncio.CancelledError):
            await turn
        await asyncio.sleep(0.1)

    with caplog.at_level(logging.WARNING):
        _run(scenario())
    assert sent == ["navigate_to_waypoint"], "query отменён до владельца, движение доехало"
    assert "stale_epoch navigate_to_waypoint t22/1" in caplog.text


# -- срок класса считается от запроса, а не от конца вызова тула (#3960, живой прогон 23.10 акт 5) ------------------


def _timed(executor, call, turn_id, settle_s=0.0):
    """Исполнить одно действие; итог, сколько ждал ход, и дать позднему событию дойти (``settle_s``)."""

    async def scenario():
        loop = asyncio.get_running_loop()
        began = loop.time()
        [res] = await executor.run([call], SNAP, turn_id)
        took = loop.time() - began
        await asyncio.sleep(settle_s)
        return res, took

    return _run(scenario())


def test_class_deadline_runs_from_request_while_tool_call_still_works(monkeypatch):
    """MCP-вызов v2 исполняет тул до конца (ждёт ``started``): срок класса идёт рядом с ним, а не после него."""
    monkeypatch.setattr("rob_box_dialog.execute.deadline_s", lambda cls: 0.05)

    async def send(request):
        await asyncio.sleep(0.5)  # тул всё ещё ждёт старта трека

    res, took = _timed(Executor(send), ToolCall("request_music", {"intent": "track"}), "t30")
    assert res.status == "timeout"
    assert took < 0.3, f"ход ждал конца вызова ({took:.2f} с), а не срока класса"


def _answered_after_the_deadline(call, turn_id, data, on_late=None):
    """Исполнить действие, владелец которого отвечает ``done`` ПОСЛЕ срока класса: тул держит ответ, пока ход не
    получит свой итог по сроку. Прежде тесты разводили срок (0,02 с) и ответ (0,06-0,08 с) одним ``sleep``: пауза
    цикла событий в 40-60 мс на загруженной машине укладывала оба в один такт, и ход получал ``done`` вместо
    ``timeout`` (ветка «итог на сроке класса» - она верна, но тест проверяет не её)."""

    async def scenario():
        released = asyncio.Event()

        async def send(request):
            await released.wait()
            executor.on_event(OwnerEvent(request.turn_id, "done", data=data))

        executor = Executor(send, on_late=on_late)
        [res] = await executor.run([call], SNAP, turn_id)  # срок класса вышел: ход свой итог получил
        released.set()
        await asyncio.sleep(0.05)  # позднему событию - дойти до исполнителя
        return res

    return _run(scenario())


def test_music_started_after_class_timeout_reaches_on_late(monkeypatch):
    """Музыка заиграла позже срока ``action.media``: ход получил честный ``timeout``, поздний ``done`` - в ``on_late``
    (фразу «Включаю музыку.» скажет ``turn.say_late``), а не ``stale_event``."""
    monkeypatch.setattr("rob_box_dialog.execute.deadline_s", lambda cls: 0.02)
    late = []
    res = _answered_after_the_deadline(ToolCall("request_music", {"intent": "track"}), "t31", {"title": "x"},
                                       on_late=late.append)
    assert res.status == "timeout"
    assert [(r.tool, r.status, r.cls) for r in late] == [("request_music", "done", "action.media")]


def test_late_result_of_other_class_after_timeout_stays_stale(monkeypatch, caplog):
    """Поздний итог берут только классы ``LATE_SPOKEN_CLASSES``: память после ``timeout`` - ``stale_event``."""
    monkeypatch.setattr("rob_box_dialog.execute.deadline_s", lambda cls: 0.02)
    late = []
    with caplog.at_level(logging.WARNING):
        res = _answered_after_the_deadline(ToolCall("memory_save", {"fact": "x"}), "t32", {"fact": "x", "fact_id": 1},
                                           on_late=late.append)
    assert res.status == "timeout" and late == []
    assert "stale_event ref=t32/0" in caplog.text


def test_async_send_failure_is_rejected_at_once_not_after_class_deadline():
    """Вызов тула упал (транспорт): честный ``rejected{error}`` сразу, а не ожидание события до срока класса."""

    async def send(request):
        await asyncio.sleep(0.01)
        raise OSError("MCP недоступен")

    res, took = _timed(Executor(send), ToolCall("request_music", {"intent": "track"}), "t33")
    assert (res.status, res.reason) == ("rejected", "error")
    assert took < 1.0, "срок action.media - 10 с: отказ пришёл от упавшего вызова, а не по сроку"


# -- поздний итог не теряется ни в исполнителе, ни в транспорте (#3960 п.2, марафон 23.10 n809) ----------------------


def test_event_landing_on_the_class_deadline_is_not_lost(monkeypatch):
    """n809: итог владельца лёг в ожидание в том же такте, где сработал срок класса (``wait_for`` уже бросает
    ``TimeoutError``). Он не теряется: ход получает его, запрос не висит в ожидании навсегда."""

    async def deadline_with_event(waiting, timeout):
        ex.on_event(OwnerEvent("t34/0", "done", data={"track_id": "req95964:01:A"}))
        waiting.cancel()
        raise asyncio.TimeoutError

    monkeypatch.setattr(asyncio, "wait_for", deadline_with_event)
    late = []
    ex = Executor(lambda request: None, on_late=late.append)
    [res] = _run(ex.run([ToolCall("request_music", {"intent": "track"})], SNAP, "t34"))
    assert (res.status, res.data.get("track_id")) == ("done", "req95964:01:A")
    assert late == [] and not ex.expects("t34/0")


def test_owner_event_leaves_an_entry_line_with_its_tool(monkeypatch, caplog):
    """n809: в логе не было ни строки о том, дошёл ли поздний итог до исполнителя. Каждое событие владельца - строка
    на входе ``_deliver``: тул, ref, статус, ждёт ли его ход, есть ли запрос."""
    monkeypatch.setattr("rob_box_dialog.execute.deadline_s", lambda cls: 0.02)
    with caplog.at_level(logging.INFO, logger="rob_box_dialog.execute"):
        res = _answered_after_the_deadline(ToolCall("request_music", {"intent": "track"}), "t35", {"title": "x"},
                                           on_late=lambda result: None)
    assert res.status == "timeout"
    assert "📨 [execute] событие request_music t35/0 done - ход_ждёт=False запрос=True" in caplog.text


@pytest.mark.parametrize("tool", sorted(t for t, c in kn.TOOL_CLASSES.items() if c in kn.LATE_SPOKEN_CLASSES))
def test_transport_waits_for_late_outcome_past_the_class_deadline(tool):
    """n809: транспорт v2 (``ROSMCPToolProvider``) ждал итог тула 10 с - ровно срок ``action.media``; трек заиграл
    через 1,4 с после него, а мост уже вернул «Timeout ожидания результата» и выбросил настоящий итог. Транспорт
    тула с поздним итогом ждёт дольше срока класса - до потолка хода (``TURN_CEILING_S``)."""
    from rob_box_dialog.execute import transport_timeouts

    waits = transport_timeouts()
    cls = kn.TOOL_CLASSES[tool]
    assert waits[tool] >= max(deadline_s(cls) + kn.ACTION_GRACE_S, kn.TURN_CEILING_S)


def test_transport_keeps_its_own_wait_for_tools_without_class_deadline():
    """Классы без своего срока (речь, выступление: срок задаёт владелец) транспорт ждёт как раньше; остальным -
    не меньше срока класса (#4344, ``test_motion_outcome_4344``), поздним итогам - дольше."""
    from rob_box_dialog.execute import transport_timeouts

    assert set(transport_timeouts()) == {t for t, c in kn.TOOL_CLASSES.items()
                                         if kn.ACTION_CLASSES[c].timeout_s is not None}
