"""#4243: ответ-цитата и кнопка «стоп» чата Telegram — сторона ROS-хоста ``dialog_node``.

Реплика из чата несёт ссылку на сообщение человека; каждый вывод её хода уходит с этой ссылкой, конец хода —
отдельным выводом ``turn_end``. Просьба «стоп» отменяет идущий и ждущие ходы чата и отвечает фразой кода.
«Стоп» словами (#7002) делает то же и сразу гасит движение: ход стопа не ждёт хода, который останавливают.

#3868: маршрут и озвучка живут дольше своего хода, и «стоп» снимает их тоже; движение, остановленное голосом или с
мостика, кончает и маршрут, начатый из чата.
"""

from __future__ import annotations

import sys
import types

import pytest

from rob_box_core.msg_stub import install_dialog_msgs_stub

M = install_dialog_msgs_stub()
try:  # настоящий rosidl-пакет (CI) или заглушка сервиса DialogControl (Windows)
    import rob_box_dialog_msgs.srv  # noqa: F401
except ImportError:

    class _Request:
        ACTION_HOLD, ACTION_RESUME, ACTION_RESET = 0, 1, 2

        def __init__(self, action=0, set_by="", ttl_s=0.0):
            self.action, self.set_by, self.ttl_s = action, set_by, ttl_s

    _srv = types.ModuleType("rob_box_dialog_msgs.srv")
    _srv.DialogControl = type("DialogControl", (), {"Request": _Request, "Response": lambda: types.SimpleNamespace()})
    sys.modules["rob_box_dialog_msgs.srv"] = _srv
    sys.modules["rob_box_dialog_msgs"].srv = _srv

import asyncio  # noqa: E402
import concurrent.futures  # noqa: E402
import threading  # noqa: E402
import time  # noqa: E402

from rob_box_dialog.command import parse  # noqa: E402
from rob_box_dialog_host.command_bridge import CommandResponse, for_turn  # noqa: E402
from rob_box_llm.provider import ToolResult  # noqa: E402
from rob_box_voice import dialog_node as dn  # noqa: E402
from rob_box_voice.core import chat_reply  # noqa: E402
from rob_box_voice.core.chat_stop import TurnSteps, on_motion_stop  # noqa: E402

TIME = type(M.TurnEvent().stamp)
REF = "tg:42:700"
CHANNEL = "telegram:42"
SAY = {"speech": "Сейчас 12:30."}
LOOK = {"actions": [{"tool": "get_current_time", "args": {}}]}
TRIP = {"actions": [{"tool": "navigate_to_waypoint", "args": {"waypoint": "столовая"}}]}
ROUTE = {
    "actions": [
        {"tool": "navigate_to_waypoint", "args": {"waypoint": name}} for name in ("столовая", "склад", "холл")
    ]
}


def _reply(args):
    """Ответ цепочки в режиме команд: команда хода из аргументов вызова ``command`` модели."""
    return CommandResponse(command=for_turn(parse(args)))


class _LLM:
    """LLM чата: отвечает по очереди; ``hang`` — первый вызов висит, пока задачу хода не отменят."""

    def __init__(self, responses, hang=False):
        self.responses, self.calls, self.hang = list(responses), 0, hang
        self.answered_by = "deepseek"
        self.started = threading.Event()

    async def complete(self, messages, tools=(), settings=None):
        self.calls += 1
        self.started.set()
        if self.hang:
            await asyncio.sleep(60)
        return self.responses.pop(0)


class _Tools:
    """Тулы чата: ``hang`` — исполнение висит (действие уже отдано владельцу), пока ход не отменят."""

    def __init__(self, hang=False):
        self.calls, self.hang = [], hang
        self.started = threading.Event()

    async def execute(self, call):
        self.calls.append(call.name)
        self.started.set()
        if self.hang:
            await asyncio.sleep(60)
        return ToolResult(tool_call_id=call.id, content="ok", data={"status": "done"})


class _Road:
    """Тулы робота в пути: поездка едет, пока её не остановят. Владелец движения отвечает на ``stop_motion`` отменой."""

    def __init__(self):
        self.went = []
        self.started = threading.Event()
        self._halted = asyncio.Event()

    async def execute(self, call):
        self.went.append(call.arguments["waypoint"])
        self.started.set()
        await asyncio.wait_for(self._halted.wait(), 10)
        data = {"status": "rejected", "reason": "canceled"}
        return ToolResult(tool_call_id=call.id, content="", data=data)

    def halt(self, made):
        """Робот встал: ``stop_motion`` дошёл до владельца движения."""
        made._loop.call_soon_threadsafe(self._halted.set)

    def close(self, made):
        """Конец теста: никто не едет, вереницы закончились, нода закрыта."""
        self.halt(made)
        _loop_idle(made)
        made.shutdown()


def _make(monkeypatch, llm, tools, personality=None):
    monkeypatch.setattr(
        dn,
        "build_llm",
        lambda node, counter, agent="personality": (
            (llm, "Ты пульт робота.") if agent == "telegram" else (personality or _LLM([]), "Ты робот.")
        ),
    )
    monkeypatch.setattr(dn, "build_tools", lambda node: types.SimpleNamespace(execute=tools.execute))
    monkeypatch.setattr(dn, "build_chat_tools", lambda node, personality_tools: tools)
    made = dn.DialogNode()
    stamp = TIME(sec=1, nanosec=0)
    made.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: stamp))
    return made


def _say(made, text, ref="", chat_id=42):
    msg = M.Utterance()
    msg.text, msg.source, msg.chat_id, msg.provider = text, M.Utterance.SOURCE_TELEGRAM, chat_id, "telegram"
    msg.utterance_id = ref
    made._on_utterance(msg)
    return made.last_chat_turn


def _stop(made, chat_id=42):
    dn.on_chat_stop(made, types.SimpleNamespace(data=f"telegram:{chat_id}"))


def _outputs(made):
    pubs = [p for t, p in made._publishers if t == "/dialog/output"]
    return [c.args[0] for p in pubs for c in p.publish.call_args_list]


def _halts(made):
    """Сколько просьб «остановить движение» ушло владельцу движения (``command_node``)."""
    pubs = [p for t, p in made._publishers if t == "/dialog/intent"]
    return [c.args[0].kind for p in pubs for c in p.publish.call_args_list].count("stop_motion")


def _texts(made, chat_id=42):
    """Что робот написал в чат словами (без подписей шагов и границ хода)."""
    return [o.text for o in _outputs(made) if not o.kind and o.channel_ref == f"telegram:{chat_id}"]


def _wait(event):
    assert event.wait(timeout=10), "ход не дошёл до нужного места за 10 с"


def _until(condition, what):
    deadline = time.monotonic() + 5.0
    while not condition():
        assert time.monotonic() < deadline, f"за 5 с не дождались: {what}"
        time.sleep(0.01)


def _turn_ends(made, count):
    """Дождаться ``count`` выводов «конец хода». Отмена приходит в задачу хода из другого потока: Future уже
    отменён, а блок ``finally`` хода ещё только выполняется в цикле ноды."""
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        ends = [o for o in _outputs(made) if o.kind == chat_reply.TURN_END_KIND]
        if len(ends) >= count:
            return ends
        time.sleep(0.01)
    raise AssertionError(f"за 5 с выводов «конец хода» меньше {count}: {[o.kind for o in _outputs(made)]}")


# --- ссылка на сообщение и конец хода ------------------------------------------------------------------------


def test_every_output_of_a_turn_carries_the_message_ref_and_the_turn_ends_with_a_marker(monkeypatch):
    made = _make(monkeypatch, _LLM([_reply(SAY)]), _Tools())
    try:
        _say(made, "который час в Токио", REF).result(timeout=10)
        outputs = _outputs(made)
        replies = [o for o in outputs if not o.kind]
        assert [(o.text, o.speech_id) for o in replies] == [("Сейчас 12:30.", REF)]
        assert all(o.speech_id == REF for o in outputs if o.kind == "progress")
        last = outputs[-1]
        assert (last.kind, last.text, last.speech_id, last.channel_ref) == (
            chat_reply.TURN_END_KIND,
            "",
            REF,
            "telegram:42",
        )
        assert [o.kind for o in outputs].count(chat_reply.TURN_END_KIND) == 1
    finally:
        made.shutdown()


def test_turn_without_a_message_ref_keeps_plain_ids_and_still_ends_with_a_marker(monkeypatch):
    # Реплика от кнопки меню или старого бота: ссылки нет. Вывод идёт с прежним id, конец хода — с пустым.
    made = _make(monkeypatch, _LLM([_reply(SAY)]), _Tools())
    try:
        _say(made, "который час в Токио").result(timeout=10)
        outputs = _outputs(made)
        reply = next(o for o in outputs if not o.kind)
        assert reply.speech_id and not chat_reply.is_ref(reply.speech_id)
        assert (outputs[-1].kind, outputs[-1].speech_id) == (chat_reply.TURN_END_KIND, "")
    finally:
        made.shutdown()


def test_coordinator_call_starts_no_turn_and_sends_no_marker(monkeypatch):
    made = _make(monkeypatch, _LLM([_reply(SAY)]), _Tools())
    try:
        made.last_chat_turn = None
        assert _say(made, "Клод, проверь сборку", REF) is None
        assert _outputs(made) == []
    finally:
        made.shutdown()


# --- кнопка «стоп» -------------------------------------------------------------------------------------------


def test_stop_cancels_the_running_turn_and_answers_with_a_code_phrase(monkeypatch):
    llm = _LLM([_reply(SAY)], hang=True)
    made = _make(monkeypatch, llm, _Tools())
    try:
        turn = _say(made, "расскажи длинную сказку", REF)
        _wait(llm.started)
        _stop(made)
        with pytest.raises(concurrent.futures.CancelledError):
            turn.result(timeout=10)
        assert [o.speech_id for o in _turn_ends(made, 1)] == [REF]
        outputs = _outputs(made)
        stopped = [o for o in outputs if o.kind == chat_reply.STOPPED_KIND]
        assert [(o.text, o.speech_id, o.channel_ref) for o in stopped] == [
            (chat_reply.STOPPED_TEXT, REF, "telegram:42")
        ]
        assert [o.text for o in outputs if not o.kind] == [], "ответа отменённого хода в чате нет"
        assert llm.calls == 1
    finally:
        made.shutdown()


def test_stop_after_an_action_was_handed_to_its_owner_says_so(monkeypatch):
    # Действие уже у владельца: отменить его нельзя. «Остановил» без оговорки было бы неправдой.
    tools = _Tools(hang=True)
    made = _make(monkeypatch, _LLM([_reply(LOOK)]), tools)
    try:
        turn = _say(made, "который час в Токио", REF)
        _wait(tools.started)
        _stop(made)
        with pytest.raises(concurrent.futures.CancelledError):
            turn.result(timeout=10)
        stopped = [o.text for o in _outputs(made) if o.kind == chat_reply.STOPPED_KIND]
        assert stopped == [chat_reply.STOPPED_AFTER_ACTION_TEXT]
        _turn_ends(made, 1)
        assert not made._chat_send.steps.acted(CHANNEL, REF), "отметка хода убрана вместе с ходом"
    finally:
        made.shutdown()


def test_stop_cancels_queued_turns_too_and_answers_once(monkeypatch):
    llm = _LLM([_reply(SAY), _reply(SAY)], hang=True)
    made = _make(monkeypatch, llm, _Tools())
    try:
        first = _say(made, "первый вопрос", REF)
        _wait(llm.started)
        second = _say(made, "второй вопрос", "tg:42:701")  # ждёт конца первого хода этого чата
        _stop(made)
        for turn in (first, second):
            with pytest.raises(concurrent.futures.CancelledError):
                turn.result(timeout=10)
        assert sorted(o.speech_id for o in _turn_ends(made, 2)) == [REF, "tg:42:701"]
        outputs = _outputs(made)
        assert [o.text for o in outputs if o.kind == chat_reply.STOPPED_KIND] == [chat_reply.STOPPED_TEXT]
        assert llm.calls == 1, "второй ход до LLM не дошёл"
    finally:
        made.shutdown()


def _loop_idle(made):
    """Цикл ноды отработал всё, что было поставлено к этому моменту."""
    for _ in range(3):
        asyncio.run_coroutine_threadsafe(asyncio.sleep(0), made._loop).result(timeout=10)


def test_stopping_one_turn_does_not_let_the_queue_start_between_cancellations(monkeypatch):
    # Между двумя Future.cancel() в потоке ROS цикл ноды успевает отработать отмену. Если первым снять
    # идущий ход, он отпустит замок чата и пустит ждущий ход в LLM до того, как «стоп» дойдёт до него.
    llm = _LLM([_reply(SAY)] * 3, hang=True)
    made = _make(monkeypatch, llm, _Tools())
    try:
        first = _say(made, "первый вопрос", REF)
        _wait(llm.started)
        second = _say(made, "второй вопрос", "tg:42:701")
        third = _say(made, "третий вопрос", "tg:42:702")
        _loop_idle(made)  # оба ждущих хода уже в очереди за замком чата
        # Последний callback Future вызывается внутри cancel(), после передачи отмены в цикл ноды.
        first.add_done_callback(lambda _: _loop_idle(made))
        _stop(made)
        assert all(turn.cancelled() for turn in (first, second, third))
        assert sorted(o.speech_id for o in _turn_ends(made, 3)) == [REF, "tg:42:701", "tg:42:702"]
        stopped = [o.speech_id for o in _outputs(made) if o.kind == chat_reply.STOPPED_KIND]
        assert stopped == [REF]
        assert llm.calls == 1, "отмена идущего хода пустила следующий в LLM"
    finally:
        made.shutdown()


def test_stop_before_the_loop_took_the_turn_still_ends_it_once(monkeypatch):
    # «Стоп» пришёл раньше, чем цикл ноды взял ход в работу. На Python 3.14 задача хода снимается до первого шага:
    # ни тела, ни его finally — «конец хода» не уходил, индикатор в чате не гас (#6302). До 3.12 тело успевало
    # начаться. В обоих случаях: «конец хода» один, до LLM ход не доходит.
    llm = _LLM([_reply(SAY)])
    made = _make(monkeypatch, llm, _Tools())
    busy = threading.Event()
    try:
        made._loop.call_soon_threadsafe(busy.wait, 10)  # цикл занят: ход поставлен, но не начат
        turn = _say(made, "первый вопрос", REF)
        _stop(made)
        busy.set()
        with pytest.raises(concurrent.futures.CancelledError):
            turn.result(timeout=10)
        _loop_idle(made)
        outputs = _outputs(made)
        assert [o.speech_id for o in outputs if o.kind == chat_reply.TURN_END_KIND] == [REF]
        assert [o.text for o in outputs if o.kind == chat_reply.STOPPED_KIND] == [chat_reply.STOPPED_TEXT]
        assert llm.calls == 0, "отменённый до старта ход до LLM не дошёл"
        assert not made._chat_send.steps.acted(CHANNEL, REF)
    finally:
        busy.set()
        made.shutdown()


def test_turn_end_is_sent_once_by_the_body_or_by_the_future_callback():
    sent = []
    # Обычный ход: тело началось, «конец хода» шлёт оно; обратный вызов Future после этого молчит.
    usual = chat_reply.TurnEnd(lambda: sent.append("usual"))
    assert usual.begin()
    usual.on_done()  # Future отменён, пока тело идёт: его finally ещё впереди
    assert sent == []
    usual.finish()
    usual.on_done()
    assert sent == ["usual"]
    # Ход отменён до первого шага: шлёт обратный вызов, а тело, начнись оно позже, не исполняется.
    early = chat_reply.TurnEnd(lambda: sent.append("early"))
    early.on_done()
    assert sent == ["usual", "early"]
    assert not early.begin()
    early.finish()
    early.on_done()
    assert sent == ["usual", "early"]


def test_stop_with_nothing_running_is_silent(monkeypatch):
    made = _make(monkeypatch, _LLM([_reply(SAY)]), _Tools())
    try:
        _say(made, "который час в Токио", REF).result(timeout=10)
        before = len(_outputs(made))
        _stop(made)
        _stop(made, chat_id=777)
        dn.on_chat_stop(made, types.SimpleNamespace(data="мусор"))
        assert len(_outputs(made)) == before, "ответ уже ушёл: останавливать нечего, говорить тоже"
    finally:
        made.shutdown()


def test_stop_of_one_chat_does_not_touch_another(monkeypatch):
    llm = _LLM([_reply(SAY), _reply(SAY)], hang=True)
    made = _make(monkeypatch, llm, _Tools())
    try:
        mine = _say(made, "мой вопрос", "tg:7:5", chat_id=7)
        _wait(llm.started)
        _stop(made, chat_id=42)
        assert not mine.done()
        _stop(made, chat_id=7)
        with pytest.raises(concurrent.futures.CancelledError):
            mine.result(timeout=10)
    finally:
        made.shutdown()


# --- «стоп» словами (#7002) ----------------------------------------------------------------------------------


@pytest.mark.parametrize("words", ["стоп", "Стой!", "робот, остановись", "стой, а музыку оставь"])
def test_stop_words_drop_the_running_and_waiting_turns_and_halt_the_robot_at_once(monkeypatch, words):
    # Ходы чата идут по очереди. «Стоп», написанный посреди хода, раньше вставал в хвост и ждал его конца.
    llm = _LLM([_reply(SAY)] * 3, hang=True)
    made = _make(monkeypatch, llm, _Tools())
    try:
        first = _say(made, "расскажи длинную сказку", REF)
        _wait(llm.started)
        second = _say(made, "а потом ещё одну", "tg:42:701")
        _say(made, words, "tg:42:702").result(timeout=10)
        assert first.cancelled() and second.cancelled()
        assert _halts(made) == 1
        assert sorted(o.speech_id for o in _turn_ends(made, 3)) == [REF, "tg:42:701", "tg:42:702"]
        stopped = [(o.text, o.speech_id) for o in _outputs(made) if o.kind == chat_reply.STOPPED_KIND]
        assert stopped == [(chat_reply.STOPPED_TEXT, REF)]
        assert llm.calls == 1, "ни ждущий ход, ни сам стоп до LLM не дошли"
    finally:
        made.shutdown()


def test_stop_words_halt_the_robot_while_an_action_is_still_running(monkeypatch):
    # Случай, ради которого всё это: чат ждёт действия (робот едет), человек пишет «стоп».
    tools = _Tools(hang=True)
    made = _make(monkeypatch, _LLM([_reply(LOOK)]), tools)
    try:
        turn = _say(made, "который час в Токио", REF)
        _wait(tools.started)
        _say(made, "стоп", "tg:42:701").result(timeout=10)
        assert turn.cancelled() and _halts(made) == 1
        stopped = [o.text for o in _outputs(made) if o.kind == chat_reply.STOPPED_KIND]
        assert stopped == [chat_reply.STOPPED_AFTER_ACTION_TEXT]
    finally:
        made.shutdown()


@pytest.mark.parametrize("words", ["а который час", "спой песню про стоп"])
def test_other_words_wait_for_the_running_turn(monkeypatch, words):
    # Не стоп и спорный стоп (стоп-слово внутри просьбы) идущий ход не рвут — как у голоса.
    llm = _LLM([_reply(SAY)] * 2, hang=True)
    made = _make(monkeypatch, llm, _Tools())
    try:
        first = _say(made, "расскажи длинную сказку", REF)
        _wait(llm.started)
        second = _say(made, words, "tg:42:701")
        _loop_idle(made)
        assert not first.done() and not second.done()
        assert _halts(made) == 0
        assert [o for o in _outputs(made) if o.kind == chat_reply.STOPPED_KIND] == []
        _stop(made)
        _turn_ends(made, 2)
    finally:
        made.shutdown()


def test_stop_words_of_one_chat_do_not_touch_turns_of_another(monkeypatch):
    # Ходы у чатов свои, робот один: чужой ход живёт, движение гаснет.
    llm = _LLM([_reply(SAY)], hang=True)
    made = _make(monkeypatch, llm, _Tools())
    try:
        other = _say(made, "мой вопрос", "tg:7:5", chat_id=7)
        _wait(llm.started)
        _say(made, "стоп", REF).result(timeout=10)
        assert not other.done()
        assert _halts(made) == 1
        _stop(made, chat_id=7)
        _turn_ends(made, 2)
    finally:
        made.shutdown()


def test_stop_words_with_nothing_running_only_halt_the_robot(monkeypatch):
    # Поездка живёт дольше своего хода: ходов в чате нет, а робот едет.
    llm = _LLM([])
    made = _make(monkeypatch, llm, _Tools())
    try:
        _say(made, "стоп", REF).result(timeout=10)
        assert _halts(made) == 1 and llm.calls == 0
        assert [o.kind for o in _outputs(made) if o.kind == chat_reply.STOPPED_KIND] == []
        assert [o.speech_id for o in _turn_ends(made, 1)] == [REF]
    finally:
        made.shutdown()


# --- маршрут, поездка и озвучка чата (#3868) -----------------------------------------------------------------


def _motion_stop(made, kind="stop_motion"):
    """Сообщение в ``/dialog/intent``: «Робот, стой» голосом, «СТОП» с мостика или своё же, вернувшееся из топика."""
    msg = M.Intent()
    msg.kind = kind
    on_motion_stop(made, msg)
    _loop_idle(made)


def _on_the_road(made, road, chat_id=42):
    """Чат попросил маршрут и ответил «поехали»; робот едет к первой точке."""
    _say(made, "объедь столовую, склад и холл", f"tg:{chat_id}:1", chat_id).result(timeout=10)
    road.started.clear()
    _say(made, "поехали", f"tg:{chat_id}:2", chat_id)
    _wait(road.started)


def test_the_button_ends_the_route_and_halts_the_robot(monkeypatch):
    # Ход, начавший маршрут, давно кончился: снимать «стопу» раньше было нечего, робот ехал дальше.
    road = _Road()
    made = _make(monkeypatch, _LLM([_reply(ROUTE)]), road)
    try:
        _on_the_road(made, road)
        _stop(made)
        _loop_idle(made)
        assert _halts(made) == 1
        road.halt(made)
        _until(lambda: _texts(made)[-1].startswith("Остановился."), "итог маршрута в чате")
        assert _texts(made)[-1] == "Остановился. Не доехал: столовая. Не стал: склад, холл."
        assert road.went == ["столовая"]
        _motion_stop(made)  # своё сообщение вернулось из топика
        _stop(made)
        _loop_idle(made)
        assert _halts(made) == 1, "останавливать уже нечего"
    finally:
        road.close(made)


def test_the_button_halts_the_trip_its_turn_is_driving(monkeypatch):
    road = _Road()
    made = _make(monkeypatch, _LLM([_reply(TRIP)]), road)
    try:
        turn = _say(made, "съезди в столовую", REF)
        _wait(road.started)
        _stop(made)
        with pytest.raises(concurrent.futures.CancelledError):
            turn.result(timeout=10)
        _loop_idle(made)
        assert _halts(made) == 1
        stopped = [o.text for o in _outputs(made) if o.kind == chat_reply.STOPPED_KIND]
        assert stopped == [chat_reply.STOPPED_TEXT], "поездка не «могла выполниться»: робот встал"
    finally:
        road.close(made)


def test_the_button_under_a_thinking_turn_leaves_the_wheels_alone(monkeypatch):
    # Робота может везти кто-то другой: чат, который только думал, его не останавливает.
    llm = _LLM([_reply(SAY)], hang=True)
    made = _make(monkeypatch, llm, _Tools())
    try:
        _say(made, "который час в Токио", REF)
        _wait(llm.started)
        _stop(made)
        _turn_ends(made, 1)
        _loop_idle(made)
        assert _halts(made) == 0
    finally:
        made.shutdown()


def test_the_button_of_another_chat_does_not_touch_the_route(monkeypatch):
    road = _Road()
    made = _make(monkeypatch, _LLM([_reply(ROUTE)]), road)
    try:
        _on_the_road(made, road)
        _stop(made, chat_id=7)
        _loop_idle(made)
        assert _halts(made) == 0
        _stop(made)
        road.halt(made)
    finally:
        road.close(made)


def test_a_motion_stop_from_elsewhere_ends_the_routes_of_every_chat(monkeypatch):
    # «Робот, стой» сказали вслух: колёса одни, и маршрут, начатый из чата, дальше не едет (ADR-0165 §9.3).
    road = _Road()
    made = _make(monkeypatch, _LLM([_reply(ROUTE), _reply(ROUTE)]), road)
    try:
        _on_the_road(made, road)
        _on_the_road(made, road, chat_id=7)
        _motion_stop(made, kind="status")
        assert _halts(made) == 0, "другое намерение маршрут не гасит"
        _motion_stop(made)
        road.halt(made)
        for chat_id in (42, 7):
            _until(lambda: _texts(made, chat_id)[-1].startswith("Остановился."), f"итог маршрута в чате {chat_id}")
        assert road.went == ["столовая", "столовая"]
        assert [o for o in _outputs(made) if o.kind == chat_reply.STOPPED_KIND] == [], "кнопку никто не нажимал"
        _motion_stop(made)
        assert _halts(made) == 1
    finally:
        road.close(made)


def test_a_motion_stop_from_a_chat_ends_the_route_of_the_personality(monkeypatch):
    road = _Road()
    made = _make(monkeypatch, _LLM([]), road, personality=_LLM([_reply(ROUTE)]))
    try:
        msg = M.Utterance()
        msg.text, msg.source, msg.utterance_id = "Робот, объедь столовую, склад и холл", "respeaker", "u1"
        made._on_utterance(msg)
        _wait(road.started)
        _say(made, "стоп", REF).result(timeout=10)
        _motion_stop(made)
        road.halt(made)
        made.last_turn.result(timeout=10)
        _loop_idle(made)
        assert road.went == ["столовая"]
    finally:
        road.close(made)


class _Aloud:
    """Тулы чата: владелец речи взял озвучку в работу, итог придёт событием."""

    async def execute(self, call):
        return ToolResult(tool_call_id=call.id, content="ok", data={"status": "pending", "event_ref": "sp-77"})


@pytest.mark.parametrize("words", [None, "стой", "стоп"])
def test_the_stop_of_a_chat_silences_its_words_in_the_speakers(monkeypatch, words):
    # Без слов — кнопка. Обрыв — сразу (``BOUNDARY_NOW``): границ внутри у озвучки нет, и мягкий стоп ждал бы её конца.
    aloud = {"speech": "Скажу.", "actions": [{"tool": "say_aloud", "args": {"text": "Купите слона!"}}]}
    made = _make(monkeypatch, _LLM([_reply(aloud)]), _Aloud())

    def cancelled():
        pubs = [p for t, p in made._publishers if t == "/voice/speech/cancel"]
        return [c.args[0] for p in pubs for c in p.publish.call_args_list]

    try:
        _say(made, "скажи вслух: купите слона", REF).result(timeout=10)
        _stop(made, chat_id=7)
        assert cancelled() == [], "чужой «стоп» озвучку не снимает"
        if words is None:
            _stop(made)
        else:
            _say(made, words, "tg:42:701").result(timeout=10)
        assert [(c.agent, c.speech_id, c.boundary) for c in cancelled()] == [("telegram", "sp-77", 1)]
    finally:
        made.shutdown()


def test_marks_of_a_turn_live_while_it_is_open():
    steps = TurnSteps()
    with steps.turn(CHANNEL, ""):
        with steps.turn(CHANNEL, ""):  # второй ход без ссылки на сообщение
            steps.note(CHANNEL, "", "Думаю…")
            assert not steps.moving(CHANNEL, "") and not steps.acted(CHANNEL, "")
            steps.note(CHANNEL, "", "Еду…")
        assert steps.moving(CHANNEL, "") and not steps.acted(CHANNEL, "")
        steps.note(CHANNEL, "", "Еду - готово")
        assert not steps.moving(CHANNEL, "") and steps.acted(CHANNEL, "")
        steps.note(CHANNEL, "", "Еду…")
    steps.note(CHANNEL, "", "Еду…")  # вереница шлёт подписи и после хода
    assert not steps.moving(CHANNEL, "") and not steps.acted(CHANNEL, "")
