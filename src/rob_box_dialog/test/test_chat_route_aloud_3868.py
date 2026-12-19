"""Агент чата: объезд точек со словами вслух на каждой (rob_box_project#3868, стенд HIL 19.12.2026 10:58Z).

Слово владельца 22.10: «едь по всем точкам и продавай слона» из чата - и робот это делает. Стенд `zub` 19.12: на
«Объедь столовую и аудиторию 101 и в каждой скажи вслух: купите слона!» агент чата собрал верный план
``[поездка, say_aloud, поездка, say_aloud]``, а озвучка была «одна на вереницу» (``ChainClass.single``): с двумя
озвучками команда шла «одним действием владельца», и две поездки отбило ``single_action_class`` - робот не поехал.
Теперь озвучек в веренице сколько угодно, а шаг озвучки ждёт конца реплики (``knowledge.CHAIN_END_WAIT_CLASSES``,
``execute.end_wait_s``): робот договаривает на точке и только потом едет дальше.

LLM нет: ответ модели - заготовка; исполнитель настоящий, владельцы - заглушки (поездка ``done`` сразу, озвучка -
``pending`` с ``event_ref``, конец реплики - событием речи от теста).
"""

import asyncio
from types import SimpleNamespace

import pytest

from rob_box_dialog import action_chain
from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import Addressed
from rob_box_dialog.chats import ChatPorts, ChatTurns, channel_ref
from rob_box_dialog.command import Command, ToolCall, validate
from rob_box_dialog.execute import Executor, OwnerEvent, end_wait_s, full_wait, wait_s
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, TurnEngine, action_term, settle

TRIP, ALOUD = "navigate_to_waypoint", kn.ALOUD_TOOL
HEARD = "Объедь столовую и аудиторию 101 и в каждой скажи вслух: купите слона!"
SLOGAN = "Купите слона!"
KIND_FINISHED = 4  # ``SpeechEvent.FINISHED`` (как в ``test_chats_aloud``)


def round_command(text=SLOGAN):
    """План модели со стенда: поездка, слова вслух, поездка, слова вслух."""
    return Command(actions=(
        ToolCall(TRIP, {"waypoint": "столовая"}), ToolCall(ALOUD, {"text": text}),
        ToolCall(TRIP, {"waypoint": "аудитория 101"}), ToolCall(ALOUD, {"text": text}),
    ))


class Owners:
    """Порты хоста чата под ``ChatPorts``: заготовка модели и настоящий ``Executor``. Поездка отвечает ``done`` сразу,
    озвучка - ``pending`` с ``event_ref`` (реплика зазвучала); конец реплики шлёт тест (``ChatTurns.on_speech``)."""

    def __init__(self, command):
        self.command = command
        self.requests = []
        self.executor = Executor(self._send, on_late=lambda result: self.on_late(result))
        self.on_late = lambda result: None

    async def ask(self, messages, tools, timeout_s):
        return Answer(self.command, "stub")

    async def execute(self, actions, snapshot, turn_id):
        return await self.executor.run(actions, snapshot, turn_id)

    async def _send(self, request):
        self.requests.append(request)
        if request.tool == ALOUD:
            speech_id = f"sp-{sum(r.tool == ALOUD for r in self.requests)}"
            self.executor.on_event(OwnerEvent(request.turn_id, "pending", None, {"seconds": 0}, event_ref=speech_id))
        else:
            self.executor.on_event(OwnerEvent(request.turn_id, "done", None, {}))

    def intent(self, turn_id, epoch, kind):
        return None


class Host:
    """Хост чата, как ``dialog_node.build_chats`` (и ``test_chats_aloud.Host``): исполнитель усыновлён, поздний итог -
    в ``ChatPorts.late``."""

    def __init__(self, command):
        self.owners = Owners(command)
        self.sent = []
        self.now = 0.0
        self.chats = ChatTurns(self._make, ("робот",), clock=lambda: self.now)

    def _make(self, chat_id):
        session = Session("telegram", session_id=channel_ref(chat_id))
        ports = ChatPorts(self.owners, chat_id, lambda ref, text, sid: self.sent.append(text), hold=lambda: False)
        self.owners.on_late = ports.late
        self.chats.adopt(self.owners.executor)
        return TurnEngine(session, ports, system_prompt="Ты ассистент в чате.")

    def went(self):
        return [r.args["waypoint"] for r in self.owners.requests if r.tool == TRIP]

    def aloud(self):
        return [r for r in self.owners.requests if r.tool == ALOUD]

    async def finished(self, speech_id, seconds=2.0):
        """Конец реплики ``speech_id`` - событием речи, когда исполнитель её ждёт (обещание или ожидание шага)."""
        assert await until(lambda: self.owners.executor.expects(speech_id)), speech_id
        event = SimpleNamespace(kind=KIND_FINISHED, speech_id=speech_id, reason="", seconds=seconds,
                                agent="telegram")
        assert self.chats.on_speech(event), "конец реплики дошёл до исполнителя"


async def until(check, ticks=400):
    for _ in range(ticks):
        if check():
            return True
        await asyncio.sleep(0.005)
    return False


# -- вереница, а не «одно действие владельца» ------------------------------------------------------------------------


def test_the_round_with_words_aloud_runs_as_a_chain():
    assert action_chain.runs_as_chain(round_command().actions)
    assert not kn.CHAIN_CLASSES["action.speak_aloud"].single


def test_the_chat_validator_accepts_the_round():
    """Тот же план, что отбило ``single_action_class`` на стенде."""
    checked = validate(round_command(), {TRIP, ALOUD, "list_waypoints"}, Session("telegram").snapshot)
    assert isinstance(checked, Command), checked


def test_the_end_wait_classes_are_chain_steps():
    assert all(kn.CHAIN_CLASSES[cls].step for cls in kn.CHAIN_END_WAIT_CLASSES)


# -- шаг озвучки ждёт конца реплики ------------------------------------------------------------------------------------


def test_the_robot_drives_on_only_after_the_words_have_sounded():
    async def scenario():
        host = Host(round_command())
        await host.chats.run(1, host.chats.decide(1, HEARD, 0.0))
        assert await until(lambda: len(host.aloud()) == 1)
        await asyncio.sleep(0.05)
        assert host.went() == ["столовая"], "реплика звучит - робот стоит на точке"
        await host.finished("sp-1")
        assert await until(lambda: len(host.aloud()) == 2)
        assert host.went() == ["столовая", "аудитория 101"]
        await host.finished("sp-2")
        await settle(host.chats.engine(1))
        return host

    host = asyncio.run(scenario())
    assert [r.tool for r in host.owners.requests] == [TRIP, ALOUD, TRIP, ALOUD]
    assert [r.args["text"] for r in host.aloud()] == [SLOGAN, SLOGAN]
    assert host.sent == ["Еду: столовая, аудитория 101. Скажу вслух: «Купите слона!».",
                         "Готово. Доехал: столовая, аудитория 101. Сказал вслух: «Купите слона!»."], \
        "в чат - план и итог кода; «Делаю: Купите слона!» не пишется"
    before = list(host.sent)
    host.now = 10_000.0
    host.chats.tick()
    assert host.sent == before, "конец реплики забрал шаг - обещания без итога нет, «Не знаю, договорил ли» не будет"


def test_without_the_end_event_the_round_goes_on_and_the_outcome_comes_late(monkeypatch):
    """Событие конца потеряно - маршрут не встаёт: по сроку шаг ``pending``, итог реплики придёт в чат поздно."""
    monkeypatch.setattr(kn, "STOP_SPEECH_SLACK_S", 0.05)

    async def scenario():
        host = Host(round_command(text="А"))
        await host.chats.run(1, host.chats.decide(1, HEARD, 0.0))
        await settle(host.chats.engine(1))  # оба шага озвучки не дождались конца - вереница прошла по сроку
        assert host.went() == ["столовая", "аудитория 101"] and len(host.aloud()) == 2
        await host.finished("sp-1", seconds=1.0)
        await host.finished("sp-2", seconds=1.0)
        await asyncio.sleep(0)
        return host

    host = asyncio.run(scenario())
    assert host.sent.count("Озвучил (1 с).") == 2, host.sent


# -- сроки -----------------------------------------------------------------------------------------------------------


def test_long_words_aloud_are_named_by_their_beginning_not_by_the_class():
    """Длинный текст озвучки шаг называл словом класса: «Скажу вслух: озвучка.»."""
    from rob_box_dialog.action_chain import step_label

    long_words = "Купите слона! Он большой, добрый и умеет носить портфели по этажу."
    label = step_label(ToolCall(ALOUD, {"text": long_words}))
    assert label.startswith("«Купите слона!") and label.endswith("…»") and len(label) <= kn.CHAIN_LABEL_MAX_CHARS + 3
    assert step_label(ToolCall(ALOUD, {"text": SLOGAN})) == "«Купите слона!»"
    assert step_label(ToolCall(ALOUD, {"text": "  "})) == ""


def test_the_end_wait_is_the_length_of_the_words_and_a_margin():
    words = "а" * 110
    assert end_wait_s("action.speak_aloud", {"text": words}) == pytest.approx(
        110 / kn.SPEECH_CHARS_PER_S_GUESS + kn.STOP_SPEECH_SLACK_S)
    assert end_wait_s("action.motion", {"waypoint": words}) == 0.0


def test_a_chain_step_with_words_aloud_gets_the_time_to_say_them():
    call = ToolCall(ALOUD, {"text": SLOGAN})
    cls = kn.TOOL_CLASSES[ALOUD]
    assert action_term([call]) == wait_s(ALOUD, cls) + kn.ACTION_GRACE_S, "ход озвучку до конца не ждёт"
    with full_wait():
        assert action_term([call]) == pytest.approx(
            wait_s(ALOUD, cls) + end_wait_s(cls, call.args) + kn.ACTION_GRACE_S)


def test_the_chat_prompt_teaches_the_round():
    from rob_box_dialog.prompts import telegram_prompt

    prompt = telegram_prompt("Роббокс")
    assert "each trip followed by `say_aloud`" in prompt and "ONE command" in prompt
