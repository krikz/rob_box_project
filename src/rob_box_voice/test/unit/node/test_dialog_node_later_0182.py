"""Дела на потом в ``dialog_node`` (ADR-0182): срок подошёл - ход робота или чата, а что запланировано, модель видит в снимке."""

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
import json  # noqa: E402
import threading  # noqa: E402
import time  # noqa: E402

from rob_box_dialog import later_events  # noqa: E402
from rob_box_dialog.address import ASK_REPLY, VOICE, Addressed  # noqa: E402
from rob_box_dialog.command import parse  # noqa: E402
from rob_box_dialog.later import Due, Later  # noqa: E402
from rob_box_dialog_host import meet_watch  # noqa: E402
from rob_box_dialog_host.command_bridge import CommandResponse, for_turn  # noqa: E402
from rob_box_llm.provider import ToolResult  # noqa: E402
from rob_box_nav_common import hand_up, heard_status, sound_event  # noqa: E402
from rob_box_voice import dialog_node as dn  # noqa: E402
from rob_box_voice.core import dialog_v2_parity as parity  # noqa: E402
from rob_box_voice.core import registry_feeds, sound_alarm  # noqa: E402

KETTLE = Due("remind", "выключить чайник", "Напоминаю: выключить чайник.")
JOKE = Due("act", "расскажи анекдот", asked_at="19:40")
MUSIC = Due("act", "включи музыку", chat="telegram:42", asked_at="19:40")


class _LLM:
    """Отвечает по очереди; ``hang`` - думает, пока ход не отменят."""

    answered_by = "deepseek"

    def __init__(self, *answers, hang=False):
        self.answers, self.hang, self.asked, self.started = list(answers), hang, [], threading.Event()

    async def complete(self, messages, tools=(), settings=None):
        self.asked.append(messages[-1].content if hasattr(messages[-1], "content") else messages[-1]["content"])
        self.started.set()
        if self.hang:
            await asyncio.sleep(60)
        return CommandResponse(command=for_turn(parse(self.answers.pop(0))))


class _Tools:
    """Что вызвали и в каком контексте хода: его скрытые аргументы получают тулы."""

    def __init__(self):
        self.calls = []

    async def execute(self, call):
        self.calls.append((call.name, {key: dn.tool_turn_context().get(key) for key in ("heard_text", "chat")}))
        return ToolResult(tool_call_id=call.id, content="ok", data={"status": "done"})


async def _no_wait(_seconds):
    await asyncio.sleep(0)


@pytest.fixture()
def robot(monkeypatch):
    """Нода с моделью: ``robot(voice=..., chat=...)``; напоминание повторяется сразу, а не через полминуты."""
    made = []

    def make(voice=None, chat=None):
        voice, chat, tools = voice or _LLM(), chat or _LLM(), _Tools()
        monkeypatch.setattr(dn, "build_llm", lambda node, counter, agent="personality": (chat, "Чат.") if agent == "telegram" else (voice, "Робот."))
        monkeypatch.setattr(dn, "build_tools", lambda node: tools)
        monkeypatch.setattr(dn, "build_chat_tools", lambda node, personality_tools: tools)
        node = dn.DialogNode()
        stamp = type(M.TurnEvent().stamp)(sec=1, nanosec=0)
        node.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: stamp))
        node._later._sleep, node.test_tools = _no_wait, tools
        made.append(node)
        return node

    yield make
    for node in made:
        node.shutdown()


def _due(node, due):
    dn.on_later(node, types.SimpleNamespace(data=due.wire()))


def _published(node, topic):
    return [call.args[0] for name, pub in node._publishers if name == topic for call in pub.publish.call_args_list]


def _until(condition, what):
    deadline = time.monotonic() + 10.0
    while not condition():
        assert time.monotonic() < deadline, f"не дождались: {what}"
        time.sleep(0.01)


def _said(node):
    return [message.text for message in _published(node, "/voice/speech/request")]


def _hear(node, text):
    message = M.Utterance()
    message.text, message.source, message.utterance_id = text, "respeaker", "u1"
    node._on_utterance(message)


def test_the_reminder_is_said_by_the_code_and_once_more_if_nobody_answered(robot):
    node = robot()
    _due(node, KETTLE)
    _until(lambda: len(_said(node)) == 2, "повтор напоминания")
    assert _said(node) == [KETTLE.say] * 2


def test_the_request_goes_to_the_model_and_its_tools_see_the_words(robot):
    llm = _LLM({"speech": "Лови.", "actions": [{"tool": "play_animation", "args": {"animation": "happy"}}]})
    node = robot(voice=llm)
    _due(node, JOKE)
    _until(lambda: node.test_tools.calls, "тул отложенной просьбы")
    assert node.test_tools.calls == [("play_animation", {"heard_text": "расскажи анекдот", "chat": None})]
    assert "расскажи анекдот" in llm.asked[0] and "19:40" in llm.asked[0]


def test_what_was_asked_in_the_chat_is_done_in_the_chat(robot):
    node = robot(chat=_LLM({"speech": "Включаю.", "actions": [{"tool": "play_animation", "args": {"animation": "happy"}}]}))
    _due(node, MUSIC)
    _until(lambda: node.test_tools.calls, "тул просьбы из чата")
    _until(lambda: [m for m in _published(node, "/dialog/output") if m.kind == "turn_end"], "конец хода: гаснет индикатор чата")
    assert "Включаю." in [m.text for m in _published(node, "/dialog/output")]
    assert node.test_tools.calls[0][1] == {"heard_text": "включи музыку", "chat": "telegram:42"} and _said(node) == []


def test_the_stop_breaks_the_turn_of_the_request(robot):
    """«Через пять минут поезжай в столовую», модель думает, а человек говорит «стой»: поездки не будет."""
    llm = _LLM(hang=True)
    node = robot(voice=llm)
    _due(node, JOKE)
    assert llm.started.wait(10)
    _hear(node, "Робот, стой")
    node.last_turn.result(timeout=10)
    assert len(llm.asked) == 1 and node.test_tools.calls == []


def test_the_button_stop_of_the_chat_breaks_it_too(robot):
    llm = _LLM(hang=True)
    node = robot(chat=llm)
    _due(node, MUSIC)
    assert llm.started.wait(10)
    dn.on_chat_stop(node, types.SimpleNamespace(data="telegram:42"))
    _until(lambda: [m for m in _published(node, "/dialog/output") if m.kind == "turn_end"], "конец отменённого хода")
    assert node.test_tools.calls == []


def test_the_model_knows_what_is_planned(robot):
    llm = _LLM({"speech": "Хорошо."})
    node = robot(voice=llm)
    book = Later("", tell=lambda deeds: registry_feeds.feeder(node._later_plan)(types.SimpleNamespace(data=deeds)))
    book.call({"do": "act", "when": "каждые 10 минут", "what": "объезжай этаж", "promise": "буду объезжать этаж"})
    _hear(node, "Робот, я передумал")
    node.last_turn.result(timeout=10)
    assert "каждые десять минут буду объезжать этаж" in llm.asked[0]


def _waits_for(node, when):
    """В списке владельца - дело до встречи: диалог узнаёт о нём темой."""
    book = Later("", tell=lambda deeds: registry_feeds.feeder(node._later_plan)(types.SimpleNamespace(data=deeds)), hears=lambda: True,
                 sees=lambda: True)
    book.call({"do": "remind", "when": when, "what": "ужин в холодильнике"})


def _met(node):
    return [json.loads(message.data) for message in _published(node, meet_watch.TOPIC)]


def _sees(node, **fields):
    values = {"event_type": "face", "source_camera": "oak_d", "embedding_id": "p1", "display_name": "", "attributes_json": "",
              "confidence": 0.9, **fields}
    parity.on_vision_event(node, types.SimpleNamespace(**values))


def test_the_face_that_is_waited_for_is_told_to_the_owner(robot):
    """«Когда придёт Маша, передай ей…»: узнал в лицо - сказал тулу; один кадр и чужие лица - нет."""
    node = robot()
    _sees(node, display_name="Маша")
    _sees(node, display_name="Маша")
    assert _met(node) == [], "никто никого не ждёт"
    _waits_for(node, "когда придёт Маша")
    _sees(node, display_name="Маша")
    [seen] = _met(node)
    assert (seen["name"], seen["aliases"]) == ("Маша", []) and seen["away"] >= 0


def test_the_cat_that_is_waited_for_is_told_to_the_owner(robot):
    """«Когда увидишь кошку, пришли фото»: предмет в кадре - тоже встреча; стул, которого никто не ждёт, - нет."""
    node = robot()
    _waits_for(node, "когда увидишь кошку")
    for thing in ("chair", "cat", "chair", "cat", "cat"):
        _sees(node, event_type="object", class_name=thing)
    assert [seen["name"] for seen in _met(node)] == ["*cat"]


def _hears(node, *sounds):
    """Что ухо услышало за пять секунд: тема, которую слушает диалог."""
    parity.meet_feed.on_heard(node._meets, heard_status.payload(heard_status.HeardStatus(1.0, 5.0, -50.0, True, (1.0,), sounds)))


def test_the_bark_that_is_waited_for_is_told_to_the_owner(robot):
    """«Когда залает собака, скажи»: лай называет ухо; воду, которой никто не ждёт, тул пропустит сам - ему скажут и о ней."""
    node = robot()
    _hears(node, "bark")
    assert _met(node) == [], "никто ничего не ждёт"
    _waits_for(node, "когда замяукает кошка")
    _hears(node)
    _hears(node, "meow")
    assert "*meow" in [seen["name"] for seen in _met(node)]


def test_the_knock_comes_at_once(robot):
    """Стук, стекло и плач ждать пять секунд не могут: у них своя тема."""
    node = robot()
    _waits_for(node, "когда постучат")
    for line in ("", "не JSON", sound_event.payload(sound_event.SoundEvent(1.0, "knock", 0.7))):
        parity.meet_feed.on_sound(node._meets, line)
    assert [seen["name"] for seen in _met(node)] == ["*knock"]


def test_the_raised_hand_comes_with_its_place(robot):
    """«Когда подниму руку, подъезжай» (#7602): знак приносит владелец списка дел, а диалог знает, свободен ли робот."""
    node = robot()
    _waits_for(node, "когда подниму руку")
    for line in ("", "не JSON", "{}", hand_up.payload(-0.4)):
        parity.meet_feed.on_hand(node._meets, line)
    assert [(seen["name"], seen["place"]) for seen in _met(node)] == [("*hand_up", -0.4)]


def test_a_long_beep_is_told_without_being_asked(robot, monkeypatch):
    """Датчик дыма: вслух - просьбой владельцу речи, хозяину - темой бота. Просить об этом робота никто не должен."""
    said = []
    monkeypatch.setattr(parity.meet_feed.speech_client, "say", lambda node, utterance, agent: said.append((utterance.text, agent)))
    node = robot()
    clock = [100.0]
    monkeypatch.setattr(parity.meet_feed.time, "monotonic", lambda: clock[0])
    warns = parity.meet_feed._warner(node, node.create_publisher(None, sound_alarm.TOPIC, 10))
    beep = heard_status.payload(heard_status.HeardStatus(1.0, 5.0, -40.0, True, (1.0,), ("alarm",)))
    for _ in range(8):
        parity.meet_feed.on_heard(node._meets, beep, warns)
        clock[0] += 5
    parity.meet_feed.on_heard(node._meets, "не JSON", warns)
    [notice] = _published(node, sound_alarm.TOPIC)
    assert "датчик ли дыма" in notice.data and said == [(sound_alarm.RULES["alarm"].notice.spoken, "system")]


def _empty_room(node, absent="person"):
    """Кадр без людей: тема детектора, которую слушает диалог."""
    parity.meet_feed.on_clear(node._meets, json.dumps({"absent": absent, "event_type": "empty_frame"}))
    node._meets.tick()


def test_everybody_has_left(robot):
    """«Когда все уйдут, выключи музыку»: десять минут ни человека, ни слова - и камера жива."""
    node = robot()
    _waits_for(node, "когда все уйдут")
    clock = [node._meets._clock()]
    node._meets._clock = lambda: clock[0]
    clock[0] += later_events.LEFT_S - 60
    parity.meet_feed.overheard(node, types.SimpleNamespace(text="а вчера была такая метель", source="respeaker"))
    clock[0] += 120
    _empty_room(node)
    assert _met(node) == [], "рядом говорили минуту назад"
    clock[0] += later_events.LEFT_S
    _empty_room(node, absent="face")
    assert _met(node) == [], "лица не видно, а человек, может быть, спиной"
    _empty_room(node)
    [seen] = _met(node)
    assert seen["name"] == later_events.LEFT and seen["here"] >= later_events.LEFT_S


@pytest.mark.parametrize("line", ["", "не JSON", "[]", "{}", None])
def test_a_broken_frame_is_not_an_empty_room(robot, line):
    node = robot()
    parity.meet_feed.on_clear(node._meets, line)
    assert node._meets._empty < 0


def test_the_stub_camera_meets_nobody(robot):
    node = robot()
    _waits_for(node, "когда придёт Маша")
    for _ in range(4):
        _sees(node, display_name="Маша", source_camera="stub")
    assert _met(node) == []


def test_the_busy_robot_does_not_take_the_deed(robot):
    """Рот заклеен - дело ждёт: отданное, оно пропало бы."""
    node = robot()
    _waits_for(node, "когда придёт Маша")
    node._session.push_scene("Silence", "user")
    for _ in range(4):
        _sees(node, display_name="Маша")
    assert _met(node) == []
    node._session.pop_scene("Silence", "user")
    node._meets.tick()
    assert [seen["name"] for seen in _met(node)] == ["Маша"]


def test_the_voice_that_is_waited_for_is_told_too(robot, monkeypatch):
    node = robot()
    _waits_for(node, "когда придёт Маша")
    result = M.SpeakerResult()
    result.utterance_id = "u7"
    monkeypatch.setattr(dn, "speaker_result_to_payload", lambda message: {"utterance_id": "u7"})
    monkeypatch.setattr(dn, "confident_name", lambda data: "Маша")
    monkeypatch.setattr(dn, "speaker_ref", lambda data, now, prev: prev)
    node._on_speaker(result)
    node._meets.tick()
    assert [seen["name"] for seen in _met(node)] == ["Маша"]


def test_the_answer_to_the_question_is_told_to_the_owner(robot):
    """«Когда встретишь Степаныча, спроси, где ключи» - «у вахтёра»: диалог отдаёт слова тулу, тот - тому, кто просил."""
    node = robot(voice=_LLM({"ask": {"text": "Степаныч, а где ключи?", "expects": "free"}}))
    _due(node, Due("act", "спроси, где ключи", asked_at="в 15:20", met="Степаныч"))
    _until(lambda: node._later._question, "робот спросил")
    parity.meet_feed.on_reply(node, Addressed("Робот, который час?", VOICE))
    parity.meet_feed.on_reply(node, Addressed("ключи у вахтёра", ASK_REPLY))
    parity.meet_feed.on_reply(node, Addressed("и ещё у Маши", ASK_REPLY))
    assert [(seen["name"], seen["said"]) for seen in _met(node)] == [("Степаныч", "ключи у вахтёра")]


def _remembers(node, **deed):
    """В списке владельца - условное слово: диалог узнаёт о нём темой."""
    book = Later("", tell=lambda deeds: registry_feeds.feeder(node._later_plan)(types.SimpleNamespace(data=deeds)))
    assert book.call({"do": "act", "when": "когда я скажу «вечеринка»", "what": "включи музыку и танцуй", "promise": "включу музыку", **deed},
                     deed.pop("chat", "")).done


@pytest.mark.parametrize("phrase", ["Робот, вечеринка", "вечеринка!"])
def test_the_word_brings_the_request_itself(robot, phrase):
    """«Когда я скажу „вечеринка“, включи музыку и танцуй»: слово сказано - модель и тулы видят саму просьбу, и по имени, и без."""
    llm = _LLM({"speech": "Лови.", "actions": [{"tool": "play_animation", "args": {"animation": "happy"}}]})
    node = robot(voice=llm)
    _remembers(node)
    _hear(node, phrase)
    node.last_turn.result(timeout=10)
    assert "включи музыку и танцуй [сказали условное слово «вечеринка»" in llm.asked[0]
    assert node.test_tools.calls == [("play_animation", {"heard_text": "включи музыку и танцуй", "chat": None})]


def test_the_word_among_other_words_is_a_talk(robot):
    llm = _LLM({"speech": "Весёлая."})
    node = robot(voice=llm)
    _remembers(node)
    _hear(node, "вчера была вечеринка")
    assert node.last_turn is None, "не роботу"
    _hear(node, "Робот, какая была вечеринка?")
    node.last_turn.result(timeout=10)
    assert "условное слово" not in llm.asked[0]


@pytest.mark.parametrize("phrase, goes", [("поехали", False), ("Робот, поехали", True)])
def test_the_robot_does_not_move_without_its_name(robot, phrase, goes):
    """«Поехали!» говорят и друг другу."""
    llm = _LLM({"speech": "Еду."})
    node = robot(voice=llm)
    _remembers(node, when="когда я скажу «поехали»", what="поезжай в столовую")
    _hear(node, phrase)
    if goes:
        node.last_turn.result(timeout=10)
    assert (node.last_turn is not None) is goes and bool(llm.asked) is goes


@pytest.mark.parametrize("scene, sounds", [("Silence", False), ("", True)])
def test_the_silent_or_speaking_robot_does_not_listen_for_the_word(robot, scene, sounds):
    """Рот заклеен - молчит; говорит сам - слово может быть его же эхом."""
    node = robot()
    _remembers(node)
    if scene:
        node._session.push_scene(scene, "user")
    node._engine.sounding.update({"s1": node._engine._clock()} if sounds else {})
    _hear(node, "вечеринка")
    assert node.last_turn is None


def test_the_word_in_the_chat_is_done_in_the_chat(robot):
    node = robot(chat=_LLM({"speech": "Включаю.", "actions": [{"tool": "play_animation", "args": {"animation": "happy"}}]}))
    _remembers(node)
    node._on_chat(42, "вечеринка", 1.0, "ref")
    node.last_chat_turn.result(timeout=10)
    assert node.test_tools.calls[0][1] == {"heard_text": "включи музыку и танцуй", "chat": "telegram:42"} and _said(node) == []


def test_the_chat_that_waits_for_the_word_is_told(robot):
    """«Когда кто-нибудь скажет „пожар“, пришли мне фото» из чата, а слово прозвучало вслух: весть - владельцу списка, он - в чат."""
    node = robot()
    _remembers(node, when="когда кто-нибудь скажет «пожар»", what="пришли фото", chat="telegram:42")
    _hear(node, "пожар")
    assert [seen["name"] for seen in _met(node)] == ["*said пожар"] and node.last_turn is None


def test_the_request_of_the_checks_does_not_wait_for_the_battle_mode(robot):
    """Со стенда просили поехать, робот был занят, а стенд выключили: настоящий робот этого не сделает."""
    llm = _LLM({"speech": "Лови."})
    node = robot(voice=llm)
    node._later._moving = lambda: True
    _due(node, JOKE)
    _until(lambda: node._later._waiting, "просьба ждёт робота")
    node._apply_e2e_mode(False)
    _until(lambda: not node._later._waiting, "ждать перестали")
    assert llm.asked == [] and _said(node) == []


def test_a_broken_event_starts_nothing(robot):
    node = robot()
    dn.on_later(node, types.SimpleNamespace(data="не JSON"))
    assert _said(node) == []
