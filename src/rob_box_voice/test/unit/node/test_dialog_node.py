"""PR-8 ч.8e2 (#3702): ROS-хост диалога v2 ``dialog_node`` на заглушках rclpy (conftest) и фейковых LLM/тулах."""

from __future__ import annotations

import asyncio
import concurrent.futures
import json
import os
import re
import socket
import sys
import threading
import time
import types
from unittest.mock import MagicMock

import pytest

from rob_box_core import speech_client, tools_db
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

from rob_box_dialog import phrases  # noqa: E402
from rob_box_dialog.command import parse  # noqa: E402
from rob_box_dialog_host.command_bridge import CommandResponse, for_turn  # noqa: E402
from rob_box_dialog_msgs.srv import DialogControl  # noqa: E402
from rob_box_llm.provider import ToolResult  # noqa: E402
from rob_box_voice import dialog_node as dn  # noqa: E402

TIME = type(M.TurnEvent().stamp)


def _reply(args):
    """Ответ цепочки в режиме команд: команда хода из аргументов вызова ``command`` модели (как её отдаёт мост)."""
    return CommandResponse(command=for_turn(parse(args)))


class _LLM:
    def __init__(self, responses):
        self.responses, self.calls, self.messages = list(responses), 0, []
        self.answered_by = "deepseek"

    async def complete(self, messages, tools=(), settings=None):
        self.calls += 1
        self.messages.append(messages)
        return self.responses.pop(0)


class _Tools:
    def __init__(self):
        self.calls = []

    async def execute(self, call):
        self.calls.append(call.name)
        return ToolResult(tool_call_id=call.id, content="ok", data={"status": "done"})


@pytest.fixture()
def node(monkeypatch, tmp_path):
    # путь БД памяти инструментов нода берёт при старте (``rob_box_core.tools_db``): без env тест открывал бы настоящую
    # ``/data/voice_memory.db`` хоста, где он идёт (на роботе - живые факты людей). Тест, что задал путь сам до ноды,
    # его и получит.
    monkeypatch.setenv(
        tools_db.TOOLS_DB_ENV, os.environ.get(tools_db.TOOLS_DB_ENV) or str(tmp_path / "tools_isolated.db")
    )
    llm = _LLM([_reply({"speech": "Привет, я робот."})])
    chat_llm = _LLM([_reply({"speech": "Привет из чата."})])
    tools = _Tools()
    monkeypatch.setattr(
        dn,
        "build_llm",
        lambda node, counter, agent="personality": (
            (chat_llm, "Ты ассистент чата.") if agent == "telegram" else (llm, "Ты робот.")
        ),
    )
    monkeypatch.setattr(dn, "build_tools", lambda node: tools)
    monkeypatch.setattr(dn, "build_chat_tools", lambda node, personality_tools: tools)
    made = dn.DialogNode()
    stamp = TIME(sec=1, nanosec=0)
    made.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: stamp))
    made.test_llm, made.test_tools, made.test_chat_llm = llm, tools, chat_llm
    yield made
    made.shutdown()


def _topics(made, kind):
    return [t for t, _ in getattr(made, kind)]


def _utterance(text):
    msg = M.Utterance()
    msg.text, msg.source, msg.utterance_id = text, "respeaker", "u1"
    return msg


def _published(made, topic):
    pubs = [p for t, p in made._publishers if t == topic]
    return [c.args[0] for p in pubs for c in p.publish.call_args_list]


def test_wiring_v2_topics_and_no_v1_dialogue_topics(node):
    subs = set(_topics(node, "_subscribers"))
    assert {
        "/voice/stt/utterance",
        "/voice/speaker/result",
        "/voice/speech/event",
        "/voice/sound/event",
        "/voice/music/state",
        "/voice/music/event",
        "/voice/providers/state",
        "/dialog/interrupt_request",
        "/dialog/chat/stop",
        "/dialog/intent",
    } <= subs
    pubs = set(_topics(node, "_publishers"))
    assert {"/dialog/session", "/dialog/intent"} <= pubs  # /dialog/plan_event — plan_host в build_tools (подменён)
    for legacy in ("/voice/dialogue/response", "/voice/tts/request", "/dialogue/control", "/dialogue/control_ack"):
        assert legacy not in subs | pubs, legacy
    assert not hasattr(node, "engine_flag")  # метки движка нет (#4354 A4): её читала только ветка v1 e2e


def test_node_fixture_never_points_the_facts_reader_at_the_host_voice_memory_db(request, monkeypatch, tmp_path):
    """Хвост ревью #4131: фикстура ``node`` не открывает настоящую ``/data/voice_memory.db`` хоста, где идут тесты."""
    monkeypatch.delenv(tools_db.TOOLS_DB_ENV, raising=False)
    made = request.getfixturevalue("node")
    assert made._speaker_memory._facts_db == str(tmp_path / "tools_isolated.db")
    assert made._speaker_memory._facts_db != tools_db.TOOLS_DB_DEFAULT


def test_addressed_utterance_runs_turn_and_speaks(node):
    node._on_utterance(_utterance("Робот, как дела"))
    node.last_turn.result(timeout=10)
    said = _published(node, "/voice/speech/request")
    assert [s.text for s in said] == ["Привет, я робот."]
    assert node.test_llm.calls == 1


def _chat_utterance(text, chat_id=42):
    msg = M.Utterance()
    msg.text, msg.source, msg.chat_id, msg.provider = text, M.Utterance.SOURCE_TELEGRAM, chat_id, "telegram"
    return msg


def test_telegram_utterance_is_a_chat_agent_turn_answered_as_dialog_output(node):
    """PR-12a (#3706): реплика чата — ход телеграм-агента своего чата (своя LLM), ответ — ``DialogOutput`` в
    ``/dialog/output``; Личность её не слышит и в динамики ничего не идёт. О времени в Токио: на просто «который час»
    отвечает код, модель не зовётся."""
    node._on_utterance(_chat_utterance("который час в Токио"))
    node.last_chat_turn.result(timeout=10)
    out = _published(node, "/dialog/output")
    replies = [(o.agent, o.channel_ref, o.text) for o in out if not o.kind]
    assert replies == [("telegram", "telegram:42", "Привет из чата.")]
    assert [o.text for o in out if o.kind == "progress"] == ["Думаю…"]  # #4243: ход пошёл - подпись шага
    assert node.test_chat_llm.calls == 1 and node.test_llm.calls == 0
    assert _published(node, "/voice/speech/request") == [] and node.last_turn is None
    assert node._chats.engine(42).session.snapshot.session_id == "telegram:42"


class _AloudTools:
    """Исполнитель чата: владелец речи ответил «началось» (``pending`` с ``event_ref``), итог придёт событием."""

    def __init__(self):
        self.calls = []

    async def execute(self, call):
        self.calls.append((call.name, dict(call.arguments)))
        return ToolResult(tool_call_id=call.id, content="ok", data={"status": "pending", "event_ref": "sp-77"})


def _aloud_node(monkeypatch, hold=False):

    story = "Жил-был робот."
    command = {"speech": story, "actions": [{"tool": "say_aloud", "args": {"text": story}}]}
    llm, chat_llm, chat_tools = _LLM([]), _LLM([_reply(command)]), _AloudTools()
    monkeypatch.setattr(
        dn,
        "build_llm",
        lambda node, counter, agent="personality": (
            (chat_llm, "Ты ассистент чата.") if agent == "telegram" else (llm, "Ты робот.")
        ),
    )
    monkeypatch.setattr(dn, "build_tools", lambda node: _Tools())
    monkeypatch.setattr(dn, "build_chat_tools", lambda node, personality_tools: chat_tools)
    made = dn.DialogNode()
    made.test_chat_tools = chat_tools
    if hold:
        made._session.push_scene("OperatorHold", "operator")
    return made


def _speech_event(kind, speech_id, seconds=0.0, reason="", agent="telegram"):
    event = M.SpeechEvent()
    event.kind, event.speech_id, event.agent, event.seconds, event.reason = kind, speech_id, agent, seconds, reason
    return event


def test_say_aloud_from_chat_confirms_by_the_finished_speech_event_not_by_the_request(monkeypatch):
    """PR-12b (#3707): в чат — текст истории; «Озвучил (N с)» — только когда владелец речи прислал ``finished``."""
    made = _aloud_node(monkeypatch)
    try:
        made._on_utterance(_chat_utterance("сочини историю про робота и расскажи вслух"))
        made.last_chat_turn.result(timeout=10)
        assert made.test_chat_tools.calls == [("say_aloud", {"text": "Жил-был робот."})]
        assert [o.text for o in _published(made, "/dialog/output") if not o.kind] == ["Жил-был робот."]
        made._on_speech_event(_speech_event(M.SpeechEvent.KIND_STARTED, "sp-77"))
        assert [o.text for o in _published(made, "/dialog/output") if not o.kind] == ["Жил-был робот."]
        made._on_speech_event(_speech_event(M.SpeechEvent.KIND_FINISHED, "sp-77", seconds=11.6))
        asyncio.run_coroutine_threadsafe(asyncio.sleep(0.1), made._loop).result(5)
        assert [(o.channel_ref, o.text) for o in _published(made, "/dialog/output") if not o.kind][1:] == [
            ("telegram:42", "Озвучил (12 с).")
        ]
        assert _published(made, "/voice/speech/request") == []
    finally:
        made.shutdown()


def test_late_outcome_of_a_chat_action_fixes_the_chat_window_3960(monkeypatch):
    """Поздний итог правит журнал хода у любого агента, не только у Личности: обещание ``say_aloud`` (``pending``) в
    окне чата сменяется итогом владельца речи - модель следующего хода чата не видит «ещё звучит»."""
    made = _aloud_node(monkeypatch)
    try:
        made._on_utterance(_chat_utterance("сочини историю про робота и расскажи вслух"))
        made.last_chat_turn.result(timeout=10)
        window = made._chats.engine(42).log.window
        assert [dict(e.content)["status"] for e in window() if e.role == "tool"] == ["pending"]
        made._on_speech_event(_speech_event(M.SpeechEvent.KIND_FINISHED, "sp-77", seconds=11.6))
        asyncio.run_coroutine_threadsafe(asyncio.sleep(0.1), made._loop).result(5)
        assert [dict(e.content)["status"] for e in window() if e.role == "tool"] == ["done"]
    finally:
        made.shutdown()


def test_late_outcome_of_a_chat_action_in_a_new_epoch_fixes_the_window_without_words_5824(monkeypatch):
    """Итог обещания пришёл в новой эпохе чата (#5824): «Озвучил (12 с).» в чат не идёт, как и раньше, а окно чата
    всё равно видит ``done`` - итог без слов исполнитель отдаёт журналу (``V2Ports.on_quiet``), а не теряет."""
    made = _aloud_node(monkeypatch)
    try:
        made._on_utterance(_chat_utterance("сочини историю про робота и расскажи вслух"))
        made.last_chat_turn.result(timeout=10)
        engine = made._chats.engine(42)
        engine.session.replace_epoch()  # перебивание в чате: исход прошлой эпохи словами не идёт
        made._on_speech_event(_speech_event(M.SpeechEvent.KIND_FINISHED, "sp-77", seconds=11.6))
        asyncio.run_coroutine_threadsafe(asyncio.sleep(0.1), made._loop).result(5)
        assert [dict(e.content)["status"] for e in engine.log.window() if e.role == "tool"] == ["done"]
        assert [o.text for o in _published(made, "/dialog/output") if not o.kind] == ["Жил-был робот."]
    finally:
        made.shutdown()


def test_say_aloud_is_refused_while_the_operator_holds_the_robot(monkeypatch):
    made = _aloud_node(monkeypatch, hold=True)
    try:
        made._on_utterance(_chat_utterance("расскажи историю вслух"))
        made.last_chat_turn.result(timeout=10)
        assert made.test_chat_tools.calls == []
        assert "Не озвучил: оператор занял робота." in [
            o.text for o in _published(made, "/dialog/output") if not o.kind
        ]
    finally:
        made.shutdown()


def test_chat_tools_sign_as_the_telegram_agent(monkeypatch):
    import rob_box_mcp_tools.llm_adapter as adapter
    from rob_box_mcp_tools.mcp_auth import DEFAULT_ALLOWED_SENDERS, TELEGRAM_SENDER

    seen = {}

    class _Stop(Exception):
        pass

    def fake_adapter(node, **kwargs):
        seen.update(kwargs)
        raise _Stop

    monkeypatch.setattr(adapter, "LLMToolCallAdapter", fake_adapter)
    with pytest.raises(_Stop):
        dn.build_chat_tools(types.SimpleNamespace(utterance_id=""), types.SimpleNamespace(planner=None))
    assert seen["sender"] == TELEGRAM_SENDER and TELEGRAM_SENDER in DEFAULT_ALLOWED_SENDERS


def test_coordinator_call_from_chat_reaches_nobody(node):
    node._on_utterance(_chat_utterance("Клод, глянь лог"))
    assert node.last_chat_turn is None and node.last_turn is None
    assert node.test_chat_llm.calls == 0 and _published(node, "/dialog/output") == []


def test_unaddressed_utterance_goes_to_backlog_without_turn(node):
    node._on_utterance(_utterance("ну вот покажи анимацию"))
    assert node.last_turn is None and node.test_llm.calls == 0
    assert [e.text for e in node._backlog._entries] == ["ну вот покажи анимацию"]


def _background(text, uid):
    msg = _utterance(text)
    msg.utterance_id = uid
    return msg


def _long(text, uid, ago=0.0, length=3.0):
    """Фраза длиннее ``VOICE_MIN_PHRASE_S``: голосу верим (``started_at``/``ended_at`` задают длительность)."""
    msg = _background(text, uid)
    end = time.time() - ago
    msg.started_at, msg.ended_at = TIME(sec=int(end - length), nanosec=0), TIME(sec=int(end), nanosec=0)
    return msg


def _voice(payload):
    from rob_box_core.speaker_wire import fill_speaker_result

    return fill_speaker_result(M.SpeakerResult(), payload)


def test_bare_wake_pickup_gives_llm_background_phrases_with_their_authors_3892(node):
    """Акт 3 (#3892): Борис и незнакомец говорят без вейка (биометрия до и после STT), Саша — голое «Робот»: в
    запросе LLM обе фразы с тегами авторов на момент самой фразы, не текущего собеседника."""
    node._on_speaker(
        _voice({"is_known": True, "speaker_id": "spk-boris", "name": "Борис", "confidence": 0.9, "utterance_id": "u-b"})
    )
    node._on_utterance(_background("закажи пиццу на вечер", "u-b"))
    node._on_utterance(_background("не шумите тут", "u-x"))
    node._on_speaker(_voice({"is_known": False, "utterance_id": "u-x"}))
    node._on_speaker(
        _voice({"is_known": True, "speaker_id": "spk-sasha", "name": "Саша", "confidence": 0.9, "utterance_id": "u-r"})
    )
    node._on_utterance(_background("Робот", "u-r"))
    node.last_turn.result(timeout=10)
    blob = json.dumps(node.test_llm.messages[-1], ensure_ascii=False, default=str)
    assert "[говорит: Борис] закажи пиццу на вечер" in blob
    assert "[говорит: незнакомый голос] не шумите тут" in blob
    assert node._backlog.background_phrases(time.time()) == 0


def test_addressed_turn_sees_only_same_speakers_background_phrase_3894(node):
    """ADR-0150 §7.3: Борис и Саша говорят без вейка, Саша спрашивает с вейком — в снимке LLM `recent_unaddressed`
    с фразой Саши и автором; фраза Бориса (другой голос) туда не попадает."""
    node._on_speaker(
        _voice({"is_known": True, "speaker_id": "spk-boris", "name": "Борис", "confidence": 0.9, "utterance_id": "u-b"})
    )
    node._on_utterance(_long("закажи пиццу на вечер", "u-b", 6.0))
    node._on_speaker(
        _voice({"is_known": True, "speaker_id": "spk-sasha", "name": "Саша", "confidence": 0.9, "utterance_id": "u-s"})
    )
    node._on_utterance(_long("мне нужна кофемашина", "u-s", 3.0))
    node._on_speaker(
        _voice({"is_known": True, "speaker_id": "spk-sasha", "name": "Саша", "confidence": 0.9, "utterance_id": "u-q"})
    )
    node._on_utterance(_long("Робот, что скажешь", "u-q"))
    node.last_turn.result(timeout=10)
    blob = json.dumps(node.test_llm.messages[-1], ensure_ascii=False, default=str)
    assert "recent_unaddressed" in blob and "мне нужна кофемашина" in blob
    recent = blob.split("recent_unaddressed")[1].split("background_since_reply")[0]
    assert "закажи пиццу" not in recent  # раздел по ADR §7.3 — только фраза того же собеседника
    assert '\\"who\\":\\"Саша\\"' in blob


def test_backlog_phrase_of_a_nameless_voice_reaches_the_wake_turn_with_its_author_4145(node):
    """Решение Шифу 28.10 (#4145): у фразы бэклога автор — id профиля. Безымянный голос с кличкой (#3858) сказал фразу
    без вейка (биометрия пришла ПОСЛЕ STT), потом тот же голос — с вейком: в снимке LLM `recent_unaddressed` фраза с
    `speaker_id` этого профиля (имени нет — `who` «незнакомый голос»)."""
    nameless = {"is_known": True, "speaker_id": "spk-nab", "epithet": "Наблюдатель", "confidence": 0.81}
    node._on_utterance(_long("поставь что нибудь весёлое", "u-bg", 4.0))
    node._on_speaker(_voice({**nameless, "utterance_id": "u-bg"}))
    node._on_speaker(_voice({**nameless, "utterance_id": "u-q"}))
    node._on_utterance(_long("Робот, ну что скажешь", "u-q"))
    node.last_turn.result(timeout=10)
    blob = json.dumps(node.test_llm.messages[-1], ensure_ascii=False, default=str)
    recent = blob.split("recent_unaddressed")[1].split("background_since_reply")[0]
    assert "поставь что нибудь весёлое" in recent
    assert '\\"speaker_id\\":\\"spk-nab\\"' in recent


def test_barge_in_whose_voice_comes_first_gets_its_own_speaker_and_no_foreign_backlog_4161(node):
    """Ревью #4161 (зонд ``test_zz_probe_4145_order``): Борис без вейка «закажи пиццу на вечер», потом Саша перебивает
    робота «Робот, что скажешь». Опознание фразы рядом с речью робота ``speaker_id_node`` публикует сразу (изменения
    профилей ждут вердикта) — порядок как у любой фразы: SpeakerResult Саши, затем её Utterance. Собеседник хода —
    Саша, фразы Бориса в `recent_unaddressed` нет. Порядок со стороны биометрии —
    ``test_issue_4145_echo_not_a_voice_profile.test_barge_in_result_reaches_the_dialog_before_its_utterance``."""
    node._on_speaker(
        _voice({"is_known": True, "speaker_id": "spk-boris", "name": "Борис", "confidence": 0.9, "utterance_id": "u-b"})
    )
    node._on_utterance(_long("закажи пиццу на вечер", "u-b", 6.0))
    node._on_speaker(
        _voice({"is_known": True, "speaker_id": "spk-sasha", "name": "Саша", "confidence": 0.9, "utterance_id": "u-q"})
    )
    node._on_utterance(_long("Робот, что скажешь", "u-q"))
    node.last_turn.result(timeout=10)
    blob = json.dumps(node.test_llm.messages[-1], ensure_ascii=False, default=str)
    speaker = blob.split("<speaker>")[1].split("</speaker>")[0]
    assert "Саша" in speaker and "Борис" not in speaker
    recent = (
        blob.split("recent_unaddressed")[1].split("background_since_reply")[0] if "recent_unaddressed" in blob else ""
    )
    assert "закажи пиццу" not in recent


def test_addressed_turn_sees_all_background_of_the_last_3_minutes_3892(node):
    """Решение Шифу 23.10 (В23): Борис и незнакомец говорят без вейка, Саша «Робот, кто говорил на фоне?» — в
    запросе LLM раздел `background_since_reply` с обеими фразами, авторами и возрастом; ответ робота его не обнуляет, фраза старше окна не попадает.
    """
    node.test_llm.responses.append(_reply({"speech": "Ещё раз."}))
    node._on_utterance(_long("совсем давняя фраза", "u-old", 200.0))
    node._on_speaker(
        _voice({"is_known": True, "speaker_id": "spk-boris", "name": "Борис", "confidence": 0.9, "utterance_id": "u-b"})
    )
    node._on_utterance(_long("закажи пиццу на вечер", "u-b", 9.0))
    node._on_utterance(_long("не шумите тут", "u-x", 5.0))
    node._on_speaker(_voice({"is_known": False, "utterance_id": "u-x"}))
    node._on_speaker(
        _voice({"is_known": True, "speaker_id": "spk-sasha", "name": "Саша", "confidence": 0.9, "utterance_id": "u-q"})
    )
    node._on_utterance(_long("Робот, кто говорил на фоне?", "u-q"))
    node.last_turn.result(timeout=10)
    blob = json.dumps(node.test_llm.messages[-1], ensure_ascii=False, default=str)
    section = blob.split("background_since_reply")[1]
    assert "закажи пиццу на вечер" in section and "не шумите тут" in section
    assert "Борис" in section and "незнакомый голос" in section and "age_s" in section
    said = _published(node, "/voice/speech/request")[0]
    event = M.SpeechEvent()
    event.kind, event.speech_id, event.agent, event.spoken_chars = (
        M.SpeechEvent.KIND_FINISHED,
        said.speech_id,
        "personality",
        7,
    )
    node._on_speech_event(event)
    node._on_utterance(_long("Робот, что ещё", "u-n"))
    node.last_turn.result(timeout=10)
    again = json.dumps(node.test_llm.messages[-1], ensure_ascii=False, default=str).split("background_since_reply")[1]
    assert "закажи пиццу на вечер" in again and "совсем давняя" not in section + again


def test_speech_end_puts_spoken_part_into_window(node):
    node._on_utterance(_utterance("Робот, как дела"))
    node.last_turn.result(timeout=10)
    said = _published(node, "/voice/speech/request")[0]
    event = M.SpeechEvent()
    event.kind, event.speech_id, event.agent, event.spoken_chars = (
        M.SpeechEvent.KIND_FINISHED,
        said.speech_id,
        "personality",
        7,
    )
    node._on_speech_event(event)
    assert [e.content for e in node._engine.log.window()] == ["как дела", "Привет,"]


@pytest.mark.parametrize(
    "kind, ended",
    [
        (M.SpeechEvent.KIND_FINISHED, True),
        (M.SpeechEvent.KIND_CANCELLED, True),
        (M.SpeechEvent.KIND_REJECTED, True),
        (M.SpeechEvent.KIND_QUEUED, False),
        (M.SpeechEvent.KIND_SYNTHESIZED, False),
        (M.SpeechEvent.KIND_STARTED, False),
        (M.SpeechEvent.KIND_PROGRESS, False),
    ],
)
def test_only_the_end_of_a_speech_puts_its_spoken_part_into_window(node, kind, ended):
    """Конец реплики - ``speech_client.is_speech_end`` (одно знание, ревью PR #4108; своей копии списка видов в ноде нет):
    ``finished``/``cancelled``/``rejected`` кладут озвученную часть в окно, остальные виды - нет: реплика ещё звучит,
    в окне она меткой «говорю сейчас» (#4207)."""
    from rob_box_dialog import knowledge as kn

    node._on_utterance(_utterance("Робот, как дела"))
    node.last_turn.result(timeout=10)
    said = _published(node, "/voice/speech/request")[0]
    event = M.SpeechEvent()
    event.kind, event.speech_id, event.agent, event.spoken_chars = kind, said.speech_id, "personality", 7
    node._on_speech_event(event)
    sounding = kn.WINDOW_SOUNDING_REPLY.format(text="Привет, я робот.")
    assert [e.content for e in node._engine.log.window()] == ["как дела", "Привет," if ended else sounding]


def test_control_reset_hold_resume(node):
    response = types.SimpleNamespace()
    out = node._on_control(
        DialogControl.Request(action=DialogControl.Request.ACTION_RESET, set_by="operator"), response
    )
    assert out.ok and out.epoch == 1
    node._on_control(
        DialogControl.Request(action=DialogControl.Request.ACTION_HOLD, set_by="operator", ttl_s=60.0),
        types.SimpleNamespace(),
    )
    assert node._session.snapshot.top("OperatorHold") is not None
    node._on_control(
        DialogControl.Request(action=DialogControl.Request.ACTION_RESUME, set_by="operator"), types.SimpleNamespace()
    )
    assert node._session.snapshot.top("OperatorHold") is None
    assert _published(node, "/dialog/session"), "снимок сессии latched-топиком на каждое изменение"


def test_music_state_goes_to_session_snapshot(node):
    msg = MagicMock()
    msg.data = json.dumps({"state": "playing", "track_id": "t9", "dj": {"enabled": True, "title": "Сет"}})
    node._on_music_state(msg)
    music = node._session.snapshot.music
    assert (music.state, music.track_id) == ("playing", "t9")
    assert node._session.snapshot.top("DJ") is not None
    assert music.dj and node._session.snapshot.set_playing  # «играй вживую» под сетом меняет сет (#6949)


def test_clear_stop_interrupt_cancels_speech_of_epoch(node):
    msg = M.InterruptRequest()
    msg.text_partial, msg.utterance_id = "Робот, стоп", "u2"
    node._on_interrupt(msg)
    assert _published(node, "/voice/speech/cancel")


@pytest.mark.parametrize("words, stops", [("Робот, стой", 1), ("Робот, помолчи", 0), ("Робот, который час", 0)])
def test_the_wheels_do_not_wait_for_the_whole_phrase(node, words, stops):
    """Облако отвечает до пяти секунд, а робот едет: ранний «стой» останавливает колёса сам, не дожидаясь своего хода."""
    msg = M.InterruptRequest()
    msg.text_partial, msg.utterance_id = words, "u2"
    node._on_interrupt(msg)
    assert [one.kind for one in _published(node, "/dialog/intent")] == ["stop_motion"] * stops
    node._interrupt("стой", "u3", "utterance")  # это уже ход: свой stop_motion он пошлёт сам
    assert len(_published(node, "/dialog/intent")) == stops


def _hear_sound(node, msg):
    """Событие владельца звука — через подписку, которую нода завела сама."""
    (callback,) = [fake.callback for topic, fake in node._subscribers if topic == "/voice/sound/event"]
    callback(msg)


def _sound_answer_lines(node):
    """Строки режима, которые нода реально отдала логгеру. Префикс один — приёмка грепает его.

    Логгер берётся тот, что нода захватила на старте (``RosLogHandler``): повторный ``get_logger()``
    в заглушке rclpy — уже другой мок, и строки хода в нём нет.
    """
    logger = node._package_logs._ros
    return [
        call.args[0]
        for call in logger.info.call_args_list
        if call.args and isinstance(call.args[0], str) and call.args[0].startswith("🔇 [sound-answer]")
    ]


def test_turn_logs_mode_enable_and_disable(node):
    """Включение и снятие пишутся из хода, до ответа модели. Режима нет — строки нет."""
    snap = node._session.snapshot
    node._sound_answer.gate.observe("привет", snap.session_id, snap.session_generation)
    node._sound_answer.report()
    assert _sound_answer_lines(node) == []

    node._on_utterance(_utterance("Робот, отвечай звуками"))
    node.last_turn.result(timeout=10)
    assert _sound_answer_lines(node)[0] == "🔇 [sound-answer] включён"
    node._on_utterance(_utterance("Робот, обычным голосом"))
    node.last_turn.result(timeout=10)
    assert _sound_answer_lines(node)[-1] == "🔇 [sound-answer] снят"


def test_speech_port_logs_the_chosen_clip_and_an_empty_catalog(node, tmp_path):
    """Клип и пустой каталог логирует порт речи, когда шаг реально подменяет ответ."""
    (tmp_path / "bird_hello.wav").write_bytes(b"")
    gate = node._sound_answer.gate
    gate.clip_dir = str(tmp_path)
    snap = node._session.snapshot
    gate.observe("отвечай звуками", snap.session_id, snap.session_generation)
    node._sound_answer.report()

    assert node._ports.say("t", 0, "привет") == ""
    assert "🔇 [sound-answer] клип 'bird_hello'" in _sound_answer_lines(node)

    empty = tmp_path / "empty.json"
    empty.write_text('{"version": "empty", "clips": []}', encoding="utf-8")
    gate.manifest_path = str(empty)
    spoken = node._ports.say("t2", 0, "хорошо")
    assert spoken  # пустой каталог речь не съедает
    assert "🔇 [sound-answer] клипа нет (каталог пуст)" in _sound_answer_lines(node)


def test_voice_stop_reaches_the_owner_of_the_sound(node):
    """«Стоп» уходит владельцу звука и сам ничего не заявляет: оборвал ли он крик, пишет владелец."""
    node._interrupt("стоп", "u-stop", "utterance")
    assert [msg.data for msg in _published(node, "/voice/sound/stop")] == ["STOP"]
    assert _sound_answer_lines(node) == []


def test_the_cry_is_the_whole_answer(node, tmp_path):
    """Крик доиграл — робот молчит. До 27.12 он после каждого крика говорил голосом «Сказал.»."""
    from rob_box_dialog_msgs.msg import SoundEvent

    (tmp_path / "bird_hello.wav").write_bytes(b"")
    node._sound_answer.gate.clip_dir = str(tmp_path)
    snap = node._session.snapshot
    node._sound_answer.gate.observe("отвечай звуками", snap.session_id, snap.session_generation)
    assert node._ports.say("t", 0, "привет") == ""
    (trigger,) = _triggers(node)
    assert trigger["sound"] == "bird_hello"

    finished = SoundEvent()
    finished.request_id, finished.kind, finished.reason = trigger["request_id"], SoundEvent.KIND_FINISHED, ""
    _hear_sound(node, finished)
    assert _published(node, "/voice/speech/request") == []


def test_count_keeps_its_sentence_boundary_through_the_mode_wrapper_4207(node):
    """«Хватит» дочитывает звучащее число. Ядро шлёт границу, только если видит параметр ``boundary`` у ``ports.say``:
    обёртка режима (22.11.2026) его прятала, и счёт обрывался посередине числа."""
    from rob_box_dialog.turn import send_speech
    from rob_box_dialog_msgs.msg import SpeechRequest

    send_speech(node._ports, "t-count", 0, "Один. Два. Три.", None, None)
    send_speech(node._ports, "t-words", 0, "Всё хорошо.", None, None)
    count, words = _published(node, "/voice/speech/request")
    assert (count.text, count.boundary) == ("Один. Два. Три.", SpeechRequest.BOUNDARY_SENTENCE)
    assert (words.text, words.boundary) == ("Всё хорошо.", SpeechRequest.BOUNDARY_NONE)


def _clip_going(log, request_id):
    """Запись хода о крике зверя, что зазвучал: исход тула ``pending`` с id запроса звука в данных."""
    from rob_box_dialog import knowledge as kn
    from rob_box_dialog.respond import ActionResult

    data = {"creature": "слон", "call": "труба", "status": "pending", "reason": "started",
            kn.OWNER_REQUEST_FIELD: request_id}
    log.begin("t-clip", 0, "изобрази слона")
    log.result("t-clip", ActionResult("t-clip/0", 0, "personality", kn.CHIMERA_TOOL,
                                      kn.TOOL_CLASSES[kn.CHIMERA_TOOL], "pending", "started", data))


def _clip_said(log):
    return [e.text() for e in log.window() if e.role == "assistant"]


CLIP_HEAD_5748 = "[ответ действием: chimera_perform слон (call: труба)"


def test_sound_event_of_the_finished_clip_closes_its_record_in_the_turn_window_5748(node):
    """#5748: клип Химеры доиграл - колбэк ``SoundEvent`` узла отдаёт конец журналу хода. Робот 14.12 через 13 с после
    конца клипа видел в окне «идёт (started)» и ответил «Битбокс уже запущен, сейчас зазвучит»."""
    from rob_box_dialog_msgs.msg import SoundEvent

    _clip_going(node._engine.log, "clip-5748")
    assert _clip_said(node._engine.log) == [f"{CLIP_HEAD_5748} — идёт (started)]"]
    started = SoundEvent()
    started.request_id, started.kind = "clip-5748", SoundEvent.KIND_STARTED
    _hear_sound(node, started)
    assert _clip_said(node._engine.log) == [f"{CLIP_HEAD_5748} — идёт (started)]"]
    finished = SoundEvent()
    finished.request_id, finished.kind = "clip-5748", SoundEvent.KIND_FINISHED
    _hear_sound(node, finished)
    assert _clip_said(node._engine.log) == [f"{CLIP_HEAD_5748} — сделано]"]
    assert _published(node, "/voice/speech/request") == [], "слов об итоге клипа нет"


def test_a_joke_asked_beside_a_cry_is_told_when_the_cry_is_over_5542(node, monkeypatch):
    """«Изобрази слона и расскажи анекдот»: крик зовёт код, анекдот - модель, и пока крик звучит, она уже думает. Слова
    уходят владельцу речи по ``SoundEvent finished``: клип играет мимо его очереди, и они легли бы поверх слона."""
    from rob_box_dialog import knowledge as kn
    from rob_box_dialog_msgs.msg import SoundEvent

    async def execute(call):
        node.test_tools.calls.append(call.name)
        data = {"status": "pending", "reason": "started", "call": "труба", kn.OWNER_REQUEST_FIELD: "cry-5542"}
        return ToolResult(tool_call_id=call.id, content="ok", data=data)

    monkeypatch.setattr(node.test_tools, "execute", execute)
    node.test_llm.responses[:] = [_reply({"speech": "Заходит слон в бар."})]
    node._on_utterance(_utterance("Робот, изобрази слона и расскажи анекдот"))
    until = time.monotonic() + 5
    while not node.test_llm.calls and time.monotonic() < until:
        time.sleep(0.01)
    time.sleep(0.2)
    assert node.test_tools.calls == [kn.CHIMERA_TOOL]
    assert _speech_texts(node) == [] and not node.last_turn.done(), "слон ещё трубит"
    over = SoundEvent()
    over.request_id, over.kind = "cry-5542", SoundEvent.KIND_FINISHED
    _hear_sound(node, over)
    node.last_turn.result(timeout=10)
    assert _speech_texts(node) == ["Заходит слон в бар."] and node.test_llm.calls == 1


def test_sound_event_of_the_cut_clip_closes_its_record_in_the_chat_that_asked_5748(node):
    """Клип просил чат Telegram, «стоп» его оборвал: запись закрывается в окне этого чата, Личности не касается."""
    from rob_box_dialog_msgs.msg import SoundEvent

    chat = node._chats.engine(42).log
    _clip_going(chat, "clip-chat-5748")
    cut = SoundEvent()
    cut.request_id, cut.kind, cut.reason = "clip-chat-5748", SoundEvent.KIND_SKIPPED, "cancelled"
    _hear_sound(node, cut)
    assert _clip_said(chat) == [f"{CLIP_HEAD_5748} — отменено (cancelled)]"]
    assert _clip_said(node._engine.log) == []


def test_known_name_from_the_session_is_not_replaced_by_a_clip(node, tmp_path):
    """«Это Маша» остаётся речью: имя собеседника нода отдаёт гейту сама, тест список не подсовывает."""
    from rob_box_dialog.session import SpeakerRef

    (tmp_path / "dog_yes.wav").write_bytes(b"")
    node._sound_answer.gate.clip_dir = str(tmp_path)
    node._session.set_speaker(SpeakerRef(name="Маша", name_state="confirmed"))
    snap = node._session.snapshot
    node._sound_answer.gate.observe("отвечай звуками", snap.session_id, snap.session_generation)
    assert node._sound_answer.gate.instead_of_speech("это Маша", snap.session_id, snap.session_generation) is None


def _ready_clip_dir(tmp_path):
    """Каталог с готовым клипом подтверждения. Пустой каталог клип не подменяет."""
    (tmp_path / "dog_yes.wav").write_bytes(b"RIFF")
    return str(tmp_path)


def _triggers(node):
    return [json.loads(msg.data) for msg in _published(node, "/voice/sound/trigger")]


def test_enabled_mode_substitutes_the_next_conversational_reply(node, tmp_path):
    """Проба #5067: включён → следующий разговорный ответ — клип или «клипа нет», не тишина.

    Фраза без числа и без известного имени. Имя в тексте само по себе точным его не делает.
    """
    node._sound_answer.gate.clip_dir = _ready_clip_dir(tmp_path)
    node.test_llm.responses.append(_reply({"speech": "Всё хорошо. Работаю ровно."}))

    node._on_utterance(_utterance("Робот, отвечай звуками"))
    node.last_turn.result(timeout=10)
    node._on_utterance(_utterance("Робот, как дела"))
    node.last_turn.result(timeout=10)

    lines = _sound_answer_lines(node)
    assert lines[0] == "🔇 [sound-answer] включён"
    assert any(line.startswith("🔇 [sound-answer] клип ") or "клипа нет (" in line for line in lines[1:])
    assert _triggers(node), "разговорный ответ ушёл речью, клип не публиковался"
    assert "Всё хорошо. Работаю ровно." not in _speech_texts(node)


def test_enable_on_a_stale_window_still_answers_the_next_turn_with_a_clip(node, tmp_path):
    """Включение на устаревшем окне не вооружает режим поколением, которое речь не увидит.

    До фикса ``observe`` шёл до ``reset_if_idle`` внутри ``engine.run``: строка «включён» была,
    следующий разговорный ответ звучал целиком и строки клипа не было (проба #5067).
    """
    from rob_box_dialog import knowledge as kn

    node._sound_answer.gate.clip_dir = _ready_clip_dir(tmp_path)
    node.test_llm.responses.append(_reply({"speech": "Всё хорошо. Работаю ровно."}))
    node._engine._window.touch(node._engine._clock() - kn.DIALOG_WINDOW_IDLE_RESET_S - 1)
    armed = node._session.snapshot.session_generation

    node._on_utterance(_utterance("Робот, отвечай звуками"))
    node.last_turn.result(timeout=10)
    fresh = node._session.snapshot
    assert fresh.session_generation == armed + 1
    assert node._sound_answer.gate.active(fresh.session_id, fresh.session_generation)

    node._on_utterance(_utterance("Робот, как дела"))
    node.last_turn.result(timeout=10)

    lines = _sound_answer_lines(node)
    assert any(line.startswith("🔇 [sound-answer] клип ") or "клипа нет (" in line for line in lines)
    assert _triggers(node)
    assert "Всё хорошо. Работаю ровно." not in _speech_texts(node)


def test_later_session_reset_still_clears_a_mode_armed_across_idle(node, tmp_path):
    """Поздний ``DialogControl.reset`` режим снимает. Перенос через сброс этого хода его не отменяет."""
    from rob_box_dialog import knowledge as kn

    node._sound_answer.gate.clip_dir = _ready_clip_dir(tmp_path)
    node._engine._window.touch(node._engine._clock() - kn.DIALOG_WINDOW_IDLE_RESET_S - 1)
    node._on_utterance(_utterance("Робот, отвечай звуками"))
    node.last_turn.result(timeout=10)
    node._session.reset()
    fresh = node._session.snapshot
    node._sound_answer.gate.observe("привет", fresh.session_id, fresh.session_generation)
    assert not node._sound_answer.gate.active(fresh.session_id, fresh.session_generation)


def test_reset_clears_the_sound_answer_mode(node, tmp_path):
    """``DialogControl.reset`` — новая сессия при том же session_id: режим не переживает её."""
    (tmp_path / "bird_hello.wav").write_bytes(b"")
    node._sound_answer.gate.clip_dir = str(tmp_path)
    snap = node._session.snapshot
    node._sound_answer.gate.observe("отвечай звуками", snap.session_id, snap.session_generation)
    assert node._sound_answer.gate.active(snap.session_id, snap.session_generation)
    node._session.reset()
    fresh = node._session.snapshot
    assert fresh.session_id == snap.session_id
    node._sound_answer.gate.observe("привет", fresh.session_id, fresh.session_generation)
    assert not node._sound_answer.gate.active(fresh.session_id, fresh.session_generation)


def test_e2e_db_outside_data_only(node, tmp_path):
    assert "e2e_mode" not in node._declared, "#3904: у dialog_node своего режима e2e нет — включает непустой путь"
    assert node._open_events() is None
    node._declared["e2e_db_path"].value = "/data/x.db"
    assert node._open_events() is None
    node._declared["e2e_db_path"].value = str(tmp_path / "e2e.db")
    events = node._open_events()
    assert events is not None and events.path.endswith("e2e.db")
    events.close()


def test_mcp_tools_sign_as_the_personality_not_as_the_ros_node(monkeypatch):
    """#3853: ``dialog_node`` подписывает MCP-запросы именем личности — иначе mcp_server режет все тулы v2."""
    import rob_box_mcp_tools.llm_adapter as adapter
    from rob_box_mcp_tools.mcp_auth import DEFAULT_ALLOWED_SENDERS

    seen = {}

    class _Stop(Exception):
        pass

    def fake_adapter(node, **kwargs):
        seen.update(kwargs)
        raise _Stop

    monkeypatch.setattr(adapter, "LLMToolCallAdapter", fake_adapter)
    with pytest.raises(_Stop):
        dn.build_tools(types.SimpleNamespace(utterance_id=""))
    assert seen["sender"] in DEFAULT_ALLOWED_SENDERS


@pytest.mark.parametrize("mode,model", [("deterministic", False), ("", True), ("chain", True)])
def test_sing_route_takes_the_chooser_mode_of_the_music_path_4079(monkeypatch, mode, model):
    """Ревью #4071 N4: путь пения хода выбирает тем же выбирателем, что путь тула музыки, — режим ``music_chooser``
    (значение ``mcp_server.music_chooser`` передаёт launch), а не цепочка по умолчанию; пусто — умолчание выбирателя."""
    import logging

    import rob_box_mcp_tools.engine.chooser_model as cm

    seen, real = [], cm.chooser_from_env

    def spy(m="", env=None, log=None):
        seen.append(m)
        return real(m, env={}, log=log)

    monkeypatch.setattr(cm, "chooser_from_env", spy)
    params = {"music_chooser": mode}
    node = types.SimpleNamespace(
        get_parameter=lambda name: types.SimpleNamespace(value=params[name]),
        get_logger=lambda: logging.getLogger("dialog_node_test"),
    )
    host = dn.build_sing(node, lambda: [])
    assert seen == [mode] and (host._chooser._model is not None) is model  # noqa: SLF001
    assert host("Робот, спой вживую", (), False) == "live:song"


def test_the_sing_route_asks_the_music_process_whether_the_piece_is_known_3609(monkeypatch):
    """«Сыграй калинку»: хост спрашивает библиотеки музыки через исполнитель тулов ноды и отдаёт заказ коду."""
    import logging

    asked = []
    monkeypatch.setattr(dn, "robot_knows", lambda node, text: asked.append((node, text)) or True)
    node = types.SimpleNamespace(
        get_parameter=lambda name: types.SimpleNamespace(value="deterministic"),
        get_logger=lambda: logging.getLogger("dialog_node_test"),
    )
    host = dn.build_sing(node, lambda: [])
    assert host("сыграй калинку", (), False) == "play:named" and asked == [(node, "сыграй калинку")]


def test_in_a_live_evening_the_sing_route_leaves_out_the_generation_6949():
    """«Сегодня всё играем вживую» хост читает из последнего снимка плеера ноды: песню поёт сам робот."""
    import logging

    node = types.SimpleNamespace(
        get_parameter=lambda name: types.SimpleNamespace(value="deterministic"),
        get_logger=lambda: logging.getLogger("dialog_node_test"),
        _music_player_state=None,
    )
    host = dn.build_sing(node, lambda: [])
    metal = "Робот, спой метал про енота"  # синт метал не играет: обычным вечером перевес у генерации
    assert host(metal, (), False) == "generate:song:V6"
    node._music_player_state = types.SimpleNamespace(dj_info={"live_until": time.time() + 60})
    assert host(metal, (), False) == "live:song"
    node._music_player_state = types.SimpleNamespace(dj_info={"enabled": False})
    assert host(metal, (), False) == "generate:song:V6"


def test_next_track_calls_back_the_set_that_waits_for_a_song_6949():
    """Что сет ждёт конца заказанной песни, хост читает из последнего снимка плеера ноды: «следующий трек» — кодом."""
    import logging

    node = types.SimpleNamespace(
        get_parameter=lambda name: types.SimpleNamespace(value="deterministic"),
        get_logger=lambda: logging.getLogger("dialog_node_test"),
        _music_player_state=types.SimpleNamespace(dj_info={"set_waits": True}),
    )
    host = dn.build_sing(node, lambda: [])
    assert host("Робот, следующий трек", (), True) == "next:track"
    node._music_player_state = types.SimpleNamespace(dj_info={"enabled": False})
    assert host("Робот, следующий трек", (), True) == ""


def test_dialog_node_declares_the_music_chooser_parameter(node):
    assert node.get_parameter("music_chooser").value == ""


# -- перебивание по эпохе (PR-9 #3703, ADR-0150 §6.2) ---------------------------------------------------------------


class _SilentServer:
    """HTTP-сервер, который принимает запрос и молчит (LLM «думает»): видно, закрыл ли клиент соединение."""

    def __init__(self):
        self.sock = socket.socket()
        self.sock.bind(("127.0.0.1", 0))
        self.sock.listen(1)
        self.port = self.sock.getsockname()[1]
        self.got_request, self.closed = threading.Event(), threading.Event()
        threading.Thread(target=self._serve, daemon=True).start()

    def _serve(self):
        conn, _ = self.sock.accept()
        conn.settimeout(30)
        while True:
            data = conn.recv(4096)
            if not data:
                self.closed.set()  # клиент закрыл соединение — запрос к провайдеру оборван
                return
            self.got_request.set()


class _HttpLLM:
    """Провайдер, чей ``complete`` — настоящий HTTP-запрос httpx к молчащему серверу."""

    answered_by = "deepseek"

    def __init__(self, port):
        self.url, self.calls = f"http://127.0.0.1:{port}/v1/chat/completions", 0
        self.cancelled = threading.Event()

    async def complete(self, messages, tools=(), settings=None):
        self.calls += 1
        import httpx

        try:
            async with httpx.AsyncClient(timeout=60) as client:
                await client.post(self.url, json={"messages": []})
        except asyncio.CancelledError:
            self.cancelled.set()
            raise
        raise AssertionError("молчащий сервер не отвечает")


def _hang_node(monkeypatch, llm):
    tools = _Tools()
    monkeypatch.setattr(dn, "build_llm", lambda node, counter, agent="personality": (llm, "Ты робот."))
    monkeypatch.setattr(dn, "build_tools", lambda node: tools)
    monkeypatch.setattr(dn, "build_chat_tools", lambda node, personality_tools: tools)
    made = dn.DialogNode()
    stamp = TIME(sec=1, nanosec=0)
    made.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: stamp))
    return made


def _drain(node):
    """Дать отменённым задачам хода доотмениться в цикле ноды, затем остановить её."""
    asyncio.run_coroutine_threadsafe(asyncio.sleep(0.2), node._loop).result(5)
    node.shutdown()


def _said(text, uid):
    msg = _utterance(text)
    msg.utterance_id = uid
    return msg


@pytest.mark.parametrize("word, boundary", [("стой", 1), ("хватит", 0)])
def test_stop_during_llm_turn_closes_http_request_and_bumps_epoch(monkeypatch, word, boundary):
    """«Робот, расскажи сказку» → LLM думает (HTTP-запрос висит) → «Робот, стой/хватит»: задача хода отменена,
    httpx закрыл соединение с провайдером, речь эпохи 0 отменена по границе слова, эпоха 1, ответа сказки нет."""
    server = _SilentServer()
    llm = _HttpLLM(server.port)
    node = _hang_node(monkeypatch, llm)
    try:
        node._on_utterance(_said("Робот, расскажи сказку", "u1"))
        story = node.last_turn
        assert server.got_request.wait(10), "запрос к провайдеру не ушёл"
        node._on_utterance(_said(f"Робот, {word}", "u2"))
        node.last_turn.result(timeout=10)
        assert story.cancelled() and llm.cancelled.is_set()
        assert server.closed.wait(10), "HTTP-соединение старой эпохи не закрыто"
        cancels = _published(node, "/voice/speech/cancel")
        assert cancels and all(c.epoch == 0 for c in cancels) and cancels[0].boundary == boundary
        assert node._session.snapshot.epoch == 1
        assert _published(node, "/voice/speech/request") == [], "речи старой эпохи нет"
        assert llm.calls == 1
    finally:
        _drain(node)


def test_interrupt_request_clear_stop_cancels_turn_in_flight(monkeypatch):
    server = _SilentServer()
    llm = _HttpLLM(server.port)
    node = _hang_node(monkeypatch, llm)
    try:
        node._on_utterance(_said("Робот, расскажи сказку", "u1"))
        story = node.last_turn
        assert server.got_request.wait(10)
        msg = M.InterruptRequest()
        msg.text_partial, msg.utterance_id = "Робот, стой", "u2"
        node._on_interrupt(msg)
        with pytest.raises(concurrent.futures.CancelledError):
            story.result(timeout=10)
        assert server.closed.wait(10)
        assert _published(node, "/voice/speech/cancel")[0].boundary == 1
    finally:
        _drain(node)


def test_interrupt_request_of_the_stop_phrase_does_not_cancel_its_own_turn(node):
    """Порядок топиков не гарантирован: запрос перебивания пришёл после реплики той же фразы — ход стопа живёт."""
    node._on_utterance(_said("Робот, стой", "u7"))
    own = node.last_turn
    msg = M.InterruptRequest()
    msg.text_partial, msg.utterance_id = "Робот, стой", "u7"
    node._on_interrupt(msg)
    own.result(timeout=10)
    assert not own.cancelled() and node._session.snapshot.epoch == 1


def test_not_a_stop_waits_for_turn_and_does_not_cancel_speech(node):
    msg = M.InterruptRequest()
    msg.text_partial, msg.utterance_id = "Робот, а который час", "u3"
    node._on_interrupt(msg)
    assert _published(node, "/voice/speech/cancel") == []


def test_cancel_goes_through_fallback_chain_without_asking_next_provider(monkeypatch):
    """Отмена хода не считается сбоем провайдера: цепочка ``HealthAwareFallbackLLM`` не зовёт следующего (иначе
    «стой» запустил бы второй HTTP-запрос старой эпохи) и не метит первого больным."""
    from rob_box_harness.health import HealthAwareFallbackLLM, HealthCache

    server = _SilentServer()
    first = _HttpLLM(server.port)
    first.name = "deepseek"
    second = _LLM([_reply({"speech": "Жили-были…"})])
    second.name = "minimax"
    cache = HealthCache()
    node = _hang_node(monkeypatch, HealthAwareFallbackLLM([first, second], cache=cache))
    try:
        node._on_utterance(_said("Робот, расскажи сказку", "u1"))
        assert server.got_request.wait(10)
        node._on_utterance(_said("Робот, стой", "u2"))
        node.last_turn.result(timeout=10)
        assert server.closed.wait(10) and first.cancelled.is_set()
        assert second.calls == 0 and not cache.is_unavailable("deepseek")
    finally:
        _drain(node)


def _music_msg(**dj):
    msg = MagicMock()
    msg.data = json.dumps({"state": "playing", "track_id": "t9", "dj": {"enabled": True, **dj}})
    return msg


def _voice_changed(requested, applied, provider, speech_id="", agent=speech_client.VOICE_OWNER_AGENT):
    """``voice_changed`` владельца голоса (``speech_owner.voice_changed``: ``agent=system``, без реплики); с
    ``speech_id`` — подмена голоса одной реплики/сегмента (``speech_owner.synthesized``)."""
    event = M.SpeechEvent()
    event.kind, event.voice_requested, event.voice_applied, event.provider = (
        M.SpeechEvent.KIND_VOICE_CHANGED,
        requested,
        applied,
        provider,
    )
    event.speech_id, event.agent, event.turn_id = speech_id, agent, "req-1" if not speech_id else "t-tale"
    return event


def test_4045_segment_voice_substitution_does_not_change_the_robots_voice(node):
    """#4045: подмена голоса сегмента сказки (#4043, ``voice_unavailable``, есть ``speech_id``) — не смена голоса
    робота: ``session.voice`` остаётся ответом владельца голоса на ``set_voice``."""
    node._on_speech_event(_voice_changed("Reliable_Man", "Reliable_Man", "minimax"))
    before = node._session.snapshot.voice
    assert (before.requested, before.applied, before.provider) == ("Reliable_Man", "Reliable_Man", "minimax")
    node._on_speech_event(
        _voice_changed("Wise_Woman", "Reliable_Man", "minimax", speech_id="seg-3", agent="personality")
    )
    node._on_speech_event(_voice_changed("alena", "Reliable_Man", "minimax", speech_id="line-1", agent="personality"))
    assert node._session.snapshot.voice == before
    node._on_speech_event(_voice_changed("alena", "alena", "yandex"))  # set_voice: владелец голоса ответил
    after = node._session.snapshot.voice
    assert (after.requested, after.applied, after.provider) == ("alena", "alena", "yandex")


def test_4045_only_the_voice_owner_event_is_the_robots_voice():
    owner = _voice_changed("alena", "alena", "yandex")
    assert dn.robot_voice_changed(owner)
    assert not dn.robot_voice_changed(_voice_changed("alena", "x", "minimax", speech_id="seg-1", agent="personality"))
    assert not dn.robot_voice_changed(_voice_changed("alena", "x", "minimax", speech_id="seg-1"))
    assert not dn.robot_voice_changed(_voice_changed("alena", "x", "minimax", agent="personality"))


def _hold(node, action, set_by="operator", ttl_s=0.0):
    return node._on_control(DialogControl.Request(action=action, set_by=set_by, ttl_s=ttl_s), types.SimpleNamespace())


def test_control_refuses_foreign_set_by_and_unknown_action(node):
    out = _hold(node, DialogControl.Request.ACTION_HOLD, set_by="user")
    assert out.ok is False and node._session.snapshot.top("OperatorHold") is None
    assert _hold(node, 99).ok is False


def test_operator_hold_drops_voice_and_does_not_collect_backlog(node):
    _hold(node, DialogControl.Request.ACTION_HOLD, set_by="tars", ttl_s=60.0)
    node._on_utterance(_utterance("Робот, как дела"))
    node._on_utterance(_utterance("ну вот покажи анимацию"))
    assert node.last_turn is None and node.test_llm.calls == 0
    assert list(node._backlog._entries) == []
    _hold(node, DialogControl.Request.ACTION_RESUME, set_by="tars")
    node._on_utterance(_utterance("Робот, как дела"))
    node.last_turn.result(timeout=10)
    assert node.test_llm.calls == 1


def test_dj_set_pushes_frames_and_idle_returns_voice_changed_during_set(node):
    node._on_speech_event(_voice_changed("Reliable_Man", "Reliable_Man", "minimax"))
    node._on_music_state(_music_msg(set_id="s1", persona="Дядя Стёпа"))
    assert [f.kind for f in node._session.snapshot.scenes] == ["DJ", "Persona"]
    node._on_speech_event(_voice_changed("alena", "alena", "yandex"))  # LLM сета сменила голос
    idle = MagicMock()
    idle.data = json.dumps({"state": "idle"})
    node._on_music_state(idle)
    assert node._session.snapshot.scenes == ()
    asked = [json.loads(m.data) for m in _published(node, "/voice/tts/voice_request")]
    assert [(a["provider"], a["voice"]) for a in asked] == [("minimax", "Reliable_Man")]
    assert asked[0]["request_id"]


def test_new_session_returns_default_voice_once(node):
    node._on_speech_event(_voice_changed("alena", "alena", "yandex"))
    _hold(node, DialogControl.Request.ACTION_RESET)
    asked = [json.loads(m.data) for m in _published(node, "/voice/tts/voice_request")]
    assert [(a["provider"], a["voice"]) for a in asked] == [tuple(dn.robot_default_voice())]


def _remember(node, tmp_path, person="spk-boris"):
    """Память собеседника на файлах tmp: факт Бориса в ``voice_facts`` (куда пишет ``memory_save``)."""
    import sqlite3

    from rob_box_dialog_host.speaker_memory import SpeakerMemory

    facts = tmp_path / "voice_memory.db"
    conn = sqlite3.connect(facts)
    conn.execute(
        "CREATE TABLE voice_facts (id INTEGER PRIMARY KEY, fact TEXT, category TEXT, speaker_id TEXT, "
        "created_at REAL, updated_at REAL)"
    )
    conn.execute(
        "INSERT INTO voice_facts (fact, category, speaker_id, created_at, updated_at) "
        "VALUES ('любит зелёный чай', 'general', ?, 0, 1)",
        (person,),
    )
    conn.commit()
    conn.close()
    node._speaker_memory = SpeakerMemory(
        str(tmp_path / "harness_voice.db"), str(facts), is_e2e=lambda: node._e2e_follower.applied, log=node.get_logger()
    )


def test_snapshot_remembers_confirmed_speaker_3919(node, tmp_path):
    """#3919: узнанный Борис — в снимке хода `speaker_memory` с номером диалога и его фактом; второй ход — «2»."""
    _remember(node, tmp_path)
    node.test_llm.responses.append(_reply({"speech": "Ещё раз."}))
    for uid in ("u-1", "u-2"):
        node._on_speaker(
            _voice(
                {"is_known": True, "speaker_id": "spk-boris", "name": "Борис", "confidence": 0.9, "utterance_id": uid}
            )
        )
        node._on_utterance(_long("Робот, что скажешь", uid))
        node.last_turn.result(timeout=10)
    first, second = (json.dumps(m, ensure_ascii=False, default=str) for m in node.test_llm.messages)
    assert '<speaker_memory>{\\"dialog_count\\":1,\\"facts\\":[\\"любит зелёный чай\\"]}' in first
    assert '\\"dialog_count\\":2' in second


def test_memory_is_of_the_one_who_speaks_even_when_his_voice_comes_after_the_text(node, tmp_path):
    """n758 (марафон 01.01.2027): голос Саши узнан на 60 мс позже текста - в снимок ехал Борис с прошлой фразы и его чай."""
    _remember(node, tmp_path)
    node.test_llm.responses.append(_reply({"speech": "Ещё раз."}))

    def voice(uid, person, name):
        known = {"is_known": True, "speaker_id": person, "name": name, "confidence": 0.9, "utterance_id": uid}
        node._on_speaker(_voice(known))

    voice("u-1", "spk-boris", "Борис")
    node._on_utterance(_long("Робот, что скажешь", "u-1"))
    node.last_turn.result(timeout=10)
    node._on_utterance(_long("Робот, кто с тобой говорит", "u-2"))
    time.sleep(0.05)
    voice("u-2", "spk-sasha", "Саша")
    node.last_turn.result(timeout=10)
    first, second = (json.dumps(m[-1], ensure_ascii=False, default=str) for m in node.test_llm.messages)
    assert "Борис" in first and "зелёный чай" in first
    assert '<speaker>{\\"name\\":\\"Саша\\"' in second and "Борис" not in second and "зелёный чай" not in second


def test_e2e_mode_of_the_owner_keeps_the_live_profile_untouched_3919(node, tmp_path, monkeypatch):
    """#3904 + #3919: владелец режима сказал e2e (`/e2e/mode`) — профиль не в боевую harness_voice.db, факты не боевые."""
    _remember(node, tmp_path)
    monkeypatch.setitem(sys.modules, "rclpy.parameter", types.SimpleNamespace(Parameter=lambda name, value: name))
    node.set_parameters = lambda params: []  # заглушка rclpy: параметр e2e_mode_applied пишется в живой ноде
    node._e2e_follower.on_mode(types.SimpleNamespace(data=True))
    assert node._e2e_follower.applied
    node._on_speaker(
        _voice({"is_known": True, "speaker_id": "spk-boris", "name": "Борис", "confidence": 0.9, "utterance_id": "u-e"})
    )
    node._on_utterance(_long("Робот, что скажешь", "u-e"))
    node.last_turn.result(timeout=10)
    blob = json.dumps(node.test_llm.messages[-1], ensure_ascii=False, default=str)
    assert '<speaker_memory>{\\"dialog_count\\":1}' in blob and "зелёный чай" not in blob
    assert not (tmp_path / "harness_voice.db").exists()


def test_speaker_facts_are_read_from_the_tools_db_memory_save_writes_4082(monkeypatch, tmp_path, request):
    """#4082: без своих путей в YAML нода читает факты из той же БД инструментов, куда их пишет ``memory_save``
    (``rob_box_core.tools_db``); e2e-факты — из того же e2e-файла, что у ``mcp_server``."""
    import sqlite3

    from rob_box_core import tools_db

    facts = tmp_path / "tools.db"
    conn = sqlite3.connect(facts)
    conn.execute(
        "CREATE TABLE voice_facts (id INTEGER PRIMARY KEY, fact TEXT, category TEXT, speaker_id TEXT, "
        "created_at REAL, updated_at REAL)"
    )
    conn.execute(
        "INSERT INTO voice_facts (fact, category, speaker_id, created_at, updated_at) "
        "VALUES ('пьёт чай без сахара', 'general', 'spk-boris', 0, 1)"
    )
    conn.commit()
    conn.close()
    monkeypatch.setenv(tools_db.TOOLS_DB_ENV, str(facts))
    made = request.getfixturevalue("node")  # нода строится после env: путь берётся при старте, как на роботе
    made._on_speaker(
        _voice({"is_known": True, "speaker_id": "spk-boris", "name": "Борис", "confidence": 0.9, "utterance_id": "u-t"})
    )
    made._on_utterance(_long("Робот, что скажешь", "u-t"))
    made.last_turn.result(timeout=10)
    assert "пьёт чай без сахара" in json.dumps(made.test_llm.messages[-1], ensure_ascii=False, default=str)
    assert made._speaker_memory._e2e_facts_db == tools_db.TOOLS_E2E_DB_DEFAULT


def test_snapshot_has_no_memory_of_unconfirmed_speaker_3919(node, tmp_path):
    _remember(node, tmp_path)
    node._on_speaker(_voice({"is_known": False, "utterance_id": "u-x"}))
    node._on_utterance(_long("Робот, что скажешь", "u-x"))
    node.last_turn.result(timeout=10)
    assert "speaker_memory" not in json.dumps(node.test_llm.messages[-1], ensure_ascii=False, default=str)
    assert not (tmp_path / "harness_voice.db").exists()


# -- MCP-тулы v2 настоящим транспортом: поздний итог (#3960 п.2) и реплика хода в тул (#4013) ------------------------

N809 = "поставь фоном ровный ритм на Ренардо, только не громко"
#: Время тестов транспорта сжато в 10 раз: срок класса, ожидание моста и задержка итога тула — все в одном масштабе.
SCALE = 0.1


class _Bridge:
    """``LLMToolCallAdapter`` по поведению (время - в масштабе :data:`SCALE`): контекст хода читает в момент отправки
    (``_prepare_parameters``), итог тула ждёт не дольше ``timeout`` - иначе «Timeout ожидания результата инструмента»,
    а настоящий итог, пришедший позже, уходит в кэш никому (n809: ``on_result`` через 1,4 с после срока)."""

    def __init__(self, turn_context, delay):
        self.turn_context, self.delay, self.calls = turn_context, delay, []

    def execute_tool_call_sync(self, name, params, timeout=None):
        self.calls.append((name, dict(params), timeout, dict(self.turn_context())))
        if self.delay > timeout * SCALE:
            time.sleep(timeout * SCALE)
            return {"success": False, "error": "Timeout ожидания результата инструмента"}
        time.sleep(self.delay)
        return {"success": True, "data": {"status": "done", "track_id": "req95964:01:A"}}


def _music_node(monkeypatch, delay, tool="request_music", args=None):
    """Нода с настоящими ``build_tools``/``build_chat_tools`` (``ROSMCPToolProvider`` под планировщиком) и мостом
    :class:`_Bridge`; LLM заказывает ``request_music`` (или другой ``tool`` с ``args``)."""
    import rob_box_mcp_tools.llm_adapter as adapter

    bridges = []
    monkeypatch.setattr(
        adapter,
        "LLMToolCallAdapter",
        lambda node, sender=None, turn_context=None: (bridges.append(_Bridge(turn_context, delay)) or bridges[-1]),
    )
    order = {"actions": [{"tool": tool, "args": args or {"intent": "track", "text": N809}}]}
    llm = _LLM([_reply(order)])
    monkeypatch.setattr(dn, "build_llm", lambda node, counter, agent="personality": (llm, "Ты робот."))
    made = dn.DialogNode()
    now = types.SimpleNamespace(nanoseconds=10**9, to_msg=lambda: TIME(sec=1, nanosec=0))
    made.get_clock = lambda: types.SimpleNamespace(now=lambda: now)
    made.test_bridge, made.test_bridges = bridges[0], bridges  # первый - Личности (build_tools), второй - чата
    return made


def _said_texts(made):
    return [(s.text, s.speech_id) for s in _published(made, "/voice/speech/request")]


def test_request_music_gets_the_heard_text_of_its_turn_4013(monkeypatch):
    """#4013: в v2 тул получал только ``utterance_id`` - опору движка ``request_music`` сверял с пересказом LLM. Теперь
    скрытый ``heard_text`` - реплика хода, как в v1 (``_mcp_turn_context``), вместе с её ``utterance_id``."""
    made = _music_node(monkeypatch, delay=0.0)
    try:
        made._on_utterance(_said(f"Робот, {N809}", "u809"))
        made.last_turn.result(timeout=10)
        [(tool, _, _, context)] = made.test_bridge.calls
        assert tool == "request_music"
        assert context == {"utterance_id": "u809", "heard_text": N809}
        assert dn.tool_turn_context() == {}, "вне хода контекста нет: чужой вызов не получит чужую реплику"
    finally:
        made.shutdown()


def test_chat_tool_call_gets_the_chat_text_not_the_voice_turn(monkeypatch):
    """#4013 (заказы из Telegram 24.10): тул хода чата видит реплику чата, а не последнюю реплику голосом."""
    seen = []

    class _ChatTools:
        async def execute(self, call):
            seen.append(dict(dn.tool_turn_context()))
            return ToolResult(tool_call_id=call.id, content="ok", data={"status": "done"})

    order = {"actions": [{"tool": "request_music", "args": {"intent": "track", "text": "сыграй Running Up That Hill"}}]}
    chat_llm = _LLM([_reply(order)])
    monkeypatch.setattr(
        dn,
        "build_llm",
        lambda node, counter, agent="personality": (
            (chat_llm, "Ты ассистент чата.") if agent == "telegram" else (_LLM([]), "Ты робот.")
        ),
    )
    monkeypatch.setattr(dn, "build_tools", lambda node: _Tools())
    monkeypatch.setattr(dn, "build_chat_tools", lambda node, personality_tools: _ChatTools())
    made = dn.DialogNode()
    try:
        made._on_utterance(_chat_utterance("сыграй Running Up That Hill на балалайке"))
        made.last_chat_turn.result(timeout=10)
        assert seen == [{"heard_text": "сыграй Running Up That Hill на балалайке", "chat": "telegram:42"}]
    finally:
        made.shutdown()


SING_THIS = "хором спой эту песню"


@pytest.mark.parametrize(
    "said, turn, about",
    [
        (lambda: _said(f"Робот, {SING_THIS}", "u5542"), "last_turn", {"utterance_id": "u5542"}),
        (lambda: _chat_utterance(SING_THIS), "last_chat_turn", {"chat": "telegram:42"}),
    ],
    ids=["voice", "chat"],
)
def test_the_tool_gets_what_the_robot_has_just_read_5542(monkeypatch, said, turn, about):
    """«Хором спой эту песню» после рэпа: его слова едут в тул с ходом - голосом и из чата."""
    from rob_box_dialog.command import Performance

    made = _music_node(monkeypatch, delay=0.0, args={"intent": "melody", "text": SING_THIS})
    try:
        rap = Performance(kind="rap", segments=("Шифу держит плату\nЯ держу провода",), backing="none")
        made._tool_executor.performer.start(rap, "t0")
        made._on_utterance(said())
        getattr(made, turn).result(timeout=10)
        [context] = [call[3] for bridge in made.test_bridges for call in bridge.calls if call[0] == "request_music"]
        assert context == {**about, "heard_text": SING_THIS, "recited": "Шифу держит плату\nЯ держу провода"}
    finally:
        made.shutdown()


# -- Гейт ``register_speaker`` в v2 (#2925, #4054): кем голос узнан уверенно и как человек назвал себя ----------------

#: Реплики акта 2c (марафон 27.10) без вейка: ``decision.text``, как её видит тул.
TAMARA_HEARD = "привет, я Тамара, мы с тобой ещё не знакомы, запомни мой голос"
FACT_HEARD = "запомни, что Саша любит чай"
NINA = {"is_known": True, "speaker_id": "e35517b2", "name": "Нина", "confidence": 0.93}


def _register_call(monkeypatch, heard, voice, name):
    """Голосовой ход: биометрия фразы (``voice`` или её нет) → реплика → LLM заказывает ``register_speaker(name)``;
    скрытый контекст хода, как его читает ``LLMToolCallAdapter`` в момент отправки запроса тула."""
    made = _music_node(monkeypatch, delay=0.0, tool="register_speaker", args={"name": name})
    try:
        if voice is not None:
            made._on_speaker(_voice({**voice, "utterance_id": "u4054"}))
        made._on_utterance(_said(f"Робот, {heard}", "u4054"))
        made.last_turn.result(timeout=10)
        # Диктовка факта (#5128) добавляет второй вызов — ``memory_save``. Гейт #4054 смотрит
        # контекст ``register_speaker``; берём его явно, а не «ровно один вызов моста».
        [(tool, _, _, context)] = [c for c in made.test_bridge.calls if c[0] == "register_speaker"]
        return context, [c[0] for c in made.test_bridge.calls]
    finally:
        made.shutdown()


def test_register_speaker_gets_the_voice_and_the_introduction_of_its_turn_4054(monkeypatch):
    """Акт 2c: Нина уверенно + «привет, я Тамара … запомни мой голос» - в тул едут и «назвалась Тамарой», и «по голосу это
    Нина» (раньше только ``utterance_id`` и ``heard_text``: гейт #2925 в v2 молчал)."""
    context, tools = _register_call(monkeypatch, TAMARA_HEARD, NINA, "Тамара")
    assert tools == ["register_speaker"]  # самопредставление — не диктовка факта, второго вызова нет
    assert context == {
        "utterance_id": "u4054",
        "heard_text": TAMARA_HEARD,
        "self_intro_name": "тамара",
        "known_speaker_name": "Нина",
    }


def test_register_speaker_of_a_fact_about_someone_else_gets_no_introduction_4054(monkeypatch):
    """«Запомни, что Саша любит чай» голосом Нины: человек себя не называл (``self_intro_name`` нет), голос - Нина; гейт
    по этому контексту откажет ``register_speaker("Саша")`` (``rob_box_mcp_tools/test/test_issue_4054_register_gate_v2``).
    """
    context, tools = _register_call(monkeypatch, FACT_HEARD, NINA, "Саша")
    assert context == {"utterance_id": "u4054", "heard_text": FACT_HEARD, "known_speaker_name": "Нина"}
    # Факт про другого человека — диктовка (#5128): код сохраняет его, гейт регистрации не ослаблен. Действия одной
    # команды исполняются разом (``asyncio.gather``, вызов моста каждого — в своём потоке), порядок их прихода в мост
    # не задан: на Python 3.14 он плавал (#6302).
    assert sorted(tools) == ["memory_save", "register_speaker"]


@pytest.mark.parametrize(
    "voice",
    [
        None,
        {"is_known": False},
        {
            "is_known": True,
            "speaker_id": "e35517b2",
            "name": None,
            "tentative_name": "Нина",
            "tentative_kind": "single",
        },
        {
            "is_known": True,
            "speaker_id": "e35517b2",
            "name": None,
            "tentative_name": "Нина",
            "tentative_kind": "contested",
        },
        {"is_known": True, "speaker_id": "e35517b2", "name": None, "epithet": "Хмурый"},
    ],
    ids=["no-biometry", "unknown", "tentative", "contested", "nameless"],
)
def test_register_speaker_gets_no_known_speaker_unless_the_voice_is_confident_4054(monkeypatch, voice):
    """Нет биометрии фразы, голос не узнан, гипотеза, спор, профиль без имени - ключа ``known_speaker_name`` нет: гейт
    молчит, регистрацию разбирает ADR-0127 (граница #2925: уверенно - значит уверенно)."""
    context, tools = _register_call(monkeypatch, "меня зовут Олег", voice, "Олег")
    assert tools == ["register_speaker"]  # «меня зовут» — представление, не диктовка: второго вызова нет
    assert context == {"utterance_id": "u4054", "heard_text": "меня зовут Олег", "self_intro_name": "олег"}


def test_known_speaker_is_read_when_the_tool_is_called_not_when_the_turn_starts_4054():
    """Биометрия приходит, пока идёт LLM (STT и голос независимы): к вызову тула она уже в реестре - гейт её видит. В
    момент начала хода её ещё не было."""
    from rob_box_voice.core.utterance_speaker import UtteranceSpeakerRegistry

    registry = UtteranceSpeakerRegistry()
    context = dn.voice_turn_context(registry, "u-late", FACT_HEARD)

    async def turn():
        before = dict(dn.tool_turn_context())
        registry.submit("u-late", {**NINA, "utterance_id": "u-late"})
        return before, dict(dn.tool_turn_context())

    before, after = asyncio.run(dn.in_tool_turn(context, turn()))
    assert "known_speaker_name" not in before and after["known_speaker_name"] == "Нина"
    assert dn.tool_turn_context() == {}, "вне хода контекста нет"


def test_chat_turn_gets_no_gate_keys_even_when_the_text_names_someone_4054(monkeypatch):
    """Telegram-ход: диктора-голоса нет, ключей гейта нет, что бы в тексте ни было (``меня зовут Тамара``); синтетика без
    голоса - как раньше."""
    seen = []

    class _ChatTools:
        async def execute(self, call):
            seen.append(dict(dn.tool_turn_context()))
            return ToolResult(tool_call_id=call.id, content="ok", data={"status": "done"})

    order = {"actions": [{"tool": "request_music", "args": {"intent": "track", "text": "сыграй Running Up That Hill"}}]}
    chat_llm = _LLM([_reply(order)])
    monkeypatch.setattr(
        dn,
        "build_llm",
        lambda node, counter, agent="personality": (
            (chat_llm, "Ты ассистент чата.") if agent == "telegram" else (_LLM([]), "Ты робот.")
        ),
    )
    monkeypatch.setattr(dn, "build_tools", lambda node: _Tools())
    monkeypatch.setattr(dn, "build_chat_tools", lambda node, personality_tools: _ChatTools())
    made = dn.DialogNode()
    try:
        made._speakers.submit("u4054", {**NINA, "utterance_id": "u4054"})
        text = "меня зовут Тамара, сыграй Running Up That Hill"
        made._on_utterance(_chat_utterance(text))
        made.last_chat_turn.result(timeout=10)
        assert seen == [{"heard_text": text, "chat": "telegram:42"}], "чат - куда прислать готовую песню (#5542)"
    finally:
        made.shutdown()


def test_music_started_after_the_class_deadline_is_said_late_and_fixes_the_window_3960(monkeypatch):
    """n809 (марафон 23.10): срок ``action.media`` истёк - «ещё собираю», не отказ (#5006); трек заиграл через 1,4 с.
    Мост ``ROSMCPToolProvider`` ждал итог тула свои 10 с по умолчанию - ровно срок класса - и вернул «Timeout ожидания
    результата», настоящий итог ушёл в кэш никому, «Включаю музыку.» не прозвучало. Теперь итог доходит настоящим
    транспортом до ``say_late``, а окно следующего хода видит ``done``, а не таймаут. Время сжато (:data:`SCALE`)."""
    import dataclasses

    from rob_box_dialog import knowledge as kn

    deadline = kn.ACTION_CLASSES["action.media"].timeout_s
    media = dataclasses.replace(kn.ACTION_CLASSES["action.media"], timeout_s=deadline * SCALE)
    monkeypatch.setattr(kn, "ACTION_CLASSES", types.MappingProxyType({**kn.ACTION_CLASSES, "action.media": media}))
    made = _music_node(monkeypatch, delay=(deadline + 1.4) * SCALE)
    try:
        made._on_utterance(_said(f"Робот, {N809}", "u809"))
        made.last_turn.result(timeout=10)
        until = time.monotonic() + 5.0
        while len(_said_texts(made)) < 2 and time.monotonic() < until:  # поздний итог - через 1,4 с (×SCALE) после хода
            time.sleep(0.05)
        asyncio.run_coroutine_threadsafe(asyncio.sleep(0.05), made._loop).result(5)  # say_late дописал журнал
        said = _said_texts(made)
        assert [t for t, _ in said] == [phrases.text(kn.MEDIA_STILL_WORKING_PHRASE), "Включаю музыку."]
        for _, speech_id in said:  # обе фразы отзвучали целиком
            made._engine.speech_ended(speech_id, 100)
        window = made._engine.log.window()
        assert [e.content for e in window if e.role == "assistant"] == ["Включаю музыку."]
        assert [dict(e.content)["status"] for e in window if e.role == "tool"] == ["done"]
        [(_, _, waited, _)] = made.test_bridge.calls
        assert waited >= kn.TURN_CEILING_S, "транспорт ждёт итог тула с поздним итогом дольше срока класса"
    finally:
        made.shutdown()


def test_music_started_after_the_epoch_changed_fixes_the_window_without_words_5824(monkeypatch):
    """Тот же n809, но между сроком класса и итогом человек перебил робота - эпоха новая (#5824). «Включаю музыку.»
    уже не звучит, как и раньше, а окно следующего хода всё равно видит ``done``, а не «итога нет в срок»: итог без
    слов исполнитель отдаёт журналу (``V2Ports.on_quiet``), а не теряет."""
    import dataclasses

    from rob_box_dialog import knowledge as kn

    deadline = kn.ACTION_CLASSES["action.media"].timeout_s
    media = dataclasses.replace(kn.ACTION_CLASSES["action.media"], timeout_s=deadline * SCALE)
    monkeypatch.setattr(kn, "ACTION_CLASSES", types.MappingProxyType({**kn.ACTION_CLASSES, "action.media": media}))
    made = _music_node(monkeypatch, delay=(deadline + 1.4) * SCALE)

    def statuses():
        return [dict(e.content)["status"] for e in made._engine.log.window() if e.role == "tool"]

    try:
        made._on_utterance(_said(f"Робот, {N809}", "u809"))
        made.last_turn.result(timeout=10)
        assert statuses() == ["timeout"]
        made._session.replace_epoch()  # перебивание: исход прошлой эпохи словами не идёт
        until = time.monotonic() + 5.0
        while statuses() != ["done"] and time.monotonic() < until:  # итог тула - через 1,4 с (×SCALE) после хода
            time.sleep(0.05)
        asyncio.run_coroutine_threadsafe(asyncio.sleep(0.05), made._loop).result(5)
        assert statuses() == ["done"]
        assert [t for t, _ in _said_texts(made)] == [phrases.text(kn.MEDIA_STILL_WORKING_PHRASE)]
    finally:
        made.shutdown()


# -- «Ты меня узнал?» по голосу ЭТОЙ фразы (#4141): живой реестр биометрии ноды и ``_on_speaker`` ---------------------

SASHA_4141 = {"is_known": True, "speaker_id": "spk-sasha", "name": "Саша", "confidence": 0.93}
TOO_SHORT_4141 = {"is_known": False, "inconclusive": True, "reason": "too_short_for_biometry"}


def _speech_texts(made):
    return [s.text for s in _published(made, "/voice/speech/request")]


def test_short_question_keeps_the_recognized_speaker_and_is_answered_by_code_4141(node):
    """Саша подтверждён, «Робот, ты меня узнал?» короче 1 с речи: ``speaker_id_node`` публикует ``inconclusive`` -
    собеседник сессии остаётся Сашей (#2863), ответ кода «Узнал — ты Саша.» (раньше «По голосу пока не узнаю.»)."""
    node._on_speaker(_voice({**SASHA_4141, "utterance_id": "u-s"}))
    node._on_speaker(_voice({**TOO_SHORT_4141, "utterance_id": "u-q"}))
    assert node._session.snapshot.speaker.person_ref == "spk-sasha"
    node._on_utterance(_said("Робот, ты меня узнал?", "u-q"))
    node.last_turn.result(timeout=10)
    assert _speech_texts(node) == ["Узнал — ты Саша."] and node.test_llm.calls == 0


def test_new_voice_whose_biometry_is_late_hears_not_sure_4141(node, monkeypatch):
    """Новый голос спрашивает после Саши, SpeakerResult его фразы за окно не пришёл - «не уверен», не имя Саши."""
    monkeypatch.setattr(dn.kn, "RECOGNIZED_VOICE_WAIT_S", 0.2)
    node._on_speaker(_voice({**SASHA_4141, "utterance_id": "u-s"}))
    node._on_utterance(_said("Робот, ты меня узнал?", "u-new"))
    node.last_turn.result(timeout=10)
    assert _speech_texts(node) == ["Пока не уверен, кто ты: голос этой фразы не успел разобрать."]
    assert node.test_llm.calls == 0


def test_biometry_of_this_phrase_after_stt_decides_the_answer_4141(node):
    """STT раньше биометрии: ход ждёт SpeakerResult своей фразы по ``utterance_id`` - ответ по нему (Борис), а не по
    собеседнику сессии на начало хода (Саша)."""
    node._on_speaker(_voice({**SASHA_4141, "utterance_id": "u-s"}))
    node._on_utterance(_said("Робот, ты меня узнал?", "u-b"))
    node._on_speaker(
        _voice(
            {"is_known": True, "speaker_id": "spk-boris", "name": "Борис", "confidence": 0.91, "utterance_id": "u-b"}
        )
    )
    node.last_turn.result(timeout=10)
    assert _speech_texts(node) == ["Узнал — ты Борис."]


def test_4328_clear_stop_counts_barge_in_and_non_stop_does_not(node):
    prometheus = pytest.importorskip("prometheus_client")
    count = lambda: prometheus.REGISTRY.get_sample_value("voice_barge_in_total") or 0.0  # noqa: E731
    before = count()
    msg = M.InterruptRequest()
    msg.text_partial, msg.utterance_id = "Робот, расскажи анекдот", "u1"
    node._on_interrupt(msg)
    assert count() == before
    msg.text_partial, msg.utterance_id = "Робот, стоп", "u2"
    node._on_interrupt(msg)
    assert count() == before + 1


def test_snapshot_sections_carry_tts_context_4370(node):
    """#4370: окно модели получает ``tts_context`` с именем звучащего голоса - подсказка ссылается на него (М10 n402)."""
    sections = node._sections(node._session.snapshot, "какой у тебя голос?")
    section = sections["tts_context"]
    assert section["provider"] and section["current_voice"] and section["current_voice_name"]
    assert re.fullmatch(r"[а-я]+, \d+ [а-я]+ 20\d\d, \d\d:\d\d", sections["now"])  # день и час - первым делом


def test_the_chat_agent_knows_what_day_it_is(node):
    engine = node._chats.engine(495)
    assert set(engine._sections(engine.session.snapshot, "какой сегодня праздник")) == {"now"}
