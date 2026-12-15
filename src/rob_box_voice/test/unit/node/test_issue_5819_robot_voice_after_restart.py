"""#5819 - после пересоздания контейнера модель видит голос, которым робот звучит, а не голос по умолчанию.

Стенд, сеанс владельца 14.12.2026 15:12Z (журнал ``voice-assistant``):

    [tts_node]: 🎙️ [issue 1229] TTS provider_state → 'minimax' (voice: English_Jovialman, reason: synthesis_ok)
    <tts_context>{"provider":"minimax","default_voice":"male-qn-qingse","current_voice":"male-qn-qingse",
                  "current_voice_name":"Qingse (legacy)", …

``tts_node`` восстановил выбор владельца из файла, а новая сессия диалога о нём не знала: голос робота она брала из
``session.voice`` (ответ на ``set_voice`` в этой сессии), иначе - голос провайдера по умолчанию. Теперь владелец голоса
называет голос робота в ``/voice/tts/provider_state`` (поле ``robot_voice``), и диалог берёт его, пока сессия молчит.
"""

from __future__ import annotations

import json
import sys
import types

import pytest
from rob_box_core import speech_client
from rob_box_core.msg_stub import install_dialog_msgs_stub

M = install_dialog_msgs_stub()
try:  # настоящий rosidl-пакет (CI) или заглушка сервиса DialogControl (Windows) — как в test_dialog_node.py
    import rob_box_dialog_msgs.srv  # noqa: F401
except ImportError:
    class _Request:
        ACTION_HOLD, ACTION_RESUME, ACTION_RESET = 0, 1, 2

    _srv = types.ModuleType("rob_box_dialog_msgs.srv")
    _srv.DialogControl = type("DialogControl", (), {"Request": _Request,
                                                    "Response": lambda: types.SimpleNamespace()})
    sys.modules["rob_box_dialog_msgs.srv"] = _srv
    sys.modules["rob_box_dialog_msgs"].srv = _srv

from rob_box_voice import dialog_node as dn  # noqa: E402
from rob_box_voice.core import plan_host  # noqa: E402
from rob_box_dialog_host.tts_voice_registry import default_voice_for, role_voices_for  # noqa: E402

OWNER_VOICE = "English_Jovialman"       # выбор владельца на роботе («Весельчак»)
ROLE_VOICE = "Russian_BrightHeroine"    # голос роли сказки: звучит в одной реплике
MINIMAX_DEFAULT = default_voice_for("minimax")


class _Tools:
    async def execute(self, call):  # pragma: no cover — ходов эти тесты не делают
        raise AssertionError(call.name)


@pytest.fixture()
def node(monkeypatch):
    """Узел диалога сразу после старта контейнера: сессия новая, голос в ней не менялся."""
    class _LLM:
        answered_by = "deepseek"

        async def complete(self, messages, tools=(), settings=None):  # pragma: no cover
            raise AssertionError("ход не ожидался")

    monkeypatch.setattr(dn, "build_llm", lambda node, counter, agent="personality": (_LLM(), "Ты робот."))
    monkeypatch.setattr(dn, "build_tools", lambda node: _Tools())
    monkeypatch.setattr(dn, "build_chat_tools", lambda node, personality_tools: _Tools())
    made = dn.DialogNode()
    yield made
    made.shutdown()


def _provider_state(node, **payload):
    """Сообщение ``/voice/tts/provider_state`` от ``tts_node``."""
    plan_host.on_tts_provider_state(node, types.SimpleNamespace(data=json.dumps(payload)))


def _voice_changed(applied, provider):
    """``voice_changed`` владельца голоса - ответ на ``set_voice`` в этой сессии."""
    event = M.SpeechEvent()
    event.kind, event.voice_requested, event.voice_applied, event.provider = \
        M.SpeechEvent.KIND_VOICE_CHANGED, applied, applied, provider
    event.speech_id, event.agent, event.turn_id = "", speech_client.VOICE_OWNER_AGENT, "req-1"
    return event


def test_the_live_case_before_the_owner_names_the_voice_the_model_sees_the_default(node):
    """Как было на стенде: провайдер известен, голос робота - нет. Сообщение старого вида (без ``robot_voice``)
    ничего не ломает и голос не называет."""
    _provider_state(node, provider="minimax", voice=OWNER_VOICE, reason="synthesis_ok")
    context = plan_host.tts_context(node)
    assert (context["provider"], context["current_voice"]) == ("minimax", MINIMAX_DEFAULT)


def test_after_a_restart_the_model_sees_the_voice_the_owner_restored(node):
    assert node._session.snapshot.voice.applied is None, "сессия новая: голос в ней не меняли"

    _provider_state(node, provider="minimax", voice=OWNER_VOICE, robot_voice=OWNER_VOICE, reason="startup")

    context = plan_host.tts_context(node)
    assert context["current_voice"] == OWNER_VOICE
    assert context["current_voice_name"] not in ("", MINIMAX_DEFAULT, "Qingse (legacy)"), context["current_voice_name"]
    assert context["default_voice"] == MINIMAX_DEFAULT


def test_narrator_of_a_tale_is_the_restored_voice_so_a_role_does_not_get_it(node):
    """Каталог голосов ролей исключает голос робота (#4045) - тот, которым он звучит, а не голос по умолчанию."""
    _provider_state(node, provider="minimax", voice=OWNER_VOICE, robot_voice=OWNER_VOICE, reason="startup")
    pool = plan_host.perform_busy(node).voices
    assert pool == tuple(role_voices_for("minimax", OWNER_VOICE))
    assert OWNER_VOICE not in pool


def test_reply_in_a_role_voice_does_not_become_the_robot_voice(node):
    """``voice`` сообщения - голос последней реплики: роль сказки отзвучала, голос робота прежний."""
    _provider_state(node, provider="minimax", voice=OWNER_VOICE, robot_voice=OWNER_VOICE, reason="startup")
    _provider_state(node, provider="minimax", voice=ROLE_VOICE, robot_voice=OWNER_VOICE, reason="synthesis_ok")
    assert plan_host.tts_context(node)["current_voice"] == OWNER_VOICE


def test_voice_set_in_this_session_is_still_the_first_word(node):
    _provider_state(node, provider="minimax", voice=OWNER_VOICE, robot_voice=OWNER_VOICE, reason="startup")
    node._on_speech_event(_voice_changed("Russian_ReliableMan", "minimax"))
    assert plan_host.tts_context(node)["current_voice"] == "Russian_ReliableMan"


def test_fallback_provider_sounds_with_its_own_voice_not_with_the_choice_for_the_main_one(node):
    """MiniMax упал, звучит Yandex: голос робота у него свой, выбор для MiniMax к нему не относится."""
    _provider_state(node, provider="minimax", voice=OWNER_VOICE, robot_voice=OWNER_VOICE, reason="startup")
    _provider_state(node, provider="yandex", voice="anton", robot_voice="anton", reason="provider_dead")
    assert plan_host.tts_context(node)["current_voice"] == "anton"

    node._actual_tts_provider = "silero"   # провайдер сменился, а слова владельца о нём ещё нет
    assert plan_host.robot_voice(node, "silero", "aidar") == "aidar", "голос другого провайдера не подставляется"


@pytest.mark.parametrize("data", ["не json", "[]", "null", json.dumps({"provider": "prefetch", "robot_voice": "x"}),
                                  json.dumps({"robot_voice": OWNER_VOICE})])
def test_garbage_and_unknown_providers_do_not_rename_the_robot_voice(node, data):
    _provider_state(node, provider="minimax", voice=OWNER_VOICE, robot_voice=OWNER_VOICE, reason="startup")
    plan_host.on_tts_provider_state(node, types.SimpleNamespace(data=data))
    assert node._actual_tts_provider == "minimax"
    assert plan_host.tts_context(node)["current_voice"] == OWNER_VOICE


def test_node_without_a_word_from_the_owner_answers_as_before():
    """Нода v1 и заглушки без поля: голос - из сессии либо запасной, как до правки."""
    assert plan_host.robot_voice(types.SimpleNamespace(), "minimax", MINIMAX_DEFAULT) == MINIMAX_DEFAULT
    told = types.SimpleNamespace(_robot_voice_told=("minimax", ""))
    assert plan_host.robot_voice(told, "minimax", MINIMAX_DEFAULT) == MINIMAX_DEFAULT
