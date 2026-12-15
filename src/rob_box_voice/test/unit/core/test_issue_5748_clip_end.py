"""#5748 - клип Химеры доиграл, а в окне хода он навсегда «идёт (started)».

Робот, 14.12.2026 (журнал ``voice-assistant``, реплики текстом в ``/voice/stt/utterance``):

    11:46:57.361 [sound_node] ▶️ Играю: beatbox_groove_16k.wav
    11:46:57.381 [dialog_node] 📨 [execute] событие chimera_perform 9f4aaeb33fc5/0 pending started
    11:47:05.282 [sound_node] ✅ Завершено: beatbox_groove_16k.wav
    11:47:18.689 окно следующего хода: '[ответ действием: chimera_perform call (creature: битбокс; call: качающий)
                 — идёт (started)]'
    11:47:19.136 LLM: «Битбокс уже запущен, сейчас зазвучит — не от меня, а от Химеры, я только просил.»

``SoundEvent`` конца клипа диалог получал (по нему план освобождает звук), а журналу хода не отдавал.
"""

from __future__ import annotations

import types

import pytest
from rob_box_core.msg_stub import install_dialog_msgs_stub

M = install_dialog_msgs_stub()

from rob_box_dialog import knowledge as kn  # noqa: E402
from rob_box_dialog.chats import ChatTurns  # noqa: E402
from rob_box_dialog.respond import ActionResult  # noqa: E402
from rob_box_dialog.turn_log import ASSISTANT, TurnLog  # noqa: E402
from rob_box_voice.core import clip_end, plan_host  # noqa: E402

GROOVE = {"action": "call", "creature": "битбокс", "call": "качающий"}
REF = "9f4aaeb3-1c52-4d1e-8a41-000000000001"
HEAD = "[ответ действием: chimera_perform call (creature: битбокс; call: качающий)"
GOING = f"{HEAD} — идёт (started)]"


def _sounding(ref=REF):
    """Исход ``chimera_perform`` в журнале хода: клип зазвучал, в данных - id запроса звука."""
    data = {**GROOVE, "status": "pending", "reason": "started", kn.OWNER_REQUEST_FIELD: ref, "route": "clip",
            "clip": "beatbox_groove_16k.wav", "sang": False}
    return ActionResult("t1/0", 0, "personality", kn.CHIMERA_TOOL, kn.TOOL_CLASSES[kn.CHIMERA_TOOL], "pending",
                        "started", data)


def _asked(log, ref=REF):
    log.begin("t1", 0, "битбокс")
    log.result("t1", _sounding(ref))
    return log


def _said(log):
    return [entry.text() for entry in log.window() if entry.role == ASSISTANT]


class _Planner:
    """Планировщик ресурсов: что ему сказали о звуке."""

    def __init__(self):
        self.heard, self.changes = [], 0
        self.state = types.SimpleNamespace(on_sound=lambda kind, request_id: self.heard.append((kind, request_id)))

    def changed(self):
        self.changes += 1


class _Node:
    """Узел диалога, каким его видят колбэки звука: журнал хода Личности, чаты, планировщик, логгер."""

    def __init__(self, voice=True, chats=True, planner=True):
        self.lines = []
        if voice:
            self._engine = types.SimpleNamespace(log=TurnLog())
        if chats:
            self._chats = ChatTurns(lambda chat_id: types.SimpleNamespace(log=TurnLog(), session=None))
        if planner:
            self._tool_executor = types.SimpleNamespace(planner=_Planner(), performer=None)

    def get_logger(self):
        return types.SimpleNamespace(info=self.lines.append)


def _event(kind, request_id=REF, reason=""):
    event = M.SoundEvent()
    event.kind, event.request_id, event.reason, event.sound = kind, request_id, reason, "beatbox_groove_16k.wav"
    return event


FINISHED, SKIPPED, STARTED = M.SoundEvent.KIND_FINISHED, M.SoundEvent.KIND_SKIPPED, M.SoundEvent.KIND_STARTED


# --- событие звука -> итог действия ---------------------------------------------------------------------------------


@pytest.mark.parametrize("kind,reason,outcome", [
    ("finished", "", ("done", None)),
    ("finished", "cancelled", ("done", None)),  # причина у доигравшего звука ничего не значит
    ("skipped", "cancelled", ("cancelled", "cancelled")),  # стоп оборвал клип Химеры
    ("skipped", "stopped", ("cancelled", "stopped")),  # оборван клип режима звуковых ответов
    ("skipped", "busy", ("rejected", "busy")),  # устройство занято: started был, звука не было
    ("skipped", "error", ("rejected", "error")),
    ("skipped", "", ("rejected", "error")),  # пропуск без причины - всё равно отказ, а не «сделано»
    ("started", "", None),
    ("", "", None),
    ("paused", "", None),
])
def test_sound_event_becomes_the_outcome_of_the_action(kind, reason, outcome):
    assert clip_end.sound_outcome(kind, reason) == outcome


def test_reasons_of_a_cut_are_the_ones_the_sound_owner_sends():
    """``sound_node.play_sound_thread``: ``cancelled`` (стоп Химеры) и ``stopped`` (клип режима)."""
    assert clip_end.CUT_REASONS == ("cancelled", "stopped")


# --- конец клипа закрывает запись хода ------------------------------------------------------------------------------


def test_clip_of_the_voice_turn_is_done_when_the_sound_owner_says_finished():
    node = _Node()
    log = _asked(node._engine.log)
    assert _said(log) == [GOING]
    assert clip_end.on_sound(node, "finished", REF) is True
    assert _said(log) == [f"{HEAD} — сделано]"]
    [line] = node.lines
    assert "request=9f4aaeb3" in line and "done" in line and "голос" in line


@pytest.mark.parametrize("reason,said", [("cancelled", "отменено (cancelled)"), ("busy", "отказ (busy)"),
                                         ("", "отказ (error)")])
def test_clip_that_was_cut_or_did_not_sound_says_so(reason, said):
    node = _Node()
    log = _asked(node._engine.log)
    assert clip_end.on_sound(node, "skipped", REF, reason) is True
    assert _said(log) == [f"{HEAD} — {said}]"]


def test_clip_asked_from_a_chat_is_closed_in_that_chat():
    node = _Node()
    chat = _asked(node._chats.engine(7).log)
    assert clip_end.on_sound(node, "finished", REF) is True
    assert _said(chat) == [f"{HEAD} — сделано]"] and _said(node._engine.log) == []
    assert "чат" in node.lines[0]


def test_clip_asked_from_a_chat_and_cut_tells_the_chat_why():
    node = _Node()
    chat = _asked(node._chats.engine(7).log)
    assert clip_end.on_sound(node, "skipped", REF, "cancelled") is True
    assert _said(chat) == [f"{HEAD} — отменено (cancelled)]"]


def test_start_of_the_clip_closes_nothing():
    node = _Node()
    log = _asked(node._engine.log)
    assert clip_end.on_sound(node, "started", REF) is False
    assert _said(log) == [GOING] and node.lines == []


def test_sound_nobody_asked_for_changes_nothing_and_is_not_logged():
    """``play_sound`` и сигналы хода: их исход итоговый сразу, журнал их конца не ждёт."""
    node = _Node()
    log = _asked(node._engine.log)
    assert clip_end.on_sound(node, "finished", "52c0d7aa-other") is False
    assert _said(log) == [GOING] and node.lines == []


def test_sound_without_a_request_id_closes_nothing():
    """Сигнал хода (earcon) идёт без id запроса, и длинное действие Химеры кладёт в данные пустой id."""
    node = _Node()
    log = _asked(node._engine.log, ref="")
    assert clip_end.on_sound(node, "finished", "") is False
    assert _said(log) == [GOING]


def test_node_that_is_still_starting_does_not_fail():
    """Событие звука может прийти раньше, чем узел собрал движок и чаты."""
    assert clip_end.on_sound(_Node(voice=False, chats=False), "finished", REF) is False
    only_chats = _Node(voice=False)
    _asked(only_chats._chats.engine(1).log)
    assert clip_end.on_sound(only_chats, "finished", REF) is True
    only_voice = _Node(chats=False)
    _asked(only_voice._engine.log)
    assert clip_end.on_sound(only_voice, "finished", REF) is True


# --- проводка: колбэк ``SoundEvent`` узла ---------------------------------------------------------------------------


def test_sound_event_of_the_node_closes_the_clip_and_still_feeds_the_plan():
    node = _Node()
    log = _asked(node._engine.log)
    plan_host.on_sound(node, _event(STARTED))
    assert _said(log) == [GOING]
    plan_host.on_sound(node, _event(FINISHED))
    assert _said(log) == [f"{HEAD} — сделано]"]
    planner = node._tool_executor.planner
    assert planner.heard == [("started", REF), ("finished", REF)] and planner.changes == 2, "план слышит звук, как раньше"


def test_sound_event_carries_the_reason_of_the_skip_to_the_record():
    node = _Node()
    log = _asked(node._engine.log)
    plan_host.on_sound(node, _event(SKIPPED, reason="cancelled"))
    assert _said(log) == [f"{HEAD} — отменено (cancelled)]"]


def test_node_without_a_planner_still_closes_the_clip():
    """До правки колбэк без планировщика выходил сразу - журнал до события не доходил бы."""
    node = _Node(planner=False)
    log = _asked(node._engine.log)
    plan_host.on_sound(node, _event(FINISHED))
    assert _said(log) == [f"{HEAD} — сделано]"]
