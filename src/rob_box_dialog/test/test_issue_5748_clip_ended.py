"""Клип Химеры доиграл, а в окне хода он навсегда «идёт (started)» (rob_box_project#5748).

Живой ход на роботе 14.12.2026, ядро 0.7.60 («Робот, битбокс», потом ещё один):

    11:46:57.361 [sound_node] ▶️ Играю: beatbox_groove_16k.wav
    11:46:57.381 [dialog_node] 📨 [execute] событие chimera_perform 9f4aaeb33fc5/0 pending started
    11:47:05.282 [sound_node] ✅ Завершено: beatbox_groove_16k.wav       (о конце диалогу никто не сказал)
    11:47:18.689 окно следующего хода: '[ответ действием: chimera_perform call (creature: битбокс; call: качающий)
                 — идёт (started)]'
    11:47:19.136 LLM: «Битбокс уже запущен, сейчас зазвучит — не от меня, а от Химеры, я только просил.»

Тул отвечает, когда клип зазвучал, и кладёт в данные id запроса звука. Конец клипа владелец звука сообщает событием с
тем же id - по нему журнал хода заменяет запись «идёт» итогом на месте.
"""

import asyncio
from types import SimpleNamespace

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.chats import ChatTurns
from rob_box_dialog.command import Command, ToolCall
from rob_box_dialog.owners import OWNERS
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session
from rob_box_dialog.shift_log import ACTION, ShiftLog
from rob_box_dialog.turn import Answer, TurnEngine
from rob_box_dialog.turn_log import ASSISTANT, TOOL, TurnLog, action_ended

GROOVE = {"action": "call", "creature": "битбокс", "call": "качающий"}
FAST = {"action": "call", "creature": "битбокс", "call": "быстрый"}
REF, OTHER_REF = "9f4aaeb3-sound", "52c0d7aa-sound"
HEAD = "[ответ действием: chimera_perform call (creature: битбокс; call: качающий)"
GOING = f"{HEAD} — идёт (started)]"


def _sounding(call_id="t1/0", ref=REF, call=None, status="pending", reason="started"):
    """Исход тула, каким его кладёт в журнал исполнитель: аргументы вызова и поверх них данные тула
    (``ChimeraOutcome.as_data``) - свои копии статуса и причины, id запроса звука, клип."""
    data = {**(call or GROOVE), "status": status, "reason": reason, kn.OWNER_REQUEST_FIELD: ref, "route": "clip",
            "clip": "beatbox_groove_16k.wav", "sang": False}
    return ActionResult(call_id, 0, "personality", kn.CHIMERA_TOOL, kn.TOOL_CLASSES[kn.CHIMERA_TOOL], status, reason,
                        data)


def _log(*, on_outcome=None, max_turns=kn.TURN_WINDOW_MAX_TURNS):
    log = TurnLog(max_turns=max_turns, on_outcome=on_outcome)
    log.begin("t1", 0, "битбокс")
    log.result("t1", _sounding())
    return log


def _said(log):
    return [entry.text() for entry in log.window() if entry.role == ASSISTANT]


def _record(log, call_id="t1/0"):
    return next(entry.content for entry in log.window() if entry.role == TOOL and entry.content["tool"] == kn.CHIMERA_TOOL
                and entry.content["data"][kn.OWNER_REQUEST_FIELD] == log._actions[call_id][2].data[kn.OWNER_REQUEST_FIELD])


# --- журнал: конец клипа закрывает его запись -----------------------------------------------------------------------


def test_clip_that_played_to_its_end_is_done_in_the_window():
    log = _log()
    assert _said(log) == [GOING], "до события конца - как в живом ходе"
    assert action_ended(log, REF, "done") is True
    assert _said(log) == [f"{HEAD} — сделано]"]


@pytest.mark.parametrize("status,reason,said", [
    ("cancelled", "cancelled", "отменено (cancelled)"),
    ("cancelled", "stopped", "отменено (stopped)"),
    ("rejected", "busy", "отказ (busy)"),
    ("rejected", "error", "отказ (error)"),
])
def test_clip_that_was_cut_or_failed_says_so_in_the_window(status, reason, said):
    log = _log()
    assert action_ended(log, REF, status, reason) is True
    assert _said(log) == [f"{HEAD} — {said}]"]


def test_the_record_does_not_name_two_statuses():
    """Тул кладёт в данные свои копии статуса и причины (``pending``, ``started``): итог правит и их, иначе модель
    видела бы в одной записи и «done», и «pending»."""
    log = _log()
    action_ended(log, REF, "done")
    record = _record(log)
    assert (record["status"], record.get("reason")) == ("done", None)
    assert (record["data"]["status"], record["data"]["reason"]) == ("done", "")
    assert {key: record["data"][key] for key in GROOVE} == GROOVE, "что звучало - как было"
    cut = _log()
    action_ended(cut, REF, "cancelled", "stopped")
    assert (_record(cut)["data"]["status"], _record(cut)["data"]["reason"]) == ("cancelled", "stopped")


def test_data_without_the_tools_own_status_gets_none_added():
    log = TurnLog()
    log.begin("t1", 0, "битбокс")
    bare = ActionResult("t1/0", 0, "personality", kn.CHIMERA_TOOL, kn.TOOL_CLASSES[kn.CHIMERA_TOOL], "pending",
                        "started", {**GROOVE, kn.OWNER_REQUEST_FIELD: REF})
    log.result("t1", bare)
    assert action_ended(log, REF, "done")
    assert _record(log)["data"] == {**GROOVE, kn.OWNER_REQUEST_FIELD: REF}


def test_only_the_clip_of_this_request_is_closed():
    """Третий ход живого сеанса видел «идёт» у обоих клипов: конец одного второй не закрывает."""
    log = _log()
    log.begin("t2", 0, "давай быстрый")
    log.result("t2", _sounding("t2/0", OTHER_REF, FAST))
    assert action_ended(log, REF, "done")
    fast = "[ответ действием: chimera_perform call (creature: битбокс; call: быстрый)"
    assert _said(log) == [f"{HEAD} — сделано]", f"{fast} — идёт (started)]"]
    assert action_ended(log, OTHER_REF, "cancelled", "cancelled")
    assert _said(log) == [f"{HEAD} — сделано]", f"{fast} — отменено (cancelled)]"]


def test_end_of_a_sound_nobody_waits_for_changes_nothing():
    log = _log()
    assert action_ended(log, OTHER_REF, "done") is False
    assert _said(log) == [GOING]


def test_sound_without_a_request_closes_nothing():
    """Сигналы хода (earcon) идут без id запроса, и длинное действие Химеры кладёт в данные пустой id: пустой запрос
    ничьим концом не считается."""
    log = TurnLog()
    log.begin("t1", 0, "спой")
    log.result("t1", _sounding(ref="", call={"action": "sing", "title": "Этюд"}))
    assert action_ended(log, "", "done") is False
    assert _record(log)["status"] == "pending"


def test_the_end_is_written_once():
    log = _log()
    assert action_ended(log, REF, "done") is True
    assert action_ended(log, REF, "cancelled", "cancelled") is False, "конец уже записан - второй его не правит"
    assert _said(log) == [f"{HEAD} — сделано]"]


def test_action_that_is_not_going_is_not_touched():
    """Запрос звука несёт и исход, что уже итоговый (звук не нашёлся): его событие конца не трогает."""
    log = TurnLog()
    log.begin("t1", 0, "битбокс")
    log.result("t1", _sounding(status="rejected", reason="missing_file"))
    assert action_ended(log, REF, "done") is False
    assert _record(log)["status"] == "rejected"


def test_new_session_and_a_turn_out_of_the_window_have_nothing_to_close():
    fresh = _log()
    fresh.reset()
    assert action_ended(fresh, REF, "done") is False
    short = _log(max_turns=1)
    short.begin("t2", 0, "привет")  # ход с клипом выпал из окна
    assert action_ended(short, REF, "done") is False


# --- наблюдатель исходов: журнал смены узнаёт о клипе ---------------------------------------------------------------


def test_the_outcome_observer_gets_the_end():
    seen = []
    log = _log(on_outcome=seen.append)
    action_ended(log, REF, "done")
    assert [(result.turn_id, result.status, result.reason) for result in seen] == [
        ("t1/0", "pending", "started"), ("t1/0", "done", None)]


def test_shift_log_counts_the_clip_only_when_it_has_ended():
    """Обещание ``pending`` журнал смены не пишет (``SHIFT_SKIP_STATUSES``): без события конца клип не попадал в
    итог смены вовсе."""
    shift = ShiftLog()
    log = _log(on_outcome=shift.outcome)
    assert [event for event in shift.events() if event.kind == ACTION] == []
    action_ended(log, REF, "done")
    assert [(event.what, event.status) for event in shift.events() if event.kind == ACTION] == [
        (kn.CHIMERA_TOOL, "done")]


# --- ход: следующая реплика видит правду ----------------------------------------------------------------------------


class _Ports:
    """Порты хода: модель отвечает заготовками и запоминает, что ей показали; тул клипа отвечает «зазвучал»."""

    def __init__(self, answers):
        self.answers, self.shown, self.said, self.intents = list(answers), [], [], []

    async def ask(self, messages, tools, timeout_s):
        self.shown.append("\n".join(str(getattr(message, "content", message)) for message in messages))
        return self.answers.pop(0)

    async def execute(self, actions, snapshot, turn_id):
        return [_sounding(f"{turn_id}/{n}", REF, dict(call.args)) for n, call in enumerate(actions)]

    def say(self, turn_id, epoch, text, voice=None, emotion=None):
        self.said.append(text)
        return f"sp{len(self.said)}"

    def cancel_speech(self, epoch, reason, boundary="as_requested", speech_id=""):
        pass

    def stage(self, *args, **kwargs):
        pass

    def stop_perform(self, how):
        return False

    def intent(self, turn_id, epoch, kind):
        self.intents.append(kind)

    def perform(self, turn_id, epoch, perf, edit):
        return None


def _engine(ports):
    return TurnEngine(Session("personality", owners=OWNERS), ports, system_prompt="Ты робот.",
                      sing=lambda text, recent, playing: "")


def _clip_then(question, end):
    ports = _Ports([Answer(Command(actions=(ToolCall(kn.CHIMERA_TOOL, GROOVE),)), "stub"),
                    Answer(Command(speech="Ничего, жду тебя."), "stub")])
    engine = _engine(ports)

    async def scenario():
        await engine.run(Addressed("Робот, битбокс", VOICE))
        end(engine)
        await engine.run(Addressed(question, VOICE))

    asyncio.run(scenario())
    return ports.shown[-1]


def test_the_turn_after_the_clip_sees_it_done_and_not_going():
    """Готово, когда: битбокс доиграл, следующей репликой «что ты сейчас делаешь?» - в окне действие не «идёт»."""
    shown = _clip_then("Робот, что ты сейчас делаешь?", lambda engine: action_ended(engine.log, REF, "done"))
    assert f"{HEAD} — сделано]" in shown and "идёт" not in shown


def test_without_the_end_event_the_turn_still_sees_it_going():
    """Как было (и как остаётся, если событие конца потерялось): запись «идёт»."""
    shown = _clip_then("Робот, что ты сейчас делаешь?", lambda engine: None)
    assert GOING in shown


def test_clip_cut_by_stop_is_closed_though_the_epoch_has_changed():
    """«Робот, стоп» посреди клипа начинает новую эпоху, а владелец звука отвечает концом «оборвали»: запись клипа
    прошлой эпохи закрывается - журнал говорит, что было, а не что ещё можно сказать."""
    ports = _Ports([Answer(Command(actions=(ToolCall(kn.CHIMERA_TOOL, GROOVE),)), "stub")])
    engine = _engine(ports)

    async def scenario():
        await engine.run(Addressed("Робот, битбокс", VOICE))
        before = engine.session.snapshot.epoch
        await engine.run(Addressed("Робот, стоп", VOICE))
        return before

    before = asyncio.run(scenario())
    assert engine.session.snapshot.epoch > before, "стоп сменил эпоху"
    assert action_ended(engine.log, REF, "cancelled", "cancelled") is True
    assert f"{HEAD} — отменено (cancelled)]" in _said(engine.log)


# --- чаты: клип просил чат ------------------------------------------------------------------------------------------


def _chats():
    chats = ChatTurns(lambda chat_id: SimpleNamespace(log=TurnLog(), session=None))
    asked, quiet = chats.engine(1).log, chats.engine(2).log
    asked.begin("t1", 0, "битбокс")
    asked.result("t1", _sounding())
    quiet.begin("t1", 0, "привет")
    return chats, asked, quiet


def test_end_of_the_clip_closes_it_in_the_chat_that_asked():
    chats, asked, quiet = _chats()
    assert chats.action_ended(REF, "done") is True
    assert _said(asked) == [f"{HEAD} — сделано]"] and _said(quiet) == []


def test_chats_do_not_claim_a_clip_they_did_not_ask_for():
    chats, asked, _ = _chats()
    assert chats.action_ended(OTHER_REF, "done") is False
    assert _said(asked) == [GOING]
    assert ChatTurns(lambda chat_id: None).action_ended(REF, "done") is False, "чатов нет - закрывать нечего"


def test_every_chat_that_waits_for_this_request_is_closed():
    """Мутация: закрыть запись только в первом чате нельзя - окно смотрится по каждому."""
    chats, asked, quiet = _chats()
    quiet.result("t1", _sounding())
    assert chats.action_ended(REF, "cancelled", "stopped") is True
    assert _said(asked) == _said(quiet) == [f"{HEAD} — отменено (stopped)]"]


# --- знание ---------------------------------------------------------------------------------------------------------


def test_the_request_field_is_the_one_the_tool_writes():
    """Контракт с тулом робота: ``rob_box_mcp_tools.tools.chimera_decide.ChimeraOutcome.as_data`` кладёт id запроса
    звука полем ``request_id`` (сверяет тест монорепо)."""
    assert kn.OWNER_REQUEST_FIELD == "request_id"
    assert "pending" in kn.SHIFT_SKIP_STATUSES and kn.WINDOW_ACTION_STATUS["pending"] == "идёт"
