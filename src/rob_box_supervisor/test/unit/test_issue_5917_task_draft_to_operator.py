"""Черновик задания личности доходит до шлема (#5917): ``tool_calls`` итога ТАРС несут поля черновика ``personality_task``.

Экран ТАРС 2 (``vector4``) показывает черновик из ``/avatar/command_result``; до правки туда шли только имя, статус и
причина тула, а текст задания оставался в данных результата.
"""

from types import MappingProxyType

from rob_box_dialog.respond import ActionResult
from rob_box_supervisor import operator_turns as ot

TASK = "Проедь кабинеты 101, 102 и 103, в каждом пошути свежей шуткой."


def _result(tool, status, reason, **data):
    return ActionResult("t1/0", 0, "operator", tool, "action.local", status, reason, MappingProxyType(data))


def test_the_draft_of_a_personality_task_goes_to_the_operator():
    asked = _result("personality_task", "rejected", "needs_task_confirmation", task=TASK, chars=len(TASK),
                    outcome="asked", question="Отправляю личности задание: «…»? Скажи «да, отправляй».", confirm=False)
    call = ot.tool_call(asked)
    assert call == {"name": "personality_task", "status": "rejected", "reason": "needs_task_confirmation", "task": TASK,
                    "chars": len(TASK), "outcome": "asked",
                    "question": "Отправляю личности задание: «…»? Скажи «да, отправляй»."}


def test_quest_can_distinguish_an_amendment_even_when_the_turn_failed():
    sent = _result("personality_task", "done", None, task=TASK, amend=True, confirm=True, private="secret")
    reply = ot.reply_of("failed", [], [sent])
    assert not reply.ok
    assert reply.tool_calls[0] == {
        "name": "personality_task", "status": "done", "reason": "", "task": TASK, "amend": True,
    }


def test_amend_is_only_a_flag():
    assert "amend" not in ot.tool_call(_result("personality_task", "done", None, amend={"private": "secret"}))
    assert ot.tool_call(_result("personality_task", "done", None, amend=False))["amend"] is False


def test_other_tools_keep_only_name_status_and_reason():
    published = _result("topic_publish", "done", None, topic="/x", fields={"data": "секрет"}, summary="Опубликовал.")
    assert ot.tool_call(published) == {"name": "topic_publish", "status": "done", "reason": ""}


def test_the_reply_carries_the_draft():
    sent = _result("personality_task", "done", None, task=TASK, chars=len(TASK), summary="Отправил личности задание.")
    reply = ot.reply_of("finished", ["Отправил."], [sent])
    assert reply.tool_calls[0]["task"] == TASK and reply.tool_calls[0]["summary"] == "Отправил личности задание."
