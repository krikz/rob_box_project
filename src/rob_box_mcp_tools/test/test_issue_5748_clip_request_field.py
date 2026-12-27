"""#5748 - контракт тула клипа с журналом хода: id запроса звука лежит в данных исхода тем полем, по которому
событие конца закрывает запись «идёт».

Тул отвечает, когда клип зазвучал (``pending``, причина ``started``); о конце клипа владелец звука говорит событием
с ``request_id`` запроса. Журнал ищет действие по ``knowledge.OWNER_REQUEST_FIELD`` - поле переименовали бы в одном
месте, и запись снова стояла бы «идёт (started)» до конца окна. Здесь путь целиком: данные тула -> событие владельца
(``execute.owner_event``) -> исполнитель -> журнал -> конец по id запроса.
"""

from __future__ import annotations

import asyncio
import types

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import ToolCall
from rob_box_dialog.execute import Executor, owner_event
from rob_box_dialog.session import Session
from rob_box_dialog.turn_log import ASSISTANT, TurnLog, action_ended

from ._ros_stubs import RosStubs

_ros = RosStubs()
with _ros:
    from rob_box_mcp_tools.chimera_package import Cry
    from rob_box_mcp_tools.tools import chimera
_ros_stubs = _ros.fixture()

pytestmark = pytest.mark.unit

REQUEST = "9f4aaeb3-1c52-4d1e-8a41-000000000001"
ASKED = {"creature": "слон", "text": "изобрази слона"}
HEAD = "[ответ действием: chimera_perform слон (call: труба)"


class _Node:
    def create_publisher(self, *_args):
        return None

    def get_logger(self):
        return self

    def info(self, *_args):
        pass


def _clip_data(monkeypatch, kind, reason=""):
    """Данные исхода тула, когда нода звука первой ответила событием ``kind``."""
    event = types.SimpleNamespace(kind=kind, reason=reason, KIND_SKIPPED="skipped", KIND_FINISHED="finished")
    monkeypatch.setattr(chimera, "ask_sound", lambda *_args, **_kwargs: (REQUEST, event))
    tool = chimera.ChimeraPerformTool(_Node(), cries=(Cry("слон", "труба", "elephant_trumpet.wav"),))
    return tool.execute(**ASKED).data


def test_clip_that_started_carries_the_sound_request_in_the_field_the_journal_reads(monkeypatch):
    data = _clip_data(monkeypatch, "started")
    assert (data["status"], data["reason"]) == ("pending", "started")
    assert data[kn.OWNER_REQUEST_FIELD] == REQUEST


def _journal_after_the_tool(data):
    """Исход тула, как он доходит до журнала на роботе: событие владельца из данных результата, исполнитель, ход."""

    def send(request):
        tool_result = types.SimpleNamespace(data=data, is_error=False, content="", message=None)
        executor.on_event(owner_event(request, tool_result))

    executor = Executor(send)
    [result] = asyncio.run(executor.run([ToolCall(kn.CHIMERA_TOOL, ASKED)], Session("personality").snapshot, "t1"))
    log = TurnLog()
    log.begin("t1", 0, "изобрази слона")
    log.result("t1", result)
    return log, result


def _said(log):
    return [entry.text() for entry in log.window() if entry.role == ASSISTANT]


def test_end_of_the_sound_request_closes_the_record_the_tool_left_going(monkeypatch):
    log, result = _journal_after_the_tool(_clip_data(monkeypatch, "started"))
    assert (result.status, result.reason) == ("pending", "started")
    assert _said(log) == [f"{HEAD} — идёт (started)]"]
    assert action_ended(log, REQUEST, "done") is True
    assert _said(log) == [f"{HEAD} — сделано]"]


def test_clip_the_sound_owner_refused_at_once_is_final_and_needs_no_end(monkeypatch):
    """Первое событие - пропуск (занято, файла нет): исход тула итоговый, событие конца его не трогает."""
    log, result = _journal_after_the_tool(_clip_data(monkeypatch, "skipped", "busy"))
    assert (result.status, result.reason) == ("rejected", "busy")
    assert action_ended(log, REQUEST, "done") is False
    assert _said(log) == [f"{HEAD} — отказ (busy)]"]
