"""``hear_around``: что слышно вокруг, с какой стороны и насколько громко.

Контракт:
  1. Отвечает отрезок, который начался после вопроса: в прежнем звучит сам вопрос.
  2. Сторона - только когда звук с одной стороны и поворот платы узнан; не узнан - робот её не выдумывает.
  3. Слух выключен и «сам говорил» - разные отказы.
"""

from __future__ import annotations

import math
import threading
from unittest.mock import MagicMock

import pytest

from rob_box_mcp_tools.core import hear_around as words
from rob_box_mcp_tools.core.board_turn import Turn
from rob_box_nav_common import heard_status
from rob_box_nav_common.heard_status import HeardStatus

from .._ros_stubs import RosStubs
from ..test_board_turn import beam

_ros = RosStubs()
with _ros:
    from rob_box_mcp_tools.ear_feed import EarFeed
    from rob_box_mcp_tools.tools import hear_around as tool_module
_ros_stubs = _ros.fixture()

pytestmark = pytest.mark.unit

NOW = 1_798_800_000.0
EVERYWHERE = (1.0 / 180,) * 180
#: Плата повёрнута на четверть круга влево: её ноль смотрит налево от робота.
LEFT_BOARD = Turn(math.radians(90.0))


#: Сколько шумит сам робот: столько он услышал у себя 2 января 2027.
OWN = -55.4


def status(ended=NOW + 5.0, above=5.0, angles=EVERYWHERE, sounds=()):
    """Отрезок, который на ``above`` дБ громче самого робота."""
    return HeardStatus(ended, 4.0, OWN + above, True, tuple(angles), tuple(sounds), OWN)


@pytest.mark.parametrize(("heard", "turn", "said"), [
    (status(angles=beam(0.0), sounds=("water",)), LEFT_BOARD, "Слышу: вода, слева, негромко"),
    (status(angles=beam(math.radians(180.0)), sounds=("bark", "knock"), above=15.0), LEFT_BOARD, "Слышу: лай, стук, справа, громко"),
    (status(angles=beam(0.0), sounds=("water",)), None, "Слышу: вода, негромко"),
    (status(angles=beam(math.radians(90.0)), above=-3.0), LEFT_BOARD, "Слышу: что-то, а что - не узнал, сзади, тихо"),
    (status(sounds=("alarm",), above=30.0), LEFT_BOARD, "Слышу: писк, очень громко"),
    (status(above=-6.0), LEFT_BOARD, "Тихо, ничего не слышу"),
    (status(above=15.0), LEFT_BOARD, "Шумно со всех сторон, громко; что это, не узнал"),
    (status(angles=beam(0.0))._replace(own_known=False, own_dba=None), LEFT_BOARD, words.NOT_USED_TO_ITSELF),
    (status(angles=beam(0.0), sounds=("water",))._replace(own_known=False, own_dba=None), LEFT_BOARD, "Слышу: вода"),
])
def test_what_is_heard_is_told_in_words(heard, turn, said):
    assert words.told(heard, turn)[0] == said


def the_tool(turn=LEFT_BOARD, now=NOW):
    """Тул и его ухо."""
    node = MagicMock()
    node.count_publishers.return_value = 1
    ear = EarFeed(node)
    return tool_module.HearAroundTool(node, ear, turn=lambda: turn, clock=lambda: now), ear


def test_the_question_itself_is_not_a_sound_around(monkeypatch):
    """Отрезок, который начался до вопроса, не годится: в нём человек спрашивает."""
    monkeypatch.setattr(tool_module, "WAIT_S", 5.0)
    tool, ear = the_tool()
    ear.on_heard(heard_status.payload(status(ended=NOW + 2.0, sounds=("clap",))))
    later = threading.Timer(0.1, ear.on_heard, [heard_status.payload(status(angles=beam(0.0), sounds=("water",)))])
    later.start()
    result = tool.execute()
    assert result.success and result.message == "Слышу: вода, слева, негромко"
    assert result.data == {"sounds": ["вода"], "side": "слева", "loudness": "негромко", "one_side": True}


def test_no_ear_and_own_voice_are_told_apart(monkeypatch):
    monkeypatch.setattr(tool_module, "WAIT_S", 0.05)
    tool, ear = the_tool()
    ear.on_heard("не JSON")
    ear.on_heard(heard_status.payload(status(ended=NOW - 10.0)))
    assert tool.execute().data["reason"] == tool_module.NOT_HEARD, "отрезка после вопроса не дождались"
    monkeypatch.setattr(tool_module, "WAIT_S", 60.0)
    tool.node.count_publishers.return_value = 0
    assert tool.execute().data["reason"] == tool_module.NO_EAR, "слух выключен - минуту не ждём"
