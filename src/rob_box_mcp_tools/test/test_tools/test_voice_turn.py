"""«Подойди ко мне» из-за спины (#7608): кто позвал - помнит ухо, поворот - на его сторону."""

import math
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from rob_box_mcp_tools.base import MCPToolResult
from rob_box_mcp_tools.core.board_turn import Turn
from rob_box_nav_common import heard_status
from rob_box_nav_common.heard_status import HeardStatus

from .._ros_stubs import RosStubs
from ..test_board_turn import beam

_ros = RosStubs()
with _ros:
    from rob_box_mcp_tools.ear_feed import CALLED_S, EarFeed
    from rob_box_mcp_tools.voice_turn import IN_VIEW_RAD, TURNED_FIELD, VoiceTurn
_ros_stubs = _ros.fixture()

pytestmark = pytest.mark.unit

NOW = 1_798_800_000.0
TURN = Turn(math.radians(90.0))


def phrase(side_deg, ago=3.0, sure=0.8):
    """Фраза с этой стороны робота, ``ago`` секунд назад."""
    board = math.radians(side_deg) - TURN.yaw
    return heard_status.payload(HeardStatus(NOW - ago, 1.5, -50.0, True, beam(board, sure)))


def ear(*phrases, turn=TURN):
    feed = EarFeed(MagicMock(), turn=lambda: turn, clock=lambda: NOW)
    for text in phrases:
        feed.on_voice(text)
    return feed


def test_who_called_is_the_last_one_who_spoke():
    assert math.degrees(ear(phrase(60.0, 9.0), phrase(-150.0)).caller()) == pytest.approx(-150.0, abs=2.0)


@pytest.mark.parametrize(
    "phrases, turn",
    [
        ([], TURN),
        (["не JSON"], TURN),
        ([phrase(90.0, ago=CALLED_S + 1.0)], TURN),  # давно: позвал уже не он
        ([phrase(90.0, sure=0.2)], TURN),  # со всех сторон сразу
        ([phrase(90.0)], None),  # как повёрнута плата, ещё не узнал
    ],
)
def test_nobody_called(phrases, turn):
    assert ear(*phrases, turn=turn).caller() is None


def test_an_unclear_word_does_not_hide_the_call():
    assert math.degrees(ear(phrase(120.0), phrase(0.0, 1.0, sure=0.2)).caller()) == pytest.approx(120.0, abs=2.0)


def turned(side_deg, success=True):
    """Поворот на голос: что ответил и на сколько крутанулся робот."""
    spins = []

    def spin(yaw):
        spins.append(round(math.degrees(yaw)))
        return MCPToolResult(success=success, data={"outcome": "succeeded" if success else "aborted"})

    side = None if side_deg is None else math.radians(side_deg)
    node = SimpleNamespace(get_logger=lambda: SimpleNamespace(info=lambda line: None))
    return VoiceTurn(node, lambda: side, spin)(), spins


@pytest.mark.parametrize("side_deg", [None, 0.0, math.degrees(IN_VIEW_RAD) - 1.0, 1.0 - math.degrees(IN_VIEW_RAD)])
def test_there_is_nowhere_to_turn(side_deg):
    """Прямо перед носом камера и так смотрит."""
    assert turned(side_deg) == (None, [])


@pytest.mark.parametrize("side_deg, success", [(170.0, True), (-60.0, True), (100.0, False)])
def test_the_robot_turns_to_the_voice_and_tells_how_it_went(side_deg, success):
    result, spins = turned(side_deg, success)
    assert spins == [round(side_deg)] and result.success is success
    assert result.data[TURNED_FIELD] == round(side_deg) and "outcome" in result.data
