"""Фраза тула ``get_perception_context`` - что в кадре, а не служебное «Контекст восприятия получен».

Стенд HIL 17.12.2026 14:28Z (`voice-assistant`): «робот а если так» → ``get_perception_context`` → модель пообещала
подъезд без тула (``done_claim``), и ядро сказало фразу тула по данным (``turn.query_fallback`` →
``MCPToolResult.message``) - вслух прозвучало «Контекст восприятия получен».
"""

import pytest

from ._ros_stubs import RosStubs

_ros = RosStubs()
with _ros:
    from rob_box_mcp_tools.tools.perception import (
        CONTEXT_STALE_S,
        NO_VIEW_PHRASE,
        GetPerceptionContextTool,
        view_phrase,
    )
_ros_stubs = _ros.fixture()

pytestmark = pytest.mark.unit


class _Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


def _tool(context):
    clock = _Clock()
    tool = GetPerceptionContextTool(node=None, clock=clock)
    tool.log_info = lambda *_a, **_k: None
    tool.update_context(context)
    return tool, clock


def test_the_phrase_is_what_the_camera_sees():
    tool, _ = _tool({"vision_context": "в кадре: лицо «Пётр Сергеевич»; силуэт человека", "faces": []})
    assert tool.execute().message == "В кадре: лицо «Пётр Сергеевич»; силуэт человека."


def test_a_stale_snapshot_says_the_camera_is_silent():
    tool, clock = _tool({"vision_context": "в кадре: лицо «Маша»", "faces": [{"name": "Маша"}]})
    clock.t += CONTEXT_STALE_S + 12
    message = tool.execute().message
    assert message.startswith("Камера: нет данных (восприятие молчит")
    assert "Маша" not in message


@pytest.mark.parametrize("context", [{}, {"vision_context": ""}, {"vision_context": "  "}, {"vision_context": None}])
def test_no_view_phrase_is_an_honest_no_data(context):
    assert view_phrase(context) == NO_VIEW_PHRASE


def test_the_phrase_ends_with_one_full_stop():
    assert view_phrase({"vision_context": "сейчас в кадре никого."}) == "Сейчас в кадре никого."
