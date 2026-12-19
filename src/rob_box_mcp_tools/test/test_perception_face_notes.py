"""Канал «дела -> лицо»: ``get_perception_context`` отдаёт у лица в кадре ``notes`` - что модель о нём записала.

Слово владельца 18.12.2026 13:38Z: «а робот понимает, что аркадный герой курит?». Стенд №72: модель записала о
курящем сантехнике (лицо ``8de909a7``) в книжку маршрута, а встретив его снова, этого бы не увидела. Теперь факт с
``about`` лежит и под лицом, а контекст восприятия показывает его рядом с id.
"""

import pytest

from ._ros_stubs import RosStubs

_ros = RosStubs()
with _ros:
    from rob_box_mcp_tools.tools.perception import GetPerceptionContextTool
_ros_stubs = _ros.fixture()

pytestmark = pytest.mark.unit

SMOKER = "8de909a7"
_LIVE = {
    "vision_context": "в кадре: незнакомое лицо; силуэт человека",
    "faces": [{"id": SMOKER, "name": None, "distance_m": None, "age_s": 0.0}],
    "apriltag_ids": [],
    "is_moving": False,
}


class _Memory:
    def __init__(self, rows):
        self.rows = rows

    def get_facts(self, category=None, limit=20, *, speaker_id=None):
        return [r for r in self.rows if r["speaker_id"] in (speaker_id, None)][:limit]


class _Node:
    def __init__(self, memory):
        self.voice_memory = memory


def _execute(node):
    tool = GetPerceptionContextTool(node=node, clock=lambda: 1000.0)
    tool.log_info = lambda *_a, **_k: None
    tool.update_context(dict(_LIVE))
    return tool.execute()


def test_a_face_with_facts_comes_with_its_notes():
    memory = _Memory([{"fact": "курил в санузле 18.12", "speaker_id": f"face:{SMOKER}"},
                      {"fact": "общий факт без хозяина", "speaker_id": None}])
    result = _execute(_Node(memory))
    assert result.success
    assert result.data["faces"][0]["notes"] == ["курил в санузле 18.12"]
    assert result.message == "В кадре: незнакомое лицо; силуэт человека."


def test_without_facts_or_memory_the_context_is_as_before():
    assert "notes" not in _execute(_Node(_Memory([]))).data["faces"][0]
    assert "notes" not in _execute(None).data["faces"][0]


def test_the_description_tells_the_model_what_notes_are():
    description = GetPerceptionContextTool(node=None).description
    assert "notes" in description and "about" in description
