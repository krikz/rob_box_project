"""faces[].name=null - запись в базе лиц без имени, а не «нет в базе» (ТАРС, 16.12.2026 19:31Z).

На «кто сейчас в кадре?» ТАРС ответил «Лицо незнакомое, в базе его нет — id 5c736427», а запись 5c736427 в базе была
(три встречи), только без имени. Описание тула говорило «name=null — не узнан, id — лицо в базе лиц, null — его там
нет»: «не узнан» модель прочла как «нет в базе». Теперь описание различает три случая.
"""

import pytest

from ._ros_stubs import RosStubs

_ros = RosStubs()
with _ros:
    from rob_box_mcp_tools.tools.perception import GetPerceptionContextTool
_ros_stubs = _ros.fixture()

pytestmark = pytest.mark.unit


def test_the_description_tells_an_unnamed_record_from_no_record():
    text = GetPerceptionContextTool(node=None).description
    assert "id — запись в базе лиц (null — записи нет)" in text
    assert "null — запись есть, но без имени" in text
    assert "не узнан" not in text
