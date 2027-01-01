"""#7302: тул ``read_text`` - «что тут написано?»: просит узел на Vision и ждёт итог по ``request_id``.

Контракт:
  1. Запрос - JSON ``{request_id, what}`` в ``/perception/read/request``.
  2. Успех - ``texts`` (``text``, ``place``) в данных; рамка и кадр остаются узлу. Надписей нет - успех, список пуст.
  3. Отказ узла - его ``reason`` и слова для человека; нет итога за срок - ``no_answer``.
"""

import importlib.util
import sys
import types
from pathlib import Path
from unittest.mock import MagicMock

import pytest

_PKG = Path(__file__).resolve().parents[2] / "rob_box_mcp_tools"


@pytest.fixture
def read_text(monkeypatch):
    for name in ("rclpy", "rclpy.action", "std_msgs", "std_msgs.msg"):
        monkeypatch.setitem(sys.modules, name, MagicMock())
    tools_pkg = types.ModuleType("rob_box_mcp_tools.tools")
    tools_pkg.__path__ = [str(_PKG / "tools")]
    monkeypatch.setitem(sys.modules, "rob_box_mcp_tools.tools", tools_pkg)
    modules = {}
    for short in ("people", "observe", "read_text"):
        full = f"rob_box_mcp_tools.tools.{short}"
        monkeypatch.delitem(sys.modules, full, raising=False)
        spec = importlib.util.spec_from_file_location(full, _PKG / "tools" / f"{short}.py")
        module = importlib.util.module_from_spec(spec)
        monkeypatch.setitem(sys.modules, full, module)
        spec.loader.exec_module(module)
        modules[short] = module
    monkeypatch.setattr(modules["read_text"], "RESULT_WAIT_S", 0.05)
    return modules["read_text"]


SIGN = {"text": "Осторожно, ступенька", "place": "табличка на стене", "box": [0.313, 0.093, 0.499, 0.24]}


def _read(module, reply, what=""):
    """Тул с узлом-заглушкой: на запрос тут же приходит ``reply`` (``None`` - узел молчит)."""
    asked = []

    def publish(request):
        asked.append(request)
        if reply is not None:
            tool._box.deliver({"request_id": "read-чужой", "ok": True, "texts": []})
            tool._box.deliver({"request_id": request["request_id"], **reply})

    tool = module.ReadTextTool(MagicMock(), publish=publish)
    return tool.execute(what), asked


@pytest.mark.unit
def test_what_is_written_and_on_what(read_text):
    plate = {"text": "Каб. 312", "place": "", "box": None}
    result, asked = _read(
        read_text, {"ok": True, "texts": [SIGN, plate], "id": "20261227T0810Z_read"}, " табличка  тут "
    )
    assert result.success is True
    assert result.data["texts"] == [
        {"text": "Осторожно, ступенька", "place": "табличка на стене"},
        {"text": "Каб. 312", "place": ""},
    ]
    assert result.message == "Написано: «Осторожно, ступенька» (табличка на стене); «Каб. 312»"
    assert result.data["id"] == "20261227T0810Z_read"
    assert asked[0]["what"] == "табличка тут" and asked[0]["request_id"].startswith("read-")


@pytest.mark.unit
def test_letters_not_made_out_are_named(read_text):
    result, _asked = _read(read_text, {"ok": True, "texts": [{"text": "К?ФЕ", "place": "вывеска"}, SIGN]})
    assert result.message.startswith("Написано: «К?ФЕ» (вывеска); «Осторожно, ступенька» (табличка на стене). «?»")


@pytest.mark.unit
def test_it_says_that_it_read_without_the_cloud(read_text):
    result, _asked = _read(read_text, {"ok": True, "own": True, "texts": [{"text": "К?ФЕ", "place": ""}]})
    assert result.message == f"Написано: «К?ФЕ». {read_text.PARTLY_READ}. {read_text.READ_ITSELF}"
    result, _asked = _read(read_text, {"ok": True, "own": True, "texts": []})
    assert result.message == f"{read_text.NOTHING_WRITTEN}. {read_text.READ_ITSELF}"


@pytest.mark.unit
def test_nothing_written_is_a_true_answer(read_text):
    result, _asked = _read(read_text, {"ok": True, "texts": []})
    assert result.success is True and result.data["texts"] == []
    assert result.message == read_text.NOTHING_WRITTEN


@pytest.mark.unit
@pytest.mark.parametrize("reason", ["camera_silent", "vlm_failed", "vlm_budget", "busy", "privacy_mode"])
def test_a_refusal_keeps_its_reason_and_has_words(read_text, reason):
    result, _asked = _read(read_text, {"ok": False, "reason": reason})
    assert result.success is False and result.data["reason"] == reason
    assert result.message.startswith("Не могу прочитать: ")


@pytest.mark.unit
def test_an_unknown_refusal_and_a_silent_node(read_text):
    result, _asked = _read(read_text, {"ok": False, "reason": "vlm_bad_answer"})
    assert result.success is False and result.message == read_text.REFUSAL_OTHER
    result, _asked = _read(read_text, None)
    assert result.success is False and result.data["reason"] == "no_answer"
    assert result.message == "Не могу прочитать: зрение не ответило"


@pytest.mark.unit
def test_the_tool_only_looks(read_text):
    tool = read_text.ReadTextTool(MagicMock(), publish=lambda request: None)
    assert tool.name == "read_text" and tool.slice == "personality"
    assert tool.read_only is True and tool.destructive is False
    assert "слово в слово, без догадок" in tool.description and "сочиняешь сам" in tool.description
