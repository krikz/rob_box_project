"""Тул ``search_web``: ищет ядро (``rob_box_core.web_search``, проверки поиска — там), тул отдаёт найденное модели и ходу."""

from __future__ import annotations

import json
import queue
import sys
import threading
from pathlib import Path
from types import SimpleNamespace

import pytest

from rob_box_core.web_search import SearchAnswer, WebSearch

from ._ros_stubs import RosStubs

_ros = RosStubs()
with _ros:
    from rob_box_mcp_tools.tools.web_search import SearchWebTool
_ros_stubs = _ros.fixture()

pytestmark = pytest.mark.unit

ROWS = [{"title": "Прогноз погоды: Батайск", "body": "завтра: от 0 до плюс 2, небольшой дождь", "url": "u"}]


def _tool(answer):
    asked: list = []
    search = SimpleNamespace(find=lambda query, count: asked.append((query, count)) or answer)
    return SearchWebTool(None, search=search), asked


def test_the_rows_reach_the_model_and_the_turn():
    found = {"query": "погода в Батайске", "results": ROWS, "backend": "open-meteo"}
    tool, asked = _tool(SearchAnswer(True, found))
    result = tool.execute(query="погода в Батайске", max_results=3)
    assert asked == [("погода в Батайске", 3)]
    assert result.success and result.data == found and json.loads(result.message) == found and result.error is None


def test_an_empty_answer_is_told_in_words():
    tool, _ = _tool(SearchAnswer(True, {"results": [], "tried": ["deepseek"]}, "вернул 0 результатов — про эту строку"))
    result = tool.execute("танец маленьких утят ноты")
    assert result.success and result.message == "вернул 0 результатов — про эту строку"


def test_a_refusal_travels_as_a_rejected_status_for_the_dialog():
    refused = {"status": "rejected", "reason": "search_unavailable", "results": []}
    tool, _ = _tool(SearchAnswer(False, refused, "это сбой, а не «ничего не найдено»", "search_unavailable: ddgs: сеть"))
    result = tool.execute("рецепт борща")
    assert not result.success and result.data == refused and result.error == "search_unavailable: ddgs: сеть"


def test_the_home_forecast_is_kept_by_a_thread_that_does_not_hold_the_node():
    """Поток — демон: метод ядра не кончается, а узел останавливать не должен."""
    seen = queue.Queue()
    search = SimpleNamespace(keep_home_forecast=lambda: seen.put(threading.current_thread()))
    SearchWebTool(None, search=search).keep_home_forecast()
    worker = seen.get(timeout=5)
    assert worker.daemon and worker is not threading.current_thread()


def test_the_core_keeps_the_home_forecast_and_the_server_starts_it():
    """Поток запускает ``main``, а не узел: тесты узла в сеть не ходят."""
    assert callable(WebSearch.keep_home_forecast)
    source = Path(sys.modules[SearchWebTool.__module__].__file__).parents[1] / "mcp_server.py"
    main = source.read_text(encoding="utf-8").split("\ndef main(", 1)[1]
    assert main.index("node = MCPServer()") < main.index("node._search_web_tool.keep_home_forecast()")


def test_one_search_for_the_node_writes_to_its_log():
    """Поиск у узла один: что ответили источники, помнит он."""
    log = SimpleNamespace(info=lambda *_: None, warning=lambda *_: None, error=lambda *_: None, debug=lambda *_: None)
    tool = SearchWebTool(SimpleNamespace(get_logger=lambda: log))
    assert isinstance(tool._search, WebSearch) and tool._search._log is log
    assert (tool.name, tool.destructive, [one.name for one in tool.parameters]) == (
        "search_web", False, ["query", "max_results"])
