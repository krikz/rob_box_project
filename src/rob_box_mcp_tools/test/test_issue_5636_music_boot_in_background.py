"""#5636: сервер тулов не ждёт подъёма Renardo, а заказ музыки в первые полминуты получает честный отказ.

Запись 13.12.2026 (стенд HIL, перезапуск ``mcp_server``): между строками «Music master_gain» и «MCP Server запущен»
30,6 с, и всё это время не отвечал ни один тул - ни «который час», ни стоп навигации. Подъём ушёл в фон
(``RenardoRuntime.boot_in_background``, свои тесты - ``test_engine_renardo_runtime.py``). Здесь - что получает человек,
заказавший музыку раньше конца подъёма, цепочкой без LLM: владелец плеера из проводки ``mcp_server`` -> результат тула
-> ``owner_event`` -> фраза кода.
"""

from types import SimpleNamespace

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.execute import ActionRequest, owner_event
from rob_box_dialog.respond import ActionResult, phrase_from_result
from rob_box_dialog_host.media_phrases import REQUEST_FAIL_TEXT
from rob_box_llm.provider import ToolResult
from rob_box_mcp_tools.engine.engine_tools import tool_result
from rob_box_mcp_tools.engine.renardo_adapter import ENGINE_BOOTING, ENGINE_BOOTING_TEXT

from .test_mcp_server import _load_mcp_server_module
from .test_player_owner_wiring import _Node

pytestmark = pytest.mark.unit

_PROGRAM = SimpleNamespace(track_id="req1:01:A", synths=frozenset(), samples=frozenset(), sample_files=frozenset())


@pytest.fixture(autouse=True)
def _history_in_memory(monkeypatch):
    """``music_history`` - не в общую ``/data`` хоста (как в ``test_player_owner_wiring.py``)."""
    monkeypatch.setenv("VOICE_MEMORY_DB_PATH", ":memory:")


def _booting_runtime():
    """Звуковой сервер посреди подъёма в фоне: контекст пуст, палитра неизвестна, ``booting`` истинно."""
    return SimpleNamespace(context=lambda: {}, known_synth_names=lambda: None, send_osc=lambda *a: None,
                           osc_fail_listener=None, booting=True, available=False, turn_master=lambda knobs: None)


def _refusal():
    return {"ok": False, "track_id": "req1:01:A", "reason": ENGINE_BOOTING,
            "detail": "звуковой движок ещё поднимается после запуска"}


def _spoken(tool_name, mcp_result):
    """Результат MCP-тула -> фраза кода, как в живом ходе диалога v2 (тот же путь, что в ``test_issue_4344``)."""
    request = ActionRequest("t1/1", 0, "personality", tool_name, {"intent": "track", "text": "включи музыку"},
                            kn.TOOL_CLASSES[tool_name], 120.0)
    result = ToolResult(tool_call_id="c1", content=mcp_result.to_json(), is_error=not mcp_result.success,
                        data=mcp_result.data, message=mcp_result.message)
    event = owner_event(request, result)
    outcome = ActionResult(request.turn_id, 0, "personality", tool_name, request.cls, event.status, event.reason,
                           event.data)
    return phrase_from_result(outcome).text


def test_wired_owner_refuses_an_order_during_boot_as_booting(monkeypatch):
    """Проводка ``mcp_server``: адаптер деки знает о подъёме от рантайма - отказ ``renardo_booting``, не «недоступен»."""
    module = _load_mcp_server_module(monkeypatch)
    node, runtime = _Node(), _booting_runtime()
    owner = module._attach_player_owner(node, runtime)
    played = owner.play(_PROGRAM)
    assert played == {"ok": False, "track_id": "req1:01:A", "reason": ENGINE_BOOTING,
                      "detail": "звуковой движок ещё поднимается после запуска"}
    assert not owner.is_playing()  # отложенного заказа нет: после подъёма музыка сама не заиграет
    runtime.booting = False  # подъём кончился неудачей - тот же заказ честно «недоступен»
    assert owner.play(_PROGRAM)["reason"] == "renardo_unavailable"


def test_refusal_carries_the_phrase_of_code():
    refused = _refusal()
    result = tool_result(refused, "трек не заиграл")
    assert result.success is False
    assert result.data["reason"] == ENGINE_BOOTING and result.data["message"] == ENGINE_BOOTING_TEXT
    assert result.error == f"трек не заиграл: renardo_booting: {ENGINE_BOOTING_TEXT}"  # это читает модель в чате
    assert "message" not in refused  # данные владельца плеера не тронуты


@pytest.mark.parametrize("tool_name", ["request_music", "generate_music"])
def test_the_voice_says_the_engine_is_still_booting(tool_name):
    """Диалог v2 говорит фразу кода из ``message`` результата, а не общее «Не получилось включить музыку.»."""
    said = _spoken(tool_name, tool_result(_refusal(), "трек не заиграл"))
    assert said == ENGINE_BOOTING_TEXT == "Музыка ещё поднимается после запуска. Попроси через полминуты."


def test_other_refusals_keep_the_general_phrase():
    unavailable = {"ok": False, "track_id": "req1:01:A", "reason": "renardo_unavailable",
                   "detail": "нет Clock/Samples в контексте Renardo"}
    result = tool_result(unavailable, "трек не заиграл")
    assert result.error == "трек не заиграл: renardo_unavailable" and "message" not in result.data
    assert _spoken("request_music", result) == REQUEST_FAIL_TEXT
