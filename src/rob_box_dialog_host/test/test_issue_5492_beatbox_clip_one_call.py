"""Битбокс клипом: слова модели рядом с клипом не стоят второго вызова (rob_box_project#5492).

Живые ходы на роботе 12.12.2026, ядро 0.7.51. На «зачитай битбокс» модель дважды из двух ответила словами вместе с
клипом — мост отбил команду как ``speech_with_actions`` и спросил модель ещё раз::

    LLM RESPONSE: ('command', '{"speech": "Сейчас будет битбокс, держись!", "actions": [{"tool": "chimera_perform", ...
    [command] provider=deepseek mode=tool_choice verdict=invalid:speech_with_actions actions=[] speech_dropped=0
    [command] retry=1 violations=['speech_with_actions'] → verdict=command (1561 мс)
    Играю: beatbox_fast_16k.wav

До звука 4,1 и 3,2 с; у «давай быстрый битбокс» и «сделай качающий битбокс» (модель слов не добавила) — 1,3–1,6 с.

Фейковый провайдер стоит за НАСТОЯЩИМ мостом (схема запроса, разбор, проверка, повтор) и отвечает как модель того хода.
"""

import asyncio

from rob_box_dialog import command as cm
from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import VOICE
from rob_box_dialog.command import Command
from rob_box_dialog.owners import OWNERS
from rob_box_dialog.session import SessionSnapshot
from rob_box_dialog.tools_view import available_tools
from rob_box_dialog.turn import _Turn, command_form, form_tools
from rob_box_dialog_host import command_bridge
from rob_box_dialog_host.command_bridge import CommandModeLLM
from rob_box_llm.provider import LLMMessage, LLMResponse, ProviderCapabilities, ToolCall
from rob_box_llm.providers.fake import FakeLLMProvider

HEARD = "робот зачитай битбокс"
CLIP = {"tool": kn.CHIMERA_TOOL, "args": {"action": "call", "creature": "битбокс", "call": "быстрый"}}
#: Первый ответ модели в обоих живых ходах: слова рядом с клипом.
ANNOUNCED = {"speech": "Сейчас будет битбокс, держись!", "actions": [CLIP]}


def _snap() -> SessionSnapshot:
    return SessionSnapshot(agent="personality", session_id="t", epoch=0, started_at=0.0, owners=OWNERS)


class _Model:
    """«Модель» живого хода: на каждый вызов отвечает словами вместе с клипом."""

    def __init__(self) -> None:
        self.calls = 0

    async def __call__(self, msgs, tools, settings) -> LLMResponse:
        self.calls += 1
        return LLMResponse(content="", tool_calls=(ToolCall("c1", kn.COMMAND_TOOL, ANNOUNCED),),
                           finish_reason="tool_calls")


def _ask(model: _Model):
    """Один запрос хода через мост в форме хода «зачитай битбокс»: ответ и строки лога моста."""
    log: list = []
    form = command_form(_Turn("t1", 0, HEARD, VOICE, deadline=None), _snap(), sing="")
    assert form.sing_form is kn.SING_FORMS["beatbox"]
    offered = [tool.name for tool in form_tools(available_tools(_snap(), text=HEARD), form, "personality", OWNERS)]
    inner = FakeLLMProvider(on_complete=model, name="deepseek",
                            capabilities=ProviderCapabilities(tools=True, tool_choice=True))
    bridge = CommandModeLLM(inner, log=log.append, owners=OWNERS)
    messages = [LLMMessage(role="system", content="Ты робот."), LLMMessage(role="user", content=HEARD)]
    with cm.turn_form(form):
        response = asyncio.run(bridge.complete(messages, tools=command_bridge._schemas(offered)))
    return response.command, log


def test_the_clip_with_words_beside_it_is_taken_on_the_first_model_call():
    model = _Model()
    command, log = _ask(model)
    assert model.calls == 1, log
    assert isinstance(command, Command) and command.speech is None
    assert [(a.tool, dict(a.args)) for a in command.actions] == [(CLIP["tool"], CLIP["args"])]
    assert not [line for line in log if "retry=" in line], log
    assert [line for line in log if "fields_dropped" in line and "speech" in line], log  # отброшенное поле видно в логе


def test_without_the_fix_the_same_answer_costs_a_second_model_call(monkeypatch):
    """Откат правки: та же команда — нарушение ``speech_with_actions`` и повтор, как на роботе 12.12."""
    monkeypatch.setattr(cm, "_drop_speech_beside_clip", lambda cmd, form: cmd)
    model = _Model()
    _command, log = _ask(model)
    assert model.calls >= 2
    assert [line for line in log if kn.VIOLATION_SPEECH_WITH_ACTIONS in line], log
