#!/usr/bin/env python3
"""power.py - «робот, выключайся»: робот встаёт, прощается и гасит свои платы чисто (#5396).

Гасит не этот процесс. Тул просит агента здоровья своей платы (``docker/common/scripts/health/board_power.py``),
агент передаёт просьбу остальным, а на хосте каждой платы её исполняет юнит. Есть у робота плата питания - потом
она снимет и питание. Порядок целиком - ``docs/runbooks/power-off.md``.

Включить робота потом можно только кнопкой. Поэтому без ``confirm`` тул лишь спрашивает (:data:`NEEDS_CONFIRMATION`),
«да» исполняет код ядра тем же вызовом с ``confirm`` (``knowledge.TOOL_QUESTIONS``), а ``confirm`` от модели ядро
снимает. Тул есть только у голоса: чат Telegram и ТАРС бывают далеко от робота, и включить его им нечем.
"""

import json
import threading
import urllib.error
import urllib.request
from typing import Any, Callable, Dict, List, Optional, Tuple

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType

#: Агент здоровья этой платы: сеть у контейнеров робота - хоста.
AGENT_URL = "http://127.0.0.1:9108/power_off"
#: Столько ждём агента: молчащую плату он ждёт полторы секунды, диалог ждёт тул три.
AGENT_TIMEOUT_S = 2.5
#: Через столько гаснут платы: успеть сказать :data:`BYE`. Плата с голосом гаснет ещё на четыре секунды позже.
AFTER_S = 12.0
#: Причина в журналах плат.
WHO_ASKED = "попросил человек, голосом"
#: Отказы (машинные ключи; фразы - ``phrases/ru.yaml`` ядра, ``local.rejected.<ключ>``).
NEEDS_CONFIRMATION = "needs_power_confirmation"
POWER_OFF_FAILED = "power_off_failed"

QUESTION = "Выключиться совсем? Потом меня включит только кнопка питания. Скажи «да» — выключусь."
BYE = "Выключаюсь. Через минуту можно нажать кнопку питания. До встречи!"
#: То же, когда питание робот снимет сам. Кнопка при этом остаётся нажатой: ей нужно два нажатия.
BYE_CUT = "Выключаюсь, питание сниму сам. Чтобы включить меня, отожми кнопку и нажми снова. До встречи!"
#: Почему не гаснет: причина отказа агента -> слова человеку.
REFUSALS = {"hil": "Не выключаюсь: на мне идёт проверка на стенде."}
AGENT_SILENT = "Сам выключиться не могу: платы меня не слышат. Выключи меня кнопкой."
#: Платы словами: какая осталась включённой.
BOARDS = {"main": "главная плата", "vision": "плата зрения", "sound": "плата голоса"}


def bye_text(silent: List[str], cut: bool = False) -> str:
    """Прощание; плата не ответила - честно: её погасит только кнопка. ``cut`` - питание снимет сам робот."""
    if not silent:
        return BYE_CUT if cut else BYE
    names = " и ".join(BOARDS.get(name, name) for name in silent)
    verb = "не отвечает, её" if len(silent) == 1 else "не отвечают, их"
    return f"Выключаюсь, но {names} {verb} погасит только кнопка питания. Нажми её через минуту. До встречи!"


def ask_agent(ask: Dict[str, Any], url: str = AGENT_URL) -> Tuple[int, Dict[str, Any]]:
    """Просьба агенту: код и тело ответа. Агента нет или ответил не JSON - код 0."""
    request = urllib.request.Request(url, data=json.dumps(ask).encode("utf-8"))
    try:
        with urllib.request.urlopen(request, timeout=AGENT_TIMEOUT_S) as reply:
            return reply.status, json.loads(reply.read().decode("utf-8"))
    except urllib.error.HTTPError as error:
        try:
            return error.code, json.loads(error.read().decode("utf-8"))
        except ValueError:
            return error.code, {}
    except (OSError, ValueError):
        return 0, {}


def _rejected(reason: str, summary: str, **data: Any) -> MCPToolResult:
    payload: Dict[str, Any] = {"status": "rejected", "reason": reason, "summary": summary, **data}
    return MCPToolResult(success=False, error=reason, message=summary, data=payload)


class PowerOffTool(MCPTool):
    """Погасить робота целиком по просьбе человека рядом."""

    #: Отвечает агент здоровья этой же платы, его ответ и есть результат вызова.
    event_source = "inproc:health_agent"

    def __init__(
        self,
        node: Any = None,
        stop: Optional[Callable[[], Any]] = None,
        ask: Callable[[Dict[str, Any]], Tuple[int, Dict[str, Any]]] = ask_agent,
    ) -> None:
        """``stop`` - остановка движения (``StopNavigationTool.execute``): робот не должен погаснуть на ходу."""
        super().__init__(node)
        self._stop = stop
        self._ask = ask

    @property
    def name(self) -> str:
        return "power_off"

    @property
    def slice(self) -> str:
        return "voice"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.FAST

    @property
    def description(self) -> str:
        return (
            "Выключить робота целиком: он остановится, попрощается и погасит свои платы. Обратно его включит только "
            "человек кнопкой питания. Для «выключайся», «отключись», «выключи себя», «заверши работу» - когда просят о "
            "самом роботе, а не о музыке, звуке или свете. Без confirm тул только спрашивает «Выключиться совсем?». "
            "Фразу «Выключаюсь» говорит код по факту: не пиши её сам."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="confirm",
                type="boolean",
                required=False,
                default=False,
                description="true - только после того, как человек ответил «да» на вопрос «Выключиться совсем?» (его "
                "задаёт сам тул ответом needs_power_confirmation).",
            )
        ]

    def execute(self, confirm: Any = False, **_: Any) -> MCPToolResult:
        if confirm is not True and confirm != "true":
            return _rejected(NEEDS_CONFIRMATION, QUESTION, question=QUESTION, outcome="asked")
        status, answer = self._ask({"reason": WHO_ASKED, "after_s": AFTER_S})
        if status != 200:
            refusal = str(answer.get("refuse") or "")
            self.log_info(f"power_off: агент отказал: код {status}, {refusal or answer or 'не отвечает'}")
            return _rejected(POWER_OFF_FAILED, REFUSALS.get(refusal, AGENT_SILENT), refuse=refusal)
        if self._stop is not None:  # в своём потоке: прощание не ждёт ответа Nav2
            threading.Thread(target=self._stop, name="power-off-stop", daemon=True).start()
        silent = [str(name) for name in answer.get("silent") or []]
        cut = bool(answer.get("cut"))
        summary = bye_text(silent, cut)
        self.log_info(f"power_off: платы гаснут через {AFTER_S:g} с: {answer}")
        return MCPToolResult(
            success=True,
            message=summary,
            data={
                "status": "done",
                "summary": summary,
                "off": answer.get("off") or [],
                "silent": silent,
                "cut": cut,
            },
        )


__all__ = ["AFTER_S", "AGENT_SILENT", "AGENT_URL", "BYE", "BYE_CUT", "NEEDS_CONFIRMATION", "POWER_OFF_FAILED",
           "PowerOffTool", "QUESTION", "REFUSALS", "ask_agent", "bye_text"]
