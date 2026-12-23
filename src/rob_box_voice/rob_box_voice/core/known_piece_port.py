"""Порт «знает ли робот такую пьесу» хода v2: вопрос процесса диалога к процессу музыки (#3609).

Спрашивает хост пути пения (``rob_box_mcp_tools.engine.sing_route``) до модели и из потока исполнителя: петля ноды
свободна, ждать ответа можно. Отвечает ``request_music(intent=known)`` — библиотеки музыки открыты в его процессе.
Срок вышел, тула нет или он отказал — «не знает»: пьесу по словам человека выберет модель, как раньше.
"""

from __future__ import annotations

import asyncio
from typing import Any

from rob_box_dialog.knowledge import KNOWN_INTENT
from rob_box_llm.provider import ToolCall

from rob_box_voice.core.plan_tools import BACKING_TOOL

#: Столько ждём ответа, с. На роботе поиск кандидатов занимал 0,1–0,67 с (заказы 17–23.12); опоздавший поиск не
#: пропадает: его помнит процесс музыки, и заказ модели возьмёт готовое.
KNOWN_WAIT_S = 1.5


def robot_knows(node: Any, text: str) -> bool:
    """Назвала ли реплика ``text`` пьесу, которую робот знает. ``node`` — нода диалога: её исполнитель тулов и петля."""
    question = ToolCall(id="known-piece", name=BACKING_TOOL, arguments={"intent": KNOWN_INTENT, "text": text})
    asked = asyncio.run_coroutine_threadsafe(node._tool_executor.execute_owned(question), node._loop)
    try:
        answer = asked.result(KNOWN_WAIT_S)
    except Exception as exc:  # noqa: BLE001 — срок или сбой транспорта ход не роняет: пьесу выберет модель
        asked.cancel()
        node.get_logger().warning(f"⚠️ [named] знает ли робот пьесу, не спросилось: {type(exc).__name__}: {exc}")
        return False
    return bool((answer.data or {}).get("known"))


__all__ = ["KNOWN_WAIT_S", "robot_knows"]
