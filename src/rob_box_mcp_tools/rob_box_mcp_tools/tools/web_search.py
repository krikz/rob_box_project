"""web_search.py — тул ``search_web``: поиск в интернете для свежих данных (issues #1101, #4026).

Кого спросить и что считается ответом, решает ядро (``rob_box_core.web_search.WebSearch``), общее с колонкой: погоду — у
Open-Meteo, новости — у лент, курсы — у Банка России, остальное — у DuckDuckGo, а промолчал он — у DeepSeek. Здесь — только
имя, описание и форма ответа. Своего поиска у робота больше нет: 27.12.2026 он отдавал прогнозы двухмесячной давности, а
живые источники получила одна колонка.
"""

from __future__ import annotations

import json
import logging
import threading
from typing import List, Optional

from rob_box_core.web_search import WebSearch

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType


class SearchWebTool(MCPTool):
    """Поиск в интернете. Один на узел: что ответили источники, помнит его ``WebSearch``."""

    def __init__(self, node, search: Optional[WebSearch] = None) -> None:
        super().__init__(node)
        self._search = search or WebSearch(node.get_logger() if node else logging.getLogger(__name__))

    @property
    def name(self) -> str:
        return "search_web"

    @property
    def description(self) -> str:
        return (
            "Поиск в интернете через DuckDuckGo. Возвращает до N сниппетов "
            "(title, text, url). Используй ОБЯЗАТЕЛЬНО для любых вопросов, "
            "требующих свежих данных, которых нет в твоей тренировочной "
            "выборке: "
            "погода («погода в Батайске сегодня»), "
            "новости («что случилось в мире сегодня»), "
            "курсы и цены («курс доллара сейчас», «сколько стоит iPhone 16»), "
            "спорт («счёт матча Спартак-Зенит»), "
            "локальная информация («работает ли метро в Москве»), "
            "факты и даты («когда день города в Ростове»). "
            # issue #1810: the old wording («не для музыкального ресёрча») pushed the
            # music skill away from the one tool that can find a melody it does
            # not know, so it substituted a generic scale instead. Notes and
            # artist style are web search; samples are picked by the arranger.
            "ТАКЖЕ для музыки: ноты незнакомой мелодии («<название> ноты», "
            "«<name> melody notes MIDI») и стиль/темп артиста или группы. "
            "НЕ используй для: личных фактов о собеседнике "
            "(memory_search/memory_context)."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="query",
                type="string",
                description=(
                    "Поисковый запрос на русском или английском. "
                    "Будь конкретным: укажи город, дату, тему."
                ),
                required=True,
            ),
            MCPToolParameter(
                name="max_results",
                type="integer",
                description="Сколько результатов вернуть (1-10, по умолчанию 5).",
                required=False,
            ),
        ]

    @property
    def execution_type(self):
        return ToolExecutionType.FAST

    @property
    def destructive(self) -> bool:
        return False

    def keep_home_forecast(self) -> None:
        """Прогноз дома (``HOME_PLACE``) — заранее, своим потоком: «какая погода» не ждёт сети, даже медленной (#7011)."""
        threading.Thread(target=self._search.keep_home_forecast, name="rbx-home-forecast", daemon=True).start()

    def execute(self, query: str, max_results: int = 5) -> MCPToolResult:
        found = self._search.find(query, max_results)
        return MCPToolResult(success=found.success, data=dict(found.data), error=found.error,
                             message=found.note or json.dumps(found.data, ensure_ascii=False))
