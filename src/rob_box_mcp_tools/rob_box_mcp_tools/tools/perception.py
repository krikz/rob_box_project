#!/usr/bin/env python3
"""
perception.py - Инструменты для запроса данных восприятия

Инструменты:
- GetPerceptionContextTool: Получить текущий контекст восприятия
- GetBatteryLevelTool: Получить уровень заряда батареи
"""

from typing import Callable, List, Optional
import time

from rob_box_core.battery import minutes_left, on_charger, voltage_to_percent

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType
from .face_notes import with_face_notes

#: Агрегатор шлёт контекст 2 раза в секунду. Снимок старше этого - восприятие молчит (issue #4352).
CONTEXT_STALE_S = 5.0
#: Фраза тула, когда в контексте нет фразы о кадре (поле ``vision_context`` пустое).
NO_VIEW_PHRASE = "Не знаю, что в кадре: данных камеры нет."


def view_phrase(context: dict) -> str:
    """Фраза тула о кадре (ADR-0148: фразу строит код) - готовая фраза ``vision_context`` предложением.

    Её говорит ядро, когда ответ модели по данным не прошёл проверку и после повтора (``turn.query_fallback`` →
    ``MCPToolResult.message``). Стенд HIL 17.12.2026 14:28Z: модель после запроса пообещала подъезд без тула
    (``done_claim``), и робот сказал вслух служебное «Контекст восприятия получен» вместо того, что видит.
    """
    view = " ".join(str(context.get("vision_context") or "").split()).rstrip(".")
    if not view:
        return NO_VIEW_PHRASE
    return f"{view[0].upper()}{view[1:]}."


#: Ниже этого остатка робот сам советует зарядку, %.
BATTERY_LOW_PCT = 20.0


def battery_phrase(volts: float) -> str:
    """Фраза тула о заряде. На проводе остатка в ней нет: вольты там говорят о зарядном устройстве, а не о батарее
    (27.12.2026 после полного разряда шина сразу показала 40,7 В)."""
    percent = voltage_to_percent(volts)
    if on_charger(volts):
        return "Стою на зарядке, батарея заряжена." if percent >= 100.0 else "Стою на зарядке, ещё заряжаюсь."
    advice = ", пора на зарядку" if percent < BATTERY_LOW_PCT else ""
    return f"Заряд {percent:.0f} %: стоя хватит минут на {minutes_left(volts):.0f}{advice}."


class GetPerceptionContextTool(MCPTool):
    """Инструмент для получения контекста восприятия."""

    def __init__(self, node, clock: Callable[[], float] = time.monotonic):
        super().__init__(node)
        # Кэш последнего контекста (будет обновляться из подписки)
        self.last_context: Optional[dict] = None
        self._clock = clock
        self._received_at: Optional[float] = None

    @property
    def name(self) -> str:
        return "get_perception_context"

    @property
    def description(self) -> str:
        # Честное описание (issue #2532): что реально лежит в контексте,
        # задаётся PROJECTED_FIELDS в perception_projection.py. Зрительные
        # события (vision_events_json) входят туда с PR #2583 — stub-детекции
        # отсекает продюсер. Про камеру сказано первым: без этого на «что ты
        # видишь» модель не находила тул и отвечала из головы (16.09.2026). faces: ТАРС 16.12.2026 19:31Z на «кто в
        # кадре?» сказал «лицо незнакомое, в базе его нет — id 5c736427», а запись была (3 встречи), только без имени:
        # «name=null — не узнан» читалось как «нет в базе». Температуры и сводки недавних событий в данных нет (#6298):
        # первая всегда 0.0, вторая несла неадресованные реплики.
        return (
            "Что робот сейчас видит камерой и чувствует. vision_context — готовая фраза о кадре "
            "(лица с именем, если узнаны, силуэты, метки AprilTag; «нет данных», если данных нет) — "
            "говори о кадре только по ней. faces — лица в кадре: id — запись в базе лиц (null — записи нет), "
            "name — её имя (null — запись есть, но без имени: лицо в базе, просто не названо); лицо в кадре — "
            "не обязательно тот, кто с тобой говорит: кто говорит — раздел speaker хода; notes — что ты раньше "
            "записал об этом человеке (memory_save с about), свежее первым. Ещё: "
            "время суток, заряд батареи, движение (is_moving), здоровье системы, "
            "режим картографирования. Вызывай на «что ты видишь», "
            "«кто перед тобой», «видишь меня»."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return []

    @property
    def execution_type(self) -> ToolExecutionType:
        """Get perception context - MEDIUM операция (кэшированные данные, но может потребовать запросов)."""
        return ToolExecutionType.MEDIUM

    def execute(self) -> MCPToolResult:
        """Получить контекст восприятия."""
        self.log_info("Запрос контекста восприятия")

        if self.last_context is None:
            return MCPToolResult(
                success=False, error="Контекст восприятия недоступен", message="Данные восприятия ещё не получены"
            )

        age = self._clock() - self._received_at
        if age > CONTEXT_STALE_S:
            # Старый снимок не выдаём за «сейчас»: кадр и метки обнуляются честной фразой.
            data = dict(self.last_context, faces=[], apriltag_ids=[], perception_age_s=round(age, 1))
            data["vision_context"] = f"камера: нет данных (восприятие молчит {age:.0f} с)"
            return MCPToolResult(success=True, data=data, message=view_phrase(data))

        # Канал «дела -> лицо»: у лица в кадре - последние записанные о нём факты (``face_notes``).
        data = with_face_notes(self.last_context, getattr(self.node, "voice_memory", None))
        return MCPToolResult(success=True, data=data, message=view_phrase(data))

    def update_context(self, context: dict):
        """Обновить кэш контекста (вызывается из MCP сервера при получении данных)."""
        self.last_context = context
        self._received_at = self._clock()


class GetBatteryLevelTool(MCPTool):
    """Инструмент для получения уровня заряда батареи."""

    def __init__(self, node):
        super().__init__(node)
        self.volts: Optional[float] = None

    @property
    def name(self) -> str:
        return "get_battery_level"

    @property
    def description(self) -> str:
        return "Получить текущий уровень заряда батареи робота в процентах."

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return []

    @property
    def execution_type(self) -> ToolExecutionType:
        """Get battery level - FAST операция (кэшированные данные)."""
        return ToolExecutionType.FAST

    def execute(self) -> MCPToolResult:
        """Сколько заряда осталось и на сколько минут его хватит; на проводе - что робот заряжается."""
        self.log_info("Запрос уровня батареи")

        percent = voltage_to_percent(self.volts)
        if percent is None:
            return MCPToolResult(success=False, error="Данные о батарее недоступны")
        # Ключи с «battery»: по ним ядро сверяет слова робота о заряде (knowledge.STATE_CLAIMS).
        data = {"battery_charging": on_charger(self.volts), "warning": percent < BATTERY_LOW_PCT}
        if not data["battery_charging"]:
            data.update(battery_level=round(percent), minutes_left_standing=round(minutes_left(self.volts)))
        return MCPToolResult(success=True, data=data, message=battery_phrase(self.volts))

    def update_battery(self, volts: float):
        """Свежее напряжение шины (вызывается из MCP сервера); ноль - данных нет."""
        self.volts = volts
