#!/usr/bin/env python3
"""read_text.py - тул ``read_text``: «что тут написано?» - надписи перед роботом дословно (#7302).

Владелец 26.12.2026 (Telegram, 20:21Z) на «робот читает таблички»: «да, это должно быть как-то в контексте ну или в
карте где такое было написано». Читает узел на Vision (``rob_box_perception.observe_node``: там камера и клиент
облачной визуальной модели), тул просит и ждёт: запрос ``/perception/read/request``, итог ``/perception/read/result``.
Прочитанное - данные модели хода и остаётся в разговоре: спросить «а что там было написано?» можно и потом.
"""

from __future__ import annotations

import uuid
from typing import Any, Callable, Dict, List, Optional

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType
from .observe import REASON_NO_ANSWER, ResultBox, listener, sender

REQUEST_TOPIC = "/perception/read/request"
RESULT_TOPIC = "/perception/read/result"
#: Сколько ждём итог, с: первый кадр (до 5), выбор резкого (1), модель (срок 20) и сеть между платами.
RESULT_WAIT_S = 32.0

#: Отказ узла - словами для человека; причина - в данных.
REFUSALS = {
    "camera_silent": "Не могу прочитать: камера молчит",
    "vlm_unavailable": "Не могу прочитать: визуальная модель не настроена",
    "vlm_budget": "Не могу прочитать: на этот час хватит, потолок запросов к визуальной модели",
    "vlm_failed": "Не могу прочитать: визуальная модель не ответила",
    "busy": "Не могу прочитать: камера занята наблюдением",
    "privacy_mode": "Не могу прочитать: в режиме приватности кадры в облако не уходят",
    REASON_NO_ANSWER: "Не могу прочитать: зрение не ответило",
}
REFUSAL_OTHER = "Не получилось прочитать"
NOTHING_WRITTEN = "Надписей перед роботом не видно"
#: Знак узла вместо буквы, которую он не разобрал.
UNREAD = "?"
PARTLY_READ = f"«{UNREAD}» — неразобранные буквы: скажи, что прочёл не всё"
#: Облако не ответило, и робот прочёл сам (``local_read``): крупное - так же верно, мелкого он не видит.
READ_ITSELF = "Прочёл сам, без облака: мелкие буквы так не видны"


def told(texts: List[Dict[str, str]], itself: bool) -> str:
    """Надписи словами для модели хода; ``itself`` - робот прочёл их без облака."""
    read = "; ".join(f"«{row['text']}»" + (f" ({row['place']})" if row["place"] else "") for row in texts)
    notes = [PARTLY_READ] if any(UNREAD in row["text"] for row in texts) else []
    notes += [READ_ITSELF] if itself else []
    return ". ".join([f"Написано: {read}" if read else NOTHING_WRITTEN, *notes])


class ReadTextTool(MCPTool):
    """Прочитать надписи перед роботом."""

    event_source = "topic:/perception/read/result"

    def __init__(self, node: Any, publish: Any = None) -> None:
        super().__init__(node)
        self._box = ResultBox()
        self._publish = publish if publish is not None else self._ros_channel(node)

    def _ros_channel(self, node: Any) -> Callable[[Dict[str, Any]], None]:
        """Издатель запроса и подписка на итог - постоянные, как у ``observe``."""
        from std_msgs.msg import String  # noqa: PLC0415 - ROS-типы только в рантайме ноды

        node.create_subscription(String, RESULT_TOPIC, listener(self._box), 10)
        return sender(node.create_publisher(String, REQUEST_TOPIC, 10))

    @property
    def name(self) -> str:
        return "read_text"

    @property
    def description(self) -> str:
        return (
            "Прочитать надписи перед роботом: табличку на двери, вывеску, ценник, лист бумаги, подпись на коробке, "
            "экран. Для «что тут написано?», «прочитай табличку», «какой это кабинет?». Возвращает texts - дословный "
            "текст каждой надписи и на чём она: повторяй его слово в слово, без догадок. Список пуст - надписей не "
            "видно: попроси поднести поближе или повернуть робота. Буквы в три сантиметра видны метров с двух-трёх. Не "
            "для стихов, сказок и рэпа - их ты сочиняешь сам."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="what",
                type="string",
                description="Что прочитать, словами человека: «табличка на двери», «синяя коробка»; пусто - всё.",
                required=False,
                default="",
            ),
        ]

    @property
    def slice(self) -> str:
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.LONG

    @property
    def read_only(self) -> bool:
        return True

    @property
    def destructive(self) -> bool:
        return False

    def execute(self, what: str = "") -> MCPToolResult:
        wanted = " ".join((what or "").split())
        self.log_info(f"👁 Читаю: {wanted or 'всё, что видно'}")
        request_id = f"read-{uuid.uuid4().hex[:12]}"
        event = self._box.expect(request_id)
        self._publish({"request_id": request_id, "what": wanted})
        event.wait(RESULT_WAIT_S)
        return self._result(self._box.take(request_id), wanted)

    def _result(self, payload: Optional[Dict[str, Any]], wanted: str) -> MCPToolResult:
        if payload is None:
            self.log_warning(f"👁 итога чтения нет за {RESULT_WAIT_S:.0f} с")
            payload = {"ok": False, "reason": REASON_NO_ANSWER}
        if not payload.get("ok"):
            reason = str(payload.get("reason") or "error")
            return MCPToolResult(
                success=False,
                error=f"Чтение не вышло: {reason}",
                message=REFUSALS.get(reason, REFUSAL_OTHER),
                data={"what": wanted, "reason": reason},
            )
        texts = [
            {"text": str(row.get("text") or ""), "place": str(row.get("place") or "")}
            for row in payload.get("texts") or []
            if isinstance(row, dict) and row.get("text")
        ]
        self.log_info(f"👁 прочитано надписей: {len(texts)}")
        return MCPToolResult(
            success=True,
            message=told(texts, bool(payload.get("own"))),
            data={"what": wanted, "texts": texts, "id": payload.get("id")},
        )
