#!/usr/bin/env python3
"""observe.py - тул ``observe``: «понаблюдай» - ответ на вопрос по серии кадров (#6158).

Слово владельца 17.12.2026 (ТГ 19:06-19:29Z): «курит ли он» одним кадром не понять - нужна серия кадров, вырезка по
рамке с запасом, визуальная модель с вопросом, ролик наблюдения файлом. Наблюдает узел ``observe_node`` на Vision
(``rob_box_perception.observe_node``): там камера, рамки детектора и клиент облачной vision-LLM. Тул только просит и
ждёт итог: запрос ``/perception/observe/request``, итог ``/perception/observe/result`` (JSON с ``request_id``, как
``/mcp/execute``), имя - в id записей лиц через службу ``/perception/people``.

Поля итога (``answer``: ``yes``/``no``/``unclear``, ``evidence``, ``at_s``, ``video``, ``id``) - для фраз ядра
диалога: с ядра 0.7.133 тул знает класс ``query``, обещание «Понаблюдаю.» и группу ``observe`` - личности виден.
"""

from __future__ import annotations

import json
import threading
import uuid
from typing import Any, Callable, Dict, List, Optional

from rob_box_dialog.about_only import about_only

from .. import waypoint_names
from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType
from . import people as people_tools

REQUEST_TOPIC = "/perception/observe/request"
RESULT_TOPIC = "/perception/observe/result"
#: Окно наблюдения по умолчанию и пределы, с (как ``rob_box_perception.observe``).
DEFAULT_SECONDS = 45.0
SECONDS_RANGE = (10.0, 90.0)
#: Сверх окна ждём: первый кадр (5 с), последняя пачка модели (до 20 с), сеть.
RESULT_SLACK_S = 40.0

ANSWER_YES = "yes"
ANSWER_NO = "no"
ANSWER_UNCLEAR = "unclear"
#: Отказы тула до наблюдения (поле ``reason``); отказы узла (камера, модель, лимит, занят, приватность) - его слова.
REASON_UNKNOWN_NAME = "person_unknown"
REASON_PEOPLE_UNAVAILABLE = "people_unavailable"
REASON_NO_ANSWER = "no_answer"

_HINTS = {
    ANSWER_YES: "Да",
    ANSWER_NO: "Нет",
    ANSWER_UNCLEAR: "Не разглядел",
}


def clamp_seconds(value: Any) -> float:
    try:
        seconds = float(value)
    except (TypeError, ValueError):
        return DEFAULT_SECONDS
    if seconds != seconds:
        return DEFAULT_SECONDS
    return min(SECONDS_RANGE[1], max(SECONDS_RANGE[0], seconds))


class ResultBox:
    """Итоги наблюдений по ``request_id``: колбэк темы кладёт, поток тула ждёт."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._waiting: Dict[str, threading.Event] = {}
        self._results: Dict[str, Dict[str, Any]] = {}

    def expect(self, request_id: str) -> threading.Event:
        event = threading.Event()
        with self._lock:
            self._waiting[request_id] = event
        return event

    def deliver(self, payload: Dict[str, Any]) -> None:
        request_id = str(payload.get("request_id") or "")
        with self._lock:
            event = self._waiting.get(request_id)
            if event is None:
                return
            self._results[request_id] = payload
        event.set()

    def take(self, request_id: str) -> Optional[Dict[str, Any]]:
        with self._lock:
            self._waiting.pop(request_id, None)
            return self._results.pop(request_id, None)


def listener(box: ResultBox) -> Callable[[Any], None]:
    """Колбэк темы итога узла зрения: JSON - в ``box``, чужое - мимо."""

    def on_result(message: Any) -> None:
        try:
            payload = json.loads(message.data)
        except (TypeError, ValueError):
            return
        if isinstance(payload, dict):
            box.deliver(payload)

    return on_result


def sender(publisher: Any) -> Callable[[Dict[str, Any]], None]:
    """Запрос узлу зрения - строкой JSON."""
    from std_msgs.msg import String  # noqa: PLC0415 - ROS-типы только в рантайме ноды

    def publish(request: Dict[str, Any]) -> None:
        message = String()
        message.data = json.dumps(request, ensure_ascii=False)
        publisher.publish(message)

    return publish


class ObserveTool(MCPTool):
    """Понаблюдать за человеком или местом перед роботом и ответить на вопрос по серии кадров."""

    event_source = "topic:/perception/observe/result"

    def __init__(self, node: Any, people_call: Optional[people_tools.PeopleCall] = None,
                 publish: Any = None) -> None:
        super().__init__(node)
        self._people = people_call if people_call is not None else people_tools.ros_people_call(node)
        self._box = ResultBox()
        self._publish = publish if publish is not None else self._ros_channel(node)

    def _ros_channel(self, node: Any) -> Callable[[Dict[str, Any]], None]:
        """Издатель запроса и подписка на итог - постоянные: тема редкая, а первый запрос не ждёт discovery."""
        from std_msgs.msg import String  # noqa: PLC0415 - ROS-типы только в рантайме ноды

        node.create_subscription(String, RESULT_TOPIC, listener(self._box), 10)
        return sender(node.create_publisher(String, REQUEST_TOPIC, 10))

    @property
    def name(self) -> str:
        return "observe"

    @property
    def description(self) -> str:
        return (
            "Понаблюдать за человеком или местом перед роботом и ответить на вопрос по увиденному: курит ли человек, "
            "упал ли, открыто ли окно, есть ли мусор. Робот стоит и смотрит до seconds секунд (по умолчанию 45), "
            "серию кадров разбирает визуальная модель, ролик наблюдения сохраняется. who - имя знакомого (смотреть "
            "на него); пусто - ближайший человек или то, что перед роботом. Не для подсчёта людей (это face_group "
            "и детектор) и не когда детектор никого перед роботом не видит."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="question",
                type="string",
                description="Закрытый вопрос по увиденному: «Курит ли человек?», «Лежит ли кто-то на полу?».",
                required=True,
            ),
            MCPToolParameter(
                name="who",
                type="string",
                description="Имя или кличка знакомого в именительном падеже; пусто - ближайший человек или место.",
                required=False,
                default="",
            ),
            # Числа - литералами: каталог тулов строится разбором исходника (tools/gen_tool_catalog.py).
            MCPToolParameter(
                name="seconds",
                type="number",
                description=(
                    "Сколько наблюдать, секунд (по умолчанию 45, от 10 до 90). Не сокращай, если человек не назвал "
                    "время: курят, пьют, звонят не всё время - короче 40 с легко пропустить (стенд: 20 с - «нет»)."
                ),
                required=False,
                default=45.0,
                minimum=10.0,
                maximum=90.0,
            ),
        ]

    @property
    def slice(self) -> str:
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.LONG

    def execute(self, question: str, who: str = "", seconds: float = DEFAULT_SECONDS) -> MCPToolResult:
        question = (question or "").strip()
        said = (who or "").strip()
        window = clamp_seconds(seconds)
        if not question:
            return MCPToolResult(success=False, error="Пустой вопрос", message="О чём понаблюдать?",
                                 data={"reason": "bad_request"})
        ids: List[str] = []
        whom: Dict[str, Any] = {"who": None}
        if said:
            named = self._ids_for(said)
            if isinstance(named, MCPToolResult):
                return named
            said, whom, ids = named
        self.log_info(f"👁 Наблюдаю {window:.0f} с: {question} ({said or 'перед собой'})")
        request_id = f"observe-{uuid.uuid4().hex[:12]}"
        event = self._box.expect(request_id)
        self._publish({"request_id": request_id, "question": question, "ids": ids, "who": said, "seconds": window})
        event.wait(window + RESULT_SLACK_S)
        payload = self._box.take(request_id)
        return self._result(payload, question, whom, window)

    def _ids_for(self, said: str):
        """Имя → ``(подпись, поля данных о человеке, id записей лиц)``; не знаем - отказ. Имени у лица нет, а есть
        кличка - в данных ``who`` пуст, а она под ``about_only``: наблюдает робот того, кто перед ним, и вслух при нём
        кличкой не зовёт (ADR-0164 §4.1)."""
        ok, reason, people = people_tools.all_people(self._people)
        if not ok:
            return MCPToolResult(success=False, error="Служба лиц /perception/people не ответила",
                                 message="Не могу узнать лица: служба лиц молчит",
                                 data={"reason": REASON_PEOPLE_UNAVAILABLE, "owner_reason": reason, "who": said})
        rows = [row for row in people if row.get("id")]
        for field in ("name", "epithet"):
            labels = sorted({str(row[field]) for row in rows if row.get(field)})
            match = waypoint_names.resolve(said, labels)
            if match.name is not None:
                whom = {"who": match.name} if field == "name" else {"who": None, **about_only(match.name)}
                return match.name, whom, [str(row["id"]) for row in rows if row.get(field) == match.name]
        return MCPToolResult(success=False, error="Такого имени нет среди знакомых лиц",
                             message=f"Не знаю человека по имени {said}",
                             data={"reason": REASON_UNKNOWN_NAME, "who": said})

    def _person(self, face_id: Any) -> Dict[str, Any]:
        """За кем наблюдал: ``face_id`` итога → строка списка лиц → id, имя, у безымянного - кличка под ``about_only``;
        не узнан или служба молчит - пусто (итог тот же, без имени). Стенд 18.12 04:15Z: доклад «лицо есть в базе,
        но без имени»."""
        if not face_id:
            return {}
        ok, _reason, people = people_tools.all_people(self._people)
        row = people_tools.person_of_face(people, str(face_id)) if ok else None
        if row is None:
            return {}
        name = row.get("name")
        return {"person_id": row.get("id"), "person_name": name, **({} if name else about_only(row.get("epithet")))}

    def _result(self, payload: Optional[Dict[str, Any]], question: str, whom: Dict[str, Any],
                window: float) -> MCPToolResult:
        base = {"question": question, **whom, "seconds": window}
        if payload is None:
            self.log_warning(f"👁 итога наблюдения нет за {window + RESULT_SLACK_S:.0f} с")
            return MCPToolResult(success=False, error="Узел наблюдения на Vision не ответил",
                                 message="Не получилось понаблюдать: зрение не ответило",
                                 data={**base, "reason": REASON_NO_ANSWER})
        fields = {key: payload.get(key) for key in (
            "answer", "evidence", "at_s", "frames", "batches", "video", "best_jpeg", "dir", "reason", "kinds", "id",
            "mosaic", "face_id", "face_samples",
        )}
        data = {**base, **fields, **self._person(payload.get("face_id"))}
        if not payload.get("ok"):
            reason = str(payload.get("reason") or "error")
            return MCPToolResult(success=False, error=f"Наблюдение не вышло: {reason}",
                                 message="Не получилось понаблюдать", data={**data, "reason": reason})
        answer = str(payload.get("answer") or ANSWER_UNCLEAR)
        evidence = str(payload.get("evidence") or "").strip()
        hint = _HINTS.get(answer, _HINTS[ANSWER_UNCLEAR])
        message = f"{hint}: {evidence}" if evidence else hint
        watched = data.get("person_name")
        if watched:
            message = f"{message.rstrip('. ')}. Наблюдал за: {watched}"
        self.log_info(f"👁 итог: {answer} ({payload.get('at_s')} с) «{evidence}»")
        return MCPToolResult(success=True, message=message, data=data)
