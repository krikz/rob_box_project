#!/usr/bin/env python3
"""personality_task.py - задание личности от ТАРС (#5917, слово владельца 15.12.2026).

Оператор далеко от робота и говорит только с ТАРС: «Тарс, выдай задание личности, чтобы она проехала пять кабинетов и в
каждом пошутила свежей шуткой». ТАРС пишет подробное задание, личность сама строит план (поездки по точкам, что говорить
на остановках, звуки, музыка) и выполняет его.

Без ``confirm`` тул ничего не шлёт: отказ-вопрос :data:`NEEDS_CONFIRMATION` с черновиком в данных (``question`` - что
спросить оператора, ``task`` - полный текст для экрана ТАРС 2). «Да, отправляй» исполняет код тем же вызовом с
``confirm`` (``rob_box_dialog.tool_ask``, вопрос тула в ``knowledge.TOOL_QUESTIONS``), а не модель; ``confirm`` от модели
ядро снимает, кроме реплики оператора со словами «сразу отправь» (``ToolQuestion.direct``).

Отправка - реплика ``Utterance{source=operator}`` в :data:`TOPIC`: личность берёт её без слова вызова и мимо удержания
оператора (``rob_box_dialog.address.decide``) - так же, как кнопку меню Telegram. Публикация синхронная, отдельного
владельца со своим событием нет; фразу «Отправил …» строит код по факту (поле ``summary``).
"""

import re
import time
from typing import Any, Callable, Dict, List, Optional

from rob_box_music.track_brief import plural

from ..base import MCPTool, MCPToolParameter, MCPToolResult, shared_publisher

TOPIC = "/voice/stt/utterance"
#: Отказы (машинные ключи; фразы - ``phrases/ru.yaml`` ядра, ``local.rejected.<ключ>``).
NEEDS_CONFIRMATION = "needs_task_confirmation"
TASK_EMPTY = "task_empty"
PUBLISH_FAILED = "task_publish_failed"
#: Так личность видит, откуда текст: задание оператора, а не реплика человека рядом.
PREFIX = "Задание от оператора: "
#: Задание длиннее - обрезается (знаков): личности хватит, срез хода не раздувается. 3000 - сценарий с ролью (кто, манера,
#: фразы дословно), шагами, звуками и эффектами лица (слово владельца 16.12.2026: «кот Бегемот ходит по этажу»); 2000 не
#: хватало на роль и шаги вместе.
TASK_MAX = 3000
#: Сколько знаков задания в вопросе оператору (звучит в шлеме); полный текст - в ``task`` для экрана.
PREVIEW_MAX = 140
#: Уточнение к уже отправленному заданию (``amend``). Стенд 16.12.2026 15:28-15:46Z: пять «да, отправляй» за сеанс -
#: каждая правка оператора («напиши ему подробнее», «пусть похвастается хвостом») была новым черновиком целиком и новым
#: подтверждением; владелец 15:59Z: «ТАРС редактирует черновик или каждый раз заново его пересоздаёт?». Короткое
#: уточнение к заданию, что уже у личности, уходит сразу, без вопроса: не длиннее :data:`AMEND_MAX` и не позже
#: :data:`AMEND_WINDOW_S` после отправки задания. Иначе - обычный черновик с вопросом «Отправляю?» (новое задание).
AMEND_PREFIX = "Уточнение к заданию от оператора: "
AMEND_MAX = 600
AMEND_WINDOW_S = 1800.0
_SPACES = re.compile(r"[ \t]+")


def task_text(task: Any) -> str:
    """Задание одной строкой абзацев: пробелы схлопнуты, пустые строки убраны, не длиннее :data:`TASK_MAX`."""
    lines = [_SPACES.sub(" ", line).strip() for line in str(task or "").splitlines()]
    text = "\n".join(line for line in lines if line)
    return text if len(text) <= TASK_MAX else text[: TASK_MAX - 1].rstrip() + "…"


def preview(text: str) -> str:
    """Начало задания для вопроса оператору: одна строка, не длиннее :data:`PREVIEW_MAX`."""
    flat = " ".join(text.split())
    return flat if len(flat) <= PREVIEW_MAX else flat[: PREVIEW_MAX - 1].rstrip() + "…"


def question_text(text: str) -> str:
    """Вопрос оператору одной строкой; ответ - «да, отправляй» (``knowledge.TOOL_QUESTIONS`` ядра)."""
    return f"Отправляю личности задание: «{preview(text)}»? Скажи «да, отправляй»."


def sent_text(text: str) -> str:
    """Фраза оператору по факту отправки; число согласовано - «71 знак», «72 знака», «75 знаков» (звучит в шлеме,
    живой ход 16.12.2026 08:40Z: «Отправил личности задание (71 знаков).»)."""
    chars = len(text)
    return f"Отправил личности задание ({chars} {plural(chars, 'знак', 'знака', 'знаков')})."


def amend_sent_text(text: str) -> str:
    """Фраза оператору по факту отправки уточнения (звучит в шлеме)."""
    chars = len(text)
    return f"Отправил личности уточнение к заданию ({chars} {plural(chars, 'знак', 'знака', 'знаков')})."


def _flag(value: Any) -> bool:
    return value is True or value == "true"


def _rejected(reason: str, summary: str, **data: Any) -> MCPToolResult:
    payload: Dict[str, Any] = {"status": "rejected", "reason": reason, "summary": summary, **data}
    return MCPToolResult(success=False, error=reason, message=summary, data=payload)


class PersonalityTaskTool(MCPTool):
    """Поставить личности задание от оператора (ТАРС-только, срез ``operator.speech``)."""

    def __init__(self, node: Any = None, clock: Callable[[], float] = time.monotonic) -> None:
        super().__init__(node)
        self._publisher = None
        self._clock = clock
        #: Когда ушло последнее задание целиком (часы ``clock``); ``None`` - ещё не уходило: уточнять нечего.
        self._sent_at: Optional[float] = None

    @property
    def name(self) -> str:
        return "personality_task"

    @property
    def llm_visible(self) -> bool:
        return False  # личность заданий себе не ставит; оператор видит тул через срез operator.speech

    @property
    def telegram_visible(self) -> bool:
        # Чат Telegram 17.12 15:40-15:44Z: владелец восемь раз просил агента чата «передай это личности», канала не
        # было, и агент соврал «Передаю дословно». Задание личности из чата - тот же тул с тем же «Отправляю?»
        # (срез ``telegram`` в slice_policy.yaml)
        return True

    @property
    def slice(self) -> str:
        return "operator.speech"

    @property
    def description(self) -> str:
        return (
            "Поставить задание личности робота: личность сама построит план и выполнит его у людей рядом с роботом - "
            "поездки по точкам по порядку, что сказать или сделать на каждой остановке, шутки, продажи, музыка, звуки, "
            "битбокс, роль персонажа. Звать на «выдай / поставь задание личности», «давай обсудим задание для "
            "личности», «пусть личность станет …». Исполняет задание личность - отдельный агент со своим именем и "
            "голосом: реплики для людей пиши от её лица (нужно представиться - пусть назовёт своё имя), своё имя и "
            "свою роль оператора ей не вкладывай. Пока задание обсуждается, сам ничего не включай - ни музыки, ни "
            "анимаций, ни say: всё это сделает личность по заданию. Не ленись: задание - готовый сценарий, личность "
            "не переспросит. Просят персонажа или тему (например, «стань котом Бегемотом») - сначала найди материал "
            "(search_web: кто это, как говорит, характерные фразы, повадки) и вставь найденное прямо в текст. Пиши по "
            "разделам. РОЛЬ: кем стать, манера речи, характерные фразы дословно, поведение, как обращаться к людям. "
            "ШАГИ по порядку: куда ехать (только точки маршрута робота из list_waypoints: чужое название личность не "
            "найдёт и остановится), что сказать и показать на каждой остановке ПО ПРИЕЗДЕ, а не в анонсе до поездки "
            "(шутки и факты - прямо в тексте), какую "
            "анимацию и эффекты лица включить (имена из play_animation: эмоция, глаза, рот, цвет, фон, эффект), какой "
            "звук или музыку (стиль, тема), ждать ли ответа людей. РЕАКЦИИ: что делать, если подошли, спросили, "
            "попросили сфотографироваться, сказали «стоп». КОНЕЦ: когда и как закончить. Без confirm тул только "
            "показывает черновик оператору на экране и спрашивает «Отправляю?»; правки черновика до отправки - новый "
            "вызов с исправленным заданием целиком. Задание уже у личности, а оператор его уточняет («пусть ещё и "
            "споёт», «добавь про хвост», «напиши ему подробнее, что делать») - amend=true и в task только само "
            "уточнение (до 600 знаков): уйдёт сразу, без вопроса. Фразу «Отправил …» говорит код по факту: не пиши "
            "«отправил» сам."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="task",
                type="string",
                required=True,
                description="Задание личности целиком - сценарий по разделам РОЛЬ, ШАГИ, РЕАКЦИИ, КОНЕЦ (до 3000 знаков), "
                "по-русски, от второго лица («проедь…, на каждой остановке…»); реплики для людей - от лица личности "
                "или её роли, без твоего имени.",
            ),
            MCPToolParameter(
                name="confirm",
                type="boolean",
                required=False,
                default=False,
                description="true - только после того, как оператор ответил «да» на вопрос «Отправляю личности "
                "задание …?» (его задаёт сам тул ответом needs_task_confirmation).",
            ),
            MCPToolParameter(
                name="amend",
                type="boolean",
                required=False,
                default=False,
                description="true - task это короткое уточнение к заданию, которое личность уже получила (до 600 "
                "знаков): уходит сразу, без вопроса. Задания ещё не было или уточнение длинное - тул покажет черновик "
                "и спросит, как обычно.",
            ),
        ]

    def execute(self, task: Any, confirm: Any = False, amend: Any = False, **_: Any) -> MCPToolResult:
        text = task_text(task)
        if not text:
            return _rejected(TASK_EMPTY, "Задание пустое — личности нечего отправить.")
        if _flag(amend) and self._amendable(text):
            return self._send(text, AMEND_PREFIX, amend_sent_text(text), amend=True)
        if not _flag(confirm):
            question = question_text(text)
            return _rejected(NEEDS_CONFIRMATION, question, question=question, task=text, chars=len(text),
                             outcome="asked")
        return self._send(text, PREFIX, sent_text(text))

    def _amendable(self, text: str) -> bool:
        """Уточнение уходит без вопроса: задание уже ушло не раньше :data:`AMEND_WINDOW_S` и уточнение короткое."""
        recent = self._sent_at is not None and self._clock() - self._sent_at <= AMEND_WINDOW_S
        return recent and len(text) <= AMEND_MAX

    def _send(self, text: str, prefix: str, summary: str, amend: bool = False) -> MCPToolResult:
        try:
            self._publish(prefix + text)
        except Exception as exc:  # noqa: BLE001 — сбой транспорта: честный отказ, а не падение тула
            self.log_info(f"personality_task: не отправлено: {exc!r}")
            return _rejected(PUBLISH_FAILED, "Не отправил задание личности: сбой связи с диалогом.")
        if not amend:
            self._sent_at = self._clock()
        self.log_info(f"personality_task: отправлено {'уточнение ' if amend else ''}{len(text)} знаков")
        return MCPToolResult(success=True, message=summary,
                             data={"status": "done", "summary": summary, "chars": len(text), "task": text,
                                   "amend": amend})

    def _publish(self, text: str) -> None:
        from rob_box_dialog_msgs.msg import Utterance  # noqa: PLC0415 — ROS-сообщение лениво: тест без ROS

        if self._publisher is None:
            self._publisher = shared_publisher(self.node, Utterance, TOPIC, 10)
        msg = Utterance()
        msg.text = text
        msg.source = Utterance.SOURCE_OPERATOR
        msg.provider = "tars"
        self._publisher.publish(msg)


__all__ = ["AMEND_MAX", "AMEND_PREFIX", "AMEND_WINDOW_S", "NEEDS_CONFIRMATION", "PREFIX", "PREVIEW_MAX", "PUBLISH_FAILED",
           "PersonalityTaskTool", "TASK_EMPTY", "TASK_MAX", "TOPIC", "amend_sent_text", "preview", "question_text",
           "sent_text", "task_text"]
