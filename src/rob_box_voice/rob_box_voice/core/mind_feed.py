"""Лента «что в голове у робота» (#5895): события хода ядра → тема ``/dialog/mind`` для экрана мостика.

Источник - события хода ``TurnEngine`` (слот ``events``, тот же, что у e2e-БД): ход начался с реплики (``user``),
вердикт команды модели (``command``), исход действия (``action``), что робот сказал (``speech``), итог хода
(``turn``), вереница - план, шаг, итог (``chain``, ядро 0.7.77). Хост добавляет ``heard`` - фразу, что услышана, но не адресована (бэклог). Одно сообщение на событие,
JSON ``{"v", "t", "agent", "turn", "kind", "text", "data"}``; текст - до :data:`TEXT_MAX` знаков, из данных - только
короткие поля своего вида. На диск лента ничего не пишет (тексты ходов в проде на диск не попадают, ADR-0150 §7.4):
только тема; e2e-БД, если харнесс её открыл, получает события как раньше (:meth:`MindFeed.wrap`).

Цель маршрута (#6270, ядро 0.7.163-0.7.165): у ``chain`` - ``goal`` (``kind``, ``target``, ``item``, ``done``: что,
сколько и сколько сделано) в плане, событии счёта (фаза ``goal``) и итоге, ``handed`` - вереница отдала цель новой
(ход «куда ещё»). ``goal`` - объект: уходит объектом коротких полей (:func:`_short`), а не строкой.

Чистый модуль: публикацию даёт хост (``publish(str)``).
"""

from __future__ import annotations

import json
import time
from typing import Any, Callable, Mapping, Optional, Tuple

TOPIC = "/dialog/mind"
VERSION = 1
#: Сколько знаков текста реплики уходит в событие: экрану хватит, сеть не греем.
TEXT_MAX = 300
#: Вид события ядра → вид в ленте.
KIND = {"user": "user", "command": "command", "action": "action", "speech_requested": "speech", "turn": "turn",
        "chain": "chain"}
#: Агент ядра → подпись в ленте (экран мостика красит по двум значениям: ``personality``, ``tars``).
AGENT = {"operator": "tars"}
#: Статус исхода действия ядра → закрытый набор экрана: начато, сделано, отказ, ошибка.
ACTION_STATUS = {"pending": "start", "done": "ok", "rejected": "rejected"}
ACTION_STATUS_OTHER = "error"
#: Какие поля данных ядра уходят в ленту по виду (остальное - внутреннее: экрану не нужно).
FIELDS = {
    "user": ("source",),
    # perform - вид выступления команды (ядро 0.7.187): song | rap | tale | poem; без выступления поля нет
    "command": ("valid", "reason", "provider", "tools", "perform"),
    # label - имя человека у тулов встречи (ядро 0.7.153, ``turn.action_data``): адресат одиночного поиска на экране;
    # group - счёт гостей у разворота к людям (``face_group``, ядро 0.7.183): {"seen": N, "expected": M}
    "action": ("tool", "status", "reason", "cls", "label", "group"),
    "speech": ("speech_id",),
    "turn": ("stage", "status", "reason", "latency_ms", "llm_calls", "llm_provider", "tokens", "source"),
    "heard": ("reason",),
    # goal, handed - цель маршрута (ядро 0.7.163/0.7.165, #6270): без них мостик не видел ни цели, ни счёта
    "chain": ("phase", "task", "steps", "n", "tool", "place", "status", "statuses", "stopped", "timed_out", "goal",
              "handed"),
}
#: Списки в данных (имена тулов, точки шагов): не длиннее стольких элементов, элемент - до :data:`ITEM_MAX` знаков;
#: объект (цель маршрута) - не больше стольких полей, имя и строковое значение поля - тоже до :data:`ITEM_MAX`.
LIST_MAX = 16
ITEM_MAX = 60


def _scalar(value: Any) -> Any:
    """Значение поля объекта: числа, логика и ``None`` как есть, прочее - строкой до :data:`ITEM_MAX`."""
    if isinstance(value, (bool, int, float)) or value is None:
        return value
    return str(value)[:ITEM_MAX]


def _short(value: Any) -> Any:
    """Поле данных в ленту: числа, логика и ``None`` как есть, список - списком коротких строк (:data:`LIST_MAX`,
    :data:`ITEM_MAX`), объект - объектом коротких полей (:func:`_scalar`), прочее - строкой до :data:`TEXT_MAX`."""
    if isinstance(value, (bool, int, float)) or value is None:
        return value
    if isinstance(value, (list, tuple)):
        return [str(item)[:ITEM_MAX] for item in value[:LIST_MAX]]
    if isinstance(value, Mapping):
        return {str(key)[:ITEM_MAX]: _scalar(item) for key, item in list(value.items())[:LIST_MAX]}
    return str(value)[:TEXT_MAX]


def event(kind: str, turn_id: str, agent: str, text: str, data: Optional[Mapping[str, Any]], now: float) -> str:
    """Сообщение ленты (JSON). ``kind`` - вид ленты (:data:`KIND` значения или ``heard``); агент - подписью
    :data:`AGENT`, статус действия - набором :data:`ACTION_STATUS` (прочее - ``error``)."""
    fields = FIELDS.get(kind, ())
    picked = {key: _short(value) for key, value in dict(data or {}).items() if key in fields}
    if kind == "action" and "status" in picked:
        picked["status"] = ACTION_STATUS.get(str(picked["status"]), ACTION_STATUS_OTHER)
    return json.dumps({"v": VERSION, "t": round(float(now), 3), "agent": AGENT.get(agent, agent), "turn": turn_id,
                       "kind": kind, "text": (text or "")[:TEXT_MAX], "data": picked}, ensure_ascii=False)


class MindFeed:
    """Писатель событий хода для ``TurnEngine(events=...)``: публикует ленту и передаёт событие e2e-БД, если она
    открыта (``inner``). Сбой публикации ход не роняет: ленту можно потерять, ход - нет."""

    def __init__(self, publish: Callable[[str], None], agent: str, clock: Callable[[], float] = time.time,
                 inner: Any = None, log: Optional[Callable[[str], None]] = None, board: Any = None) -> None:
        self._publish = publish
        self._agent = agent
        self._clock = clock
        self.inner = inner
        self._log = log
        self._failed = False
        #: Доска задач (``task_board.TaskBoard``, #5895 часть 2): те же события хода — маршрут и действия в работе.
        self.board = board

    @property
    def path(self) -> str:
        """Путь e2e-БД под лентой (хост пишет его в журнал) или ``off``."""
        return getattr(self.inner, "path", "off") if self.inner is not None else "off"

    def wrap(self, inner: Any) -> "MindFeed":
        """Та же лента поверх нового писателя e2e-БД (``None`` - e2e выключено)."""
        self.inner = inner
        return self

    def write(self, kind: str, *, turn_id: str, epoch: int, agent: str, text: str = "",
              data: Optional[Mapping[str, Any]] = None) -> None:
        """Событие хода ядра: в ленту (известный вид), затем в e2e-БД - её отказ, как раньше, летит наверх."""
        mind_kind = KIND.get(kind)
        if mind_kind is not None:
            self._send(event(mind_kind, turn_id, agent or self._agent, text, data, self._clock()))
        self._feed_board(kind, turn_id, data)
        if self.inner is not None:
            self.inner.write(kind, turn_id=turn_id, epoch=epoch, agent=agent, text=text, data=data)

    def heard(self, text: str, reason: str) -> None:
        """Фраза услышана, но ходу не досталась (бэклог: нет слова вызова и т. п.)."""
        self._send(event("heard", "", self._agent, text, {"reason": reason}, self._clock()))

    def close(self) -> None:
        """Закрыть e2e-БД под лентой (лента живёт дальше)."""
        inner, self.inner = self.inner, None
        if inner is not None:
            inner.close()

    def _feed_board(self, kind: str, turn_id: str, data: Optional[Mapping[str, Any]]) -> None:
        """Событие — доске задач, если она есть; её сбой ход не роняет (как и сбой ленты)."""
        if self.board is None:
            return
        try:
            self.board.feed(kind, turn_id, data)
        except Exception as exc:  # noqa: BLE001 — доска вторична
            if self._log is not None:
                self._log(f"🧠 [mind] доска задач не обновилась: {exc!r}")

    def _send(self, message: str) -> None:
        try:
            self._publish(message)
            self._failed = False
        except Exception as exc:  # noqa: BLE001 — лента вторична: ход робота не падает из-за экрана
            if not self._failed and self._log is not None:
                self._log(f"🧠 [mind] лента не ушла: {exc!r}")
            self._failed = True


def kinds() -> Tuple[str, ...]:
    """Все виды ленты по порядку хода."""
    return ("heard", "user", "command", "action", "speech", "turn", "chain")


__all__ = ["ACTION_STATUS", "AGENT", "FIELDS", "KIND", "MindFeed", "TEXT_MAX", "TOPIC", "VERSION", "event", "kinds"]
