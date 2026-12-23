"""Ссылка на сообщение чата и границы хода в ``/dialog/output`` — сторона хоста (ADR-0160 §2.4, #4243).

Договор с ботом Telegram описан в ``rob_box_telegram/chat_refs.py``; здесь те же значения для ``dialog_node``:
образы голоса и бота собираются из разных пакетов, общего модуля у них нет. Равенство значений держит
``tests/unit/dialog/test_chat_reply_contract.py``.

* Реплика из чата приходит с ``Utterance.utterance_id = "tg:<chat_id>:<message_id>"``.
* Каждый ``DialogOutput`` хода, начатого этой репликой, уходит с этой ссылкой в ``speech_id``: чат привязывает
  ответ к сообщению человека. Вывод вне хода (поздний итог действия) идёт с прежним id.
* Конец хода — ``DialogOutput`` ``kind="turn_end"`` с пустым текстом и ссылкой в ``speech_id``. Ровно один на ход,
  в том числе на ход, отменённый раньше, чем он начал исполняться (:class:`TurnEnd`).
* Просьба «стоп» — ``std_msgs/String`` ``telegram:<chat_id>`` в ``/dialog/chat/stop``; ответ — ``DialogOutput``
  ``kind="stopped"`` с фразой кода.

Чистый модуль: ни ROS, ни ядра диалога.
"""

from __future__ import annotations

import contextvars
import threading
from typing import Any, Callable, Dict, List, Tuple

#: Схема ссылки на сообщение Telegram.
REF_PREFIX = "tg:"
#: ``DialogOutput.kind``: ход чата кончился.
TURN_END_KIND = "turn_end"
#: ``DialogOutput.kind``: ход остановлен кнопкой «стоп» или стопом словами.
STOPPED_KIND = "stopped"
#: Топик просьбы «стоп».
STOP_TOPIC = "/dialog/chat/stop"
#: Фраза кода об остановке (ADR-0148: текст об исходе строит код, не модель).
STOPPED_TEXT = "Остановил."
#: То же, когда к моменту остановки ход уже начал действие: отменить отданное владельцу действие нельзя.
STOPPED_AFTER_ACTION_TEXT = "Остановил. То, что уже начал делать, могло выполниться."

#: Ссылка на сообщение чата, на которое отвечает идущий ход. Задаётся в задаче хода и наследуется всем, что ход
#: запустил (в том числе вереницами действий, живущими дольше хода); вне хода пуста.
REPLY_REF: "contextvars.ContextVar[str]" = contextvars.ContextVar("chat_reply_ref", default="")


def is_ref(value: object) -> bool:
    """Это ссылка на сообщение чата, а не id реплики."""
    return isinstance(value, str) and value.startswith(REF_PREFIX)


def ref_of_utterance(msg: Any) -> str:
    """Ссылка на сообщение человека из реплики чата (``Utterance.utterance_id``) или ``""``."""
    value = getattr(msg, "utterance_id", "")
    return value if is_ref(value) else ""


def output_id(speech_id: str) -> str:
    """Что положить в ``DialogOutput.speech_id``: ссылку идущего хода, а вне хода — прежний id вывода."""
    ref = REPLY_REF.get()
    return ref if is_ref(ref) else speech_id


class TurnEnd:
    """«Конец хода» чата — ровно один раз, чем бы ход ни кончился (#4243).

    Обычно его шлёт сам ход на выходе (``finally`` тела). Но ход, отменённый до первого шага, не исполняется вовсе —
    ни тела, ни ``finally``. Так выходит, когда «стоп» успел раньше, чем цикл ноды взял ход в работу: на Python 3.14
    отмена ``Future`` из потока ROS снимает задачу до старта (до 3.12 тело успевало начаться и ловило отмену на первом
    ожидании), и индикатор в чате не гас (rob_box_project#6302). Тогда «конец хода» шлёт обратный вызов ``Future``
    хода (:meth:`on_done`), а тело, если всё же начнётся после этого, дальше не идёт (:meth:`begin`).

    Зовут два потока (цикл ноды и поток ROS), поэтому под замком; сама отправка — вне замка.
    """

    def __init__(self, send: Callable[[], None]) -> None:
        self._send = send
        self._lock = threading.Lock()
        self._state = "new"  # new → running → sent; либо new → sent, если тело не началось

    def begin(self) -> bool:
        """Тело хода началось. ``False`` — «конец хода» уже ушёл (ход отменён до старта): исполнять его нельзя."""
        with self._lock:
            if self._state != "new":
                return False
            self._state = "running"
            return True

    def finish(self) -> None:
        """Тело хода выходит: «конец хода» шлёт оно."""
        self._close("running")

    def on_done(self, _future: Any = None) -> None:
        """``Future`` хода завершён. Шлёт «конец хода», только если тело так и не началось."""
        self._close("new")

    def _close(self, expected: str) -> None:
        with self._lock:
            if self._state != expected:
                return
            self._state = "sent"
        self._send()


class ChatTurnBook:
    """Ходы чатов в работе и в очереди: по ним кнопка «стоп» находит, что отменять.

    Запись — ``(ссылка на сообщение, Future хода)``. Пишет поток ROS (реплика чата, просьба «стоп»), поэтому под
    замком.
    """

    def __init__(self) -> None:
        self._turns: Dict[int, List[Tuple[str, Any]]] = {}
        self._lock = threading.Lock()

    def add(self, chat_id: int, ref: str, future: Any) -> Any:
        """Запомнить ход; законченные ходы этого чата при этом забываются. Возвращает тот же ``future``."""
        with self._lock:
            waiting = [item for item in self._turns.get(chat_id, []) if not item[1].done()]
            self._turns[chat_id] = waiting + [(ref, future)]
        return future

    def take(self, chat_id: int) -> List[Tuple[str, Any]]:
        """Забрать незаконченные ходы чата (идущий и ждущие), по порядку."""
        with self._lock:
            return [item for item in self._turns.pop(chat_id, []) if not item[1].done()]


__all__ = [
    "REF_PREFIX",
    "REPLY_REF",
    "STOPPED_AFTER_ACTION_TEXT",
    "STOPPED_KIND",
    "STOPPED_TEXT",
    "STOP_TOPIC",
    "TURN_END_KIND",
    "ChatTurnBook",
    "TurnEnd",
    "is_ref",
    "output_id",
    "ref_of_utterance",
]
