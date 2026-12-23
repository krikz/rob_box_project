"""Ссылка на сообщение чата и границы хода в ``/dialog/output`` (ADR-0160 §2.4, #4243).

Чтобы ответ робота можно было привязать к сообщению человека, а ход — остановить кнопкой, чат и хост диалога
(``rob_box_voice/dialog_node.py``) договариваются о трёх вещах. Сообщения ROS при этом не меняются: меняется
только то, что кладётся в уже существующие строковые поля.

* **Ссылка на сообщение** — ``tg:<chat_id>:<message_id>``. Бот кладёт её в ``Utterance.utterance_id`` реплики
  из чата (у голоса там id фразы по PCM, у чата раньше было пусто). Хост возвращает её в
  ``DialogOutput.speech_id`` каждого вывода хода, начатого этой репликой. Для вывода в чат это поле раньше
  несло случайный id, который никто не читал: речи у текста в чате нет.
* **Конец хода** — ``DialogOutput`` с ``kind="turn_end"``, пустым текстом и той же ссылкой в ``speech_id``.
  По нему чат снимает индикатор хода, даже если ход ничего не сказал.
* **Стоп** — ``std_msgs/String`` в ``/dialog/chat/stop`` с ``telegram:<chat_id>``: хост отменяет идущий и ждущие
  ходы этого чата и отвечает ``DialogOutput`` с ``kind="stopped"``. Вместе с ходами он снимает озвучку чата, его
  маршрут и поездку, которую чат начал (#3868).

Старый бот эти добавки не ломают: вывод с пустым текстом он отбрасывает, незнакомый ``kind`` с текстом
показывает обычной репликой, а ``speech_id`` не читает вовсе.

Те же значения продублированы у хоста (``rob_box_voice/core/chat_reply.py``): образы бота и голоса собираются
из разных пакетов. Равенство держит ``tests/unit/dialog/test_chat_reply_contract.py``.

Команды, которые обязан исполнить код (``/stop``, кнопка «Стоп навиг.», ``/stopmusic``, ``/clear``), — обычные реплики
из чата, но теми словами, которые диалог узнаёт без модели: :data:`STOP_ALL_WORDS`, :data:`STOP_MOTION_WORDS`,
:data:`STOP_MUSIC_WORDS`, :data:`NEW_SESSION_WORDS`. Строка ``/stop`` для него просто текст: исполнять ли её, решала
модель (#7002, #7034). Словами же уходит и ответ кнопок под вопросом «Поехали?» (:mod:`.route_ask`):
:data:`ROUTE_GO_WORDS`, :data:`ROUTE_NO_WORDS`. Держит ``tests/unit/dialog/test_chat_stop_words.py``.

Чистый модуль: ни ROS, ни Bot API.
"""

from __future__ import annotations

from typing import Dict, Optional, Tuple

#: Схема ссылки на сообщение Telegram.
REF_PREFIX = "tg:"
#: ``DialogOutput.kind``: ход чата кончился (текст пуст, ``speech_id`` — ссылка на начавшую его реплику).
TURN_END_KIND = "turn_end"
#: ``DialogOutput.kind``: ход остановлен кнопкой «стоп» или стопом словами (текст — фраза кода).
STOPPED_KIND = "stopped"
#: Топик просьбы «стоп»: ``std_msgs/String`` с ``telegram:<chat_id>``.
STOP_TOPIC = "/dialog/chat/stop"

#: ``/stop``: остановить движение, музыку и озвучку этого чата. Чужую речь робота стоп из чата не обрывает.
STOP_ALL_WORDS = "стоп"
#: Кнопка «Стоп навиг.»: остановить движение, музыка играет дальше.
STOP_MOTION_WORDS = "стой, а музыку оставь"
#: ``/stopmusic``: выключить музыку и сет, робот едет дальше. «Останови музыку» останавливает и поездку.
STOP_MUSIC_WORDS = "выключи музыку"
#: ``/clear``: начать разговор этого чата заново.
NEW_SESSION_WORDS = "новая сессия"
#: Кнопка «Поехали» под вопросом о маршруте.
ROUTE_GO_WORDS = "поехали"
#: Кнопка «Отменить» под ним же.
ROUTE_NO_WORDS = "отмена"


def message_ref(chat_id: int, message_id: int) -> str:
    """``tg:<chat_id>:<message_id>``."""
    return f"{REF_PREFIX}{int(chat_id)}:{int(message_id)}"


def parse_ref(ref: object) -> Optional[Tuple[int, int]]:
    """``(chat_id, message_id)`` ссылки или ``None``: чужой id (uuid реплики), пусто, мусор."""
    if not isinstance(ref, str) or not ref.startswith(REF_PREFIX):
        return None
    chat, _, message = ref[len(REF_PREFIX) :].partition(":")
    try:
        chat_id, message_id = int(chat), int(message)
    except ValueError:
        return None
    return (chat_id, message_id) if message_id > 0 else None


def ref_of(speech_id: object) -> str:
    """``DialogOutput.speech_id`` → ссылка на сообщение или ``""`` (у вывода вне хода там не ссылка)."""
    return speech_id if isinstance(speech_id, str) and parse_ref(speech_id) is not None else ""


def ref_for(chat_id: object, message_id: object) -> str:
    """Ссылка на сообщение человека или ``""``: номера нет (текст от кнопки меню) или он не число."""
    if isinstance(message_id, bool) or not isinstance(message_id, int) or message_id <= 0:
        return ""
    return message_ref(int(chat_id), message_id)


class IncomingLog:
    """Номер последнего сообщения человека в каждом чате.

    По нему отправщик решает, нужна ли ответу цитата: ответ сразу под вопросом понятен и так, цитата нужна, когда
    человек успел написать что-то ещё.
    """

    def __init__(self) -> None:
        self._last: Dict[int, int] = {}

    def note(self, chat_id: object, message_id: object) -> None:
        try:
            chat, message = int(chat_id), int(message_id)  # type: ignore[call-overload]
        except (TypeError, ValueError):
            return
        if message > self._last.get(chat, 0):
            self._last[chat] = message

    def last(self, chat_id: int) -> int:
        return self._last.get(int(chat_id), 0)


__all__ = [
    "NEW_SESSION_WORDS",
    "REF_PREFIX",
    "ROUTE_GO_WORDS",
    "ROUTE_NO_WORDS",
    "STOPPED_KIND",
    "STOP_ALL_WORDS",
    "STOP_MOTION_WORDS",
    "STOP_MUSIC_WORDS",
    "STOP_TOPIC",
    "TURN_END_KIND",
    "IncomingLog",
    "message_ref",
    "parse_ref",
    "ref_for",
    "ref_of",
]
