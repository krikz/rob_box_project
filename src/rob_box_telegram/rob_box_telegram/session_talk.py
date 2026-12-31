"""С кем владелец сейчас говорит в чате: с сессиями координатора или с роботом.

Бот у них один. «Клод …», ответ на сообщение сессии и поручение на её доску видны по самому сообщению
(``inbox.for_session``), а продолжение разговора имени не несёт: «огонь, но сейчас скину, что исправить». За 27-31.12.2026
владелец написал 326 сообщений; без имени пришли 34, и 31 из них ждали сессию, а отвечал на них робот - невпопад и с обещаниями
(«так и передал»). Все они, кроме трёх с искажённым именем, пришли не позже 31 минуты после прошлого слова сессиям. Роботу он
писал дважды, через 79 минут.

Поэтому, пока идёт разговор с сессиями, сообщение без имени - тоже им. Роботу остаются его имя первым или последним словом,
ответ на его собственное сообщение, короткий «стоп» и просьба о карте («покажи карту», «где ты на карте?»): карту рисует только
он. Ехать без имени он тут не поедет: «вернись к этому завтра» и «зайди в репозиторий» словами от поездки не отличить. Обращение
к роботу разговор с сессиями кончает. Команды с косой чертой и кнопки сюда не заходят: их разбирают свои обработчики.

Чистый модуль: ни ROS, ни Bot API.
"""

from __future__ import annotations

import time
from typing import Any, Callable, Dict, FrozenSet

from rob_box_dialog import map_photo
from rob_box_dialog.knowledge import STOP_LEAD_WORDS
from rob_box_dialog.words import STOP_CLEAR, name_tokens, stop_verdict

from .inbox import for_session, from_bot, quote_of, signed_by_session

#: Сколько секунд после слова сессиям сообщение без имени - ещё им.
TALK_S = 45 * 60.0
#: Имя робота, каким его печатают. Искажения распознавания (``docker/sound/config/wake_words.yaml``: «роман», «рыбок») в
#: чате были бы обычными словами.
ROBOT_NAMES: FrozenSet[str] = frozenset(("робот", "роббокс", "робокс", "robbox"))
#: Слова, что стоят перед именем: «эй, робот», «привет, робот».
_LEADS: FrozenSet[str] = frozenset((*STOP_LEAD_WORDS, "привет", "окей", "ок"))
#: «Стоп» останавливает робота и посреди разговора с сессиями, но коротким: «хватит слать картинки по ночам» - не ему.
STOP_WORDS_MAX = 4
#: С этого знака бот повторяет владельцу его же голосовое («🎤 Распознано: …»): это не слова робота.
_ECHO_MARK = "🎤"


def _names_robot(text: str) -> bool:
    """Стоит ли имя робота первым словом (после «эй», «ну») или последним. «Не забывай, что робот перемещается» - о нём, не ему."""
    words = name_tokens(text)
    first = next((word for word in words if word not in _LEADS), "")
    return first in ROBOT_NAMES or words[-1:] != () and words[-1] in ROBOT_NAMES


def _answers_robot(message: Any) -> bool:
    """Ответ реплаем на слова самого робота: не сессии и не повтор голосового."""
    quoted = quote_of(message).strip()
    return from_bot(message) and quoted != "" and not quoted.startswith(_ECHO_MARK) and not signed_by_session(quoted)


def _stops(text: str) -> bool:
    return len(name_tokens(text)) <= STOP_WORDS_MAX and stop_verdict(text, tuple(ROBOT_NAMES)) == STOP_CLEAR


class SessionTalk:
    """Разговоры чатов с сессиями: когда слово им было последним."""

    def __init__(self, clock: Callable[[], float] = time.monotonic) -> None:
        self._clock = clock
        self._until: Dict[int, float] = {}

    def begin(self, chat_id: int) -> bool:
        """Слово сессиям: следующие ``TALK_S`` секунд безымянное сообщение - тоже им."""
        self._until[int(chat_id)] = self._clock() + TALK_S
        return True

    def takes(self, chat_id: int, text: str, message: Any = None, operator: bool = False) -> bool:
        """Ждёт ли сообщение сессию координатора, а не робота. ``operator`` - чат в режиме ``/operator``: человек сам отдал его
        ТАРС, и безымянное сообщение - ему."""
        if for_session(text, message):
            return self.begin(chat_id)
        if _names_robot(text) or _answers_robot(message) or map_photo.asked(text):
            self._until.pop(int(chat_id), None)
            return False
        if operator or _stops(text) or self._clock() >= self._until.get(int(chat_id), 0.0):
            return False
        return self.begin(chat_id)
