"""Необратимое - в два вызова: вопрос, слово человека, подтверждённый вызов (#4025).

Тул не слышит человека, но не даёт модели стереть что-то одним вызовом: ``confirm=true`` засчитывается, только если этот
же тул уже спросил о том же. Окно ответа и сам вопрос - дело диалога (``rob_box_dialog.knowledge.TOOL_QUESTIONS``,
#4062): «да, удаляй» и «да, забудь» исполняет код с ``confirm=true``. Так удаляется трек (``music_library``) и стираются
записи о человеке (``memory_forget``, #7152). Модуль лежит рядом с тулами: сухой стенд грузит их из этой папки поверх
пакета ядра, где остального пакета тулов нет (``scripts/dialog/dry_stand.py``).
"""

from __future__ import annotations

import threading
from typing import Callable, Optional, Tuple

#: Вопрос «удалить?» ждёт ответа человека не дольше этого (с, по часам тула); дальше спрашиваем заново.
CONFIRM_TTL_S = 120.0
#: Подтверждение в ту же секунду, что и вопрос, - не ответ человека (робот ещё говорит вопрос, человек отвечает, речь
#: распознаётся): так выглядит цепочка «удали, удали с confirm» одной командой модели. Раньше этого срока - снова
#: вопрос.
CONFIRM_MIN_WAIT_S = 2.0


class DeleteConfirmation:
    """Вопрос об одном деле (``key``: трек, человек), ждущий подтверждения.

    ``confirm=true`` засчитывается, если об этом же деле уже спрашивали (:meth:`settle` вернул ``False``) не раньше
    ``CONFIRM_MIN_WAIT_S`` и не позже ``CONFIRM_TTL_S`` назад. Подтверждение без вопроса, о другом деле, просроченное
    или слишком раннее - снова вопрос (слишком раннее срок вопроса не продлевает). Вопрос расходуется подтверждением.
    """

    def __init__(self, clock: Callable[[], float]) -> None:
        self._clock = clock
        self._asked: Optional[Tuple[str, float]] = None
        self._lock = threading.Lock()

    def settle(self, key: str, confirm: bool) -> bool:
        """``True`` - делать; ``False`` - человека надо спросить (вопрос зафиксирован)."""
        now = self._clock()
        with self._lock:
            asked_key, asked_at = self._asked or ("", 0.0)
            waited = now - asked_at if asked_key == key else None
            if confirm and waited is not None and CONFIRM_MIN_WAIT_S <= waited <= CONFIRM_TTL_S:
                self._asked = None
                return True
            if not (confirm and waited is not None and waited < CONFIRM_MIN_WAIT_S):
                self._asked = (key, now)
            return False


__all__ = ["CONFIRM_MIN_WAIT_S", "CONFIRM_TTL_S", "DeleteConfirmation"]
