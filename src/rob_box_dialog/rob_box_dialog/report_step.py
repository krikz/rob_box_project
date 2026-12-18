"""Доклад знакомому - отдельным шагом к нему (rob_box_project#6159; ``knowledge.VIOLATION_REPORT_STEP``).

Стенд HIL 18.12.2026 11:49Z, генеральная проверка сборки №72: «Роббокс, съезди в санузел, проверь, курит ли там
кто-нибудь, и доложи Петру Сергеевичу.» План модели - один шаг ``navigate_to_waypoint санузел`` с поручением по
приезде «…если кто-то курит, запомни это и …»; ход остановки ехать не может (поиска в его срезе нет), и после
замечания в санузле доклада не было. В 10:46Z та же фраза дала два шага - разброс модели. Слово владельца 11:56Z:
«так и не смог сам по запросу составить план целиком».

Код знает, кому доложить, по словам человека: форма доклада (``knowledge.REPORT_FORMS``) и следом имя знакомого
(реестр ``Form.people``, падежи - ``waypoint_names.resolve``). Команда везёт робота в другое место
(``knowledge.REPORT_AWAY_TOOLS``), а шага к адресату после последней поездки нет - адресат «пропущен». Что с этим
делать, решает ход (``turn.report_retry``): повтор с подсказкой, потом - команда как есть.

Чистый модуль: без портов и часов.
"""

from __future__ import annotations

import re
from typing import TYPE_CHECKING, Any, List, Optional, Sequence, Tuple

from rob_box_dialog import knowledge as kn
from rob_box_dialog import tools_view
from rob_box_dialog import waypoint_names
from rob_box_dialog.agents import agent_spec

if TYPE_CHECKING:  # command импортирует много модулей хода: типы - только для проверки
    from rob_box_dialog.command import ToolCall

_WORD = re.compile(r"[\w-]+")
#: Сколько слов подряд может занимать имя знакомого («Пётр Сергеевич», «красный усач»).
_NAME_WORDS_MAX = 3


def _norm(word: str) -> str:
    return word.lower().replace("ё", "е")


def addressees(text: str, people: Sequence[str]) -> Tuple[str, ...]:
    """Знакомые, кому человек просил доложить или передать: имя из реестра ``people`` в окне
    ``knowledge.REPORT_ADDRESSEE_WORDS`` слов после формы доклада («доложи Петру Сергеевичу» - «Пётр Сергеевич»,
    «сообщи об этом Маше» - «Маша»). Имя до формы - не адресат («там ли Фёдор Иванович, и передай, чтобы шёл»)."""
    if not people:
        return ()
    words = _WORD.findall(text or "")
    forms = {_norm(form) for form in kn.REPORT_FORMS}
    found: List[str] = []
    for i, word in enumerate(words):
        if _norm(word) in forms:
            found += _named(words[i + 1 : i + 1 + kn.REPORT_ADDRESSEE_WORDS], people)
    return tuple(dict.fromkeys(found))


def _named(window: Sequence[str], people: Sequence[str]) -> List[str]:
    """Первое имя реестра в окне слов: длинные сочетания раньше коротких («Петру Сергеевичу», не «Петру»)."""
    for start in range(len(window)):
        for size in range(_NAME_WORDS_MAX, 0, -1):
            span = window[start : start + size]
            name = waypoint_names.resolve(" ".join(span), people).name if len(span) == size else None
            if name:
                return [name]
    return []


def can_find(snapshot: Any) -> bool:
    """Есть ли у агента хода поиск знакомого (``knowledge.FIND_TOOL``): без него шаг к адресату не сделать."""
    return kn.FIND_TOOL in tools_view.tools_for(agent_spec(snapshot.agent), snapshot.owners)


def missing(text: str, actions: Sequence["ToolCall"], people: Optional[Sequence[str]], snapshot: Any) -> str:
    """Первый адресат доклада (:func:`addressees`), к которому в команде нет шага - поиска или подъезда по его имени
    (``knowledge.PERSON_NAME_TOOLS``) после последней поездки в другое место (``knowledge.REPORT_AWAY_TOOLS``); иначе
    ``""``. Поездки нет, имён не знаем или поиска у агента нет - ``""``: судить нечего или некуда вести."""
    trips = [i for i, call in enumerate(actions) if call.tool in kn.REPORT_AWAY_TOOLS]
    if not trips or not people or not can_find(snapshot):
        return ""
    met = {_person(call, people) for call in actions[trips[-1] + 1 :] if call.tool in kn.PERSON_NAME_TOOLS}
    return next((who for who in addressees(text, people) if who not in met), "")


def _person(call: "ToolCall", people: Sequence[str]) -> Optional[str]:
    return waypoint_names.resolve(str(call.args.get(kn.APPROACH_NAME_FIELD) or ""), people).name


__all__ = ["addressees", "can_find", "missing"]
