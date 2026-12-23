"""Повод заказа из слов человека: «музыку под работу», «бит под пайку», «для нашей вечеринки» → занятие и настроение.

Повод — не название и не тема: «сыграй бит под пайку» искал пьесу «под пайку», «включи сет под танцы» играл тему «под
танцы» (rob_box_project#6997). Разбор один на всех: грамматика заказа (:mod:`.media_command_grammar`) убирает повод до
разбора названия, тема из слов реплики (``rob_box_mcp_tools.engine.theme_grounding``) — до поиска мелодий. Занятия —
закрытая таблица точных слов: «под дождём», «под гитару», «для Маши» — не повод, их решает LLM.

Разбор — по словам и таблицам, без регексов (мораторий #3132). Модуль чистый: без ROS и I/O.
"""

from __future__ import annotations

from typing import Dict, FrozenSet, Sequence, Tuple

#: Предлоги повода: «для работы», «под работу».
OCCASION_LEADS: FrozenSet[str] = frozenset({"для", "под"})
_LIST_LINKS: FrozenSet[str] = OCCASION_LEADS | {"и"}
#: Настроение (ключ ``rob_box_music.knowledge.MOOD_ENERGY``) → занятия в обеих формах: «для танцев», «под танцы».
_MOOD_OCCASIONS: Dict[str, str] = {
    "groove": "танцев танцы уборки уборку",
    "playful": "вечеринки вечеринку праздника праздник",
    "calm": "работы работу учёбы учебы учёбу учебу сна сон отдыха отдых расслабления расслабление медитации медитацию "
            "чтения чтение пайки пайку завтрака завтрак обеда обед ужина ужин чай кофе",
    "epic": "тренировки тренировку спорта спорт зарядки зарядку пробежки пробежку",
}
_OCCASION_MOOD: Dict[str, str] = {word: mood for mood, words in _MOOD_OCCASIONS.items() for word in words.split()}
#: Характер музыки словом заказа — начало слова: «бодрую музыку для работы» — бодрая, а не рабочая.
_QUALITY_MOOD: Tuple[Tuple[str, str], ...] = (
    ("весел", "playful"), ("весёл", "playful"), ("бодр", "bright"), ("энергичн", "epic"), ("эпичн", "epic"),
    ("быстр", "epic"), ("танцевальн", "groove"), ("спокойн", "calm"), ("медленн", "calm"),
)
#: Определения между предлогом и занятием («под мою вечернюю работу», «для нашей вечеринки»): концы слов и слова.
_ATTRIBUTE_ENDINGS: Tuple[str, ...] = (
    "ую", "юю", "ою", "ый", "ий", "ой", "ей", "ое", "ее", "ие", "ые", "их", "ых", "ого", "его",
)
_ATTRIBUTES: FrozenSet[str] = frozenset({"наш", "нашу", "ваш", "вашу", "этот", "эту", "весь", "всю"})


def is_attribute(word: str) -> bool:
    """Определение («мою», «вечернюю», «бодрое»), а не глагол или существительное."""
    return word in _ATTRIBUTES or word.endswith(_ATTRIBUTE_ENDINGS)


def _list_end(words: Sequence[str], last: int) -> int:
    """Конец перечня занятий: «для сна и отдыха», «под работу и под вечерний чай». Не занятие перечень не продолжает:
    «для танцев под гитару»."""
    at = last
    while at < len(words) and (words[at] in _LIST_LINKS or is_attribute(words[at])):
        at += 1
    if at == len(words) or words[last] not in _LIST_LINKS or words[at] not in _OCCASION_MOOD:
        return last
    return _list_end(words, at + 1)


def occasion_span(words: Sequence[str]) -> Tuple[int, int]:
    """Полуоткрытый отрезок повода в словах — предлог, определения, занятие или перечень занятий; ``(0, 0)`` — повода
    нет. Между предлогом и занятием только определения: «под небом голубым для сна» — повод «для сна», «для души включи
    танцы» — не повод."""
    for at, word in enumerate(words):
        if word not in _OCCASION_MOOD:
            continue
        lead = at - 1
        while lead >= 0 and is_attribute(words[lead]):
            lead -= 1
        if lead >= 0 and words[lead] in OCCASION_LEADS:
            return lead, _list_end(words, at + 1)
    return 0, 0


def occasion_mood(order: Sequence[str], occasion: Sequence[str]) -> str:
    """Настроение заказа с поводом: характер из слов заказа («бодрую»), иначе занятия («для работы» — ``calm``)."""
    said = next((mood for word in order for stem, mood in _QUALITY_MOOD if word.startswith(stem)), "")
    return said or next((_OCCASION_MOOD[word] for word in occasion if word in _OCCASION_MOOD), "")


__all__ = ["OCCASION_LEADS", "is_attribute", "occasion_mood", "occasion_span"]
