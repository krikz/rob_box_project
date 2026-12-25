"""То ли нашлось для хора (#5542): поиск сверяет слова, а песен не знает.

Проба 24.12.2026 на роботе, 54 просьбы: «продиджи брэйс» поиск понял как рингтон «Prodigy», «доброе утро, Иван» — как
«Good Morning Blues». Хор готовится полминуты, поэтому чужая песня хуже отказа. Находку, которую не подтвердил сам
каталог, проверяет модель: на слух записанную песню она узнаёт и называет так, как та пишется в оригинале. Быстрая модель
без рассуждения ответила верно на все 56 пар «просьба — находка», обычно за 0,8 с, дольше всего за 1,3 с.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass
from typing import Any, Callable, Dict, Mapping, Optional

from rob_box_dialog.words import name_tokens
from rob_box_music.arrange.song_words import Ask, AskAll

from .classic import ClassicPick
from .gen.choir_words import harness_ask_all

_LOG = logging.getLogger(__name__)
#: Дольше ответа не ждать: просьба и так ждёт разбор названия и поиск.
JUDGE_S = 2.0
RULE = (
    "Музыкальный робот ищет ноты песни, которую попросил человек. Проверь, то ли он нашёл. Просьба сказана голосом: в "
    "словах бывают ошибки распознавания, иностранные названия записаны русскими буквами на слух. Сначала пойми, что "
    "просят: author — автор, группа, фильм или игра, song — песня или пьеса; оба — как пишутся в оригинале, чего в "
    "просьбе нет — пусто. Потом same — то ли найдено. То: найдена названная песня — под своим названием, в переводе, в "
    "обработке; а если назвали только автора, группу, фильм или игру — любая их музыка. Поля «название» и «исполнитель» "
    "бывают перепутаны. Не то: другая песня, даже того же автора; похоже только одно слово; в просьбе есть имя или "
    "слова, которых у найденной песни нет.")
ANSWER: Dict[str, Any] = {
    "type": "object",
    "properties": {"author": {"type": "string"}, "song": {"type": "string"}, "same": {"type": "boolean"}},
    "required": ["author", "song", "same"],
    "additionalProperties": False,
}


@dataclass(frozen=True)
class Verdict:
    """``same`` — нашлось то, что просили; ``wanted`` — что просили, как это пишется в оригинале: автор, песня или оба.
    Пусто — модель узнала не больше, чем сказано в просьбе: этими словами уже искали."""

    same: bool = True
    wanted: str = ""


#: (название из просьбы, находка) → то ли это.
Judge = Callable[[str, ClassicPick], Verdict]


def question(name: str, pick: ClassicPick) -> Ask:
    found = f"название «{pick.work or pick.title}»" + (f", исполнитель «{pick.composer}»" if pick.composer else "")
    return Ask(RULE, f"Просят: «{name}». Нашлось: {found}.", ANSWER)


def verdict(name: str, pick: ClassicPick, answer: Optional[Mapping[str, Any]]) -> Verdict:
    """Ответ модели. Не ответила — верим поиску: чужое он находит редко."""
    if not answer or not isinstance(answer.get("same"), bool):
        return Verdict()
    author, song = (str(answer.get(field) or "").strip() for field in ("author", "song"))
    wanted = f"{author} {song}".strip()
    same = answer["same"] or _named_it_itself(name, pick, author, song)
    return Verdict(same, wanted if name_tokens(wanted) != name_tokens(name) else "")


def _named_it_itself(name: str, pick: ClassicPick, author: str, song: str) -> bool:
    """«Не то» — о песне, которую модель сама назвала слово в слово: «айрон мэн» — «Iron Man», а исполнителем записан
    тот, кто переложил ноты. Слов просьбы не больше, чем названо: «доброе утро, Иван» — не «Доброе утро»."""
    title, artist = name_tokens(pick.work or pick.title), set(name_tokens(pick.composer))
    named = name_tokens(song)
    return bool(named) and named == title and set(name_tokens(author)) <= artist and (
        len(name_tokens(name)) <= len(name_tokens(f"{author} {song}")))


def harness_judge(env: Optional[Mapping[str, str]] = None, log: Callable[[], Any] = lambda: _LOG) -> Optional[Judge]:
    """Судья — быстрая модель ``llm_harness``; ключа нет — ``None``."""
    ask: Optional[AskAll] = harness_ask_all(env, log, deadline_s=JUDGE_S, model="")
    if ask is None:
        return None

    def judge(name: str, pick: ClassicPick) -> Verdict:
        answer = ask([question(name, pick)])[0]
        said = verdict(name, pick, answer)
        log().info(f"🎼 [choir] «{name}» — «{pick.title}» {pick.composer}: {'то' if said.same else 'не то'}, "
                   f"ответ {dict(answer) if answer else '—'}")
        return said

    return judge


__all__ = ["ANSWER", "JUDGE_S", "Judge", "RULE", "Verdict", "harness_judge", "question", "verdict"]
