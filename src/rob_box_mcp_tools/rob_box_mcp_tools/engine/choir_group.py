"""Хор на заказ любой песни из группы (#3609, #5542): «новогоднюю песню», «детскую», «из мультфильма».

Песню такой заказ не называет. Готовые хоры группы поют сразу и по очереди; спели все — раскладывается та, которой хором
ещё не было. Какие песни в группе, знает :mod:`..core.ru_song_groups`.
"""

from __future__ import annotations

import random
from datetime import datetime, timedelta, timezone
from typing import Any, Callable, Dict, FrozenSet, List, Optional, Sequence, Tuple

from ..core.ru_song_groups import called, group, title_of
from .choir_find import spoken_name
from .gen.library import utc_iso

#: Спетое за это время гости ещё помнят: вместо повтора раскладывается новая песня.
REST = timedelta(hours=12)
#: Какими словами просят военные песни и как назван гимн.
WAR_SONGS, ANTHEM = "военную песню", "гимн"
#: Готовый хор и песни, о которых говорит каждое его имя.
Shelved = Tuple[Dict[str, Any], List[Tuple[str, ...]]]


def _of(songs: FrozenSet[str], known: Sequence[Shelved]) -> List[Dict[str, Any]]:
    """Хоры, которые отвечают на заказ любой из ``songs``: в них её песня или вся группа, именем которой хор записан, —
    у «Щедрика» это «новогодняя песня». Отвергнутый ждёт, пока его назовут."""
    return [row for row, names in known
            if int(row.get("rating") or 0) >= 0 and any(name and songs.issuperset(name) for name in names)]


def _rested(row: Dict[str, Any]) -> bool:
    return str(row.get("last_played_at") or "") < utc_iso(datetime.now(timezone.utc) - REST)


def choir_of_group(said: str, shelf: Sequence[Dict[str, Any]], can_arrange: Callable[[], bool],
                   seed: int) -> Tuple[Optional[Dict[str, Any]], str]:
    """Что спеть на заказ группы ``said``: ``(готовый хор, "")`` или ``(None, название песни, которую разложить)``.
    Просят не группу или петь нечего — ``(None, "")``.

    ``shelf`` — готовые хоры, давно не петые первыми; ``can_arrange`` — можно ли сейчас раскладывать."""
    songs = group(said)
    if not songs:
        return None, ""
    known = [(row, [called(tag) for tag in row["tags"]]) for row in shelf]
    ready = next(iter(_of(frozenset(songs), known)), None)
    if ready is not None and _rested(ready):
        return ready, ""
    arranged = {name for _row, names in known for name in names}
    fresh = [name for name in songs if (name,) not in arranged]
    if fresh and can_arrange():
        return None, spoken_name(title_of(random.Random(seed).choice(fresh)))
    return ready, ""


def solemn(names: Sequence[str]) -> bool:
    """Песня военных лет или гимн: звериного гостя в неё не зовут. Попросят зверя сами — споёт."""
    war = set(group(WAR_SONGS))
    return any(ANTHEM in name.split() or war & set(called(name)) for name in names)


__all__ = ["REST", "choir_of_group", "solemn"]
