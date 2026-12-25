"""Хор на заказ любой песни из группы (#3609, #5542): «новогоднюю песню», «детскую», «из мультфильма».

Песню такой заказ не называет. Готовые хоры группы поют сразу и по очереди; спели все — раскладывается та, которой хором
ещё не было. Какие песни в группе, знает :mod:`..core.ru_song_groups`.
"""

from __future__ import annotations

import random
from datetime import datetime, timedelta, timezone
from typing import Any, Callable, Dict, Optional, Sequence, Tuple

from ..core.ru_song_groups import called, group, title_of
from .choir_find import spoken_name
from .gen.library import utc_iso

#: Спетое за это время гости ещё помнят: вместо повтора раскладывается новая песня.
REST = timedelta(hours=12)


def choir_of_group(said: str, shelf: Sequence[Dict[str, Any]], can_arrange: Callable[[], bool],
                   seed: int) -> Tuple[Optional[Dict[str, Any]], str]:
    """Что спеть на заказ группы ``said``: ``(готовый хор, "")`` или ``(None, название песни, которую разложить)``.
    Просят не группу или петь нечего — ``(None, "")``.

    ``shelf`` — готовые хоры, давно не петые первыми; ``can_arrange`` — можно ли сейчас раскладывать. Хор — из группы,
    когда в ней его песня или вся группа, именем которой он записан: у «Щедрика» это «новогодняя песня»."""
    wanted = frozenset(group(said))
    if not wanted:
        return None, ""
    known = [(row, [called(tag) for tag in row["tags"]]) for row in shelf]
    ready = [row for row, names in known
             if int(row.get("rating") or 0) >= 0 and any(name and wanted.issuperset(name) for name in names)]
    if ready and str(ready[0].get("last_played_at") or "") < utc_iso(datetime.now(timezone.utc) - REST):
        return ready[0], ""
    arranged = {name for _row, names in known for name in names}
    fresh = [name for name in group(said) if (name,) not in arranged]
    if fresh and can_arrange():
        return None, spoken_name(title_of(random.Random(seed).choice(fresh)))
    return (ready[0] if ready else None), ""


__all__ = ["REST", "choir_of_group"]
