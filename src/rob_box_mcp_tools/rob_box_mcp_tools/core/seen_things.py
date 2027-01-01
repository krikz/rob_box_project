"""Где робот видел вещь - словами: «где мой рюкзак?» (#7610). Без ROS.

Вещи - из журнала обхода (:mod:`..things_store`). Имя и приметы дала модель зрения своими словами, поэтому вещь ищем по
имени, а приметы только помогают выбрать: спросили про чёрный рюкзак - сперва чёрный, нет его - любой.
"""

from __future__ import annotations

from typing import Any, Dict, List, Sequence

from .. import waypoint_names
from .find_person import when_words
from .patrol import HERE

#: Один обход - не дольше часа.
ROUND_S = 3600.0
MAX_SHOWN = 3


def find(said: str, seen: Sequence[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """Где вещь видели в последний раз, по одной на место. ``seen`` - свежее первым."""
    asked = waypoint_names.tokens(said)

    def named(text: str) -> int:
        words = waypoint_names.tokens(text)
        return sum(any(waypoint_names.same_word(one, word) for word in words) for one in asked)

    known = [row for row in seen if named(row["name"])]
    last = [row for row in known if known[0]["t"] - row["t"] < ROUND_S]
    closest = max((named(f"{row['name']} {row['look']}") for row in last), default=0)
    rooms: Dict[str, Dict[str, Any]] = {}
    for row in last:
        if named(f"{row['name']} {row['look']}") == closest:
            rooms.setdefault(row["room"], row)
    return list(rooms.values())[:MAX_SHOWN]


def told(found: Sequence[Dict[str, Any]], seen: Sequence[Dict[str, Any]], now: float) -> str:
    """«Похоже, видел вчера в 23:10: рюкзак (чёрный с жёлтым кантом) - «мастерская», слева у стены»."""
    return f"Похоже, видел {when_words(found[0]['t'], now)}: {'; '.join(_words(row, seen) for row in found)}"


def _words(row: Dict[str, Any], seen: Sequence[Dict[str, Any]]) -> str:
    about = f" ({row['look']})" if row["look"] else ""
    where = ", ".join(filter(None, ("" if row["room"] == HERE else f"«{row['room']}»", row["place"])))
    moved = any(other["room"] == row["room"] and other["t"] - row["t"] >= ROUND_S for other in seen)
    return f"{row['name']}{about} - {where}" + (", потом там не заметил" if moved else "")
