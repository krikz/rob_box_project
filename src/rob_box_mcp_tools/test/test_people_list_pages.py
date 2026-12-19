"""``people_list`` постранично (слово владельца 16.12.2026 20:17Z: «не могу смотреть всю базу лиц, только 30 из всей»).

ТАРС на «как посмотреть все лица» отвечал «всего 117, показаны 30 свежих» - страница владельца была одна. Служба лиц
отдаёт страницы ``<фильтр>@<смещение>`` (#6055, #6051); тул передаёт ``offset`` и кладёт в данные ``next_offset`` -
«дальше» модель берёт оттуда, а не считает сама.
"""

from __future__ import annotations

import sys
from unittest.mock import MagicMock, Mock

import pytest

try:
    import rclpy  # noqa: F401
except ImportError:
    for _mod in (
        "rob_box_mcp_tools.tools.navigation",
        "rob_box_mcp_tools.tools.system",
        "rob_box_mcp_tools.tools.perception",
        "rob_box_mcp_tools.tools.mapping",
        "rob_box_mcp_tools.tools.memory",
        "rob_box_mcp_tools.tools.music",
        "rob_box_mcp_tools.tools.approach",  # #6035: rclpy.action на уровне модуля
    ):
        sys.modules.setdefault(_mod, Mock())

from rob_box_mcp_tools.tools import people  # noqa: E402


def _rows(start, count):
    return [{"id": f"{n:08x}", "name": None, "epithet": f"Лицо {n}", "encounters": 1} for n in range(start, start + count)]


class Owner:
    """Владелец: страница по фильтру ``<фильтр>@<смещение>``, как ``people_service.page_reply``; база - 117 лиц."""

    def __init__(self, total=117):
        self.total, self.calls = total, []

    def __call__(self, op, flt, person_id, name):
        self.calls.append(flt)
        base, _, tail = flt.partition("@")
        offset = int(tail or 0)
        rows = _rows(offset, max(0, min(30, self.total - offset)))
        return True, "", {"people": rows, "total": self.total, "shown": len(rows), "offset": offset, "filter": base}


def listing(**args):
    owner = Owner()
    return people.PeopleListTool(MagicMock(), owner).execute(**args), owner


def test_first_page_says_where_the_next_one_starts():
    result, owner = listing()
    assert owner.calls == ["all"], "первая страница - фильтр без смещения, как раньше"
    assert result.data["next_offset"] == 30
    assert result.message.startswith("Лиц: 117, показаны 1–30; дальше - offset=30.")


@pytest.mark.parametrize("args, sent", [
    ({"offset": 30}, "all@30"),
    ({"filter": "unnamed", "offset": 60}, "unnamed@60"),
    ({"query": "Вася", "offset": 30}, "name:Вася@30"),
])
def test_offset_goes_to_the_owner_as_a_page_of_the_filter(args, sent):
    _result, owner = listing(**args)
    assert owner.calls == [sent]


def test_last_page_has_no_next():
    result, _owner = listing(offset=90)
    assert result.data["next_offset"] is None and len(result.data["people"]) == 27
    assert result.message.startswith("Лиц: 117, показаны 91–117.")


def test_past_the_end_says_there_are_no_more():
    result, _owner = listing(offset=120)
    assert result.message == "Дальше лиц нет: всего 117."


@pytest.mark.parametrize("bad", ["30", -5, 2.5, True, None])
def test_bad_offset_is_the_first_page(bad):
    _result, owner = listing(offset=bad)
    assert owner.calls == ["all"]
