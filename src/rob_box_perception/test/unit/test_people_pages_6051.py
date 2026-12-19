"""Страницы списка лиц (rob_box_project#6051): ``<фильтр>@<смещение>`` в поле ``filter`` ``OP_LIST``.

Экран «ЛИЦА» в шлеме листает всю базу (у владельца 117 записей), а служба отдавала только :data:`LIST_MAX` свежих.
Настоящий ``FaceStore`` во временной папке, время подставное; ROS, камера и сеть не нужны.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

_PKG_ROOT = Path(__file__).resolve().parents[2]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from rob_box_perception.face_store import MODE_WORKSHOP, FaceStore

from rob_box_perception import people_service as ps

DIM = 512
DAY = 86400.0
NOON = 1_762_000_000.0


class Clock:
    def __init__(self, now: float) -> None:
        self.now = now

    def __call__(self) -> float:
        return self.now


def _basis(i: int) -> np.ndarray:
    v = np.zeros(DIM, dtype=np.float32)
    v[i] = 1.0
    return v


def _base(tmp_path, count: int, clock: Clock) -> tuple[FaceStore, list[str]]:
    """``count`` разных лиц, каждое следующее встречено на минуту позже: свежие - последние."""
    store = FaceStore(root=str(tmp_path), mode=MODE_WORKSHOP, clock=clock)
    ids = []
    for i in range(count):
        clock.now = NOON + 60.0 * i
        ids.append(store.record_encounter(_basis(i), snapshot=b"jpeg").person_id[:8])
    return store, ids


def test_pages_cover_the_whole_base_once_in_fresh_first_order(tmp_path):
    clock = Clock(NOON)
    store, ids = _base(tmp_path, 2 * ps.LIST_MAX + 7, clock)
    service = ps.PeopleService(store, clock)

    pages = [service.handle(ps.OP_LIST, filter=f"all@{offset}") for offset in (0, ps.LIST_MAX, 2 * ps.LIST_MAX)]

    assert all(page.ok for page in pages)
    assert [page.data["offset"] for page in pages] == [0, ps.LIST_MAX, 2 * ps.LIST_MAX]
    assert [page.data["shown"] for page in pages] == [ps.LIST_MAX, ps.LIST_MAX, 7]
    assert {page.data["total"] for page in pages} == {len(ids)}
    assert {page.data["filter"] for page in pages} == {"all"}
    seen = [row["id"] for page in pages for row in page.data["people"]]
    assert seen == list(reversed(ids))  # свежие первыми, каждая запись ровно один раз


def test_no_page_suffix_is_the_first_page_as_before(tmp_path):
    clock = Clock(NOON)
    store, ids = _base(tmp_path, ps.LIST_MAX + 3, clock)
    service = ps.PeopleService(store, clock)

    plain = service.handle(ps.OP_LIST, filter="all")
    first = service.handle(ps.OP_LIST, filter="all@0")

    assert plain.data == first.data
    assert plain.data["offset"] == 0 and plain.data["shown"] == ps.LIST_MAX and plain.data["total"] == len(ids)


def test_a_page_past_the_end_is_empty_not_refused(tmp_path):
    clock = Clock(NOON)
    store, ids = _base(tmp_path, 5, clock)

    reply = ps.PeopleService(store, clock).handle(ps.OP_LIST, filter=f"all@{ps.LIST_MAX}")

    assert reply.ok and reply.data["people"] == [] and reply.data["shown"] == 0 and reply.data["total"] == len(ids)


def test_today_filter_pages_only_today(tmp_path):
    clock = Clock(NOON)
    store = FaceStore(root=str(tmp_path), mode=MODE_WORKSHOP, clock=clock)
    clock.now = NOON - 2 * DAY
    store.record_encounter(_basis(0), snapshot=b"jpeg")
    today = []
    for i in range(1, ps.LIST_MAX + 3):
        clock.now = NOON + i
        today.append(store.record_encounter(_basis(i), snapshot=b"jpeg").person_id[:8])

    second = ps.PeopleService(store, clock).handle(ps.OP_LIST, filter=f"today@{ps.LIST_MAX}")

    assert second.ok and second.data["filter"] == "today" and second.data["total"] == len(today)
    assert [row["id"] for row in second.data["people"]] == list(reversed(today))[ps.LIST_MAX:]


def test_name_search_pages_too(tmp_path):
    clock = Clock(NOON)
    store, ids = _base(tmp_path, ps.LIST_MAX + 2, clock)
    for pid in ids:
        store.attach_name(next(p["person_id"] for p in store.people() if p["person_id"].startswith(pid)), "Василий")

    reply = ps.PeopleService(store, clock).handle(ps.OP_LIST, filter=f"name:васил@{ps.LIST_MAX}")

    assert reply.ok and reply.data["filter"] == "name" and reply.data["query"] == "васил"
    assert reply.data["offset"] == ps.LIST_MAX and reply.data["shown"] == 2 and reply.data["total"] == len(ids)


@pytest.mark.parametrize("flt", ["all@", "all@-1", "all@x", "all@1e3", "all@1234567", "everyone@30", "@30", "all@ 30"])
def test_a_bad_page_is_refused_not_guessed(tmp_path, flt):
    reply = ps.PeopleService(FaceStore(root=str(tmp_path), mode=MODE_WORKSHOP)).handle(ps.OP_LIST, filter=flt)
    assert (reply.ok, reply.reason) == (False, "bad_filter")


@pytest.mark.parametrize(
    ("flt", "expected"),
    [("all", ("all", 0)), ("today@60", ("today", 60)), ("name:вася@30", ("name:вася", 30)), ("all@x", None)],
)
def test_split_page(flt, expected):
    assert ps.split_page(flt) == expected
