"""Склейка лиц по id у ТАРС (слово владельца в шлеме 16.12.2026 20:10-20:17Z).

«объединить тихий капюшон, денчик и задумчивый странник - это один и тот же человек», «тёмный силуэт и литвин - это одно
лицо» - ТАРС отвечал «слить не могу, только переименовать»: ``merge_people`` был только у чата и только по номерам
коллажа (#4469). Теперь id записей из ``people_list`` / ``faces[].id`` (без коллажа), вопрос с именем цели от
владельца, «да» - и только тогда ``OP_MERGE``. Срез ``operator.people`` (ТАРС и чат).

Владелец лиц подставной: тест проверяет, что тул кладёт в вызов владельца и что отказывает сам.
"""

from __future__ import annotations

import sys
from pathlib import Path
from unittest.mock import MagicMock, Mock

import pytest
import yaml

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

LITVIN, SILHOUETTE, HOOD = "566331d3", "5c736427", "d4b6e7ca"
POLICY = Path(people.__file__).resolve().parents[1] / "data" / "slice_policy.yaml"


class Owner:
    """Владелец: отвечает по ``op``, записывает вызовы."""

    def __init__(self, replies):
        self.replies, self.calls = replies, []

    def __call__(self, op, flt, person_id, name):
        self.calls.append((op, flt, person_id, name))
        return self.replies[op]


PHOTO = (True, "", {"id": LITVIN, "size": 1000, "name": "Литвин", "epithet": "Тёмный капюшон"})
MERGED = (True, "", {"id": LITVIN, "merged": 2, "name": "Литвин", "gallery": 31, "backup": "/data/faces_backup/y",
                     "merged_ids": [SILHOUETTE, HOOD]})


def tool(photo=PHOTO, merge=MERGED):
    owner = Owner({people.OP_PHOTO: photo, people.OP_MERGE: merge})
    return people.MergePeopleTool(MagicMock(), owner, people.CollageMemory()), owner


def test_ids_ask_with_the_targets_name_from_the_owner_and_merge_nothing_before_yes():
    merge, owner = tool()

    result = merge.execute(target=LITVIN, ids=[SILHOUETTE, HOOD])

    assert result.success is False and result.data["reason"] == people.NEEDS_MERGE_CONFIRMATION
    assert result.data["question"] == f"Склеиваю 2 записи в «Литвин» ({LITVIN})? Скажи «да, склей»."
    assert owner.calls == [(people.OP_PHOTO, "", LITVIN, "")], "до «да» - только имя цели, ни слияния, ни бэкапа"


def test_yes_merges_exactly_those_ids_and_the_phrase_is_the_stores():
    merge, owner = tool()

    result = merge.execute(target=LITVIN.upper(), ids=[SILHOUETTE, HOOD, SILHOUETTE], confirm=True)

    assert owner.calls[-1] == (people.OP_MERGE, f"{SILHOUETTE},{HOOD}", LITVIN, "")
    assert result.success and result.data["merged"] == 2
    assert result.message == result.data["summary"] == "Склеено 2, теперь у Литвин 31 снимок."


@pytest.mark.parametrize("target, ids, reason", [
    (LITVIN, ["тёмный силуэт"], "bad_id"),
    ("Литвин", [SILHOUETTE], "bad_id"),
    (LITVIN, [LITVIN, SILHOUETTE], "same_person"),
    (LITVIN, [f"{n:08x}" for n in range(1, 14)], "bad_ids"),
])
def test_bad_ids_are_refused_before_the_owner(target, ids, reason):
    merge, owner = tool()

    result = merge.execute(target=target, ids=ids, confirm=True)

    assert result.success is False and result.data["reason"] == reason and owner.calls == []


def test_ids_and_collage_numbers_together_are_not_a_choice():
    merge, owner = tool()

    assert merge.execute(target=LITVIN, ids=[SILHOUETTE], numbers=[1]).data["reason"] == "bad_selection"
    assert owner.calls == []


def test_an_unknown_target_is_refused_without_merging():
    merge, owner = tool(photo=(False, "person_not_found", {}))

    result = merge.execute(target=LITVIN, ids=[SILHOUETTE], confirm=True)

    assert result.data["reason"] == "person_not_found"
    assert [call[0] for call in owner.calls] == [people.OP_PHOTO]


def test_without_the_targets_name_the_question_does_not_call_it_nameless():
    merge, owner = tool(photo=(False, "no_snapshot", {}))

    result = merge.execute(target=LITVIN, ids=[SILHOUETTE])

    assert result.data["question"] == f"Склеиваю 1 запись в запись {LITVIN}? Скажи «да, склей»."


def test_merge_is_in_the_operator_people_slice_for_tars_and_the_chat():
    merge, _ = tool()
    policy = yaml.safe_load(POLICY.read_text(encoding="utf-8"))
    assert merge.slice == people.OPERATOR_PEOPLE_SLICE
    assert "merge_people" in policy["slices"][people.OPERATOR_PEOPLE_SLICE]
    assert "merge_people" not in policy["slices"]["telegram"]
    assert people.OPERATOR_PEOPLE_SLICE in policy["senders"]["avatar_supervisor"]
    assert merge.llm_visible is False, "голосу личности склейка не даётся"
