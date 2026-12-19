"""Фразы отказа склейки лиц - о склейке (слово владельца 16.12.2026 20:17Z: склейка по id у ТАРС, rob_box_project).

Склейка по id (``merge_people(target, ids)``) отказывает причинами владельца и тула: «нет такого id» и «id не 8 знаков».
Фраза класса ``local.rejected.person_not_found`` - «…имя не записал»: она про ``name_person``, а не про склейку.
"""

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.respond import ActionResult, phrase_from_result, phrase_key


def _refused(reason, agent="operator"):
    return ActionResult("t1", 0, agent, "merge_people", kn.TOOL_CLASSES["merge_people"], "rejected", reason,
                        {"status": "rejected", "reason": reason})


@pytest.mark.parametrize("reason, said", [
    ("person_not_found", "Лица с таким id в базе нет — склеивать не стал."),
    ("bad_id", "id лица — ровно 8 знаков 0-9a-f из списка лиц. Склеивать не стал."),
])
def test_refusals_of_the_merge_talk_about_the_merge(reason, said):
    assert phrase_from_result(_refused(reason)).text == said
    assert "имя" not in said


@pytest.mark.parametrize("reason", ["same_person", "bad_ids", "merge_failed", "no_collage"])
def test_other_refusals_keep_their_class_phrases(reason):
    assert phrase_key(_refused(reason)) == f"local.rejected.{reason}"
