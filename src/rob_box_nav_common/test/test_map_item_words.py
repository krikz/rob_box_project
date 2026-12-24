"""Как робот называет предметы карты (#4369)."""

import pytest

from rob_box_nav_common.map_item_words import item_word


@pytest.mark.parametrize("class_name, word", [("couch", "диван"), ("tv", "телевизор"), ("cat", "cat")])
def test_thing_is_called_by_its_first_word(class_name, word):
    assert item_word(class_name) == word
