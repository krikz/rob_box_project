"""#3546, живой сеанс 19.12 12:48Z: «Робот, включи диджей сет в стиле лоуфай на тему Моцарт на синтезаторе» — сет
играет синтезом (отказа ``music_source`` нет, #6304), но партитур Моцарта 0: тема модели «Моцарт на синтезаторе»
уходила в поиск лишним словом (``искали: «Моцарт на синтезаторе» ['mozart', 'motsart', 'sintezatore']``), а та же тема
без слова движка находит в индексе партитур робота 8. Слово движка — путь заказа (``source.engine_words``), а не тема:
тема сета — «Моцарт». Без сети, денег и модели: чойсер кода (``DeterministicChooser``).
"""

from __future__ import annotations

import pytest

from rob_box_mcp_tools.engine.search import ThemeQuery, part_query
from rob_box_mcp_tools.engine.theme_choice import choose_theme, chosen_slots
from rob_box_mcp_tools.engine.theme_grounding import request_theme, title_without_engine
from rob_box_music.choice import DeterministicChooser

pytestmark = pytest.mark.unit

HEARD = "Робот, включи диджей сет в стиле лоуфай на тему Моцарт на синтезаторе"
LLM = "Моцарт на синтезаторе"


class _Log:
    def __init__(self):
        self.lines = []

    def info(self, msg):
        self.lines.append(msg)

    warning = info


def test_live_phrase_theme_is_the_composer_without_the_engine():
    log = _Log()
    pick = choose_theme(LLM, HEARD, (), DeterministicChooser(), log=log)
    assert pick.theme == "Моцарт"
    assert not any("тема LLM не из текущей реплики" in line for line in log.lines)


def test_new_set_slots_theme_is_named_by_human():
    theme, _persona, named = chosen_slots(LLM, None, HEARD, None, (), DeterministicChooser(), _Log())
    assert (theme, named) == ("Моцарт", True)


def test_score_search_words_have_no_engine_word():
    """Строки поиска мелодий и партитур темы (``part_query``) — без «на синтезаторе»."""
    pick = choose_theme(LLM, HEARD, (), DeterministicChooser(), log=_Log())
    described = ThemeQuery(pick.theme, (part_query(None, pick.theme),)).describe()
    assert "sintez" not in described and "синтез" not in described


@pytest.mark.parametrize("llm_theme, expected", [
    ("Моцарт на синтезаторе", "Моцарт"),
    ("Моцарт синтезатором", "Моцарт"),
    ("космос на Ренардо", "космос"),
    ("Моцарт", "Моцарт"),
    ("песня про синтезатор", "песня про синтезатор"),  # ввод темы: синтезатор — тема, не движок
])
def test_llm_theme_loses_only_engine_words(llm_theme, expected):
    assert title_without_engine(llm_theme) == expected


def test_heard_words_were_already_without_the_engine():
    """Слова реплики и раньше шли без движка (``request_theme``): теперь и тема модели."""
    assert request_theme(HEARD) == "моцарт"
