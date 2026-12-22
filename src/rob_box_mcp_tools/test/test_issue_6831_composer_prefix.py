"""#6831: «короля» — не композитор «Koroli»: поле «композитор» совпадает началом слова только у известных композиторов.

Живой робот 21.12.2026 22:08Z, набор №6: «Робот, сыграй горного короля Грига» — разбор слов заказа отдал
``композитор=[('korolya', 'korol')]``: основа «korol» началом совпала с «Alex Koroli» в поле «композитор» каталога PDMX,
слово стало композитором, жёсткий фильтр композитора (#3604) оставил только его пьесы, и робот сыграл «CyÐep гyÐ» Alex
Koroli вместо Грига. Падеж знаменитостей («чайковского») по-прежнему находит их началом слова (``knowledge.COMPOSER_RU``),
а редкий автор совпадает целым словом.
"""

from __future__ import annotations

from rob_box_music.works import WorkWord

from rob_box_mcp_tools.engine.score_library import _KNOWN_COMPOSER_KEYS, ScoreIndex
from rob_box_mcp_tools.engine.search import sound_key

ROWS = [
    {"material_id": f"pdmx:koroli{i}", "title": title, "composer": "Alex Koroli", "rating": 4.0}
    for i, title in enumerate(("Intro Show by Typical Addiction", "Night Drive", "Cyber Gun", "Morning"))
] + [
    {"material_id": "pdmx:grieg", "title": "In the Hall of the Mountain King", "composer": "Edvard Grieg", "rating": 4.5},
    {"material_id": "pdmx:swan", "title": "Swan Lake", "composer": "Pyotr Ilyich Tchaikovsky", "rating": 4.6},
    {"material_id": "pdmx:nutcracker", "title": "Dance of the Sugar Plum Fairy", "composer": "Tchaikovsky",
     "rating": 4.7},
]

#: Как в журнале робота: написания слова «короля» — само слово и его основа.
KOROLYA = WorkWord(("korolya", "korol"))


def test_korolya_from_the_live_log_is_not_a_composer():
    assert ScoreIndex(ROWS).composer_role(KOROLYA) is not True


def test_case_form_of_a_known_composer_still_finds_him_by_the_beginning():
    """«чайковского»: основа длиннее :data:`search._WHOLE_WORD_MAX`, слово поля — известный композитор."""
    assert sound_key("tchaikovsky") in _KNOWN_COMPOSER_KEYS
    assert ScoreIndex(ROWS).composer_role(WorkWord(("tchaikovskogo", "tchaikovsk"))) is True


def test_a_rare_composer_said_whole_is_still_a_composer():
    """Не из таблицы, но назван целым словом — композитор, как раньше."""
    assert ScoreIndex(ROWS).composer_role(WorkWord(("koroli",))) is True


def test_title_search_by_the_beginning_is_unchanged():
    """Ограничение — только для решения «композитор ли слово»: слово названия по-прежнему находится началом
    («mountai» → «Mountain»), и поле «композитор» без ``known`` — тоже (кандидаты названного композитора)."""
    index = ScoreIndex(ROWS)
    assert {index.ids[i] for i in index._spelled(WorkWord(("mountai",)), "title")} == {"pdmx:grieg"}
    assert {index.ids[i] for i in index._spelled(KOROLYA, "composer")} == {f"pdmx:koroli{i}" for i in range(4)}
