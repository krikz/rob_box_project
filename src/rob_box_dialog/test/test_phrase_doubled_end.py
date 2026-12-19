"""Слот в конце фразы: знак конца из слота не удваивается точкой шаблона (стенд 16.12.2026 23:38:50Z).

«Запомнил: {fact}.» с фактом модели «В столовой познакомился с Тамарой — назвала своё имя.» звучало и писалось
«…назвала своё имя.. Не смог запомнить голос.». Шаблонов со слотом перед точкой в каталоге больше восьмидесяти
(«Вот что нашёл в сети: {text}.», «Вот что нашёл в памяти: {facts}.»), исправление - в одном месте (``phrases.tidy``).
"""

import re

import pytest

from rob_box_dialog import phrases

FACT = "В столовой познакомился с Тамарой — назвала своё имя."


def test_memory_saved_fact_with_its_own_period_has_one_period():
    assert phrases.text("memory.saved", fact=FACT) == f"Запомнил: {FACT}"


def test_pick_tidies_too():
    said, _index = phrases.pick("memory.saved", fact=FACT)
    assert said == f"Запомнил: {FACT}"


@pytest.mark.parametrize("raw, tidy", [
    ("Запомнил: имя..", "Запомнил: имя."),
    ("Ты любишь чай?.", "Ты любишь чай?"),
    ("Ура!.", "Ура!"),
    ("Ну…. Дальше", "Ну… Дальше"),
    ("Ну... и всё.", "Ну... и всё."),
    ("Версия 0.7.111.", "Версия 0.7.111."),
    ("Запомнил: имя.", "Запомнил: имя."),
])
def test_tidy(raw, tidy):
    assert phrases.tidy(raw) == tidy


def test_templates_have_no_doubled_end_of_their_own():
    for key, variants in phrases.catalog().items():
        for variant in variants:
            bare = re.sub(r"\{[^}]*\}", "X", variant)
            assert phrases.tidy(bare) == bare, key
