"""Повод и родовые слова заказа — не тема (rob_box_project#6997).

«Включи сет под танцы» играл тему «под танцы», будто её назвал человек; «включи новый трек» — тему «новый», а у этого
слова строка новогодних мелодий. Слово повода с опорой в знании — тема: «для новогодней вечеринки», «под праздник».
"""

import pytest

from rob_box_mcp_tools.engine.engine_tools import club_theme
from rob_box_mcp_tools.engine.theme_grounding import heard_theme, names_theme, theme_support
from rob_box_music.theme import match_row


@pytest.mark.parametrize("text,theme", [
    ("включи сет под танцы", ""),
    ("включи сет для сна и отдыха", ""),
    ("включи сет для романтического ужина", ""),
    ("сет про космос для вечеринки и танцев", "космос"),
    ("сыграй сет про космос под пайку", "космос"),
    ("сет для вечеринки про пиратов", "пиратов"),
    ("сет для новогодней вечеринки", "новогодней"),
    ("сет для детской вечеринки", "детской"),
    ("включи сет под детский праздник", "детский праздник"),
    ("включи сет под гитару", "под гитару"),  # не занятие: слова человека как были
])
def test_an_occasion_is_not_the_theme_of_a_set(text, theme):
    heard = heard_theme(text)
    assert heard == theme
    assert names_theme(heard, text) is bool(theme)  # «назвал человек» — только настоящая тема


@pytest.mark.parametrize("text,theme", [
    ("сыграй бит под пайку", ""),
    ("включи под работу что-нибудь", ""),
    ("поставь бодрую музыку для работы", ""),
    ("включи новый трек", ""),
    ("включи какую-нибудь спокойную музыку", ""),
    ("включи техно под работу", "техно"),  # жанр — тема трека
    ("включи техно про космос под работу", "техно космос"),
    ("включи музыку для новогодней вечеринки", "новогодней"),
    ("спокойный ночной бит под пайку", "спокойный ночной бит"),  # заказ решает модель: родовые слова не трогаем
])
def test_an_order_of_some_music_has_a_theme_only_when_it_is_named(text, theme):
    assert club_theme(text) == theme


@pytest.mark.parametrize("text,theme", [
    ("включи новый сет", ""),
    ("включи сет на новый год", "новый год"),
    ("включи сет к новому году", "новому году"),
    ("включи новогодний сет", "новогодний"),
])
def test_new_is_not_new_year(text, theme):
    """«Новый» — это «другой», а «новый год» — тема: у неё есть новогодние мелодии."""
    heard = heard_theme(text)
    assert heard == theme
    assert (match_row(heard) == "winter") is bool(theme)


def test_new_year_is_known_as_two_words():
    assert theme_support("новый год", "включи музыку на новый год")
    assert theme_support("новому году", "сет к новому году")
    assert not theme_support("новый", "включи новый трек")
