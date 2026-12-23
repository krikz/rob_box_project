"""«Под X» и «для X» — повод заказа, а не название (rob_box_project#6997).

«Сыграй бит под пайку» искал пьесу «под пайку», «сыграй калинку под работу» — пьесу «калинку под работу», «включи рейв
под работу» терял стиль, «сет для вечеринки» не был сетом. Занятие из закрытой таблицы (``core.occasion_words``) уходит
из названия и темы, какой-нибудь музыке даёт настроение; незнакомое («под дождём», «для Маши») — не повод.
"""

import pytest

from rob_box_music.knowledge import MOOD_ENERGY
from rob_box_voice.core.media_command_grammar import MediaIntent, parse_media_command
from rob_box_voice.core.media_router import MediaRouter, MediaState
from rob_box_voice.core.occasion_words import occasion_mood, occasion_span


@pytest.mark.parametrize("text,name,mood", [
    ("сыграй бит под пайку", "бит под пайку", "calm"),
    ("включи музыку под мою вечернюю тренировку", "музыку под мою вечернюю тренировку", "epic"),
    ("включи музыку под чтение новой книги", "музыку под чтение новой книги", "calm"),
    ("включи техно под работу", "техно под работу", "calm"),
    ("под работу включи техно", "техно под работу", "calm"),
    ("включи музыку для сна и отдыха", "музыку для сна и отдыха", "calm"),
    ("поставь что-нибудь под работу и под вечерний чай", "музыку под работу и под вечерний чай", "calm"),
    ("включи под сон", "музыку под сон", "calm"),
    ("включи под работу что-нибудь", "музыку под работу", "calm"),
    ("включи техно про космос под работу", "техно под работу про космос", "calm"),
    ("включи что-то для танцев", "музыку для танцев", "groove"),
    ("поставь бодрую музыку для работы", "бодрую музыку для работы", "bright"),  # характер заказа важнее занятия
    ("для тренировки поставь что-нибудь спокойное", "музыку для тренировки", "calm"),
])
def test_some_music_for_an_occasion_is_a_request_with_a_mood(text, name, mood):
    command = parse_media_command(text)
    assert (command.intent, command.name, command.mood) == (MediaIntent.REQUEST_MUSIC, name, mood)


def test_the_router_orders_it_by_code_with_the_mood():
    plan = MediaRouter().route("сыграй бит под пайку", MediaState())
    assert [(call.name, dict(call.arguments)) for call in plan.tool_calls] == [
        ("request_music", {"intent": "track", "text": "сыграй бит под пайку", "mood": "calm"})]


@pytest.mark.parametrize("text,name", [
    ("сыграй калинку под работу", "калинку"),
    ("включи под работу калинку", "калинку"),
    ("сыграй калинку для танцев и праздника", "калинку"),
    ("ещё Баха под работу", "баха"),
    ("поставь тему космос под работу", "космос"),
    ("поставь трек Prodigy под тренировку", "prodigy"),
    ("поставь трек под названием калинка", "калинка"),
    ("сыграй под небом голубым", "под небом голубым"),  # не занятие — само название
    ("поставь песню под дождём", "под дождём"),
])
def test_a_title_comes_without_the_occasion(text, name):
    command = parse_media_command(text)
    assert (command.intent, command.name) == (MediaIntent.PLAY_NAMED, name)


def test_an_instrument_keeps_its_slot_next_to_the_occasion():
    piece = parse_media_command("сыграй калинку под работу на балалайке")
    assert (piece.intent, piece.name, piece.instrument) == (MediaIntent.PLAY_NAMED, "калинку", "balalaika")
    some = parse_media_command("сыграй на гитаре что-нибудь под пайку")
    assert (some.intent, some.instrument, some.mood) == (MediaIntent.REQUEST_MUSIC, "guitar", "calm")


@pytest.mark.parametrize("text,style,theme", [
    ("включи рейв под работу", "rave", ""),
    ("сет для вечеринки", "", ""),
    ("давай сет для нашей вечеринки", "", ""),
    ("сыграй сет про космос под пайку", "", "космос"),
    ("запусти диджей-сет для нашей вечеринки", "", ""),
    ("включи сет для вечеринки с друзьями", "", ""),
])
def test_a_set_keeps_its_style_and_theme(text, style, theme):
    command = parse_media_command(text)
    assert (command.intent, command.style or "", command.set_theme or "") == (MediaIntent.DJ, style, theme)
    assert command.closed or theme  # сет ставит код, а не модель


@pytest.mark.parametrize("text", [
    "поставь трек под дождём",  # какая-нибудь музыка под то, чего в занятиях нет
    "включи джаз под дождь",
    "включи что-нибудь для души",
    "сыграй на гитаре что-нибудь для Маши",
    "давай сет для души",
    "сыграй калинку под работу погромче",  # громкость в той же реплике
    "включи музыку под сон стоп",
    "включи музыку под чтение очень длинной книги",  # о занятии — целое описание
    "включи музыку для работы и включи свет",  # две просьбы
    "сет для вечеринки закончился",  # рассказ, а не заказ
    "включи музыку под работу про это",  # тема — ссылка на разговор
    "поставь таймер для тренировки",  # не музыка
    "включи звук для танцев",
    "давай для работы",
])
def test_the_rest_is_for_the_model(text):
    assert parse_media_command(text).intent is MediaIntent.NONE


@pytest.mark.parametrize("text,occasion", [
    ("калинку под работу на балалайке", "под работу"),
    ("сет про космос для вечеринки и танцев", "для вечеринки и танцев"),
    ("музыку под работу и под вечерний чай погромче", "под работу и под вечерний чай"),
    ("музыку для танцев под гитару", "для танцев"),  # гитара — не занятие, перечень кончился
    ("под небом голубым для сна", "для сна"),
    ("для души включи танцы", ""),  # между предлогом и занятием — не определения
    ("музыку для вечеринки и", "для вечеринки"),
    ("работу", ""),
])
def test_the_occasion_is_a_lead_and_a_known_activity(text, occasion):
    words = text.split()
    first, last = occasion_span(words)
    assert " ".join(words[first:last]) == occasion


def test_moods_are_known_to_the_music_core():
    from rob_box_voice.core import occasion_words

    moods = set(occasion_words._OCCASION_MOOD.values()) | {mood for _stem, mood in occasion_words._QUALITY_MOOD}
    assert moods <= set(MOOD_ENERGY)
    assert occasion_mood([], ["под", "дождь"]) == ""
