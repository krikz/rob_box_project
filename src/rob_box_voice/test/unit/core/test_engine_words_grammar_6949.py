"""Слова движка — путь, а не название (rob_box_project#6949): «включи клубняк вживую» — заказ клубного трека синтезом.

До правки грамматика разбирала «включи клубняк вживую» / «на синтезаторе» как ``PLAY_NAMED`` с именем «вживую» / «на
синтезаторе»: слово стиля родовое и уходило, слово движка оставалось названием — живой синтез (дирижёр вариаций #6949)
не включался. Путь по словам движка решает тул по полной реплике (``heard_text``, ``rob_box_music.source.ask_engine``).
"""

import pytest

from rob_box_voice.core.media_command_grammar import MediaIntent, parse_media_command


@pytest.mark.parametrize("text,intent,name", [
    ("включи клубняк вживую", MediaIntent.REQUEST_MUSIC, "клубняк"),
    ("Робот, включи клубняк вживую.", MediaIntent.REQUEST_MUSIC, "клубняк"),  # фраза акта core_pin_live_v1
    ("включи клубняк на синтезаторе", MediaIntent.REQUEST_MUSIC, "клубняк"),
    ("сыграй на синтезаторе клубняк", MediaIntent.REQUEST_MUSIC, "клубняк"),
    ("сыграй вживую клубняк", MediaIntent.REQUEST_MUSIC, "клубняк"),
    ("сыграй на синтезаторе клубный бит", MediaIntent.REQUEST_MUSIC, "клубный бит"),  # было NONE (модель)
    ("сыграй токкату на синтезаторе", MediaIntent.PLAY_NAMED, "токкату"),
    ("поставь клубный трек на синте", MediaIntent.REQUEST_MUSIC, "клубный трек"),
    ("сыграй калинку на синтезаторе", MediaIntent.PLAY_NAMED, "калинку"),
    ("сыграй на ренардо токкату", MediaIntent.PLAY_NAMED, "токкату"),
    ("включи клубняк", MediaIntent.REQUEST_MUSIC, "клубняк"),
])
def test_engine_words_are_the_path_not_the_title(text, intent, name):
    command = parse_media_command(text)
    assert command.intent is intent and command.name == name, command


@pytest.mark.parametrize("text", ["включи диджей сет вживую", "включи диджей сет на синтезаторе"])
def test_a_set_with_engine_words_is_still_a_set(text):
    assert parse_media_command(text).intent is MediaIntent.DJ


@pytest.mark.parametrize("text,intent", [
    ("спой песню вживую", MediaIntent.GENERATE),  # петь просят: «вживую» — не движок (путь назван), как было
    ("сгенерируй трек вживую", MediaIntent.GENERATE),
])
def test_words_of_another_path_keep_their_meaning(text, intent):
    assert parse_media_command(text).intent is intent


def test_n502_free_words_still_go_to_the_model():
    """Марафон n502 «сыграй на синтезаторе спокойный ночной бит под пайку» — свободные слова (настроение, повод): как и до
    правки, решает модель (``NONE``), а движок она берёт из ``heard_text``."""
    assert parse_media_command("сыграй на синтезаторе спокойный ночной бит под пайку").intent is MediaIntent.NONE
