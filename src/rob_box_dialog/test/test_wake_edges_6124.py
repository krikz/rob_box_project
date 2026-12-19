"""Вейк посреди длинной фразы - не обращение (rob_box_project#6124).

17.12.2026 12:44-12:45Z владелец включил рядом с роботом аудио-историю про робота: микрофон резал сплошную речь на
куски по 11-15 с, в каждом было слово «робот» - и каждый кусок стал адресованным ходом (8 ответов модели за 40 с,
владелец: «будто он этот ввод делит на чанки и отдельно части продумывает»). Замер Loki 11-17.12 (2191 принятая фраза,
315 с вейком): вейк не в первых и не в последних трёх словах - 19 фраз; 17 из них - рассказ о роботе в третьем лице
(13-53 слова), 2 настоящих обращения - по 11 слов. Правило: во фразе от ``WAKE_EDGE_PHRASE_WORDS`` слов вейк зовёт
робота, только задевая первые или последние ``WAKE_EDGE_WORDS`` слов; короче - как раньше. Фраза без обращения - фон
бэклога: «робот, что скажешь?» отвечает на рассказ целиком.
"""

import pytest

from rob_box_dialog import alone
from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import (
    ALONE_PHRASE, NO_WAKE, SOURCE_OPERATOR, VOICE, WAKE_MID_STORY, Addressed, NotAddressed, decide, decide_in_session,
)
from rob_box_dialog.backlog import Backlog, Heard
from rob_box_dialog.session import Session
from rob_box_dialog.words import has_wake_word, wake_addresses
from robot_wake_fixture import ROBOT_WAKE  # noqa: E402 — тестовый профиль робота

T0 = 1000.0
WAKES = list(ROBOT_WAKE)

#: Рассказ о роботе в третьем лице (по фразам замера): вейк четвёртым-пятым словом длинной фразы.
STORIES = [
    "и тогда маленький робот впервые испытал одиночество потому что все его друзья уехали в другой город",
    "вот смотрите когда робот увидит ваше лицо он запомнит его и потом будет здороваться с вами по имени",
    "я тебе сказал что робот стоит на кирпичах потому что колёса у него ещё не приехали из китая",
    "вчера вечером это робот проехался по этажу и нарисовал карту всех аудиторий и коридоров сам",
]
#: Настоящие обращения замера с вейком в середине - по 11 слов, короче порога (#5522: счёт робота перед «робот стоп»).
SHORT_CALLS = [
    "семь восемь восемь робот стоп лучше скажи сколько сейчас времени пожалуйста",
    "девять десять десять робот и после каждого числа делай паузу пожалуйста",
]
#: Длинные обращения: вейк в начале или в конце фразы.
LONG_CALLS = [
    "робот послушай какую историю я сегодня услышал по радио пока ехал утром на работу",
    "ну робот послушай какую историю я сегодня услышал по радио пока ехал утром на работу",
    "я сегодня услышал по радио очень интересную историю про космос хочешь расскажу тебе робот",
    "я сегодня услышал по радио очень интересную историю про космос робот хочешь расскажу",
]


def _heard(text, t=T0, source="respeaker"):
    return Heard(text=text, t=t, source=source, utterance_id="u1")


def _words(text):
    return len(text.split())


def test_the_fixtures_are_what_they_claim():
    """Рассказы - длинные, вейк в них один и посреди; обращения замера - короче порога."""
    for story in STORIES:
        assert _words(story) >= kn.WAKE_EDGE_PHRASE_WORDS and has_wake_word(story, WAKES), story
    for call in SHORT_CALLS:
        assert _words(call) == kn.WAKE_EDGE_PHRASE_WORDS - 1 and has_wake_word(call, WAKES), call
    for call in LONG_CALLS:
        assert _words(call) >= kn.WAKE_EDGE_PHRASE_WORDS, call


@pytest.mark.parametrize("story", STORIES)
def test_a_wake_in_the_middle_of_a_long_phrase_does_not_call(story):
    assert not wake_addresses(story, WAKES)


@pytest.mark.parametrize("call", SHORT_CALLS + LONG_CALLS)
def test_short_phrases_and_long_edges_still_call(call):
    assert wake_addresses(call, WAKES)


def test_the_threshold_is_twelve_words_and_the_edges_three():
    """11 слов с вейком пятым - зовёт (как раньше); 12 - уже нет. Третье слово - край, четвёртое - середина."""
    eleven = "мы тут вчера долго робот обсуждали как лучше сделать новую карту"
    assert _words(eleven) == 11 and wake_addresses(eleven, WAKES)
    twelve = eleven + " этажа"
    assert not wake_addresses(twelve, WAKES)
    third = "мы тут робот вчера долго обсуждали как лучше сделать новую карту этажа"
    assert wake_addresses(third, WAKES)
    third_from_end = "мы тут вчера долго обсуждали как лучше сделать новую карту робот этажа сегодня"
    assert wake_addresses(third_from_end, WAKES)
    fourth_from_end = "мы тут вчера долго обсуждали как лучше сделать новую робот карту этажа сегодня"
    assert not wake_addresses(fourth_from_end, WAKES)


def test_a_two_word_wake_counts_by_where_it_touches_the_edge():
    """«роб бокс» задевает третье слово - край; начинается четвёртым - середина."""
    assert "роб бокс" in WAKES
    head = "ну слушай роб бокс какую историю я сегодня услышал по радио пока ехал"
    assert wake_addresses(head, WAKES)
    middle = "ну вот слушай роб бокс тоже был в той истории которую я сегодня услышал"
    assert not wake_addresses(middle, WAKES)


def test_without_a_wake_table_everything_is_addressed():
    """Режим «без вейка» (пустая таблица) - как у ``has_wake_word``: всё адресовано."""
    assert wake_addresses(STORIES[0], [])


@pytest.mark.parametrize("story", STORIES)
def test_the_story_goes_to_the_backlog_with_its_own_reason(story):
    assert decide(_heard(story), Backlog(), WAKES) == NotAddressed(WAKE_MID_STORY)


def test_a_phrase_without_any_wake_keeps_the_old_reason():
    phrase = "мы тут вчера долго обсуждали как лучше сделать новую карту этажа и коридоров"
    assert decide(_heard(phrase), Backlog(), WAKES) == NotAddressed(NO_WAKE)


@pytest.mark.parametrize("call", SHORT_CALLS + LONG_CALLS)
def test_calls_are_voice_turns(call):
    decision = decide(_heard(call), Backlog(), WAKES)
    assert isinstance(decision, Addressed) and decision.source == VOICE


def test_after_the_story_a_call_answers_it_whole():
    """Рассказ лёг фоном; «робот, что скажешь?» - ход с рассказом в фоне (а не восемь ходов на куски)."""
    backlog = Backlog()
    for n, story in enumerate(STORIES):
        heard = _heard(story, t=T0 + 12 * n)
        assert isinstance(decide(heard, backlog, WAKES), NotAddressed)
        backlog.add(heard)
    decision = decide(_heard("робот что скажешь", t=T0 + 50), backlog, WAKES)
    assert isinstance(decision, Addressed) and decision.source == VOICE
    assert [entry["text"] for entry in decision.background] == STORIES


def test_the_operator_and_the_chat_are_addressed_as_before():
    """ТАРС в шлеме и чат Telegram адресованы всегда - правило только для микрофона."""
    for source in (SOURCE_OPERATOR, "telegram"):
        decision = decide(_heard(STORIES[0], source=source), Backlog(), WAKES)
        assert isinstance(decision, Addressed) and decision.source == source


def test_in_the_alone_mode_the_story_is_a_turn():
    """«Мы наедине» (#5972): робот слушает всё без вейка - и рассказ тоже, как любую фразу режима."""
    session = Session("personality", clock=lambda: T0)
    alone.apply(session, kn.ALONE_ON_KIND)
    decision = decide_in_session(_heard(STORIES[1]), Backlog(), WAKES, session.snapshot)
    assert isinstance(decision, Addressed) and decision.source == ALONE_PHRASE
    assert decision.text == STORIES[1]
