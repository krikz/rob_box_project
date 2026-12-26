"""Слова Шифу об очереди канала: код понимает просьбу целиком или не берётся за неё (#6310, разбор 24.12).

«Поставь этот пост раньше» студия не умела. Ошибка здесь стоит поста не в тот день, поэтому незнакомое слово значит
«просьба не об очереди» — сообщение идёт дальше, к агенту студии. Посты в тестах выдуманы, сеть не нужна.
"""

import sys
from datetime import datetime, timezone
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import channel_lib as lib  # noqa: E402
import studio_queue_words as words  # noqa: E402

UTC = timezone.utc
FRIDAY = datetime(2026, 12, 25, 21, 0, tzinfo=UTC)
LAST = words.LAST

QUEUE = (
    ("901", "26", "Робот читает реп", "Снято в мастерской одним дублем.", "#роббокс #голос #дневник"),
    ("902", "29", "Звонок старого телефона", "Робот узнаёт мелодию Nokia с двух нот.", "#роббокс #музыка #дневник"),
    ("903", "31", "Склад в 3D за один проход", "Облако точек: 88 % пола за час.", "#роббокс #симуляция #цифры"),
    ("904", "02", "Теперь роботы поют хором", "Каждый голос идёт по своей партитуре.", "#роббокс #музыка #дневник"),
)


def plan():
    found = []
    for number, day, title, body, tags in QUEUE:
        month, year = (1, 2027) if day == "02" else (12, 2026)
        slot = datetime(year, month, int(day), 10, 0, tzinfo=UTC)
        post = lib.Post(
            path=Path(f"{number}-post.md"), status="approved", media="", not_before=slot, message_id=None,
            posted_at=None, hashtags=tags.split(), body=f"<b>{title}</b>\n\n{body}\n\n{tags}",
        )  # fmt: skip
        found.append((post, slot))
    return found


RAP, PHONE, STORE, CHOIR = (f"{number}-post.md" for number, *_rest in QUEUE)


def read(text, about="", undo=False):
    request = words.read(text, plan(), about, now=FRIDAY, undo=undo)
    return {key: value for key, value in request.items() if key not in ("named", "choice")} if request else None


@pytest.mark.parametrize(
    "text, post, index",
    [
        ("хор поставь первым", CHOIR, 0),
        ("Короче давай пост про хор первым", CHOIR, 0),
        ("можно хор первым?", CHOIR, 0),
        ("в первую очередь выпусти хор", CHOIR, 0),
        ("Рэп в самый конец", RAP, LAST),  # в посте «реп», Шифу пишет «рэп»
        ("нокию на второе место", PHONE, 1),  # в посте «Nokia», и только в тексте
        ("хор на 2 место", CHOIR, 1),  # место, а не второе января
        ("поставь первым пост, где роботы поют", CHOIR, 0),  # «где» внутри просьбы — не вопрос
        ("поставь склад следующим", STORE, 0),
        ("обход склада первым", None, None),  # «обход» — слово не из очереди: просьба понята не вся
        ("Склад в 3D за один проход — первым", STORE, 0),  # заголовок целиком, «за» внутри него — не место
        ("рэп на завтра", RAP, 0),
        ("хор в четверг", CHOIR, 2),
        ("хор на 29.12", CHOIR, 1),
        ("хор на 2 января", CHOIR, 3),
        ("хор на 31-е", CHOIR, 2),
    ],
)
def test_one_post_and_one_place(text, post, index):
    assert read(text) == ({"do": "place", "post": post, "index": index} if post else None)


@pytest.mark.parametrize(
    "text, by",
    [("хор пораньше", -1), ("хор раньше", -1), ("рэп отложи", 1), ("рэп потом", 1), ("рэп попозже", 1)],
)
def test_earlier_and_later_move_by_one_slot(text, by):
    assert read(text)["do"] == "shift" and read(text)["by"] == by


@pytest.mark.parametrize(
    "text, side, post, other",
    [
        ("хор перед рэпом", "before", CHOIR, RAP),
        ("хор раньше рэпа", "before", CHOIR, RAP),
        ("хор вместо рэпа", "before", CHOIR, RAP),
        ("после склада поставь рэп", "after", RAP, STORE),
        ("рэп сразу после хора", "after", RAP, CHOIR),
        ("поменяй местами хор и рэп", "swap", CHOIR, RAP),
    ],
)
def test_a_place_next_to_another_post(text, side, post, other):
    assert read(text) == {"do": side, "post": post, "other": other}


@pytest.mark.parametrize(
    "text",
    [
        "сначала хор, потом рэп, потом склад",
        "давай сначала выпустим хор, а потом рэп и склад",
        "хор первым, рэп вторым, склад третьим",
        "первым хор, третьим склад, вторым рэп",
        "порядок такой: хор, рэп, склад",
    ],
)
def test_several_posts_in_a_row(text):
    assert read(text) == {"do": "head", "posts": [CHOIR, RAP, STORE]}


def test_a_day_without_a_slot_offers_the_nearest_one():
    assert read("хор на 28 декабря") == {"do": "offer", "post": CHOIR, "index": 1, "day": "2026-12-28"}


def test_two_matching_posts_are_a_question_not_a_guess():
    request = words.read("музыку первой", plan(), now=FRIDAY)
    assert request["post"] == "" and request["choice"] == [PHONE, CHOIR], "хештег #музыка у обоих"


def test_the_post_at_hand_needs_no_name():
    """Ответ на пост или только что одобренный: «поставь его первым». Без глагола — только «первым» и «последним»."""
    assert read("поставь этот пост раньше", about=STORE) == {"do": "shift", "post": STORE, "by": -1}
    assert read("первым", about=STORE) == {"do": "place", "post": STORE, "index": 0}
    assert read("поставь перед рэпом", about=STORE) == {"do": "before", "post": STORE, "other": RAP}
    assert read("хор первым", about=STORE)["post"] == CHOIR, "названный пост важнее того, что на слуху"
    # настоящие сообщения ноября: просьба о новом черновике, а не о месте в очереди
    assert read("давай дальше материал", about=STORE) is None
    assert read("Следующий", about=STORE) is None


@pytest.mark.parametrize(
    "text",
    [
        "что в очереди?",
        "Что там в очереди",
        "покажи очередь",
        "покажи, что в очереди",
        "когда выйдет хор?",
        "что выйдет завтра?",
        "какой пост следующий?",
        "в очереди хор и рэп?",
    ],
)
def test_a_question_about_the_queue_shows_it(text):
    assert read(text) == {"do": "show"}


def test_undo_by_words_only_right_after_a_move():
    assert read("верни как было", undo=True) == {"do": "undo"} == read("верни рэп", undo=True)
    assert read("верни как было") is None
    assert read("рэп верни первым", undo=True) == {"do": "place", "post": RAP, "index": 0}, "названо место"


@pytest.mark.parametrize("text", ["сними рэп с очереди", "убери рэп из очереди", "не публикуй рэп", "рэп не выпускай"])
def test_a_post_is_taken_off_the_queue(text):
    assert read(text) == {"do": "drop", "post": RAP}


def test_taking_off_names_the_queue_or_the_publication():
    """«Убери рэп» — правка черновика: у студии это слово значит «вырежи из поста»."""
    assert read("убери рэп") is None and read("убери хор из поста") is None
    assert read("не публикуй рэп завтра") is None, "завтра — нет, а когда — не сказано"
    assert read("сними его с очереди", about=STORE) == {"do": "drop", "post": STORE}
    assert read("не публикуем", about=STORE) is None, "о каком посте — не сказано"


@pytest.mark.parametrize(
    "text",
    [
        "хор не первым",
        "не ставь хор первым",
        "первым кадром поставь робота",
        "сделай пост про склад завтра",
        "хор после нового года",
        "хор до субботы",
        "почему хор первый?",
        "в очереди хор и рэп",
        "потом хор",
        "последний пост поставь первым",
        "Так и что с постом?",
        "Отлично! публикуем!",
        "Для видео возьми самый длинный заезд робота",
        "хор",
        "завтра",
        "",
    ],
)
def test_anything_not_understood_word_by_word_is_left_to_the_agent(text):
    assert read(text) is None


def test_a_word_matches_its_forms_but_not_its_lookalikes():
    for first, second in (("хора", "хором"), ("рэпа", "реп"), ("мастерскую", "мастерская"), ("звонка", "звонок")):
        assert words._same(first, second), (first, second)
    for first, second in (("нокию", "nokia"), ("нокией", "nokia"), ("яндекса", "yandex"), ("3д", "3d")):
        assert words._same(first, second), (first, second)
    # «блин где этот пост?» (09.11) находил пост со словом «ближе»
    for first, second in (("хор", "хорошо"), ("пол", "после"), ("блин", "ближе"), ("робот", "робость")):
        assert not words._same(first, second), (first, second)
