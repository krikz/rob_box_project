"""Поручение по приезде - только про это место; доклад человеку в другом месте - отдельный шаг (ядро 0.7.151).

Стенд HIL 18.12.2026, генеральная проверка сборки №72: 11:49Z «съезди в санузел, проверь, курит ли там кто-нибудь, и
доложи Петру Сергеевичу» - план модели из одного шага, «доложи» ушло в поручение по приезде в санузел (ход остановки
ехать не может - доклада не было); 11:59Z «доложи Петру Сергеевичу, что было в санузле» - поиск знакомого без
поручения, робот сказал только «Нашёл: Пётр Сергеевич.». Правило ``stop`` говорило «доклад… is likewise the `then` of
the last trip», и пример «посмотри, кто в кабинете, и доложи → then» учил класть доклад в поручение.

Слово владельца в TG 18.12.2026 12:06Z: не писать гвард под каждый сценарий, а дать модели правильные инструкции.
Поэтому здесь не страж, а общий принцип в инструкции: поручение - только про это место, всё, что просят сделать с
человеком в другом месте, - следующий шаг со своим поручением; у поездки к человеку поручение есть всегда.
"""

from rob_box_dialog import knowledge as kn


def _stop():
    [stop] = [rule for rule in kn.PROMPT_RULES if rule.key == "stop"]
    return stop.text


def test_a_then_is_only_about_its_place_and_the_rest_is_a_step_of_its_own():
    text = _stop()
    assert "A `then` holds only what to do at that place" in text
    assert "one more step of the route after that trip, with its own `then`" in text


def test_a_report_elsewhere_is_a_step_to_that_person_and_a_trip_to_a_person_always_has_a_then():
    text = _stop()
    assert "A report to a person in another place" in text and "is a step to that person" in text
    assert "A trip to a person always has a `then` with what to say there" in text
    assert "likewise the `then` of the last trip" not in text, "старая формулировка учила класть доклад в поручение"


def test_the_command_format_says_the_same_about_the_brief():
    fragment = kn.prompt_fragment()
    assert "Поручение — только про это место: уехать из него нельзя" in fragment
    assert "следующий шаг к нему со своим поручением" in fragment
