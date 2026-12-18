"""Блокнот маршрута у коммивояжёра: продажа - поручением по приезде, ответ людей - в записи (rob_box_project#6270).

Стенд HIL 18.12.2026 23:04-23:25Z, выкатка №86 (ядро 0.7.161), «кот Бегемот» продаёт газеты:

- круг 2, столовая: «А почём?» - «Всего три рубля, почтеннейший!»; «Нет, спасибо, дороговато.» - «Бегемот не
  настаивает, котяра он гордый». ``memory_save`` - ни одного: отказ с причиной в блокнот не лёг;
- круг 3, снова столовая: та же реклама слово в слово. Реплика остановки была готовой (``speak_text`` после поездки,
  написана до неё), хода по приезде не было - записи места читать некому.

Правило ``stop``: что сказать на остановке, зависит и от того, что робот узнал там в прошлые визиты (продажа,
предложение, опрос) - поездке ``then``, а не готовые слова; то, что стоит знать к следующему визиту, - ``memory_save``
в том ходе, где это узнал, и ответ людей на остановке - такой ход.
"""

from rob_box_dialog import knowledge as kn


def _text():
    [rule] = [rule for rule in kn.PROMPT_RULES if rule.key == "stop"]
    return rule.text


def test_a_sale_or_an_offer_is_a_then_not_ready_words():
    text = _text()
    assert "or on what you learned there on earlier visits (selling, offering, asking people around)" in text
    assert "give that trip a `then` note instead of ready words" in text


def test_the_answer_turn_writes_the_notebook():
    text = _text()
    assert "who bought, who refused and why, who was rude" in text
    assert "in the turn you learn it (an answer there is such a turn)" in text


def test_the_notebook_still_reads_at_arrival():
    assert "`recent_actions` of the arrival turn already holds what you wrote about this" in _text()
