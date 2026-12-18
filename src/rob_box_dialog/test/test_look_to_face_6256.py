"""Приметы - чтобы рассказать о человеке другим; с тем, кто перед роботом, - говорят с ним (стенд HIL 18.12.2026).

Стенд HIL 18.12.2026 20:52Z, выкатка №83 (ядро 0.7.158 и приметы ``look`` лица, rob_box_project#6256): робот приехал в
санузел, увидел курящего и сказал ему самому: «Здравствуйте! В санузле правда курят - мужчина в красной куртке, с усами,
сигарета в руке. Уже не в первый раз его здесь застаю, прошу потушить, а он снова курит.» - описал человека ему в лицо,
в третьем лице, как в докладе. Доклад Петру Сергеевичу в 20:57Z - ровно те же приметы, и там они к месту.

Правило ``people_in_speech``: приметы - чтобы рассказать о человеке другим; того, кто перед роботом, называют «вы» и
ему в лицо не описывают.
"""

from rob_box_dialog import knowledge as kn


def _text():
    [rule] = [rule for rule in kn.PROMPT_RULES if rule.key == "people_in_speech"]
    return rule.text


def test_a_look_is_for_telling_others():
    assert "A look is for telling others about someone" in _text()


def test_the_person_in_front_is_spoken_to_not_described():
    text = _text()
    assert "the person in front of you is spoken to («вы»)" in text
    assert "not described to their face" in text


def test_the_look_source_and_the_service_words_stay():
    text = _text()
    assert "face's `look` in `faces`" in text and "never an invented one" in text
    assert "«база лиц»" in text and "«я его уже встречал»" in text
