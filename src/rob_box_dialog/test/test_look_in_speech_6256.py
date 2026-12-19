"""Приметы человека - из поля ``look`` его лица, не выдумкой (rob_box_project#6256, стенд HIL 18.12.2026).

С rob_box_project#6256 у лица есть приметы - раздел «внешность» описания персонажа от модели зрения: поле ``look`` у
лица в ``faces`` контекста восприятия (и «приметы: …» в строке ``people_list``, но этого тула у Личности нет:
``test_prompt_rules_3711``). Правило ``people_in_speech`` говорит, откуда их брать, и что примет, которых робот не
видел, не бывает: пример правила («мужчина в синей куртке, с усами») - образец речи, а не готовые приметы для любого
безымянного.

Стенд HIL 18.12.2026 19:52Z (ядро 0.7.158): «Пётр Сергеевич, в санузле был мужчина с рыжими усами, он курил» - доклад
приметой, без «базы лиц»; приметы теперь есть и у безымянного без клички.
"""

from rob_box_dialog import knowledge as kn


def _text():
    [rule] = [rule for rule in kn.PROMPT_RULES if rule.key == "people_in_speech"]
    return rule.text


def test_the_look_comes_from_the_face_record_or_the_frame():
    text = _text()
    assert "face's `look` in `faces`" in text
    assert "people_list" not in text, "этого тула у Личности нет (test_prompt_rules_3711)"
    assert "what you see now" in text


def test_a_look_is_never_invented():
    assert "never an invented one" in _text()


def test_the_human_way_stays():
    text = _text()
    for word in ("clothes", "hair", "moustache", "glasses", "nickname", "«я его уже встречал»", "«база лиц»"):
        assert word in text, word
