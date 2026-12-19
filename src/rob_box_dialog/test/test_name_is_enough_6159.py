"""Имя, названное в просьбе, - уже достаточно для поиска; о людях - приметами (стенд HIL 18.12.2026 18:11Z).

«Роббокс, съезди в санузел, проверь, курит ли там кто-нибудь, и доложи Петру Сергеевичу» - после перезапуска голоса
(выкатка №79) модель позвала ``memory_search("Пётр Сергеевич")``, память была пуста, и вместо шага ``find_person``
спросила: «Кто такой Пётр Сергеевич… Я его пока не знаю». Правило ``stop`` говорило «роль - имя из памяти; не знаешь -
спроси», модель применила это к имени. Теперь: имя из просьбы - уже достаточно, тул поиска сверяет лица сам
(незнакомое имя код отбивает ``VIOLATION_UNKNOWN_PERSON``), память - только чтобы роль превратить в имя.

Слово владельца в ТГ 18.12.2026 18:13Z: «он мог бы описать его, как он выглядит: приметы, во что одет, усы, причёска».
Правило ``people_in_speech`` называет одежду, причёску, усы, очки.
"""

from rob_box_dialog import knowledge as kn


def _rule(key):
    [rule] = [rule for rule in kn.PROMPT_RULES if rule.key == key]
    return rule


def test_a_name_in_the_request_is_enough_to_search():
    text = _rule("stop").text
    assert "«доложи Петру Сергеевичу»" in text and "is already enough" in text
    assert "do not ask who it is" in text and "do not look that name up in memory" in text
    assert "not a role" in text and "ask who it is before driving" in text, "роль - по-прежнему через память"


def test_people_are_described_by_what_the_robot_saw():
    text = _rule("people_in_speech").text
    for word in ("clothes", "hair", "moustache", "glasses"):
        assert word in text, word
    assert "«я его уже встречал»" in text and "«база лиц»" in text
