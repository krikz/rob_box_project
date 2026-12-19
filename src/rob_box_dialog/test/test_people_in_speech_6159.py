"""О людях в речи - как человек, без служебных слов (стенд HIL №77 18.12.2026, rob_box_project#6159).

Доклады Петру Сергеевичу 15:46Z и 16:04Z: «в санузле был курящий - человек с усами, из базы лиц, имени не знаю»,
«опять курил тот же усатый мужчина из базы лиц, имени не знаю». «База лиц» - слова описания тула
(``get_perception_context``: «запись в базе лиц»), людям они ни к чему. Правило ``people_in_speech``: без имени -
кличкой или приметой, «я его уже встречал»; «база лиц», «запись», «id», «профиль» вслух не говорить.
"""

from rob_box_dialog import knowledge as kn


def _rule():
    [rule] = [rule for rule in kn.PROMPT_RULES if rule.key == "people_in_speech"]
    return rule


def test_the_rule_is_the_personality_s_and_lands_in_its_prompt():
    rule = _rule()
    assert rule.agents == (kn.AGENTS[0],)
    assert f"- {rule.text}" in kn.prompt_rules(kn.AGENTS[0]).splitlines()


def test_the_rule_names_the_service_words_and_the_human_way():
    text = _rule().text
    for word in ("«база лиц»", "«запись»", "«id»", "«профиль»"):
        assert word in text, word
    assert "«я его уже встречал»" in text and "nickname" in text
