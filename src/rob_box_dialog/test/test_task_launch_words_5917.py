"""«Запускаем» - согласие на черновик задания личности (rob_box_project#5917, сеанс владельца 16.12.2026 12:23Z).

На готовый черновик владелец сказал ТАРС «запускаем», а не «да, отправляй». Глаголы запуска (``knowledge.TASK_LAUNCH_VERBS``)
в вопросе тула ``personality_task`` - такое же согласие, как «отправляй»: «да» исполняет код тем же вызовом с ``confirm``.
Ответ - только реплика целиком из слов ответа: «запусти музыку» решает модель, «нет, не запускай» - отказ.
"""

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.tool_ask import answer

QUESTION = kn.TOOL_QUESTIONS[("personality_task", "needs_task_confirmation")]


@pytest.mark.parametrize(
    "text",
    ["запускаем", "Запускай!", "давай запускай", "да, запускаем", "запусти", "поехали", "погнали", "начинай",
     "стартуй", "запускай задание", "да, отправляй"],
)
def test_launch_words_confirm_the_task(text):
    assert answer(text, QUESTION) is True


@pytest.mark.parametrize("text", ["нет, не запускай", "не запускай", "нет"])
def test_no_still_declines(text):
    assert answer(text, QUESTION) is False


@pytest.mark.parametrize(
    "text",
    ["запусти музыку", "давай добавим спецэффекты", "запускаем, но сначала поправь шаг два", "давай"],
)
def test_anything_more_is_not_an_answer(text):
    assert answer(text, QUESTION) is None


def test_launch_words_are_only_for_the_task_question():
    """Удаление трека «запускай» не подтверждает: необратимое - только своим глаголом и «да»."""
    library = kn.TOOL_QUESTIONS[(kn.LIBRARY_TOOL, "needs_confirmation")]
    assert answer("запускай", library) is None
