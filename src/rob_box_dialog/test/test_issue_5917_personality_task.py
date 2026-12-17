"""Задание личности от ТАРС (rob_box_project#5917): вопрос тула, подтверждение кодом, «сразу отправь», срез и фразы.

Слово владельца 15.12.2026: «чтобы можно было с ТАРС обсудить это задание и подтвердить, либо сказать определённым
образом, чтоб сразу кидал задание». Тул ``personality_task`` (монорепо) без ``confirm`` спрашивает
(``needs_task_confirmation``, вопрос и черновик в данных), «да, отправляй» исполняет код (``tool_ask``); ``confirm``
модели ядро снимает, кроме реплики оператора со словами «сразу отправь» (``ToolQuestion.direct``).
"""

import logging

from rob_box_core.tool_catalog import CATALOG_SOURCE, PACKAGE_SOURCE, TOOL_CATALOG
from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases, tool_ask
from rob_box_dialog.command import Command, ToolCall
from rob_box_dialog.respond import ActionResult, phrase_from_result
from rob_box_dialog.turn import unconfirmed_by_model

TOOL = "personality_task"
QUESTION_KEY = (TOOL, "needs_task_confirmation")
TASK = "Проедь кабинеты 101, 102 и 103, в каждом пошути свежей шуткой и спроси, понравилось ли."


class _Turn:
    wake_words = ("тарс",)

    def __init__(self, text):
        self.text = text
        self.turn_id = "t1"


def _model_call(confirm=True):
    args = {"task": TASK, "confirm": True} if confirm else {"task": TASK}
    return Command(actions=(ToolCall(TOOL, args),))


def test_the_tool_is_in_the_catalog_for_the_operator_and_the_chat():
    """ТАРС и агент чата Telegram (чат 17.12.2026: «передай это личности»); сама личность заданий себе не ставит."""
    entry = next(t for t in TOOL_CATALOG if t.name == TOOL)
    assert entry.operator_visible and entry.telegram_visible and not entry.llm_visible
    assert kn.TOOL_CLASSES[TOOL] == "action.local"


def test_without_confirm_the_tool_asks_and_the_answer_is_judged_by_code():
    question = kn.TOOL_QUESTIONS[QUESTION_KEY]
    assert dict(question.confirm) == {"confirm": True}
    assert tool_ask.answer("да, отправляй", question) is True
    assert tool_ask.answer("отправляй задание личности", question) is True
    assert tool_ask.answer("нет, не отправляй", question) is False
    assert tool_ask.answer("добавь музыку на третьей остановке", question) is None, "правка - ход к модели"


def test_the_models_confirm_is_dropped_unless_the_operator_said_send_now():
    log = logging.getLogger("test")
    asked = unconfirmed_by_model(log, _Turn("тарс, выдай задание личности: объедь три кабинета"), _model_call())
    assert "confirm" not in asked.actions[0].args, "отправку подтверждает оператор, не модель"
    direct = unconfirmed_by_model(log, _Turn("Тарс, сразу отправь личности задание: объедь три кабинета"), _model_call())
    assert direct.actions[0].args["confirm"] is True
    for words in ("без подтверждения кидай личности задание", "не спрашивай, отправляй задание", "отправь сразу"):
        assert unconfirmed_by_model(log, _Turn(words), _model_call()).actions[0].args.get("confirm") is True, words


def test_instructions_for_the_personality_do_not_confirm_sending_a_draft():
    log = logging.getLogger("test")
    for words in (
        "исправь черновик пусть распознает лица камеры без вопросов и доложит и то",
        "пусть личность работает без обсуждения",
        "не спрашивай людей как их зовут",
        "подготовь черновик без подтверждения имён",
        "не отправляй сразу",
        "в черновике напиши сразу отправь отчёт",
        "сразу отправься в столовую",
        "Тарс, не отправляй сразу задание",
        "Тарс, измени черновик, не спрашивай имена",
    ):
        result = unconfirmed_by_model(log, _Turn(words), _model_call())
        assert "confirm" not in result.actions[0].args, words
        assert result.actions[0].args["task"] == TASK


def test_send_now_words_do_not_confirm_other_tools():
    log = logging.getLogger("test")
    call = Command(actions=(ToolCall("topic_publish", {"topic": "/x", "fields": {"data": "a"}, "confirm": True}),))
    kept = unconfirmed_by_model(log, _Turn("сразу отправь в топик /x"), call)
    assert "confirm" not in kept.actions[0].args, "у публикации в топик direct нет - только «да» на вопрос"


def test_the_task_words_open_the_tool_for_the_operator():
    group = kn.TOOL_GROUPS["task"]
    assert group.tools == (TOOL,)
    for words in ("давай обсудим задание для личности", "поручи личности объехать кабинеты"):
        assert any(word.startswith(stem) for word in words.split() for stem in group.stems), words


def test_the_phrases_come_from_the_tool_data():
    question = "Отправляю личности задание: «Проедь кабинеты…»? Скажи «да, отправляй»."
    asked = ActionResult("t1/0", 0, "operator", TOOL, "action.local", "rejected", "needs_task_confirmation",
                         {"question": question, "task": TASK})
    assert phrase_from_result(asked).text == question
    sent = ActionResult("t1/0", 0, "operator", TOOL, "action.local", "done", None,
                        {"summary": "Отправил личности задание (88 знаков).", "chars": 88})
    assert phrase_from_result(sent).text == "Отправил личности задание (88 знаков)."
    assert phrases.text(kn.TOOL_QUESTIONS[QUESTION_KEY].declined) == "Не отправляю, задание личности не ушло."



def test_the_catalog_says_the_personality_speaks_for_itself():
    """Ночная проверка 16.12.2026: ТАРС вложил личности своё имя («Здравствуйте! Я ТАРС…»). Каталог (его видит модель
    оператора) говорит: исполняет личность со своим именем и голосом, реплики - от её лица. Имён продукта нет."""
    entry = next(t for t in TOOL_CATALOG if t.name == TOOL)
    task_description = entry.parameters["properties"]["task"]["description"]
    # #4932: у робота своё описание из JSON, у пакета ядра — встроенное.
    role = "свою роль" if CATALOG_SOURCE == PACKAGE_SOURCE else "свою роль оператора"
    assert "своим именем и голосом" in entry.description
    assert f"своё имя и {role} ей не вкладывай" in entry.description
    assert "без твоего имени" in task_description
    for name in ("ТАРС", "РОББОКС"):
        assert name not in entry.description and name not in task_description
