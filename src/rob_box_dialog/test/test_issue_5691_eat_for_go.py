"""«Теперь есть на кафедру и спроси…» → «Этого я не сделал — скажи ещё раз, что нужно.» (rob_box_project#5691).

Сеанс владельца на стенде этажа 14.12.2026, ядро 0.7.62, журнал ``voice-assistant``:

    15:33:32Z промежуточные гипотезы распознавателя: «робокс теперь едет на кафедру и спроси какое домашнее задани»,
              через 0,07 с - «робокс теперь есть на кафедру и спроси какое домашнее задани»;
    15:33:33Z итог: «робокс теперь есть на кафедру и спроси какое домашнее задание нужно задать»; срез хода
              ``tools(10)`` - без тулов движения: глагола движения в реплике нет;
    15:33:35Z ответ модели ``{"speech": "Еду на кафедру.", "actions": [{"tool": "speak_text", …}]}`` -
              ``invalid:done_claim``; на повторе «Еду на кафедру, спрошу про домашнее задание.» - то же;
    15:33:36Z прозвучала фраза кода «Этого я не сделал — скажи ещё раз, что нужно.».

Модель реплику поняла оба раза - ехать ей было нечем. «Есть» само поездку не открывает («есть в столовой
кто-нибудь?»); командой его делает ответ на вопрос «куда?» сразу за ним (``words.names_where_to``): наречие
направления, предлог цели пути («к», «до») или «в / на» со словом в винительном падеже. Падеж читается по окончанию:
словаря форм в ядре нет, цена правила записана тестом ниже.

LLM нет: ответы модели - заготовки, владельцы - заглушки (``stop_stand``).
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import parse
from rob_box_dialog.session import SessionSnapshot
from rob_box_dialog.tools_view import available_tools, groups_for, motion_led, motion_named, motion_refusal
from rob_box_dialog.turn import Answer, settle
from rob_box_dialog.words import has_word, name_tokens, names_where_to
from stop_stand import SPEAK, TRIP, Checked, engine_for, trip  # noqa: E402 — стенд рядом

#: Реплика хода дословно, как её получила модель (вейк снят воротами адресации).
HEARD = "теперь есть на кафедру и спроси какое домашнее задание нужно задать"
#: Слова модели из того же хода дословно: план и вопрос по приезде. В сеансе тула поездки в срезе не было, и мост
#: судил одни слова (``done_claim``); здесь - тот же ответ с поездкой, которой модели не хватало.
PLAN = "Еду на кафедру."
ASK = "Здравствуйте! Подскажите, какое домашнее задание нужно задать?"
DRIVEN = {"speech": PLAN, "actions": [trip("кафедра"), {"tool": SPEAK, "args": {"text": ASK}}]}


def _names(text, agent="personality"):
    snapshot = SessionSnapshot(agent=agent, session_id="t", epoch=0, started_at=0.0)
    return [tool.name for tool in available_tools(snapshot, text=text, agent=agent)]


# ---------------------------------------------------------------------------------------------------------------
# 1. срез: «есть» + «куда?» головой реплики - команда движения
# ---------------------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("text", [
    HEARD,
    "есть на кафедру",
    "Есть в точку зал.",
    "есть в зал",
    "есть в библиотеку",
    "есть в аудиторию двести один",
    "есть в столовую и купи пирожок",
    "есть в деканат и узнай числится ли он",
    "есть на вахту и спроси кто там главный",
    "есть на базу",
    "есть во двор",
    "есть в здание",                    # средний род на «-ие»: предложный был бы «в здании»
    "есть на первый этаж",
    "есть в эту комнату",
    "есть к лестнице",
    "есть ко мне",
    "есть до кафедры глянь федор иванович там",
    "есть домой",
    "есть сюда",
    "а теперь есть в коридор",          # служебные слова начала реплики - как у «едет»
    "ну давай есть назад",
])
def test_eat_followed_by_where_to_is_a_motion_command(text):
    assert motion_led(text) and motion_named(text)
    snapshot = SessionSnapshot(agent="personality", session_id="t", epoch=0, started_at=0.0)
    assert kn.MOTION_GROUP in groups_for(snapshot, text)
    assert {"navigate_to_waypoint", "move_direction"} <= set(_names(text))
    assert motion_refusal("navigate_to_waypoint", text) is None, "страховка исполнителя поездку не отбивает"


@pytest.mark.parametrize("text", [
    "есть в столовой кто-нибудь",       # предложный: «где?»
    "есть на кафедре кто-нибудь",
    "есть в зале люди",
    "есть в аудитории двести один кто-нибудь",
    "есть на борту вода",               # второй предложный на «-у» - таблицей
    "есть в углу розетка",
    "есть на полу мусор",
    "есть в этом смысл",                # окончания предложного прилагательных и местоимений
    "есть в нем что-то странное",
    "есть в них что-то общее",
    "есть в новых корпусах лифты",
    "есть в залах свободные места",      # предложный множественного числа
    "есть в аудиториях люди",
    "есть в тех краях леса",
    "есть в двух шагах кафе",
    "есть на что посмотреть",
    "есть на завтра планы",
    "есть в 201 кто-нибудь",            # число цифрами падежа не называет
    "есть к тебе вопрос",               # местоимение за «к» - не цель пути
    "есть к вам дело",
    "есть к чаю что-нибудь",
    "есть до сих пор ошибки",
    "есть до завтра время",
    "есть хочу",
    "есть",
    "есть в",                           # голый предлог
    "есть к",
    "есть ли проход на кафедру",        # вопрос: за «есть» не путь
    "есть у тебя точка зал",
    "что есть на кафедру",              # «есть» не головой реплики
    "на кафедру есть проход",
    "там в зал есть проход",
    "хочу есть в зал",
    "расскажи что есть в зал",
])
def test_eat_without_where_to_is_not_a_command(text):
    assert not motion_led(text) and not motion_named(text)
    assert not set(kn.MOTION_TOOLS) & set(_names(text))
    assert motion_refusal("navigate_to_waypoint", text) is not None, "поездку по таким словам исполнитель отбивает"


@pytest.mark.parametrize("text", [
    "есть в большой зал",               # «-ой»: винительный мужского и предложный женского («в большой комнате»)
    "есть на второй этаж",
    "есть в музей",                     # «-ей»: как «в соседней»
    "есть в дом",                       # «-ом»: как «в большом»
    "есть в кафе",                      # несклоняемое: «куда?» и «где?» одной формой
    "есть в столовой и купи пирожок",   # распознаватель отдал предложный вместо винительного (тот же сеанс, 15:25:45Z)
    "есть в аудитории двести один и скажи что ты опоздал",
])
def test_the_price_of_reading_the_case_by_its_ending(text):
    """Что правило пропускает: окончание не отличает «куда?» от «где?» либо распознаватель сам отдал «где?».
    Робот тут отвечает как раньше - честным отказом, человек повторяет. Тест держит границу явной."""
    assert not motion_led(text)
    assert not set(kn.MOTION_TOOLS) & set(_names(text))


@pytest.mark.parametrize("text", ["есть в библиотеку", "теперь есть на кафедру и спроси какое домашнее задание"])
def test_operator_agent_sees_the_trip_tool_too(text):
    names = _names(text, agent="operator")
    assert "navigate_to_waypoint" in names, names
    assert len(names) <= kn.TOOLS_VISIBLE_MAX


# ---------------------------------------------------------------------------------------------------------------
# 2. сверка слов: путь за словом
# ---------------------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("tail, where_to", [
    ("на кафедру", True),
    ("в зал", True),
    ("во двор", True),
    ("к лестнице", True),
    ("до кафедры", True),
    ("домой", True),
    ("", False),
    ("в", False),
    ("на", False),
    ("до", False),
    ("на кафедре", False),
    ("в столовой", False),
    ("в углу", False),
    ("к тебе", False),
    ("кафедру", False),                 # без предлога слово пути не называет: «есть кашу»
    ("зал", False),
    ("хочу домой", False),              # путь - не сразу за словом
])
def test_names_where_to_reads_the_first_two_words(tail, where_to):
    assert names_where_to(name_tokens(tail)) is where_to


def test_the_slip_word_is_not_a_motion_verb_by_itself():
    """Поездку открывает только путь за словом: ни основой глагола, ни формой начала реплики, ни служебным словом
    «есть» не числится - иначе «есть хочу» стало бы командой либо «есть» съедалось бы перед настоящей формой."""
    form = kn.MOTION_SLIP_FORM
    assert not has_word(form, kn.MOTION_VERB_STEMS) and form not in kn.MOTION_VERB_FORMS
    assert form not in kn.MOTION_LEAD_FORMS and form not in kn.MOTION_LEAD_FILLER
    assert not motion_named(form)


def test_tables_hold_whole_lowercase_words_without_yo():
    tables = (kn.WHERE_TO_ADVERBS, kn.WHERE_TO_TOWARDS, kn.WHERE_TO_NOT_A_PLACE, kn.WHERE_TO_OR_AT,
              kn.WHERE_TO_ENDINGS, kn.WHERE_AT_ENDINGS, kn.WHERE_AT_FORMS)
    for table in tables:
        assert len(set(table)) == len(table), "повтор в таблице"
        for word in table:
            assert name_tokens(word) == (word,), word
    assert not set(kn.WHERE_TO_TOWARDS) & set(kn.WHERE_TO_OR_AT), "предлог цели и предлог, где решает падеж, - разные"
    assert not set(kn.WHERE_TO_ADVERBS) & set(kn.WHERE_TO_TOWARDS + kn.WHERE_TO_OR_AT)


def test_every_where_at_form_would_read_as_where_to_without_the_table():
    """В таблице форм «где?» только то, чего окончание не выдаёт: слово на «-у / -ю» или на согласную. Форма,
    которую и так отбивает окончание («столовой», «зале»), в таблице - мёртвый груз."""
    for word in kn.WHERE_AT_FORMS:
        assert not word.endswith(kn.WHERE_AT_ENDINGS), word
        assert word.endswith(kn.WHERE_TO_ENDINGS) or word[-1] in kn.WHERE_TO_LAST_LETTERS, word
        assert not names_where_to(("в", word)) and not names_where_to(("на", word)), word


def test_where_at_endings_all_end_with_a_letter_of_the_zero_ending():
    """Таблица окончаний «где?» нужна только там, где слово кончается буквой нулевого окончания: остальные
    предложные («зале», «аудитории») винительным и так не читаются."""
    for ending in kn.WHERE_AT_ENDINGS:
        assert ending[-1] in kn.WHERE_TO_LAST_LETTERS, ending
    for word in ("зале", "кафедре", "аудитории", "окно", "метро", "завтра"):
        assert not names_where_to(("в", word)), word


# ---------------------------------------------------------------------------------------------------------------
# 3. ход целиком: ответ модели из сеанса с поездкой - валиден, робот едет и говорит по приезде
# ---------------------------------------------------------------------------------------------------------------


@pytest.fixture(autouse=True)
def _short_reply_windows(monkeypatch):
    """После слов на остановке вереница ждёт ответа человека (``test_issue_5756_stop_talk.py``); здесь никто не
    отвечает - окно в один шаг опроса."""
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_AFTER_WORDS_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_STT_LAG_S", 0.0)


def _drive(ports, text):
    async def main():
        engine = engine_for(ports)
        await engine.run(Addressed(text, VOICE))
        await settle(engine)

    asyncio.run(main())


def test_the_heard_phrase_offers_the_trip_and_the_robot_drives_then_asks():
    ports = Checked([Answer(parse(DRIVEN), "stub")])
    _drive(ports, HEARD)
    assert TRIP in ports.asked[0][1], "в срезе хода нет тула поездки - как в сеансе 14.12"
    assert ports.judged == [[]], "ответ модели с поездкой проходит проверку моста"
    assert ports.log == [("ask", HEARD), ("say", PLAN), ("go", "кафедра"), ("say", ASK)]


def test_the_same_words_are_still_a_lie_where_nobody_asked_to_drive():
    """Правило не ослабляет проверку: на вопрос «есть в столовой кто-нибудь» слова «Еду на кафедру.» без поездки -
    по-прежнему ``done_claim``, робот стоит. Тул поездки в срезе есть только предложением (rob_box_project#6159):
    позови его модель - робот спросил бы «Поехать: …?»."""
    ports = Checked([Answer(parse({"speech": PLAN}), "stub")])
    _drive(ports, "есть в столовой кто-нибудь")
    assert ports.asked[0][1][-1] == TRIP and "move_direction" not in ports.asked[0][1]
    assert ports.judged == [[kn.VIOLATION_DONE_CLAIM]]
    assert not [row for row in ports.log if row[0] == "go"]
