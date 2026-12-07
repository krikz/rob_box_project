"""Пульт лиц в Telegram, вторая часть (#4505): потолок снимков за ход, перенос группы ``faces`` на следующий ход,
``say_aloud`` в чате только по явной просьбе озвучить (ADR-0148: решает код, а не правило в промпте)."""

import asyncio
import logging

import pytest

from rob_box_dialog import action_chain
from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import SOURCE_TELEGRAM, Addressed
from rob_box_dialog.command import Command, Invalid, ToolCall, parse, unkept_done_claims, validate
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session
from rob_box_dialog.tools_view import available_tools, groups_for
from rob_box_dialog.turn import Answer, TurnEngine, aloud_as_answer, carried_groups, query_answer, unasked_aloud
from rob_box_dialog.words import done_claims

FACES = {"people_list", "person_photo", "name_person"}
LOG = logging.getLogger("t4505")


class _Turn:
    def __init__(self, text="", pickup=False):
        self.text, self.pickup, self.turn_id = text, pickup, "t1"
        self.wake_words = None  # таблица вейков хода (``turn._Turn.wake_words``): сессия теста без профиля


class Ports:
    def __init__(self, answers):
        self.answers, self.asked, self.executed, self.said = list(answers), [], [], []

    async def ask(self, messages, tools, timeout_s):
        self.asked.append({t.name for t in tools})
        return self.answers.pop(0)

    async def execute(self, actions, snapshot, turn_id):
        self.executed += [(c.tool, dict(c.args)) for c in actions]
        return [
            ActionResult(
                f"{turn_id}/{n}",
                snapshot.epoch,
                snapshot.agent,
                c.tool,
                kn.TOOL_CLASSES[c.tool],
                "done",
                None,
                dict(c.args),
            )
            for n, c in enumerate(actions)
        ]

    def say(self, turn_id, epoch, text, voice=None, emotion=None):
        self.said.append(text)
        return f"sp{len(self.said)}"

    def stage(self, *a, **k):
        pass

    def cancel_speech(self, epoch, reason, boundary="as_requested"):
        pass

    def stop_perform(self, how):
        return False

    def intent(self, turn_id, epoch, kind):
        pass

    def perform(self, turn_id, epoch, perf, edit):
        return None


class _Clock:
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now


def _engine(ports, clock=None):
    ids = iter(f"t{n}" for n in range(1, 100))
    kwargs = {"system_prompt": "Ты робот.", "new_id": lambda: next(ids)}
    if clock is not None:
        kwargs["clock"] = clock
    return TurnEngine(Session("telegram"), ports, **kwargs)


def _run(engine, text):
    asyncio.run(engine.run(Addressed(text, SOURCE_TELEGRAM)))


# --- 4. снимки лиц: чтение, не вереница -----------------------------------------------------------------------


def _photos(n):
    return tuple(ToolCall("person_photo", {"id": f"{i:08x}"}) for i in range(n))


def test_photos_are_reads_and_never_a_chain():
    """Потолка «три за ход» больше нет (ADR-0165 этап 3): снимки - ``query``, команда с ними идёт разом, как раньше."""
    assert not action_chain.runs_as_chain(_photos(5))
    deletes = tuple(ToolCall("delete_waypoint", {"name": f"т{i}"}) for i in range(5))
    assert not action_chain.runs_as_chain(_photos(5) + deletes)


def test_the_model_may_send_ten_photos():
    assert kn.ACTIONS_ACCEPT_MAX == 10


def test_ten_photos_all_reach_the_executor_in_one_turn():
    ports = Ports(
        [
            Answer(Command(actions=_photos(10)), "deepseek"),
            Answer(Command(speech="Снимки выше."), "deepseek"),
        ]
    )

    _run(_engine(ports), "пришли снимки")

    assert ports.executed == [("person_photo", {"id": f"{n:08x}"}) for n in range(10)]


def test_the_eleventh_photo_is_rejected_by_the_existing_action_limit():
    raw = {"actions": [{"tool": "person_photo", "args": {"id": f"{n:08x}"}} for n in range(11)]}
    result = validate(parse(raw), [kn.PHOTO_TOOL], Session("telegram").snapshot)
    assert isinstance(result, Invalid) and result.reason == "too_many_actions"


# --- 3. перенос группы faces ----------------------------------------------------------------------------------


def _names(text, carry=()):
    return {t.name for t in available_tools(Session("telegram").snapshot, None, "telegram", text, carry=carry)}


@pytest.mark.parametrize("text", ["ну пришли их", "а ещё?", "покажи остальные", "давай"])
def test_followup_without_face_words_keeps_faces_tools_after_a_faces_turn(text):
    assert FACES <= _names(text, carry=(kn.FACES_GROUP,))
    assert not FACES & _names(text)


def test_another_topic_beats_the_carry():
    snap = Session("telegram").snapshot
    assert kn.FACES_GROUP not in groups_for(snap, "включи музыку", carry=(kn.FACES_GROUP,), agent="telegram")


def test_voice_agent_never_gets_faces_through_carry():
    names = {
        t.name
        for t in available_tools(
            Session("personality").snapshot, None, "personality", "а ещё?", carry=(kn.FACES_GROUP,)
        )
    }
    assert not FACES & names


@pytest.mark.parametrize("tool", ["people_list", "person_photo"])
def test_carried_groups_come_from_called_tools_only(tool):
    assert carried_groups([tool]) == (kn.FACES_GROUP,)
    assert carried_groups(["get_current_time"]) == ()


def test_engine_carries_faces_to_the_next_turn_of_the_same_source_then_drops_it():
    ports = Ports(
        [
            Answer(Command(actions=(ToolCall("name_person", {"id": "fff371fe", "name": "Кирилл"}),)), "deepseek"),
            Answer(Command(), "deepseek"),
            Answer(Command(), "deepseek"),
        ]
    )
    engine = _engine(ports)
    _run(engine, "назови fff371fe Кириллом")
    _run(engine, "а ещё?")
    assert FACES <= ports.asked[1]
    _run(engine, "а ещё?")  # второй ход тулов faces не звал - переноса нет
    assert not FACES & ports.asked[-1]


# --- 5. say_aloud в чате только по явной просьбе --------------------------------------------------------------


def _aloud():
    return Command(actions=(ToolCall(kn.ALOUD_TOOL, {"text": "привет"}),))


@pytest.mark.parametrize("text", ["скажи вслух привет", "озвучь это", "произнеси привет", "Озвучи, пожалуйста"])
def test_explicit_aloud_request_keeps_say_aloud(text):
    cmd = _aloud()
    assert unasked_aloud(LOG, _Turn(text), "telegram", cmd) is cmd


@pytest.mark.parametrize("text", ["привет, как дела", "покажи лица", "расскажи про погоду"])
def test_say_aloud_without_a_request_is_dropped_with_a_logged_reason(text, caplog):
    with caplog.at_level(logging.INFO):
        out = unasked_aloud(LOG, _Turn(text), "telegram", _aloud())
    assert out.actions == () and "say_aloud отброшен" in caplog.text


def test_other_agents_and_other_actions_are_untouched():
    cmd = _aloud()
    assert unasked_aloud(LOG, _Turn("привет"), "personality", cmd) is cmd
    other = Command(actions=(ToolCall("name_person", {"id": "fff371fe", "name": "К"}), *_aloud().actions))
    out = unasked_aloud(LOG, _Turn("привет"), "telegram", other)
    assert [a.tool for a in out.actions] == ["name_person"]


# --- 5a. отброшенный say_aloud не уносит ответ (rob_box_project#5268) ----------------------------------------

DAY = "Мой день — смена на колёсах. Утром зарядка и самопроверка, днём встречи и разговоры."


def _answer_in_aloud(text=DAY):
    return Command(actions=(ToolCall(kn.ALOUD_TOOL, {"text": text}),))


def test_dropped_say_aloud_that_was_the_whole_answer_becomes_the_chat_reply(caplog):
    # Живая приёмка 07.12: на вопрос в чате модель ответила одним say_aloud, код его отбросил - чат получил молчание.
    with caplog.at_level(logging.INFO):
        out = unasked_aloud(LOG, _Turn("расскажи подробнее про свой рабочий день"), "telegram", _answer_in_aloud())
    assert out.actions == () and out.speech == DAY
    assert "say_aloud отброшен" in caplog.text and "ушёл ответом в чат" in caplog.text


def test_own_words_of_the_command_are_not_replaced_by_the_dropped_text():
    said = Command(speech="Вот мой день.", actions=_answer_in_aloud().actions)
    out = unasked_aloud(LOG, _Turn("расскажи про свой день"), "telegram", said)
    assert out.actions == () and out.speech == "Вот мой день."


def test_dropped_text_does_not_join_other_actions():
    # Об исходе действия говорит код; слова рядом с действиями были бы VIOLATION_SPEECH_WITH_ACTIONS.
    both = Command(actions=(ToolCall("name_person", {"id": "fff371fe", "name": "К"}), *_answer_in_aloud().actions))
    out = unasked_aloud(LOG, _Turn("расскажи про свой день"), "telegram", both)
    assert [a.tool for a in out.actions] == ["name_person"] and out.speech is None


def test_overlong_dropped_text_is_cut_like_any_speech():
    long_text = " ".join(["Это предложение ответа робота о его дне."] * 20)
    out = unasked_aloud(LOG, _Turn("расскажи про свой день"), "telegram", _answer_in_aloud(long_text))
    assert out.speech and len(out.speech) <= kn.SPEECH_ACCEPT_MAX_CHARS
    assert out.speech.startswith("Это предложение ответа робота о его дне.")


@pytest.mark.parametrize("args", [{}, {"text": ""}, {"text": "  \x07 "}, {"text": None}])
def test_dropped_call_without_words_gives_no_reply(args):
    empty = Command(actions=(ToolCall(kn.ALOUD_TOOL, args),))
    out = unasked_aloud(LOG, _Turn("расскажи про свой день"), "telegram", empty)
    assert out.actions == () and out.speech is None


def test_control_characters_are_removed_and_line_breaks_stay():
    calls = (
        ToolCall(kn.ALOUD_TOOL, {"text": "Первая\x00 строка.\nВторая."}),
        ToolCall(kn.ALOUD_TOOL, {"text": "Третья."}),
    )
    assert aloud_as_answer(Command(), calls) == "Первая строка.\nВторая.\nТретья."


def test_turn_with_the_answer_in_say_aloud_replies_in_chat_and_stays_silent_aloud():
    ports = Ports([Answer(_answer_in_aloud(), "deepseek")])

    done = asyncio.run(_engine(ports).run(Addressed("расскажи подробнее про свой рабочий день", SOURCE_TELEGRAM)))

    assert ports.said == [DAY], "ответ модели дошёл до чата"
    assert ports.executed == [], "динамики молчат: озвучить человек не просил"
    assert (done.stage, done.status) == ("done", "finished"), (done.stage, done.status, done.reason)


# --- 6. обещание снимков без person_photo ----------------------------------------------------------------------


PHOTO_SEND_PROMISE = "Сейчас пришлю снимки всех, кого видел сегодня."


@pytest.mark.parametrize("text", [PHOTO_SEND_PROMISE, "Отправлю фото в чат."])
def test_photo_send_promises_are_recognized(text):
    assert done_claims(text) == ("photo_send",)


@pytest.mark.parametrize(
    "text",
    [
        "Не пришлю фото без разрешения.",
        "Пришлю ссылку в чат.",
        "Китайский зонд прислал новые снимки Луны.",
    ],
)
def test_other_send_words_are_not_photo_claims(text):
    assert done_claims(text) == ()


def test_live_photo_promise_with_only_say_aloud_is_a_done_claim_violation():
    raw = {
        "speech": PHOTO_SEND_PROMISE,
        "actions": [{"tool": kn.ALOUD_TOOL, "args": {"text": PHOTO_SEND_PROMISE}}],
    }
    result = validate(parse(raw), [kn.PHOTO_TOOL, kn.ALOUD_TOOL], Session("telegram").snapshot)
    assert isinstance(result, Invalid) and result.reason == kn.VIOLATION_DONE_CLAIM
    assert kn.PHOTO_TOOL in result.all[0].allowed


def test_a_promise_without_a_send_is_not_success():
    """«Пришлю снимки» без тула отправки — не успех. Вызов person_photo без факта send_photo фразы успеха не даёт."""
    promise = Command(speech="Сейчас пришлю снимки.", actions=())
    assert unkept_done_claims(promise) == ("photo_send",)
    queued = ActionResult(
        "t/0",
        0,
        "telegram",
        kn.PHOTO_TOOL,
        "query",
        "done",
        None,
        {kn.TOOL_MESSAGE_FIELD: "Снимок fff371fe (Кирилл) отправляю в чат.", "photo_id": "fff371fe"},
    )
    assert query_answer([queued]) is None


def test_person_photo_backs_the_send_promise_but_say_aloud_does_not():
    photo = Command(speech=PHOTO_SEND_PROMISE, actions=(ToolCall(kn.PHOTO_TOOL, {"id": "71cda108"}),))
    aloud = Command(speech=PHOTO_SEND_PROMISE, actions=_aloud().actions)
    assert unkept_done_claims(photo) == ()
    assert unkept_done_claims(aloud) == ("photo_send",)


# --- 7. «их» без id: person_photo группы, не обещание -----------------------------------------------------


PROMISE = "Сейчас пришлю снимки всех, кого видел сегодня."
KNOWN = "71cda108"


def _photo_answer(person_id, data):
    return ActionResult(
        "t/0",
        0,
        "telegram",
        kn.PHOTO_TOOL,
        "query",
        "done",
        None,
        {"photo_id": person_id, "id": person_id, **data},
    )


class _RememberingPorts(Ports):
    """Исполнитель кладёт id лица в исход: журнал помнит группу."""

    async def execute(self, actions, snapshot, turn_id):
        self.executed += [(c.tool, dict(c.args)) for c in actions]
        return [
            ActionResult(
                f"{turn_id}/{n}",
                snapshot.epoch,
                snapshot.agent,
                c.tool,
                kn.TOOL_CLASSES[c.tool],
                "done",
                None,
                {"id": c.args.get("id"), "photo_id": c.args.get("id"), "caption": c.args.get("id")},
            )
            for n, c in enumerate(actions)
        ]


def test_send_them_after_a_known_face_calls_person_photo_not_only_say_aloud():
    """Реплика без id после снимка: код зовёт person_photo. say_aloud «пришлю»
    не единственное действие и вслух не звучит (ход 06.11)."""
    promise = Command(speech=PROMISE, actions=(ToolCall(kn.ALOUD_TOOL, {"text": PROMISE}),))
    ports = _RememberingPorts(
        [
            Answer(Command(actions=(ToolCall(kn.PHOTO_TOOL, {"id": KNOWN}),)), "deepseek"),
            Answer(Command(speech="Снимок выше."), "deepseek"),
            Answer(promise, "deepseek"),
        ]
    )
    engine = _engine(ports)

    _run(engine, f"покажи {KNOWN}")
    _run(engine, "ну пришли их")

    assert ports.executed[-1] == (kn.PHOTO_TOOL, {"id": KNOWN})
    assert kn.ALOUD_TOOL not in {tool for tool, _args in ports.executed}
    assert not any("пришлю" in text.lower() for text in ports.said)
    assert engine._faces.ids == (KNOWN,)


def test_send_them_after_window_reset_does_not_reuse_the_old_group():
    """Ночь, смена e2e и «новая сессия» стирают окно. Id лиц вчерашнего хода не едут в «пришли их» (#4694)."""
    refusal = "Не знаю, чьи снимки слать: в прошлом ходе не было лиц."
    promise = Command(speech=PROMISE, actions=(ToolCall(kn.ALOUD_TOOL, {"text": PROMISE}),))

    def shown():
        ports = _RememberingPorts(
            [
                Answer(Command(actions=(ToolCall(kn.PHOTO_TOOL, {"id": KNOWN}),)), "deepseek"),
                Answer(Command(speech="Снимок выше."), "deepseek"),
                Answer(promise, "deepseek"),
            ]
        )
        clock = _Clock()
        engine = _engine(ports, clock)
        _run(engine, f"покажи {KNOWN}")
        assert engine._faces.ids == (KNOWN,)
        return ports, clock, engine

    ports, _clock, engine = shown()
    engine.reset_window("e2e_off")
    _run(engine, "ну пришли их")
    assert ports.executed == [(kn.PHOTO_TOOL, {"id": KNOWN})]
    assert ports.said[-1] == refusal
    assert engine._faces.ids == ()

    ports, clock, engine = shown()
    clock.now += kn.DIALOG_WINDOW_IDLE_RESET_S + 1
    _run(engine, "ну пришли их")
    assert ports.executed == [(kn.PHOTO_TOOL, {"id": KNOWN})]
    assert ports.said[-1] == refusal

    ports, _clock, engine = shown()
    _run(engine, "новая сессия")
    _run(engine, "ну пришли их")
    assert ports.executed == [(kn.PHOTO_TOOL, {"id": KNOWN})]
    assert ports.said[-1] == refusal


def test_send_them_without_a_saved_group_refuses_instead_of_promising():
    ports = Ports([Answer(Command(speech=PROMISE, actions=(ToolCall(kn.ALOUD_TOOL, {"text": PROMISE}),)), "deepseek")])

    _run(_engine(ports), "ну пришли их")

    assert ports.executed == []
    refusal = "Не знаю, чьи снимки слать: в прошлом ходе не было лиц."
    assert ports.said == [refusal]
    assert not any("пришлю" in text.lower() for text in ports.said)


def test_their_photos_are_the_saved_group_capped_at_the_action_limit():
    from rob_box_dialog import face_group

    ids = tuple(f"{n:08x}" for n in range(12))
    cmd, done = face_group.with_their_photos("ну пришли их", Command(speech=PROMISE), ids)
    assert done == "sent" and [call.args["id"] for call in cmd.actions] == list(ids[: kn.ACTIONS_ACCEPT_MAX])
    assert cmd.speech is None
