"""Поручение на остановке: ход модели по приезде - увидел, сказал, поехал дальше (rob_box_project#5756, шаг 2).

Слово владельца (TG 14.12.2026 18:19Z): «можно ещё давать поручение: едь до кафедры, глянь, Фёдор Иванович там? если
там - то передай, чтобы он шёл сюда, ну или кейсы в таком духе». Слова остановки шага 1 (тул речи следом за поездкой)
пишутся ДО поездки и не знают, кого робот увидит на месте. Здесь у поездки есть поле ``then`` - поручение себе; его
исполняет ход модели по приезде: реплика в нём - пометка кода, в срезе тулы зрения, промолчать можно, следующая
поездка ждёт конца его слов.

LLM нет: ответы модели - заготовки, владельцы - заглушки.
"""

import asyncio

import pytest

from rob_box_dialog import action_chain as ac
from rob_box_dialog import command as cm
from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Command, Invalid, ToolCall, parse, validate
from rob_box_dialog.session import Session
from rob_box_dialog.tools_view import available_tools, stop_slice
from rob_box_dialog.turn import Answer, settle, stop_note
from stop_stand import (LOOK, PASSED, SPEAK, TRIP, Checked, Ports, asks, engine_for, look, trip, until,  # noqa: E402
                        without_continuation, words)

TOOLS = [TRIP, "navigate_to_coordinates", "list_waypoints", "play_sound", "memory_save", LOOK, SPEAK]
BRIEF = "Глянь, там ли Фёдор Иванович. Если там - скажи ему зайти в мастерскую."
REPORT = "Доложи, передал ли ты Фёдору Ивановичу."
ERRAND = "Робот, едь до кафедры, глянь, Фёдор Иванович там? Если там, передай, чтобы шёл в мастерскую, и возвращайся"


@pytest.fixture(autouse=True)
def _short_reply_windows(monkeypatch):
    """После слов хода остановки вереница ждёт ответа человека (шаг 2б, ``test_issue_5756_stop_talk.py``). Здесь
    никто не отвечает: окно - один шаг опроса, чтобы тесты поручения не стояли по-настоящему."""
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_AFTER_WORDS_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_STT_LAG_S", 0.0)


def errand(speech=None):
    """Команда модели на поручение владельца: до кафедры с поручением и обратно с докладом."""
    raw = {"actions": [trip("кафедра", BRIEF), trip("мастерская", REPORT)]}
    if speech:
        raw["speech"] = speech
    return parse(raw)


# --- разбор: поле then у поездки -----------------------------------------------------------------------------------


def test_then_of_a_trip_is_kept_as_the_brief_of_that_trip():
    cmd = errand()
    briefs = [(a.tool, a.args["waypoint"], a.then) for a in cmd.actions]
    assert briefs == [(TRIP, "кафедра", BRIEF), (TRIP, "мастерская", REPORT)]


@pytest.mark.parametrize("empty", ["", "   ", None])
def test_empty_then_is_no_brief(empty):
    assert parse({"actions": [trip("кафедра", empty)]}).actions == (ToolCall(TRIP, {"waypoint": "кафедра"}),)


def test_then_is_stripped():
    assert parse({"actions": [trip("кафедра", "  глянь, кто там \n")]}).actions[0].then == "глянь, кто там"


def test_then_that_is_not_a_string_is_a_type_error():
    parsed = parse({"actions": [trip("кафедра", ["глянь"])]})
    assert isinstance(parsed, Invalid) and parsed.reason == "bad_type"
    assert parsed.detail == f"actions[].{kn.STOP_BRIEF_FIELD}"


def test_brief_and_ready_words_of_one_stop_live_together():
    """Слова по приезде и поручение у одной поездки: сначала заготовленные слова, потом ход модели."""
    cmd = parse({"actions": [trip("кафедра", BRIEF), {"tool": SPEAK, "args": {"text": "Добрый день!"}}]})
    assert cmd.actions == (ToolCall(TRIP, {"waypoint": "кафедра"}, say="Добрый день!", then=BRIEF),)


def test_command_with_briefs_survives_the_round_trip_through_its_arguments():
    cmd = errand(speech="Еду на кафедру.")
    args = cm.to_args(cmd)
    assert [item.get(kn.STOP_BRIEF_FIELD) for item in args["actions"]] == [BRIEF, REPORT]
    assert parse(args) == cmd


def test_command_schema_knows_the_field_and_its_limit():
    item = kn.command_schema()["properties"]["actions"]["items"]["properties"]
    assert item[kn.STOP_BRIEF_FIELD] == {"type": "string", "maxLength": kn.STOP_BRIEF_MAX_CHARS}
    assert kn.STOP_BRIEF_FIELD == "then"


# --- валидатор -----------------------------------------------------------------------------------------------------


def test_one_trip_with_a_brief_is_a_valid_command_and_runs_as_a_chain():
    cmd = parse({"actions": [trip("кафедра", BRIEF)]})
    assert isinstance(validate(cmd, TOOLS), Command)
    assert ac.runs_as_chain(cmd.actions) and ac.speaks_at_stops(ac.chain_of(cmd.actions))
    assert not ac.runs_as_chain(parse({"actions": [trip("кафедра")]}).actions)


def test_speech_next_to_a_trip_with_a_brief_is_the_plan_of_the_chain():
    checked = validate(errand(speech="Еду на кафедру, гляну Фёдора Ивановича."), TOOLS)
    assert isinstance(checked, Command) and checked.speech
    assert not cm.plans_trip(parse({"speech": "Еду на кафедру.", "actions": [trip("кафедра", BRIEF)]}))


def test_brief_on_something_that_is_not_a_trip_is_a_violation_with_a_hint():
    sound = {"tool": "play_sound", "args": {"sound": "robot_happy"}, kn.STOP_BRIEF_FIELD: BRIEF}
    cmd = parse({"actions": [trip("кафедра"), sound]})
    checked = validate(cmd, TOOLS)
    assert isinstance(checked, Invalid) and kn.VIOLATION_STOP_BRIEF in [v.reason for v in checked.all]
    assert f"actions[1].{kn.STOP_BRIEF_FIELD}" in [v.detail for v in checked.all]
    assert kn.STOP_BRIEF_HINT in cm.explain(checked)


def test_brief_longer_than_the_limit_is_a_violation():
    checked = validate(parse({"actions": [trip("кафедра", "глянь " * 80)]}), TOOLS)
    assert isinstance(checked, Invalid) and kn.VIOLATION_STOP_BRIEF in [v.reason for v in checked.all]
    assert isinstance(validate(parse({"actions": [trip("кафедра", "г" * kn.STOP_BRIEF_MAX_CHARS)]}), TOOLS), Command)


def test_brief_next_to_a_query_is_a_violation_not_a_silent_loss():
    checked = validate(parse({"actions": [{"tool": "list_waypoints"}, trip("кафедра", BRIEF)]}), TOOLS)
    assert isinstance(checked, Invalid) and kn.VIOLATION_STOP_BRIEF in [v.reason for v in checked.all]


def test_salvage_keeps_the_brief_of_a_trip_and_drops_one_that_cannot_be_done():
    """Команду отвергли за план («приехал» до шагов): поездка едет со своим поручением; поручение не у поездки и
    длиннее предела спасённому действию не достаётся."""
    cmd = parse({"speech": "Приехал на кафедру.",
                 "actions": [trip("кафедра", BRIEF), trip("мастерская", "д" * (kn.STOP_BRIEF_MAX_CHARS + 1)),
                             {"tool": "play_sound", "args": {"sound": "robot_happy"}, kn.STOP_BRIEF_FIELD: BRIEF}]})
    checked = validate(cmd, TOOLS)
    assert isinstance(checked, Invalid)
    assert [(a.tool, a.then) for a in checked.salvage] == [(TRIP, BRIEF), (TRIP, None), ("play_sound", None)]


# --- промпт ----------------------------------------------------------------------------------------------------------


def test_prompt_tells_the_field_and_the_rule_of_the_stop_turn():
    fragment = kn.prompt_fragment()
    assert f'"{kn.STOP_BRIEF_FIELD}": "глянь, там ли Фёдор' in fragment and str(kn.STOP_BRIEF_MAX_CHARS) in fragment
    [rule] = [rule for rule in kn.PROMPT_RULES if rule.key == "stop"]
    assert rule.agents == (kn.AGENTS[0],) and f"`{kn.STOP_BRIEF_FIELD}`" in rule.text and f"`{LOOK}`" in rule.text
    assert kn.STOP_NOTE.split("{")[0] in rule.text, "правило называет пометку кода так, как она начинается"
    assert rule.text not in kn.prompt_rules(kn.TEXT_CHANNEL_AGENT)


# --- срез тулов хода остановки ---------------------------------------------------------------------------------------


def names(tools):
    return [tool.name for tool in tools]


def test_stop_turn_always_sees_the_camera_and_never_the_wheels():
    snap = Session("personality").snapshot
    note = kn.STOP_NOTE.format(place="кафедра", brief="поезжай обратно и возвращайся, как увидишь его")
    usual = available_tools(snap, None, "personality", note)
    assert set(names(usual)) & set(kn.MOTION_TOOLS), "слова поручения открыли обычному срезу движение"
    seen = names(stop_slice(usual, snap, "personality"))
    assert set(kn.STOP_TURN_TOOLS) <= set(seen) and SPEAK in seen
    wheels = set(kn.MOTION_TOOLS) - set(kn.STOP_MOTION_TOOLS)  # подъезд к человеку - свой (rob_box_project#6035)
    assert not set(seen) & wheels, "дальше везёт маршрут, а не ход остановки"
    always = [name for name in seen if name in kn.TOOLS_ALWAYS]
    assert seen[:len(always) + len(kn.STOP_TURN_TOOLS)] == always + list(kn.STOP_TURN_TOOLS), "зрение - сразу за всегда-видимыми"


def test_stop_slice_keeps_the_limit_and_an_empty_slice_empty():
    snap = Session("personality").snapshot
    crowded = available_tools(snap, None, "personality", "включи музыку погромче и расскажи, что ты видишь")
    assert len(crowded) == kn.TOOLS_VISIBLE_MAX, "срез хода полон - зрению нужно место"
    seen = names(stop_slice(crowded, snap, "personality"))
    assert len(seen) <= kn.TOOLS_VISIBLE_MAX and set(kn.STOP_TURN_TOOLS) <= set(seen)
    assert stop_slice((), snap, "personality") == ()


def test_camera_already_in_the_slice_moves_forward_and_is_not_doubled():
    snap = Session("personality").snapshot
    usual = names(available_tools(snap, None, "personality", "привет"))
    assert LOOK in usual and usual.index(LOOK) > len(kn.TOOLS_ALWAYS), "зрение в обычном срезе есть, но не впереди"
    seen = names(stop_slice(available_tools(snap, None, "personality", "привет"), snap, "personality"))
    assert seen.count(LOOK) == 1, "тул зрения, уже бывший в срезе, не двоится"
    # нового в срезе - только подъезд к человеку (#6035) и наблюдение (#6158, если тул виден агенту)
    assert set(seen) - set(usual) <= set(kn.STOP_MOTION_TOOLS) | set(kn.STOP_WATCH_TOOLS)
    assert seen.index(LOOK) == len([name for name in seen if name in kn.TOOLS_ALWAYS])


def test_stop_slice_does_not_invent_the_camera_for_a_product_without_it(neutral_core):
    snap = Session("personality").snapshot
    usual = available_tools(snap, None, "personality", "привет")
    assert names(usual) == [SPEAK], "у ядра без профиля тулов продукта нет - в срезе один канал речи"
    assert names(stop_slice(usual, snap, "personality")) == [SPEAK]


def test_usual_turn_with_the_same_words_is_sliced_as_before():
    snap = Session("personality").snapshot
    usual = names(available_tools(snap, None, "personality", "поезжай обратно и возвращайся"))
    assert TRIP in usual and not set(kn.STOP_TURN_TOOLS) <= set(usual)


# --- ход остановки ----------------------------------------------------------------------------------------------------


def drive(ports, text=ERRAND, session=None):
    async def main():
        engine = engine_for(ports, session)
        agg = await engine.run(Addressed(text, VOICE))
        await settle(engine)
        return engine, agg

    return asyncio.run(main())


PLAN = "Еду на кафедру, гляну Фёдора Ивановича."
TOLD = "Фёдор Иванович, вас ждут в мастерской."
BACK = "Нашёл Фёдора Ивановича на кафедре и позвал."
NOTE_1 = kn.STOP_NOTE.format(place="кафедра", brief=BRIEF)
NOTE_2 = kn.STOP_NOTE.format(place="мастерская", brief=REPORT)


def test_errand_of_the_owner_look_tell_come_back_and_report():
    """Поручение владельца целиком: план, поездка, ход по приезде (посмотрел камерой - сказал), поездка обратно, доклад.
    Итога вереницы «Готово. Доехал: …» после доклада нет: на обеих остановках робот говорил сам."""
    ports = Ports([Answer(errand(speech=PLAN), "stub"), look(), words(TOLD), words(BACK)])
    _engine, agg = drive(ports)
    assert agg.reason == "chain"
    assert without_continuation(ports.log) == [
        ("ask", ERRAND), ("say", PLAN),
        ("go", "кафедра"), ("ask", NOTE_1), ("look", LOOK), ("ask", ports.log[5][1]), ("say", TOLD),
        ("go", "мастерская"), ("ask", NOTE_2), ("say", BACK),
    ]
    assert "Фёдор Иванович" in ports.log[5][1], "данные камеры вернулись модели тем же ходом"
    assert ports.log[-1][1].startswith("[маршрут по просьбе кончился:"), "после маршрута - ход продолжения просьбы"


def test_stop_turn_is_a_note_of_code_with_the_camera_in_the_slice():
    ports = Ports([Answer(errand(), "stub"), words(TOLD), words(BACK)])
    drive(ports)
    messages, tools = ports.asked[1]
    assert messages[-1]["role"] == "user" and messages[-1]["content"].endswith(NOTE_1)
    assert set(kn.STOP_TURN_TOOLS) <= set(tools) and not set(tools) & (set(kn.MOTION_TOOLS) - set(kn.STOP_MOTION_TOOLS))
    assert stop_note(ac.chain_of(errand().actions).steps[0]) == NOTE_1
    assert ("t2", "addressed", "started", kn.STOP_SOURCE) in ports.stages
    assert [row[1:3] for row in ports.stages if row[0] == "t2"][-1] == ("done", "finished"), "ход остановки закрыт"


def test_trip_without_a_name_is_called_a_point_of_the_route():
    step = ac.chain_of(parse({"actions": [{"tool": "navigate_to_coordinates", "args": {"x": 1.0, "y": 2.0},
                                           kn.STOP_BRIEF_FIELD: "доложи"}, trip("кафедра")]}).actions).steps[0]
    assert stop_note(step) == kn.STOP_NOTE.format(place=kn.STOP_PLACE_UNNAMED, brief="доложи")


def test_nobody_there_the_stop_turn_keeps_silent_and_the_route_goes_on():
    """В кабинете никого: модель честно молчит (``passed``) - без «Мм?» кода; маршрут едет дальше, а итог называет
    молчаливую остановку сделанной."""
    silent = Answer(Command(passed="nothing_to_say"), "stub")
    ports = Ports([Answer(errand(), "stub"), silent, silent], seen={"people": []})
    drive(ports)
    said = [text for kind, text in ports.log if kind == "say"]
    assert [row for row in ports.log if row[0] == "go"] == [("go", "кафедра"), ("go", "мастерская")]
    assert said == [phrases.text("chain.plan.trip", items="кафедра, мастерская"),
                    f"{phrases.text(kn.CHAIN_DONE_PHRASE)} {phrases.text('chain.did.trip', items='кафедра, мастерская')}"]


def test_report_after_a_silent_stop_is_the_last_word_of_the_route():
    """На кафедре никого - робот промолчал, вернулся и доложил. «Готово. Доехал: кафедра.» после доклада не звучит."""
    silent = Answer(Command(passed="nothing_to_say"), "stub")
    report = "Фёдора Ивановича на кафедре нет."
    ports = Ports([Answer(errand(), "stub"), silent, words(report)], seen={"people": []})
    drive(ports)
    assert [text for kind, text in ports.log if kind == "say"] == [
        phrases.text("chain.plan.trip", items="кафедра, мастерская"), report]


def test_summary_keeps_naming_a_silent_last_stop():
    steps = ac.chain_of(errand().actions).steps
    spoke_then_silent = [ac.StepOutcome(steps[0], "done", said=True), ac.StepOutcome(steps[1], "done")]
    silent_then_spoke = [ac.StepOutcome(steps[0], "done"), ac.StepOutcome(steps[1], "done", said=True)]
    assert ac.summary(spoke_then_silent) == (f"{phrases.text(kn.CHAIN_DONE_PHRASE)} "
                                             f"{phrases.text('chain.did.trip', items='мастерская')}")
    assert ac.summary(silent_then_spoke) == ""
    failed_last = [ac.StepOutcome(steps[0], "done", said=True), ac.StepOutcome(steps[1], "rejected")]
    assert ac.summary(failed_last) == phrases.text("chain.missed.trip", items="мастерская")
    assert ac.summary(silent_then_spoke, stopped=True) == (f"{phrases.text(kn.CHAIN_STOPPED_PHRASE)} "
                                                           f"{phrases.text('chain.did.trip', items='кафедра')}")


def test_crash_of_a_stop_turn_is_written_to_the_log_not_lost(caplog):
    """Ошибка кода в ходе остановки роняет задачу вереницы, которую никто не ждёт: строка в журнале обязательна."""
    class Broken(Ports):
        async def ask(self, messages, tools, timeout_s):
            if len(self.asked) == 1:
                raise RuntimeError("сломался порт модели")
            return await super().ask(messages, tools, timeout_s)

    ports = Broken([Answer(errand(), "stub")])
    with caplog.at_level("ERROR"):
        engine, _ = drive(ports)
    assert not engine.chains
    assert any("вереница упала" in record.getMessage() and "сломался порт модели" in record.getMessage()
               for record in caplog.records)
    assert [row for row in ports.log if row[0] == "go"] == [("go", "кафедра")]


def test_say_in_the_brief_does_not_force_words_when_the_person_is_not_there():
    """«Если там - скажи»: слово «скажи» в поручении - условие, а не просьба говорить в любом случае."""
    engine, _ = drive(Ports([Answer(parse({"actions": [trip("кафедра", "если он там - скажи ему привет")]}), "stub"),
                             Answer(Command(passed="nothing_to_say"), "stub")]))
    assert not engine.chains


def test_next_trip_waits_for_the_words_of_the_stop_turn():
    async def main():
        ports = Ports([Answer(errand(), "stub"), words(TOLD), words(BACK)], speech="held")
        engine = engine_for(ports)
        await engine.run(Addressed(ERRAND, VOICE))
        ports.finish()  # план отзвучал
        assert await until(lambda: ("say", TOLD) in ports.log)
        await asyncio.sleep(3 * kn.STOP_SPEECH_POLL_S)
        assert ("go", "мастерская") not in ports.log, "поехал дальше, не договорив"
        ports.finish()
        assert await until(lambda: ("go", "мастерская") in ports.log), "договорил - едет дальше"
        ports.speech = "at_once"
        ports.finish()
        await settle(engine)
        return ports

    ports = asyncio.run(main())
    assert without_continuation(ports.log)[-1] == ("say", BACK)


def test_failed_trip_gets_no_stop_turn_and_the_rest_is_dropped():
    ports = Ports([Answer(errand(), "stub")], outcome={"кафедра": ("rejected", "unknown_waypoint")})
    drive(ports)
    assert len(ports.asked) == 1, "не доехал - хода по приезде нет"
    assert [row for row in ports.log if row[0] == "go"] == [("go", "кафедра")]


def test_silence_keeps_the_route_going_without_stop_turns():
    """В4: «замолчи» - объезд идёт молча. Хода остановки в тишине нет: модель не зовётся впустую."""
    async def main():
        session = Session("personality")
        ports = Ports([Answer(errand(), "stub")])
        engine = engine_for(ports, session)
        await engine.run(Addressed(ERRAND, VOICE))
        session.push_scene("Silence", "user")
        await settle(engine)
        return ports

    ports = asyncio.run(main())
    assert len(ports.asked) == 1
    assert [row for row in ports.log if row[0] == "go"] == [("go", "кафедра"), ("go", "мастерская")]
    assert not [row for row in ports.stages if row[3] == kn.STOP_SOURCE], "хода остановки в тишине не было"


def test_stop_during_the_ready_words_of_a_stop_leaves_no_stop_turn():
    """У остановки и готовые слова, и поручение. «Робот, стоп», пока слова звучат: вереница погашена - модель по
    приезде уже не зовётся, остаток не едет."""
    async def main():
        cmd = parse({"actions": [trip("кафедра", BRIEF), {"tool": SPEAK, "args": {"text": "Добрый день!"}},
                                 trip("мастерская", REPORT)]})
        ports = Ports([Answer(cmd, "stub")], speech="held")
        engine = engine_for(ports)
        await engine.run(Addressed(ERRAND, VOICE))
        ports.finish()  # план отзвучал
        assert await until(lambda: ("say", "Добрый день!") in ports.log)
        await engine.run(Addressed("Робот, стоп", VOICE))
        ports.speech = "at_once"
        ports.finish()
        await settle(engine)
        return ports

    ports = asyncio.run(main())
    assert len(ports.asked) == 1, "стоп - кодом, ход остановки не начался"
    assert [row for row in ports.log if row[0] == "go"] == [("go", "кафедра")]
    assert not [row for row in ports.stages if row[3] == kn.STOP_SOURCE]


def test_command_words_inside_the_brief_are_not_a_command_of_a_person():
    """Пометка кода - не реплика человека: Tier-1 её не разбирает. «Новая сессия» в поручении (в институте это
    экзамены) у реплики человека сбросила бы сессию кодом и погасила маршрут; здесь её читает модель."""
    cmd = parse({"actions": [trip("кафедра", "объяви всем: с понедельника новая сессия"), trip("мастерская", REPORT)]})
    ports = Ports([Answer(cmd, "stub"), words("Внимание, с понедельника экзамены."), words(BACK)])
    engine, _ = drive(ports)
    assert len(asks(ports)) == 3, "ход остановки дошёл до модели, а не закрыт кодом"
    assert engine.session.snapshot.epoch == 0, "сессия не сброшена"
    assert [row for row in ports.log if row[0] == "go"] == [("go", "кафедра"), ("go", "мастерская")]


def test_next_turn_of_a_person_sees_the_note_and_the_words_of_the_stop():
    """Что было на остановке, остаётся в окне: следующий ход (и доклад) знает, кого робот видел и что сказал."""
    async def main():
        ports = Ports([Answer(parse({"actions": [trip("кафедра", BRIEF)]}), "stub"), words(TOLD), PASSED,
                       words("Да, передал.")])
        engine = engine_for(ports)
        await engine.run(Addressed(ERRAND, VOICE))
        await settle(engine)
        await engine.run(Addressed("Робот, ты передал?", VOICE))
        return ports

    ports = asyncio.run(main())
    history = [(m["role"], m["content"]) for m in ports.asked[-1][0][1:-1]]
    assert ("user", NOTE_1) in history and ("assistant", TOLD) in history


# --- проверка команды в ходе остановки: как её судит мост --------------------------------------------------------


def stop_verdict(said):
    """Нарушения ответа ``said`` в ходе остановки после поездки на кафедру."""
    ports = Checked([Answer(parse({"actions": [trip("кафедра", BRIEF)]}), "stub"),
                     said if isinstance(said, Answer) else words(said)])
    drive(ports)
    assert ports.judged[0] == [], "команда с поручением сама валидна"
    return ports.judged[1]


@pytest.mark.parametrize("said", [
    TOLD,
    "Фёдора Ивановича на кафедре нет.",
    "Приехал. Здесь никого нет.",
    "Доехал до кафедры, вижу двоих, Фёдора Ивановича среди них нет.",
    "Передал, еду дальше.",
    "Здравствуйте! Купите пылесос Вихрь, сегодня скидка.",
])
def test_words_about_the_arrival_are_true_in_the_stop_turn(said):
    """Робота привезла вереница: «приехал» и «еду дальше» в ходе остановки - правда и без тула движения."""
    assert stop_verdict(said) == []


def test_other_claims_without_a_tool_are_still_false_in_the_stop_turn():
    assert stop_verdict("Приехал и удалил точку кафедра.") == [kn.VIOLATION_DONE_CLAIM]


def test_same_words_from_a_usual_turn_are_still_a_false_claim():
    """Вне маршрута «Приехал.» без поездки - слова без действия, как и было (rob_box_project#5691)."""
    ports = Checked([words("Приехал. Здесь никого нет.")])
    drive(ports, "Робот, ты где?")
    assert ports.judged == [[kn.VIOLATION_DONE_CLAIM]]


def test_silence_in_the_stop_turn_is_valid_and_in_a_usual_turn_is_not():
    silent = Answer(Command(passed="nothing_to_say"), "stub")
    assert stop_verdict(silent) == []
    ports = Checked([silent])
    drive(ports, "Робот, ты где?")
    assert ports.judged == [[kn.VIOLATION_PASSED_ADDRESSED]]


def test_trip_started_from_the_stop_turn_is_refused_the_route_drives_itself():
    assert stop_verdict(Answer(parse({"actions": [trip("мастерская")]}), "stub")) == ["tool_not_available"]


def test_true_claims_of_the_stop_are_kinds_the_validator_knows():
    assert set(kn.STOP_TRUE_CLAIMS) <= set(kn.DONE_CLAIMS)
    assert cm.Form().on_route is False
