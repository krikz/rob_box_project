"""Маршрут с остановками: несколько поездок одной командой и слова робота на каждой (rob_box_project#5756).

Слово владельца (TG 14.12.2026 12:38Z): «я говорил роботу, что он коммивояжёр и он должен объехать все точки и продать
товары… и он составлял план сам цепочкой и ездил по точкам; ещё был такой тест: она гид и нужно поездить по точкам и
придумать интересную историю про каждую точку». Формулировки его роликов дословно: «Робот, едь на базу и когда
приедешь, скажи бугагашеньки».

Стенд этажа 14.12.2026, ядро 0.7.60:

    12:32:45Z «поезжай в аудиторию 201, потом к лестнице» - две поездки отбиты ``single_action_class``, на повторе
              модель оставила одну: доехал до 201, вторая цель пропала молча;
    12:30:32Z «поезжай к лестнице, потом скажи привет» - модель прислала ``[navigate_to_waypoint, speak_text]``, мост
              переложил слова в ``speech``, речь рядом с поездкой - ``speech_with_actions``: приехал и промолчал;
    12:34:56Z «поезжай к лестнице, потом включи музыку» - группа музыки заняла срез, поездки в нём не было.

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
from rob_box_dialog.owners import OWNERS
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session, SessionSnapshot
from rob_box_dialog.tools_view import available_tools
from rob_box_dialog.turn import Answer, TurnEngine, settle

TRIP, SPEAK = "navigate_to_waypoint", kn.SPEECH_CHANNEL_TOOLS[0]
TOOLS = [TRIP, "list_waypoints", "stop_navigation", "request_music", "play_sound", "register_speaker", SPEAK]
STOPS = (("аудитория 101", "Здравствуйте! Пылесос Вихрь, берите два."),
         ("лестница", "Кто на лестнице, тому скидка!"),
         ("аудитория 201", "Последний шанс купить пылесос."))


def trip(name):
    return {"tool": TRIP, "args": {"waypoint": name}}


def speak(text):
    return {"tool": SPEAK, "args": {"text": text}}


def route(stops=STOPS, speech=None, tail=()):
    """Команда модели: поездки по порядку, за каждой - тул речи со словами остановки."""
    actions = [item for name, words in stops for item in ((trip(name), speak(words)) if words else (trip(name),))]
    raw = {"actions": [*actions, *tail]}
    if speech:
        raw["speech"] = speech
    return parse(raw)


# --- разбор: тул речи после поездки - реплика остановки --------------------------------------------------------


def test_speech_tool_after_a_trip_becomes_the_stop_phrase_of_that_trip():
    cmd = route()
    assert [(a.tool, a.args["waypoint"], a.say) for a in cmd.actions] == [(TRIP, name, words) for name, words in STOPS]


def test_live_reply_of_12_30_32_keeps_the_greeting_for_the_arrival():
    """Ответ модели со стенда дословно по форме: поездка и тул речи. Слова остаются при поездке, а не уходят в speech."""
    cmd = parse({"actions": [trip("лестница"), speak("привет")]})
    assert cmd.speech is None and cmd.actions == (ToolCall(TRIP, {"waypoint": "лестница"}, say="привет"),)
    assert isinstance(validate(cmd, TOOLS), Command)


def test_speech_tool_before_the_first_trip_stays_for_the_plan():
    """До первой поездки слова - речь команды (план до шагов): их переносит мост, разбор не трогает."""
    cmd = parse({"actions": [speak("Объеду три кабинета."), trip("лестница"), speak("привет")]})
    assert [a.tool for a in cmd.actions] == [SPEAK, TRIP] and cmd.actions[1].say == "привет"


def test_several_phrases_in_a_row_are_one_stop_phrase():
    cmd = parse({"actions": [trip("лестница"), speak("Раз."), speak("  Два. ")]})
    assert cmd.actions == (ToolCall(TRIP, {"waypoint": "лестница"}, say="Раз. Два."),)


def test_empty_phrase_after_a_trip_is_dropped():
    cmd = parse({"actions": [trip("лестница"), speak("   "), {"tool": SPEAK}]})
    assert cmd.actions == (ToolCall(TRIP, {"waypoint": "лестница"}),)


def test_phrase_after_a_step_on_the_route_belongs_to_that_step():
    """После поездки порядок действий - порядок во времени: слова за сиреной звучат после сирены."""
    cmd = parse({"actions": [trip("лестница"), {"tool": "play_sound", "args": {"sound": "robot_happy"}}, speak("привет")]})
    assert [(a.tool, a.say) for a in cmd.actions] == [(TRIP, None), ("play_sound", "привет")]


def test_without_a_trip_the_speech_tool_is_left_as_it_was():
    cmd = parse({"actions": [{"tool": "play_sound", "args": {"sound": "robot_happy"}}, speak("привет")]})
    assert [(a.tool, a.say) for a in cmd.actions] == [("play_sound", None), (SPEAK, None)]


def test_command_survives_the_round_trip_through_its_arguments():
    cmd = route(speech="Объеду три кабинета.")
    args = cm.to_args(cmd)
    assert [item["tool"] for item in args["actions"]] == [TRIP, SPEAK] * 3
    assert parse(args) == cmd


# --- валидатор: маршрут законен, остальное - как раньше -----------------------------------------------------------


def test_two_trips_of_12_32_45_are_a_route_not_a_violation():
    cmd = parse({"actions": [trip("аудитория 201"), trip("лестница")]})
    assert isinstance(validate(cmd, TOOLS), Command)
    chain = ac.chain_of(cmd.actions)
    assert ac.runs_as_chain(cmd.actions) and chain.task == kn.CHAIN_ROUTE and not ac.over_limit(chain)


def test_route_with_stop_phrases_is_valid_and_its_speech_is_the_plan():
    checked = validate(route(speech="Объеду три кабинета и везде предложу пылесос."), TOOLS)
    assert isinstance(checked, Command) and checked.speech and len(checked.actions) == 3


def test_plan_must_not_claim_the_arrival():
    """План звучит до шагов: «приехал» в нём - неправда (как «удалил» у вереницы удалений)."""
    checked = validate(route(speech="Приехал в аудиторию 101 и всё продал."), TOOLS)
    assert isinstance(checked, Invalid) and checked.reason == kn.VIOLATION_DONE_CLAIM


@pytest.mark.parametrize("extra", [{"tool": "stop_navigation"}, {"tool": "stop_navigation", "args": {}}])
def test_stop_before_a_trip_is_not_a_route_step(extra):
    """Стоп перед поездкой шагом маршрута не становится: новая цель сама вытесняет идущую, стоп уходит в ``dropped``
    (rob_box_project#5862; до 0.7.72 - отказ ``single_action_class``), исполняется одна поездка, вереницы нет."""
    checked = validate(parse({"actions": [extra, trip("лестница")]}), TOOLS)
    assert isinstance(checked, Command) and [a.tool for a in checked.actions] == [TRIP]
    assert "actions[0].stop_navigation.stop" in checked.dropped and not ac.runs_as_chain(checked.actions)


def test_stop_after_a_trip_is_still_one_motion_action():
    checked = validate(parse({"actions": [trip("лестница"), {"tool": "stop_navigation"}]}), TOOLS)
    assert isinstance(checked, Invalid) and checked.reason == "single_action_class"


def test_two_trips_next_to_a_query_are_refused_they_would_go_at_once():
    """Рядом с запросом данных команда вереницей не идёт: поездки ушли бы разом, вторая вытеснила бы первую."""
    checked = validate(parse({"actions": [{"tool": "list_waypoints"}, trip("аудитория 201"), trip("лестница")]}), TOOLS)
    assert isinstance(checked, Invalid) and checked.reason == "single_action_class"


def test_two_music_orders_are_still_refused():
    order = {"tool": "request_music", "args": {"intent": "track", "text": "включи джаз"}}
    checked = validate(parse({"actions": [order, {**order, "args": {"intent": "track", "text": "включи рок"}}]}), TOOLS)
    assert isinstance(checked, Invalid) and checked.reason == "single_action_class"


def test_stop_phrase_next_to_a_query_is_a_violation_not_a_silent_loss():
    checked = validate(parse({"actions": [{"tool": "list_waypoints"}, trip("лестница"), speak("привет")]}), TOOLS)
    assert isinstance(checked, Invalid) and kn.VIOLATION_STOP_SPEECH in [v.reason for v in checked.all]
    assert kn.STOP_SPEECH_HINT in cm.explain(checked)
    # где слова - тулом речи после поездки, как их пишет модель; внутреннего поля ``say`` модель не видит: на стенде
    # HIL 18.12.2026 02:57Z подсказка «(actions[0].say)» кончилась повтором с ``say`` в действии - unknown_field
    assert f"({SPEAK} после navigate_to_waypoint «лестница»)" in cm.explain(checked)
    assert ".say" not in cm.explain(checked)


def test_stop_phrase_next_to_a_performance_is_chain_mixed():
    """Выступление шагом не бывает: рядом с маршрутом - отдельной командой, и подсказка называет тул речи."""
    cmd = parse({"actions": [trip("лестница"), speak("привет")],
                 "perform": {"kind": "tale", "segments": ["Жил-был робот.", "И поехал он."], "cast": []}})
    checked = validate(cmd, TOOLS)
    assert isinstance(checked, Invalid) and kn.VIOLATION_CHAIN_MIXED in [v.reason for v in checked.all]
    assert SPEAK in kn.CHAIN_MIXED_HINT


def test_stop_phrase_longer_than_speech_is_judged_as_speech_and_fitted_by_code():
    long_words = "Купите пылесос. " * 40
    cmd = parse({"actions": [trip("лестница"), speak(long_words)]})
    checked = validate(cmd, TOOLS)
    # подробность - словами модели (тул речи после поездки), не внутреннее поле ``say`` (стенд HIL 18.12.2026 02:57Z)
    assert isinstance(checked, Invalid) and cm.overlong_only(checked)
    assert f"{SPEAK} после navigate_to_waypoint «лестница»" in checked.detail and ".say" not in checked.detail
    fitted = cm.fit_speech(cmd)
    assert len(fitted.actions[0].say) <= kn.SPEECH_ACCEPT_MAX_CHARS and fitted.actions[0].say.startswith("Купите")
    assert isinstance(validate(fitted, TOOLS), Command)


def test_salvage_keeps_trips_with_their_phrases_and_drops_a_phrase_that_cannot_sound():
    """Команду отвергли за план («приехал» до шагов): поездки валидны по одной и едут со своими словами; слова длиннее
    предела не звучат, поездка остаётся."""
    too_long = "Купите пылесос. " * 40
    cmd = route(stops=(("аудитория 101", "Берите два."), ("лестница", too_long)), speech="Приехал и всё продал.")
    checked = validate(cmd, TOOLS)
    assert isinstance(checked, Invalid)
    assert [(a.args["waypoint"], a.say) for a in checked.salvage] == [("аудитория 101", "Берите два."), ("лестница", None)]
    assert ac.runs_as_chain(checked.salvage)


def test_route_over_its_limit_is_valid_for_the_validator_and_refused_by_the_runner_limit():
    cmd = parse({"actions": [trip(f"аудитория {n}") for n in range(201, 201 + kn.CHAIN_ROUTE_ACTIONS_MAX + 1)]})
    assert isinstance(validate(cmd, TOOLS), Command) and ac.over_limit(ac.chain_of(cmd.actions))


# --- вереница: одна поездка со словами - уже вереница, итог не повторяет сказанное --------------------------------


def test_one_trip_with_a_phrase_runs_as_a_chain_and_without_it_does_not():
    said = parse({"actions": [trip("база"), speak("бугагашеньки")]})
    assert ac.runs_as_chain(said.actions) and ac.speaks_at_stops(ac.chain_of(said.actions))
    assert not ac.runs_as_chain(parse({"actions": [trip("база")]}).actions)


def outcomes(*rows):
    steps = ac.chain_of(route(stops=tuple((name, "слова") for name, _, _ in rows)).actions).steps
    return [ac.StepOutcome(step, status, said=said) for step, (_, status, said) in zip(steps, rows)]


def test_summary_is_empty_when_every_stop_spoke_for_itself():
    assert ac.summary(outcomes(("аудитория 101", "done", True), ("лестница", "done", True))) == ""


def test_summary_names_only_the_stops_that_stayed_silent():
    said = ac.summary(outcomes(("аудитория 101", "done", True), ("лестница", "done", False)))
    assert said == f"{phrases.text(kn.CHAIN_DONE_PHRASE)} {phrases.text('chain.did.trip', items='лестница')}"


def test_summary_of_a_failed_route_names_what_was_missed_and_what_was_not_started():
    rows = outcomes(("аудитория 101", "done", True), ("лестница", "rejected", False),
                    ("аудитория 201", kn.CHAIN_STEP_SKIPPED, False))
    said = ac.summary(rows)
    assert said == (f"{phrases.text('chain.missed.trip', items='лестница')} "
                    f"{phrases.text(kn.CHAIN_MOTION_FAILED_PHRASE, items='аудитория 201')}")


def test_summary_after_a_stop_is_always_spoken():
    rows = outcomes(("аудитория 101", "done", True), ("лестница", kn.CHAIN_STEP_SKIPPED, False))
    assert ac.summary(rows, stopped=True) == (f"{phrases.text(kn.CHAIN_STOPPED_PHRASE)} "
                                              f"{phrases.text(kn.CHAIN_SKIPPED_PHRASE, items='лестница')}")


def test_done_without_stop_phrases_is_said_as_before():
    rows = [ac.StepOutcome(step, "done") for step in ac.chain_of(route(stops=(("а", ""), ("б", ""))).actions).steps]
    assert ac.summary(rows) == f"{phrases.text(kn.CHAIN_DONE_PHRASE)} {phrases.text('chain.did.trip', items='а, б')}"


def test_done_head_alone_is_still_said_when_no_step_spoke():
    """Все шаги - обещания (итог придёт позже) и реплик остановок не было: «Готово.» звучит, как раньше."""
    rows = [ac.StepOutcome(step, "pending") for step in ac.chain_of(route(stops=(("а", ""), ("б", ""))).actions).steps]
    assert ac.summary(rows) == phrases.text(kn.CHAIN_DONE_PHRASE)


# --- ход: робот едет, говорит на остановке и только потом едет дальше ----------------------------------------------


class Ports:
    """Модель - заготовки. Поездка отвечает ``done``, кроме ``outcome`` (точка → (статус, причина)). Реплика по
    умолчанию отзвучала сразу (``speech="at_once"``); ``"held"`` - звучит, пока тест не скажет ``finish``; ``"lost"`` -
    событие конца не приходит никогда. ``on_go`` - хук перед поездкой (номер с 1)."""

    def __init__(self, answers, outcome=None, speech="at_once", on_go=None, on_say=None, deaf_cancel=False):
        self.answers, self.outcome, self.speech, self.on_go = list(answers), dict(outcome or {}), speech, on_go
        self.on_say, self.deaf_cancel = on_say, deaf_cancel  # хук реплики; отмена речи не приносит события конца
        self.engine = None
        self.log, self.said, self.sounding, self.epochs = [], [], [], []

    async def ask(self, messages, tools, timeout_s):
        return self.answers.pop(0)

    async def execute(self, actions, snapshot, turn_id):
        out = []
        for n, call in enumerate(actions):
            name = call.args.get("waypoint") or call.tool
            if self.on_go is not None:
                self.on_go(len([row for row in self.log if row[0] == "go"]) + 1)
            self.log.append(("go", name))
            status, reason = self.outcome.get(name, ("done", None))
            out.append(ActionResult(f"{turn_id}/{n}", snapshot.epoch, snapshot.agent, call.tool,
                                    kn.TOOL_CLASSES[call.tool], status, reason, dict(call.args)))
        return out

    def say(self, turn_id, epoch, text, voice=None, emotion=None):
        speech_id = f"sp{len(self.said) + 1}"
        self.said.append(text)
        self.epochs.append(epoch)
        self.log.append(("say", text))
        if self.on_say is not None:
            self.on_say(text)
        if self.speech == "at_once":
            asyncio.get_running_loop().call_soon(self.engine.speech_ended, speech_id, len(text))
        elif self.speech == "held":
            self.sounding.append((speech_id, text))
        return speech_id

    def begin(self):
        """Владелец речи начал всё, что ждало (``SpeechEvent started``)."""
        for speech_id, _text in self.sounding:
            self.engine.speech_started(speech_id)

    def finish(self):
        """Владелец речи доиграл всё, что звучит."""
        while self.sounding:
            speech_id, text = self.sounding.pop(0)
            self.engine.speech_ended(speech_id, len(text))

    def stage(self, *args, **kwargs):
        pass

    def cancel_speech(self, epoch, reason, boundary="as_requested"):
        while self.sounding and not self.deaf_cancel:  # стоп рвёт звучащее: владелец речи шлёт ``cancelled``
            self.engine.speech_ended(self.sounding.pop(0)[0], 0)

    def stop_perform(self, how):
        return False

    def intent(self, turn_id, epoch, kind):
        self.log.append(("intent", kind))

    def perform(self, turn_id, epoch, perf, edit):
        return None


def engine_for(ports, session=None):
    ids = iter(f"t{n}" for n in range(1, 100))
    engine = TurnEngine(session or Session("personality"), ports, system_prompt="Ты робот.", new_id=lambda: next(ids))
    ports.engine = engine
    return engine


def drive(ports, text="Робот, ты коммивояжёр: объедь три кабинета и в каждом предложи пылесос", session=None):
    async def main():
        engine = engine_for(ports, session)
        agg = await engine.run(Addressed(text, VOICE))
        await settle(engine)
        return agg

    return asyncio.run(main())


async def until(check, ticks=400):
    """Дать циклу поработать, пока условие не станет правдой (вереница идёт своей задачей)."""
    for _ in range(ticks):
        if check():
            return True
        await asyncio.sleep(0.005)
    return False


def test_route_goes_point_by_point_and_speaks_at_every_stop():
    plan = "Объеду три кабинета и везде предложу пылесос."
    ports = Ports([Answer(route(speech=plan), "stub")])
    agg = drive(ports)
    expected = [("say", plan)] + [row for name, words in STOPS for row in (("go", name), ("say", words))]
    assert agg.reason == "chain" and ports.log == expected  # итога «Готово. Доехал: …» после слов на точке нет


def test_owner_phrase_drive_to_the_base_and_say_it_on_arrival():
    """«Робот, едь на базу и когда приедешь, скажи бугагашеньки»: одна поездка со словами - план кода, слова по приезде."""
    ports = Ports([Answer(parse({"actions": [trip("база"), speak("Бугагашеньки!")]}), "stub")])
    drive(ports, "Робот, едь на базу и когда приедешь, скажи бугагашеньки")
    assert ports.log == [("say", phrases.text("chain.plan.trip", items="база")), ("go", "база"), ("say", "Бугагашеньки!")]


def test_next_trip_waits_for_the_end_of_the_stop_phrase():
    async def main():
        ports = Ports([Answer(route(), "stub")], speech="held")
        engine = engine_for(ports)
        await engine.run(Addressed("Робот, объедь три кабинета", VOICE))
        ports.finish()  # план отзвучал
        assert await until(lambda: ("say", STOPS[0][1]) in ports.log)
        await asyncio.sleep(3 * kn.STOP_SPEECH_POLL_S)
        assert ("go", STOPS[1][0]) not in ports.log, "поехал дальше, не договорив"
        ports.finish()
        assert await until(lambda: ("go", STOPS[1][0]) in ports.log), "договорил - едет дальше"
        ports.speech = "at_once"
        ports.finish()
        await settle(engine)
        return ports

    ports = asyncio.run(main())
    assert [row for row in ports.log if row[0] == "go"] == [("go", name) for name, _ in STOPS]


def test_lost_events_of_the_phrase_do_not_stall_the_route(monkeypatch):
    """Событий реплики нет вовсе (потеряны): шаг ждёт срок начала и едет дальше."""
    monkeypatch.setattr(kn, "STOP_SPEECH_START_WAIT_S", 0.2)
    ports = Ports([Answer(route(), "stub")], speech="lost")
    drive(ports)
    assert [row for row in ports.log if row[0] == "go"] == [("go", name) for name, _ in STOPS]


def test_lost_end_of_a_sounding_phrase_does_not_stall_the_route(monkeypatch):
    """Реплика зазвучала, а события конца нет: шаг ждёт её длительность по тексту с запасом и едет дальше."""
    monkeypatch.setattr(kn, "STOP_SPEECH_SLACK_S", 0.2)
    monkeypatch.setattr(kn, "SPEECH_CHARS_PER_S_GUESS", 1000.0)

    async def main():
        ports = Ports([Answer(route(), "stub")], speech="held")
        engine = engine_for(ports)
        await engine.run(Addressed("Робот, объедь три кабинета", VOICE))
        for _name, words in STOPS:
            ports.finish()  # прежнее отзвучало (план, прошлая остановка)
            assert await until(lambda words=words: ("say", words) in ports.log)
            ports.begin()  # зазвучала, конца не будет
            ports.sounding.clear()
        await settle(engine)
        return ports

    ports = asyncio.run(main())
    assert [row for row in ports.log if row[0] == "go"] == [("go", name) for name, _ in STOPS]


def test_slow_synthesis_does_not_let_the_robot_drive_off_before_its_words(monkeypatch):
    """Стенд этажа 14.12.2026: MiniMax не дал звук за 8,4 с, запасной синтез заговорил через 15 с после приезда.
    Реплика ждёт своего начала дольше, чем длится сама, - робот стоит и ждёт её, а не едет дальше по сроку длины."""
    monkeypatch.setattr(kn, "STOP_SPEECH_SLACK_S", 0.1)
    monkeypatch.setattr(kn, "SPEECH_CHARS_PER_S_GUESS", 1000.0)  # «длительность по тексту» - доли секунды

    async def main():
        ports = Ports([Answer(route(), "stub")], speech="held")
        engine = engine_for(ports)
        await engine.run(Addressed("Робот, объедь три кабинета", VOICE))
        ports.finish()
        assert await until(lambda: ("say", STOPS[0][1]) in ports.log)
        await asyncio.sleep(0.6)  # синтез идёт: дольше длины реплики с запасом, но меньше срока начала
        assert ("go", STOPS[1][0]) not in ports.log, "уехал, не дождавшись начала своих слов"
        ports.begin()
        ports.finish()
        assert await until(lambda: ("go", STOPS[1][0]) in ports.log)
        ports.speech = "at_once"
        ports.finish()
        await settle(engine)

    asyncio.run(main())


def test_wait_for_the_start_does_not_eat_the_time_of_the_phrase_itself(monkeypatch):
    """Реплика долго ждала начала, потом зазвучала: срок по длине текста считается от начала звучания, а не от
    запроса - робот дослушивает свои слова, сколько бы ни шёл синтез."""
    monkeypatch.setattr(kn, "STOP_SPEECH_SLACK_S", 1.0)
    monkeypatch.setattr(kn, "SPEECH_CHARS_PER_S_GUESS", 1000.0)  # реплика «звучит» секунду с запасом

    async def main():
        ports = Ports([Answer(route(), "stub")], speech="held")
        engine = engine_for(ports)
        await engine.run(Addressed("Робот, объедь три кабинета", VOICE))
        ports.finish()
        assert await until(lambda: ("say", STOPS[0][1]) in ports.log)
        await asyncio.sleep(1.3)  # синтез дольше, чем звучит сама реплика
        ports.begin()
        await asyncio.sleep(0.3)
        assert ("go", STOPS[1][0]) not in ports.log, "реплика только началась, а робот уже едет"
        ports.finish()
        assert await until(lambda: ("go", STOPS[1][0]) in ports.log)
        ports.speech = "at_once"
        ports.finish()
        await settle(engine)

    asyncio.run(main())


@pytest.mark.parametrize("state, waited, sounded, over", [
    ("over", 0.0, 0.0, True),
    ("waiting", 29.9, 0.0, False), ("waiting", 30.0, 0.0, True),
    ("sounding", 99.0, 19.9, False), ("sounding", 99.0, 20.0, True),
])
def test_stop_speech_wait_rule(state, waited, sounded, over):
    """110 знаков звучат 10 с (11 зн./с) и ещё 10 с запаса; начала ждём 30 с."""
    from rob_box_dialog.turn import stop_speech_over

    assert (kn.STOP_SPEECH_START_WAIT_S, kn.STOP_SPEECH_SLACK_S, kn.SPEECH_CHARS_PER_S_GUESS) == (30.0, 10.0, 11.0)
    assert stop_speech_over(state, waited, sounded, 110) is over


def test_failed_trip_says_nothing_at_that_stop_and_cancels_the_rest():
    ports = Ports([Answer(route(), "stub")], outcome={"лестница": ("rejected", "aborted")})
    drive(ports)
    assert [row for row in ports.log if row[0] == "go"] == [("go", "аудитория 101"), ("go", "лестница")]
    assert STOPS[0][1] in ports.said and STOPS[1][1] not in ports.said and STOPS[2][1] not in ports.said
    assert phrases.text("chain.missed.trip", items="лестница") in ports.said[-1]
    assert ports.said[-1].endswith(phrases.text(kn.CHAIN_MOTION_FAILED_PHRASE, items="аудитория 201"))


def test_stop_during_the_stop_phrase_cuts_the_phrase_and_the_rest_of_the_route():
    async def main():
        ports = Ports([Answer(route(), "stub")], speech="held")
        engine = engine_for(ports)
        await engine.run(Addressed("Робот, объедь три кабинета", VOICE))
        ports.finish()
        assert await until(lambda: ("say", STOPS[0][1]) in ports.log)
        ports.speech = "at_once"
        await engine.run(Addressed("Робот, стой", VOICE))
        await settle(engine)
        return ports

    ports = asyncio.run(main())
    assert [row for row in ports.log if row[0] == "go"] == [("go", "аудитория 101")]
    assert ports.said[-1] == (f"{phrases.text(kn.CHAIN_STOPPED_PHRASE)} "
                              f"{phrases.text(kn.CHAIN_SKIPPED_PHRASE, items='лестница, аудитория 201')}")


def test_stop_does_not_wait_for_a_phrase_whose_end_never_comes():
    """Стоп посреди реплики остановки, а события её конца нет (потеряно): вереница гаснет сразу, не ждёт срок реплики."""

    async def main():
        ports = Ports([Answer(route(), "stub")], speech="held", deaf_cancel=True)
        engine = engine_for(ports)
        await engine.run(Addressed("Робот, объедь три кабинета", VOICE))
        ports.finish()
        assert await until(lambda: ("say", STOPS[0][1]) in ports.log)
        started = asyncio.get_running_loop().time()
        await engine.run(Addressed("Робот, стой", VOICE))
        await settle(engine)
        return ports, asyncio.get_running_loop().time() - started

    ports, took = asyncio.run(main())
    assert took < kn.STOP_SPEECH_SLACK_S / 2, f"ждал конца оборванной реплики {took:.1f} с"
    assert ports.said[-1].startswith(phrases.text(kn.CHAIN_STOPPED_PHRASE))


def test_silence_during_the_last_stop_leaves_no_empty_summary_mark():
    """Все остановки сказали своё, итога нет; тишина пришла на последней реплике - пустая метка «итог молча» в окно не
    пишется."""
    session = Session("personality")
    last = STOPS[-1][1]
    ports = Ports([Answer(route(), "stub")], on_say=lambda text: session.push_scene("Silence", "user") if text == last else None)
    engine = engine_for(ports, session)

    async def main():
        await engine.run(Addressed("Робот, объедь три кабинета", VOICE))
        await settle(engine)

    asyncio.run(main())
    assert last in ports.said and not [e for e in engine.log.window() if "итог молча" in str(e.for_llm())]


def test_in_silence_the_route_goes_on_without_words():
    """«Замолчи» (В4): объезд идёт молча - реплики остановок и итог не звучат, поездки идут."""
    session = Session("personality")
    ports = Ports([Answer(route(), "stub")], on_go=lambda n: session.push_scene("Silence", "user") if n == 2 else None)
    drive(ports, session=session)
    assert [row for row in ports.log if row[0] == "go"] == [("go", name) for name, _ in STOPS]
    assert ports.said == [phrases.text("chain.plan.trip", items=", ".join(name for name, _ in STOPS)), STOPS[0][1]]


def test_chat_channel_does_not_wait_for_a_phrase_that_is_delivered_at_once():
    """В чате реплика доставлена сразу (журнал звучащей не держит): маршрут не ждёт, хоть конец и не придёт."""
    ports = Ports([Answer(route(), "stub")], speech="lost")
    drive(ports, session=Session("telegram"))
    assert [row for row in ports.log if row[0] == "go"] == [("go", name) for name, _ in STOPS]
    assert [words for _, words in STOPS] == ports.said[1:]


def test_route_without_stop_phrases_ends_with_the_code_summary_as_before():
    ports = Ports([Answer(parse({"actions": [trip("аудитория 201"), trip("лестница")]}), "stub")])
    drive(ports, "Робот, поезжай в аудиторию 201, потом к лестнице")
    assert ports.log == [("say", phrases.text("chain.plan.trip", items="аудитория 201, лестница")),
                         ("go", "аудитория 201"), ("go", "лестница"),
                         ("say", f"{phrases.text(kn.CHAIN_DONE_PHRASE)} "
                                 f"{phrases.text('chain.did.trip', items='аудитория 201, лестница')}")]


# --- срез и промпт ---------------------------------------------------------------------------------------------


def test_motion_verb_keeps_the_trip_in_the_slice_next_to_a_full_music_group():
    """12:34:56Z: «поезжай к лестнице, потом включи музыку» - в срезе и поездка, и заказ музыки."""
    snap = SessionSnapshot(agent="personality", session_id="t", epoch=0, started_at=0.0, owners=OWNERS)
    names = [t.name for t in available_tools(snap, text="Робот, поезжай к лестнице, потом включи музыку")]
    assert TRIP in names and "request_music" in names and len(names) <= kn.TOOLS_VISIBLE_MAX
    assert names.index(TRIP) < names.index("request_music")


def test_without_a_motion_verb_music_keeps_its_whole_group():
    snap = SessionSnapshot(agent="personality", session_id="t", epoch=0, started_at=0.0, owners=OWNERS)
    names = [t.name for t in available_tools(snap, text="Робот, включи музыку")]
    assert not set(kn.MOTION_TOOLS) & set(names) and set(kn.TOOL_GROUPS["music"].tools) <= set(names)


def test_prompt_tells_the_model_how_to_speak_at_a_stop():
    fragment = kn.prompt_fragment()
    assert f'{{"tool": "{SPEAK}", "args": {{"text": "…"}}}} сразу ПОСЛЕ этой поездки' in fragment
    assert f"маршрут (до {kn.CHAIN_ROUTE_ACTIONS_MAX} действий)" in fragment
    rule = next(rule for rule in kn.PROMPT_RULES if rule.key == "route")
    # транспорт речи правило не называет (форму ответа несёт добавка о команде, #4354): только когда и что
    assert rule.agents == (kn.AGENTS[0],) and SPEAK not in rule.text and "`list_waypoints`" in rule.text


def test_retry_hints_name_the_route():
    assert "маршрут" in cm.HINTS["single_action_class"] and SPEAK in cm.HINTS[kn.VIOLATION_SPEECH_WITH_ACTIONS]
    assert cm.HINTS[kn.VIOLATION_STOP_SPEECH] == kn.STOP_SPEECH_HINT
