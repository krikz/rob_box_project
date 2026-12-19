"""Разговор на остановке: робот сказал слова - ждёт ответа и отвечает, а не уезжает (rob_box_project#5756, шаг 2б).

Слова владельца (TG 14.12.2026): «коммивояжёр: объезжает кабинеты и продаёт товары», «ездить по кабинетам, общаться».
После шага 2а (поручение по приезде) робот на остановке говорил и сразу ехал дальше: ответ человека без «робот» до
модели не доходил. Здесь слова хода остановки открывают окно ответа: фраза без вейка в окне - ход, вереница ждёт его
конца и слов робота, потом ждёт снова; никто не ответил - маршрут едет дальше.

LLM нет: ответы модели - заготовки, владельцы - заглушки (``stop_stand``). Окно ответа в тестах задаёт сам тест:
длинное - «открыто, пока тест не ответит», нулевое - «никто не ответил».
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases, stop_talk
from rob_box_dialog.address import (HELD, MUSIC_STOP_UNWOKEN, NO_WAKE, STOP_REPLY, VOICE, Addressed, NotAddressed,
                                    decide, decide_in_session)
from rob_box_dialog.backlog import Backlog, Heard
from rob_box_dialog.command import Command, parse
from rob_box_dialog.session import SceneFrame, Session
from rob_box_dialog.turn import Answer, ChainRun, heard_by_chains, settle
from robot_wake_fixture import ROBOT_WAKE  # noqa: E402 — тестовый профиль робота
from stop_stand import (LOOK, SPEAK, Checked, Ports, asks, engine_for, trip, until,  # noqa: E402 — стенд рядом
                        without_continuation, words)

ORDER = "Робот, объедь кабинеты сто один и сто два и предложи всем печенье"
BRIEF = "Предложи печенье тем, кто в кабинете. Ответят - поговори."
PITCH = "Здравствуйте! Печенье к чаю не желаете?"
PRICE = "Двадцать рублей штука, свежее."
BYE = "Тогда хорошего дня!"
NOTE_101 = kn.STOP_NOTE.format(place="кабинет 101", brief=BRIEF)
NOTE_102 = kn.STOP_NOTE.format(place="кабинет 102", brief=BRIEF)
#: Окно «открыто, пока тест не ответит»: дольше любого теста, короче зависшего прогона.
OPEN_S = 5.0
#: Срок, за который вереница кончается после стопа или тишины при открытом окне ``OPEN_S``.
AT_ONCE = 2.0
#: Числа ядра до подмены тестом (модуль читается раньше любой фикстуры).
CORE_WINDOWS = (kn.STOP_REPLY_WINDOW_S, kn.STOP_REPLY_WINDOW_AFTER_WORDS_S, kn.STOP_REPLY_STT_LAG_S,
                kn.STOP_TALK_REPLIES_MAX)


@pytest.fixture(autouse=True)
def _windows(monkeypatch):
    """Окно ответа по умолчанию длинное (тест отвечает сам), опрос журнала частый."""
    set_windows(monkeypatch, OPEN_S, OPEN_S)
    monkeypatch.setattr(kn, "STOP_SPEECH_POLL_S", 0.01)


def set_windows(monkeypatch, question, plain, lag=0.0):
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_S", question)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_AFTER_WORDS_S", plain)
    monkeypatch.setattr(kn, "STOP_REPLY_STT_LAG_S", lag)


def route(*names):
    return Answer(parse({"actions": [trip(name, BRIEF) for name in names]}), "stub")


def note(text):
    """Последняя строка запроса хода-ответа: пометка кода и слова человека."""
    return kn.STOP_REPLY_NOTE.format(text=text)


def frame_of(engine):
    return engine.session.snapshot.top(kn.STOP_TALK_SCENE)


def hear(engine, text, t=None):
    """Фраза с микрофона так, как её решает хост: адресация по снимку сессии (вейк, окна ответа)."""
    heard = Heard(text=text, t=engine.session.now() if t is None else t, utterance_id=f"u{abs(hash(text)) % 1000}")
    return decide_in_session(heard, Backlog(), ROBOT_WAKE, engine.session.snapshot)


async def arrived(ports, session=None, order=ORDER):
    """Маршрут до слов хода остановки в первом кабинете: окно ответа открыто, вереница стоит."""
    engine = engine_for(ports, session)
    await engine.run(Addressed(order, VOICE))
    assert await until(lambda: frame_of(engine) is not None), "окно ответа после слов робота не открылось"
    return engine


async def settled(engine, within=OPEN_S + 3.0):
    """Дождаться конца вереницы; застряла (дольше любого окна теста) - тест падает, а не висит. ``AT_ONCE`` - после
    стопа и тишины: открытое окно ответа вереницу не держит."""
    await asyncio.wait_for(settle(engine), within)


def trips(ports):
    return [name for kind, name in ports.log if kind == "go"]


def said(ports):
    return [text for kind, text in ports.log if kind == "say"]


# --- окно ответа: данные кадра и правило «фраза в окне» ------------------------------------------------------------


def test_window_after_a_question_is_longer_than_after_plain_words(monkeypatch):
    set_windows(monkeypatch, 15.0, 6.0)
    assert stop_talk.window_s("Здравствуйте! Печенье не желаете?") == 15.0
    assert stop_talk.window_s("Фёдор Иванович, вас ждут в мастерской.") == 6.0
    assert stop_talk.window_s("") == 6.0, "робот промолчал - ждём недолго"


def test_core_windows_are_the_reply_window_of_the_robot_and_a_shorter_one():
    """Числа ядра (без подмены теста): после вопроса - то же окно, что у вопроса об имени; после слов - короче."""
    question, plain, lag, replies = CORE_WINDOWS
    assert question == kn.REPLY_WINDOW_S == 15
    assert 0 < plain < question
    assert 0 < lag <= plain
    assert replies >= 2


def talk_frame(asked_at=100.0, seconds=6.0, kind=kn.STOP_TALK_SCENE):
    return SceneFrame(kind, "code", payload=stop_talk.frame(asked_at, seconds))


@pytest.mark.parametrize("t, inside", [
    (99.9, False),  # сказано поверх слов робота - не ответ на них
    (100.0, True),
    (103.0, True),
    (106.0, True),
    (106.1, False),
])
def test_phrase_is_an_answer_only_when_it_ended_inside_the_window(t, inside):
    assert stop_talk.answers(talk_frame(), t) is inside


def test_no_frame_or_a_frame_of_another_question_is_no_stop_window():
    assert stop_talk.answers(None, 100.0) is False
    assert stop_talk.answers(talk_frame(kind="PerformAsk"), 100.0) is False


# --- событие окна ответа владельцу микрофона -------------------------------------------------------------------------


def test_host_is_told_when_the_window_opens_and_when_it_is_gone(monkeypatch):
    """Хост робота шлёт это ``stt_node``: без события короткий ответ сразу за словами робота отсеялся бы как эхо."""
    set_windows(monkeypatch, 15.0, 6.0, lag=3.0)
    session, told = Session("personality"), []
    stop_talk.watch(session, told.append)
    session.push_scene(kn.STOP_TALK_SCENE, "code", ttl_s=9.0, payload=stop_talk.frame(session.now(), 6.0))
    session.set_music(session.snapshot.music)  # перемена сессии не про окно - события нет
    session.push_scene("Silence", "user")
    assert told == [9.0], "окно и запас на распознавание - одним событием"
    session.pop_scene(kn.STOP_TALK_SCENE)
    session.pop_scene("Silence", "user")
    assert told == [9.0, 0.0]
    session.push_scene(kn.STOP_TALK_SCENE, "code", ttl_s=18.0, payload=stop_talk.frame(session.now(), 15.0))
    session.reset()
    assert told == [9.0, 0.0, 18.0, 0.0], "новая сессия снимает кадр - окно закрыто"


def test_route_tells_the_host_each_window_of_a_talk(monkeypatch):
    async def main():
        session, told = Session("personality"), []
        stop_talk.watch(session, told.append)
        ports = Ports([route("кабинет 101"), words(PITCH), words(BYE)])
        engine = await arrived(ports, session)
        set_windows(monkeypatch, 0.0, 0.25)
        await engine.run(hear(engine, "Нет, спасибо"))
        await settled(engine)
        return told

    assert asyncio.run(main()) == [OPEN_S, 0.0, 0.25, 0.0], "открыто после вопроса, снято ответом, открыто, истекло"


# --- адресация: фраза без вейка в окне - ход ------------------------------------------------------------------------


def heard(text, t=101.0, source="respeaker"):
    return Heard(text=text, t=t, source=source, utterance_id="u7")


def test_words_without_the_name_of_the_robot_in_the_window_are_a_turn():
    out = decide(heard("а почём"), Backlog(), ROBOT_WAKE, talk=talk_frame())
    assert out == Addressed("а почём", STOP_REPLY, utterance_id="u7")
    assert STOP_REPLY == kn.STOP_REPLY_SOURCE


@pytest.mark.parametrize("talk, t", [(None, 101.0), (talk_frame(), 99.0), (talk_frame(), 107.0)])
def test_the_same_words_outside_the_window_go_to_the_backlog(talk, t):
    assert decide(heard("а почём", t=t), Backlog(), ROBOT_WAKE, talk=talk) == NotAddressed(NO_WAKE)


def test_phrase_without_words_in_the_window_is_not_a_turn():
    assert decide(heard(""), Backlog(), ROBOT_WAKE, talk=talk_frame()) == NotAddressed(NO_WAKE)


def test_words_with_the_name_of_the_robot_in_the_window_stay_a_usual_turn():
    out = decide(heard("робот, а почём"), Backlog(), ROBOT_WAKE, talk=talk_frame())
    assert isinstance(out, Addressed) and out.source == VOICE and out.text == "а почём"


def test_operator_hold_keeps_the_voice_unheard_in_the_window_too():
    hold = SceneFrame("OperatorHold", "operator")
    assert decide(heard("а почём"), Backlog(), ROBOT_WAKE, hold=hold, talk=talk_frame()) == NotAddressed(HELD)


def test_music_stop_without_the_name_keeps_its_own_turn_in_the_window():
    out = decide(heard("выключи музыку"), Backlog(), ROBOT_WAKE, music_playing=True, talk=talk_frame())
    assert isinstance(out, Addressed) and out.source == MUSIC_STOP_UNWOKEN


def test_session_frame_is_read_by_the_host_rule():
    session = Session("personality", clock=lambda: 100.0)
    backlog = Backlog()
    assert decide_in_session(heard("а почём"), backlog, ROBOT_WAKE, session.snapshot) == NotAddressed(NO_WAKE)
    session.push_scene(kn.STOP_TALK_SCENE, "code", ttl_s=9.0, payload=stop_talk.frame(session.now(), 6.0))
    out = decide_in_session(heard("а почём"), backlog, ROBOT_WAKE, session.snapshot)
    assert isinstance(out, Addressed) and out.source == STOP_REPLY


# --- вереница: ждёт ответа, отвечает, едет дальше -------------------------------------------------------------------


def test_salesman_hears_the_answer_and_replies_before_driving_on(monkeypatch):
    """Коммивояжёр: в кабинете спросил, ему ответили без «робот», он ответил - и только потом поехал дальше."""
    async def main():
        ports = Ports([route("кабинет 101", "кабинет 102"), words(PITCH), words(PRICE), words(PITCH)])
        engine = await arrived(ports)
        assert trips(ports) == ["кабинет 101"], "робот ждёт ответа, а не едет дальше"
        decision = hear(engine, "А почём?")
        assert isinstance(decision, Addressed) and decision.source == STOP_REPLY
        set_windows(monkeypatch, 0.0, 0.0)  # дальше никто не отвечает
        await engine.run(decision)
        await settled(engine)
        return engine, ports

    engine, ports = asyncio.run(main())
    assert without_continuation(ports.log)[2:] == [
        ("go", "кабинет 101"), ("ask", NOTE_101), ("say", PITCH),
        ("ask", note("А почём?")), ("say", PRICE),
        ("go", "кабинет 102"), ("ask", NOTE_102), ("say", PITCH),
    ]
    assert frame_of(engine) is None, "разговор кончился - окна нет"


def test_reply_turn_sees_the_camera_and_cannot_drive_and_the_history_keeps_plain_words(monkeypatch):
    async def main():
        ports = Ports([route("кабинет 101", "кабинет 102"), words(PITCH), words(PRICE), words(PITCH)])
        engine = await arrived(ports)
        set_windows(monkeypatch, 0.0, 0.0)
        await engine.run(hear(engine, "Поезжай отсюда в деканат и возвращайся"))
        await settled(engine)
        return ports

    ports = asyncio.run(main())
    messages, tools = ports.asked[2]
    assert messages[-1]["content"].endswith("[на остановке тебе ответили] Поезжай отсюда в деканат и возвращайся")
    wheels = set(kn.MOTION_TOOLS) - set(kn.STOP_MOTION_TOOLS)  # подъезд к человеку - свой (rob_box_project#6035)
    assert LOOK in tools and SPEAK in tools and not set(tools) & wheels, "дальше везёт маршрут"
    later = [(m["role"], m["content"]) for m in ports.asked[3][0][1:-1]]
    [kept] = [content for role, content in later if role == "user" and content.endswith("в деканат и возвращайся")]
    assert kn.STOP_REPLY_NOTE.split("{")[0].strip() not in kept, "в окне - слова человека, без пометки кода"
    assert ("assistant", PRICE) in later


def test_robot_stays_while_the_window_is_open(monkeypatch):
    async def main():
        ports = Ports([route("кабинет 101", "кабинет 102"), words(PITCH)])
        engine = await arrived(ports)
        await asyncio.sleep(0.3)
        waiting = (trips(ports), frame_of(engine) is not None)
        await engine.run(Addressed("Робот, стоп", VOICE))
        await settled(engine, AT_ONCE)
        return waiting, ports

    waiting, ports = asyncio.run(main())
    assert waiting == (["кабинет 101"], True), "окно открыто - робот стоит и слушает"
    assert trips(ports) == ["кабинет 101"], "стоп с вейком гасит маршрут и на остановке"


def test_nobody_answers_and_the_route_goes_on(monkeypatch):
    async def main():
        set_windows(monkeypatch, 0.05, 0.0)
        ports = Ports([route("кабинет 101", "кабинет 102"), words(PITCH), words(PITCH)])
        engine = engine_for(ports)
        await engine.run(Addressed(ORDER, VOICE))
        await settled(engine)
        return engine, ports

    engine, ports = asyncio.run(main())
    assert trips(ports) == ["кабинет 101", "кабинет 102"] and len(asks(ports)) == 3
    assert frame_of(engine) is None


def test_window_does_not_depend_on_the_clock_of_the_session(monkeypatch):
    """Часы сессии на роботе настенные: встали или прыгнули - робот на остановке не застревает."""
    async def main():
        set_windows(monkeypatch, 0.05, 0.0)
        ports = Ports([route("кабинет 101", "кабинет 102"), words(PITCH), words(PITCH)])
        engine = engine_for(ports, Session("personality", clock=lambda: 100.0))
        await engine.run(Addressed(ORDER, VOICE))
        await settled(engine)
        return ports

    assert trips(asyncio.run(main())) == ["кабинет 101", "кабинет 102"]


def test_text_that_comes_after_the_window_still_finds_the_robot_waiting(monkeypatch):
    """Фраза кончилась в окне, а её текст пришёл позже (распознавание): робот ждёт запас и слышит ответ."""
    async def main():
        set_windows(monkeypatch, 0.0, 0.0, lag=OPEN_S)
        ports = Ports([route("кабинет 101", "кабинет 102"), words(PITCH), words(PRICE), words(PITCH)])
        engine = await arrived(ports)
        await asyncio.sleep(0.1)
        still = frame_of(engine)
        decision = hear(engine, "А почём?", t=still.payload["asked_at"])
        set_windows(monkeypatch, 0.0, 0.0)
        await engine.run(decision)
        await settled(engine)
        return decision, ports

    decision, ports = asyncio.run(main())
    assert decision.source == STOP_REPLY and ("say", PRICE) in ports.log
    assert trips(ports) == ["кабинет 101", "кабинет 102"]


class Slow(Ports):
    """Модель думает над вызовом номер ``hold`` (с нуля), пока тест не отпустит ``gate``."""

    def __init__(self, answers, hold):
        super().__init__(answers)
        self.hold, self.gate = hold, None

    async def ask(self, messages, tools, timeout_s):
        if self.gate is None and len(self.asked) == self.hold:
            self.gate = asyncio.Event()
            await self.gate.wait()
        return await super().ask(messages, tools, timeout_s)


def test_route_waits_while_the_robot_thinks_over_the_answer(monkeypatch):
    """Окно истекло, а ход-ответ ещё идёт (модель думает): робот не уезжает посреди разговора."""
    async def main():
        set_windows(monkeypatch, OPEN_S, 0.4)
        ports = Slow([route("кабинет 101", "кабинет 102"), words("Вас ждут в мастерской."), words(PRICE),
                      words(PITCH)], hold=2)
        engine = await arrived(ports)
        reply = asyncio.ensure_future(engine.run(hear(engine, "А почём?")))
        assert await until(lambda: ports.gate is not None)
        await asyncio.sleep(0.8)  # окно после слов без вопроса (0,4 с) давно вышло
        assert trips(ports) == ["кабинет 101"], "ход-ответ ещё идёт - робот не уезжает"
        set_windows(monkeypatch, 0.0, 0.0)
        ports.gate.set()
        await reply
        await settled(engine)
        return ports

    ports = asyncio.run(main())
    assert trips(ports) == ["кабинет 101", "кабинет 102"] and ("say", PRICE) in ports.log


def test_route_waits_for_the_words_of_the_reply(monkeypatch):
    """Робот отвечает человеку - и только договорив, слушает дальше или едет."""
    async def main():
        ports = Ports([route("кабинет 101", "кабинет 102"), words(PITCH), words(PRICE), words(PITCH)],
                      speech="held")
        engine = engine_for(ports)
        await engine.run(Addressed(ORDER, VOICE))
        ports.finish()  # план отзвучал
        assert await until(lambda: ("say", PITCH) in ports.log)
        ports.finish()  # вопрос робота отзвучал
        assert await until(lambda: frame_of(engine) is not None)
        set_windows(monkeypatch, 0.0, 0.0)
        await engine.run(hear(engine, "А почём?"))
        await asyncio.sleep(0.2)
        waiting = (trips(ports), frame_of(engine))
        ports.speech = "at_once"
        ports.finish()
        await settled(engine)
        return waiting, ports

    waiting, ports = asyncio.run(main())
    assert waiting == (["кабинет 101"], None), "ответ робота ещё звучит: ни нового окна, ни поездки"
    assert trips(ports) == ["кабинет 101", "кабинет 102"]


def test_question_in_the_reply_of_the_robot_opens_the_long_window_again(monkeypatch):
    async def main():
        set_windows(monkeypatch, 7.0, 3.0)
        ports = Ports([route("кабинет 101"), words("Вас ждут в мастерской."), words("А когда вы придёте?")])
        engine = await arrived(ports)
        first = frame_of(engine).payload["window_s"]
        await engine.run(hear(engine, "Хорошо"))
        assert await until(lambda: frame_of(engine) is not None)
        second = frame_of(engine).payload["window_s"]
        await engine.run(Addressed("Робот, стоп", VOICE))
        await settled(engine, AT_ONCE)
        return first, second

    assert asyncio.run(main()) == (3.0, 7.0), "после слов без вопроса окно короткое, после вопроса робота - длинное"


def scene_changes(session):
    seen = []
    session.subscribe(lambda event: seen.append((event.change, [f.kind for f in event.snapshot.scenes])))
    return seen


def test_silent_stop_turn_opens_no_window():
    """В кабинете никого: ход остановки промолчал - ждать ответа не от кого."""
    async def main():
        silent = Answer(Command(passed="nothing_to_say"), "stub")
        session = Session("personality")
        changes = scene_changes(session)
        ports = Ports([route("кабинет 101", "кабинет 102"), silent, silent], seen={"people": []})
        engine = engine_for(ports, session)
        await engine.run(Addressed(ORDER, VOICE))
        await settled(engine)
        return changes, ports

    changes, ports = asyncio.run(main())
    assert trips(ports) == ["кабинет 101", "кабинет 102"]
    assert not [row for row in changes if kn.STOP_TALK_SCENE in row[1]]


def test_ready_words_of_a_stop_open_no_window():
    """Готовые слова остановки без вопроса (шаг 1: гид рассказал и поехал) ответа не ждут."""
    async def main():
        cmd = parse({"actions": [trip("кабинет 101"), {"tool": SPEAK, "args": {"text": GUIDE_STORY}},
                                 trip("кабинет 102")]})
        session = Session("personality")
        changes = scene_changes(session)
        ports = Ports([Answer(cmd, "stub")])
        engine = engine_for(ports, session)
        await engine.run(Addressed(ORDER, VOICE))
        await settled(engine)
        return changes, ports

    changes, ports = asyncio.run(main())
    assert trips(ports) == ["кабинет 101", "кабинет 102"]
    assert not [row for row in changes if kn.STOP_TALK_SCENE in row[1]]


#: Готовые слова остановки из команды (шаг 1): рассказ гида - без вопроса, реклама коммивояжёра - с вопросом.
GUIDE_STORY = "Это кабинет сто один: здесь в прошлом веке собрали первого робота."
READY_PITCH = "Добрый день! Чудо-кружка сама греет чай. Последний экземпляр. Берёте?"


def ready_route(say=READY_PITCH):
    """Коммивояжёр с готовыми словами (стенд этажа 15.12.2026 15:16Z): реклама стоит в команде сразу за поездкой."""
    return Answer(parse({"actions": [trip("кабинет 101"), {"tool": SPEAK, "args": {"text": say}},
                                     trip("кабинет 102")]}), "stub")


@pytest.mark.parametrize("words_of_robot, asks", [
    (READY_PITCH, True),
    (GUIDE_STORY, False),
    ("", False),
    (None, False),
])
def test_question_is_a_question_mark_in_the_words_of_the_robot(words_of_robot, asks):
    assert stop_talk.asks(words_of_robot) is asks


def test_only_ready_words_with_a_question_that_sounded_await_the_answer():
    from rob_box_dialog.turn import asked_at_stop

    step = type("S", (), {"call": type("C", (), {"say": READY_PITCH})()})()
    story = type("S", (), {"call": type("C", (), {"say": GUIDE_STORY})()})()
    assert asked_at_stop(step, ("sp2",)) == ("sp2",)
    assert asked_at_stop(step, ()) == (), "реплика не прозвучала (тишина, чат) - ждать ответа не на что"
    assert asked_at_stop(story, ("sp2",)) == ()


def test_ready_question_waits_for_the_answer_and_the_robot_replies(monkeypatch):
    """Стенд этажа 15.12.2026 15:17Z: коммивояжёр сказал «… Берёте?» и уехал. Готовая реплика с вопросом ждёт ответа,
    как слова хода остановки: фраза без «робот» в окне - ход-ответ, робот отвечает и только потом едет дальше."""
    async def main():
        set_windows(monkeypatch, 7.0, 3.0)
        ports = Ports([ready_route(), words(PRICE)])
        engine = engine_for(ports)
        await engine.run(Addressed(ORDER, VOICE))
        assert await until(lambda: frame_of(engine) is not None), "после вопроса в готовой реплике окна нет"
        waiting = (trips(ports), frame_of(engine).payload["window_s"])
        decision = hear(engine, "А почём?")
        set_windows(monkeypatch, 0.0, 0.0)  # дальше никто не отвечает
        await engine.run(decision)
        await settled(engine)
        return waiting, decision, ports

    waiting, decision, ports = asyncio.run(main())
    assert waiting == (["кабинет 101"], 7.0), "робот стоит и ждёт ответа на вопрос - окно длинное"
    assert decision.source == STOP_REPLY
    assert ports.log[2:7] == [
        ("go", "кабинет 101"), ("say", READY_PITCH),
        ("ask", note("А почём?")), ("say", PRICE),
        ("go", "кабинет 102"),
    ]


def test_ready_question_without_an_answer_and_the_route_goes_on(monkeypatch):
    async def main():
        set_windows(monkeypatch, 0.05, 0.0)
        session = Session("personality")
        changes = scene_changes(session)
        ports = Ports([ready_route()])
        engine = engine_for(ports, session)
        await engine.run(Addressed(ORDER, VOICE))
        await settled(engine)
        return changes, ports

    changes, ports = asyncio.run(main())
    assert trips(ports) == ["кабинет 101", "кабинет 102"] and len(ports.asked) == 1, "ответа нет - модель не зовётся"
    opened = [row for row in changes if row[0] == "push_scene" and kn.STOP_TALK_SCENE in row[1]]
    assert len(opened) == 1, "окно одно - после вопроса в первом кабинете"


def test_stop_in_the_window_of_a_ready_question_halts_the_route():
    async def main():
        ports = Ports([ready_route()])
        engine = engine_for(ports)
        await engine.run(Addressed(ORDER, VOICE))
        assert await until(lambda: frame_of(engine) is not None)
        await engine.run(hear(engine, "Стоп"))
        await settled(engine, AT_ONCE)
        return ports

    ports = asyncio.run(main())
    assert trips(ports) == ["кабинет 101"] and len(ports.asked) == 1, "стоп - кодом, модель не зовётся"
    assert said(ports)[-1].startswith(phrases.text(kn.CHAIN_STOPPED_PHRASE))


def test_ready_question_in_silence_is_not_said_and_awaits_nothing():
    """В4: «Робот, замолчи» до приезда - объезд идёт молча, реплика остановки не звучит, окна нет."""
    async def main():
        session = Session("personality")
        changes = scene_changes(session)
        ports = Ports([ready_route()], speech="held")
        engine = engine_for(ports, session)
        await engine.run(Addressed(ORDER, VOICE))
        await engine.run(Addressed("Робот, замолчи", VOICE))
        ports.speech = "at_once"
        ports.finish()
        await settled(engine, AT_ONCE)
        return changes, ports

    changes, ports = asyncio.run(main())
    assert trips(ports) == ["кабинет 101", "кабинет 102"]
    assert READY_PITCH not in said(ports)
    assert not [row for row in changes if kn.STOP_TALK_SCENE in row[1]]


def test_frame_tells_how_long_the_answer_is_awaited_and_is_taken_by_the_reply(monkeypatch):
    async def main():
        set_windows(monkeypatch, 7.0, 3.0, lag=1.5)
        ports = Ports([route("кабинет 101", "кабинет 102"), words(PITCH), words(BYE)])
        engine = await arrived(ports)
        first = frame_of(engine)
        reply = asyncio.ensure_future(engine.run(hear(engine, "Нет, спасибо")))
        await asyncio.sleep(0)
        taken = frame_of(engine)
        await reply
        assert await until(lambda: frame_of(engine) is not None), "после слов робота окно открылось заново"
        second = frame_of(engine)
        await engine.run(Addressed("Робот, стоп", VOICE))
        await settled(engine, AT_ONCE)
        return engine, first, taken, second

    engine, first, taken, second = asyncio.run(main())
    assert first.payload["window_s"] == 7.0 and first.set_by == "code", "после вопроса ждём дольше"
    assert first.ttl_until == pytest.approx(first.payload["asked_at"] + 7.0 + 1.5), "кадр живёт окно и запас STT"
    assert taken is None, "ход-ответ снял окно: вторая фраза подряд - не второй ответ"
    assert second.payload["window_s"] == 3.0, "после слов без вопроса ждём короче"
    assert frame_of(engine) is None


def test_words_not_for_the_robot_get_silence_and_a_short_wait(monkeypatch):
    """Люди в кабинете говорят между собой: модель молчит (``passed``) - кода «Мм?» нет, ждём недолго и едем."""
    async def main():
        set_windows(monkeypatch, OPEN_S, 0.2)
        silent = Answer(Command(passed="nothing_to_say"), "stub")
        ports = Ports([route("кабинет 101", "кабинет 102"), words(PITCH), silent, words(PITCH)])
        engine = await arrived(ports)
        await engine.run(hear(engine, "Маша, ты отчёт сдала?"))
        assert await until(lambda: frame_of(engine) is not None), "после слов не роботу он ещё слушает"
        after_silence = frame_of(engine).payload["window_s"]
        set_windows(monkeypatch, 0.0, 0.0)
        await settled(engine)
        return after_silence, ports

    after_silence, ports = asyncio.run(main())
    assert after_silence == 0.2, "вопрос робота остался без ответа, но ждать снова долго незачем"
    assert trips(ports) == ["кабинет 101", "кабинет 102"]
    assert said(ports)[1:] == [PITCH, PITCH], "робот не мычит на слова не ему"
    assert ("ask", note("Маша, ты отчёт сдала?")) in ports.log


def test_stop_without_the_name_of_the_robot_halts_the_route():
    """«Стоп» в окне ответа - стоп: Tier-1 разбирает слова человека и без вейка."""
    async def main():
        ports = Ports([route("кабинет 101", "кабинет 102"), words(PITCH)])
        engine = await arrived(ports)
        decision = hear(engine, "Стоп")
        await engine.run(decision)
        await settled(engine, AT_ONCE)
        return decision, ports

    decision, ports = asyncio.run(main())
    assert decision.source == STOP_REPLY
    assert trips(ports) == ["кабинет 101"] and len(ports.asked) == 2, "стоп - кодом, модель не зовётся"
    assert said(ports)[-1].startswith(phrases.text(kn.CHAIN_STOPPED_PHRASE))


def test_no_more_replies_at_one_stop_than_the_limit(monkeypatch):
    async def main():
        monkeypatch.setattr(kn, "STOP_TALK_REPLIES_MAX", 2)
        session = Session("personality")
        changes = scene_changes(session)
        ports = Ports([route("кабинет 101", "кабинет 102"), words(PITCH), words("А вам зачем?"),
                       words("А это кто спрашивает?"), words(BYE)])
        engine = await arrived(ports, session)
        await engine.run(hear(engine, "А зачем?"))
        assert await until(lambda: frame_of(engine) is not None)
        await engine.run(hear(engine, "А кто спрашивает?"))
        set_windows(monkeypatch, 0.0, 0.0)  # дальше никто не отвечает
        await settled(engine)
        return changes, ports

    changes, ports = asyncio.run(main())
    opened = [row for row in changes if row[0] == "push_scene" and kn.STOP_TALK_SCENE in row[1]]
    assert len(opened) == 3, "в первом кабинете два окна (предел реплик), третьего нет; одно - во втором"
    assert trips(ports) == ["кабинет 101", "кабинет 102"]


def test_turn_with_the_name_of_the_robot_at_a_stop_holds_the_route_too(monkeypatch):
    """С роботом на остановке заговорили по имени: это обычный ход, но маршрут его ждёт и слушает дальше."""
    async def main():
        ports = Ports([route("кабинет 101", "кабинет 102"), words(PITCH), words("Полдень."), words(BYE),
                       words(PITCH)])
        engine = await arrived(ports)
        decision = hear(engine, "Робот, который час?")
        usual = asyncio.ensure_future(engine.run(decision))
        await asyncio.sleep(0)
        taken = frame_of(engine)
        await usual
        assert await until(lambda: frame_of(engine) is not None), "после ответа робота окно открылось заново"
        gone = trips(ports)
        set_windows(monkeypatch, 0.0, 0.0)
        await engine.run(hear(engine, "Спасибо"))
        await settled(engine)
        return decision, taken, gone, ports

    decision, taken, gone, ports = asyncio.run(main())
    assert decision.source == VOICE and taken is None
    assert ports.asked[2][0][-1]["content"].endswith("который час?"), "ход с вейком - без пометки ответа"
    assert gone == ["кабинет 101"]
    assert ("ask", note("Спасибо")) in ports.log


def test_silence_ends_the_talk_and_the_route_goes_on_quietly():
    """В4: «Робот, замолчи» на остановке - разговор кончен, объезд идёт молча."""
    async def main():
        ports = Ports([route("кабинет 101", "кабинет 102"), words(PITCH)])
        engine = await arrived(ports)
        await engine.run(Addressed("Робот, замолчи", VOICE))
        await settled(engine, AT_ONCE)
        return engine, ports

    engine, ports = asyncio.run(main())
    assert trips(ports) == ["кабинет 101", "кабинет 102"] and len(ports.asked) == 2
    assert frame_of(engine) is None


# --- проверка ответа модели в ходе-ответе: как её судит мост --------------------------------------------------------


def reply_verdict(answer, monkeypatch, heard_text="Нет, спасибо"):
    """Нарушения ответа модели в ходе-ответе на остановке."""
    async def main():
        ports = Checked([route("кабинет 101"), words(PITCH), answer])
        engine = await arrived(ports)
        set_windows(monkeypatch, 0.0, 0.0)
        await engine.run(hear(engine, heard_text))
        await settled(engine)
        return ports

    ports = asyncio.run(main())
    assert ports.judged[:2] == [[], []]
    return ports.judged[2]


def test_words_about_driving_on_are_true_in_a_reply_at_a_stop(monkeypatch):
    assert reply_verdict(words("Понял, еду дальше. Хорошего дня!"), monkeypatch) == []


def test_silence_is_a_valid_reply_at_a_stop(monkeypatch):
    assert reply_verdict(Answer(Command(passed="nothing_to_say"), "stub"), monkeypatch) == []


def test_trip_from_a_reply_at_a_stop_is_refused(monkeypatch):
    verdict = reply_verdict(Answer(parse({"actions": [trip("деканат")]}), "stub"), monkeypatch, "Езжай в деканат")
    assert verdict == ["tool_not_available"]


def test_say_in_a_reply_asks_for_words_as_in_any_turn(monkeypatch):
    """«Скажи» в поручении - условие, а в словах человека на остановке - просьба: одним лицом не ответить."""
    face = Answer(parse({"expression": {"emotion": "happy"}}), "stub")
    assert reply_verdict(face, monkeypatch, "Скажи, сколько стоит") != []


# --- учёт ходов людей вереницей -------------------------------------------------------------------------------------


def test_cancelled_turn_of_a_person_is_still_counted_as_ended():
    """Ход человека оборван перебиванием: вереница не ждёт его вечно."""
    async def main():
        ports = Ports([])
        engine = engine_for(ports)
        turn = type("T", (), {"said": ["sp9"]})()
        chain_run = ChainRun(turn)
        engine.chains[object()] = chain_run

        async def cut():
            raise asyncio.CancelledError()

        with pytest.raises(asyncio.CancelledError):
            await heard_by_chains(engine, turn, cut())
        return chain_run

    chain_run = asyncio.run(main())
    assert (chain_run.begun, chain_run.ended, chain_run.answered) == (1, 1, ("sp9",))


def test_prompt_rule_of_the_stop_names_the_note_of_a_reply():
    [rule] = [rule for rule in kn.PROMPT_RULES if rule.key == "stop"]
    assert kn.STOP_REPLY_NOTE.split("{")[0].strip() in rule.text, "правило называет пометку так, как она начинается"
    assert "`passed`" in rule.text
