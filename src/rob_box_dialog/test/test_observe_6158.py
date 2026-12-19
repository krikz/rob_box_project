"""Наблюдение серией кадров - тул ``observe`` в ядре (rob_box_project#6158; тул и узел на Vision - vector, #6160).

Стенд HIL 17.12.2026, сценарий владельца «санузел — сигареты — начальник»: робот доехал до санузла, увидел человека,
но понять, курит ли тот, было нечем - одним кадром затяжку не поймать. Слово владельца (ТГ 19:06-19:29Z): серия
кадров → визуальная модель с вопросом «курит или не курит», вырезка по рамке с запасом, ролик наблюдения файлом. Тул
стоит и смотрит до ``seconds`` (по умолчанию 45, не больше 90), итог - ``answer`` (``yes``/``no``/``unclear``),
``evidence``, ``at_s``, ``frames``, ``video``. Ядру нужно: класс (данные - модели хода), срок дольше ``query``,
обещание «Понаблюдаю.» вместо «Секунду, думаю.», место в срезе (слова наблюдения и ход остановки), правило промпта.

LLM нет: ответы модели - заготовки, владельцы тулов - заглушки стенда остановок (``stop_stand``). Тул в каталоге пакета
скрыт, как у робота до открытия: здесь он видим (``observe_visible``).
"""

import asyncio

import pytest

from rob_box_core.tool_catalog import get_tool
from rob_box_dialog import knowledge as kn
from rob_box_dialog import tools_view
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import parse, validate
from rob_box_dialog.execute import transport_timeouts, wait_s
from rob_box_dialog.owners import OWNERS, owner_of
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session, SessionSnapshot
from rob_box_dialog.tools_view import available_tools, stop_slice
from rob_box_dialog.turn import Answer, settle
from stop_stand import Ports, engine_for, trip, words  # noqa: E402

OBSERVE = kn.OBSERVE_TOOL
QUESTION = "Курит ли человек?"
PROMISE = "Понаблюдаю."  # литерал: ловит дрейф ru.yaml
SMOKING = {"answer": "yes", "evidence": "подносит сигарету ко рту, виден дым", "at_s": 12.0, "frames": 14,
           "video": "/data/observations/20261217T2030Z_nearest/video.mp4", "question": QUESTION, "who": ""}
TOLD = "Здесь не курят, потушите, пожалуйста."
BRIEF = "Глянь, курит ли там кто. Если курит - скажи, что здесь не курят."


@pytest.fixture(autouse=True)
def observe_visible(monkeypatch):
    """Тул в срезе голоса, как у робота после открытия (в каталогах пакета и робота до пина он скрыт)."""
    tools_for = tools_view.tools_for
    monkeypatch.setattr(tools_view, "tools_for", lambda spec, owners=None: (*tools_for(spec, owners), OBSERVE))


@pytest.fixture(autouse=True)
def _short_reply_windows(monkeypatch):
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_AFTER_WORDS_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_STT_LAG_S", 0.0)


class Watching(Ports):
    """Стенд остановок, где наблюдение отвечает своими данными (``observed``) и пишет в журнал
    ``("observe", вопрос)``."""

    def __init__(self, answers, observed=None, **kwargs):
        super().__init__(answers, **kwargs)
        self.observed = dict(SMOKING if observed is None else observed)

    async def execute(self, actions, snapshot, turn_id):
        if not any(call.tool == OBSERVE for call in actions):
            return await super().execute(actions, snapshot, turn_id)
        out = []
        for n, call in enumerate(actions):
            self.log.append(("observe", call.args.get("question")))
            status = "rejected" if self.observed.get("reason") else "done"
            out.append(ActionResult(f"{turn_id}/{n}", snapshot.epoch, snapshot.agent, call.tool,
                                    kn.TOOL_CLASSES[call.tool], status, self.observed.get("reason"),
                                    {**dict(call.args), **self.observed}))
        return out


def _snap():
    return SessionSnapshot(agent="personality", session_id="t", epoch=0, started_at=0.0, owners=OWNERS)


def observe(question=QUESTION):
    return Answer(parse({"actions": [{"tool": OBSERVE, "args": {"question": question}}]}), "stub")


def run(ports, text, session=None):
    async def main():
        engine = engine_for(ports, session or Session("personality", owners=OWNERS))
        agg = await engine.run(Addressed(text, VOICE))
        await settle(engine)
        return engine, agg

    return asyncio.run(main())


# -- ядро знает тул ---------------------------------------------------------------------------------------------------


def test_observation_is_a_long_read_of_the_perception_owner():
    assert kn.TOOL_CLASSES[OBSERVE] == "query", "итог - данные модели хода: по ним она говорит и действует"
    assert owner_of(OBSERVE) == "perception"
    assert wait_s(OBSERVE, "query") == kn.OBSERVE_SECONDS_MAX + kn.OBSERVE_RESULT_SLACK_S == 130.0
    assert wait_s("get_perception_context", "query") == kn.ACTION_CLASSES["query"].timeout_s
    assert transport_timeouts()[OBSERVE] == 130.0 + kn.ACTION_GRACE_S
    tool = get_tool(OBSERVE)
    assert set(tool.parameters["properties"]) == {"question", "who", "seconds"}
    assert tool.parameters["properties"]["seconds"]["maximum"] == kn.OBSERVE_SECONDS_MAX
    assert tool.parameters["required"] == ["question"]


@pytest.mark.parametrize("text", ["понаблюдай за ним", "Робот, посмотри, курит ли он", "последи, что он делает",
                                  "кто тут курил?", "откуда дым?"])
def test_words_of_watching_open_the_observation(text):
    assert OBSERVE in [tool.name for tool in available_tools(_snap(), text=text)]


@pytest.mark.parametrize("text", ["что ты видишь?", "который час", "поезжай в холл"])
def test_other_words_do_not_offer_the_minute_long_watch(text):
    assert OBSERVE not in [tool.name for tool in available_tools(_snap(), text=text)]


def test_without_the_tool_the_stop_slice_is_as_before(monkeypatch):
    monkeypatch.setattr(tools_view, "tools_for", lambda spec, owners=None: ())
    assert OBSERVE not in [tool.name for tool in stop_slice(available_tools(_snap(), text="привет"), _snap())]


def test_the_stop_turn_sees_the_observation_right_after_the_camera():
    usual = available_tools(_snap(), text=kn.STOP_NOTE.format(place="санузел", brief=BRIEF))
    names = [tool.name for tool in stop_slice(usual, _snap())]
    camera = names.index("get_perception_context")
    assert names[camera + 1] == OBSERVE


def test_a_command_with_the_observation_is_valid():
    cmd = parse({"actions": [{"tool": OBSERVE, "args": {"question": QUESTION, "seconds": 45}}]})
    assert validate(cmd, [OBSERVE, "get_perception_context"]) == cmd


def test_prompt_tells_when_to_watch_and_how_to_speak_of_it():
    """Тул правила называют словами («the observation tool»), а не именем: пока тул скрыт, имя в промпте учило бы
    модель звать то, чего у неё нет (#1810, ``test_prompt_rules_3711``); когда тул виден, его описание - в срезе."""
    [rule] = [rule for rule in kn.PROMPT_RULES if rule.key == "observe"]
    assert "observation tool" in rule.text and "never accuse" in rule.text and "`observe" not in rule.text
    [stop] = [rule for rule in kn.PROMPT_RULES if rule.key == "stop"]
    assert "observation tool" in stop.text and "доложи начальнику" in stop.text


# -- ход: обещание, наблюдение, ответ по данным -------------------------------------------------------------------


def test_watch_request_promises_watches_and_answers_by_what_was_seen():
    """«Робот, понаблюдай, курит ли он»: обещание кода до наблюдения, данные - модели, её слова - по увиденному."""
    ports = Watching([observe(), words(TOLD)])
    _engine, agg = run(ports, "Робот, понаблюдай, курит ли он")
    assert ports.log == [("ask", "Робот, понаблюдай, курит ли он"), ("say", PROMISE), ("observe", QUESTION),
                         ("ask", ports.log[3][1]), ("say", TOLD)]
    messages, _tools = ports.asked[1]
    assert any("подносит сигарету ко рту" in str(message) for message in messages), "данные наблюдения - модели"
    assert agg.llm_calls == 2


def test_refused_observation_goes_back_to_the_model_too():
    """Отказ узла (камера молчит) - тоже данные модели: она скажет причину, а не выдумает «вижу»."""
    ports = Watching([observe(), words("Камера сейчас молчит, понаблюдать не могу.")],
                     observed={"reason": "camera_silent"})
    run(ports, "Робот, понаблюдай, курит ли он")
    assert ("say", PROMISE) in ports.log and ports.log[-1] == ("say", "Камера сейчас молчит, понаблюдать не могу.")


def test_no_promise_in_silence():
    session = Session("personality", owners=OWNERS)
    session.push_scene("Silence", "user")
    ports = Watching([observe(), words(TOLD)])
    run(ports, "Робот, понаблюдай, курит ли он", session=session)
    assert ("say", PROMISE) not in ports.log


def test_at_the_stop_the_robot_watches_then_speaks_to_the_one_there_and_drives_on():
    """Сценарий владельца: санузел с поручением «глянь, курит ли там кто», потом начальник с докладом."""
    report = "Доложи Петру Сергеевичу, что было в санузле."
    route = parse({"speech": "Загляну в санузел, потом доложу.", "actions": [
        trip("санузел", BRIEF),
        {"tool": kn.APPROACH_TOOL, "args": {"name": "Пётр Сергеевич"}, kn.STOP_BRIEF_FIELD: report},
    ]})
    done = "Пётр Сергеевич, в санузле курили, я попросил потушить."
    ports = Watching([Answer(route, "stub"), observe(), words(TOLD), words(done)])
    run(ports, "Роббокс, из санузла сигаретами тянет — съезди, разберись и доложи начальнику")
    went = [row for row in ports.log if row[0] in ("go", "observe", "say")]
    assert went == [("say", "Загляну в санузел, потом доложу."), ("go", "санузел"), ("say", PROMISE),
                    ("observe", QUESTION), ("say", TOLD), ("go", kn.APPROACH_TOOL), ("say", done)]
