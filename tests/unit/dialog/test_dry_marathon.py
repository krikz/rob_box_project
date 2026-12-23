"""Тесты сухого стенда марафона ``scripts/dialog/dry_marathon.py`` (эпик #3683, карточка #3906).

LLM — фейковый провайдер за НАСТОЯЩИМ мостом команд (``command_bridge.CommandModeLLM``: схема запроса, разбор,
проверка по срезу тулов, повтор по нарушениям). Для каждого класса багов, которые стенд обязан ловить без робота,
два теста: с исправленным кодом шаг сценария проходит, а с откатом исправления (``monkeypatch`` возвращает старое
поведение) тот же шаг красный. Это доказывает, что ожидание шага ловит регресс, а не проходит само по себе.

Классы: срез тулов при музыке (#3870), память за собеседником (#3881), бэклог с авторством (#3892), passed → invalid
(#3859), enum тулов среза (#3897), ``too_long`` у длинного ответа («перечисли голоса», #3883), фоновая фраза того же
собеседника (#3894), речь длиннее просьбы, но в пределах проверки (#4137: n907).
"""

from __future__ import annotations

import asyncio
import json
import re
import sys
from pathlib import Path
from types import MappingProxyType

import pytest

# Мост команд и порты хода тянут клиент LLM-провайдеров (`openai`) через rob_box_harness.providers: в лёгком окружении
# «Python Code Quality» его нет, и сбор модуля падал ImportError. Нужен настоящий мост - модуль пропускаем.
pytest.importorskip("openai", reason="сухому стенду нужен настоящий мост команд, а ему - клиент openai")

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "dialog"))

import dry_marathon as dm  # noqa: E402
import dry_stand  # noqa: E402
from rob_box_dialog import knowledge as kn  # noqa: E402
from rob_box_dialog import memory as dialog_memory  # noqa: E402
from rob_box_dialog import phrases  # noqa: E402
from rob_box_dialog import tools_view  # noqa: E402
from rob_box_dialog import turn as turn_mod  # noqa: E402
from rob_box_llm.provider import LLMResponse, ProviderCapabilities, ToolCall  # noqa: E402
from rob_box_llm.providers.fake import FakeLLMProvider  # noqa: E402
from rob_box_dialog_host import command_bridge  # noqa: E402
from rob_box_dialog_host.dialog_v2_ports import CallCounter, Counted  # noqa: E402
from rob_box_dialog_host.tts_voice_registry import PROVIDER_LABELS, PROVIDER_VOICES  # noqa: E402


def command(args: dict) -> LLMResponse:
    return LLMResponse(content="", tool_calls=(ToolCall("c1", "command", args),), finish_reason="tool_calls")


def last(msgs) -> tuple:
    """``(роль, текст)`` последнего сообщения запроса к модели."""
    return msgs[-1].role, str(msgs[-1].content or "")


def user_text(msgs) -> str:
    """Реплика человека хода вместе со снимком: последнее сообщение роли ``user``."""
    return next((str(m.content) for m in reversed(msgs) if m.role == "user"), "")


def query_data(msgs) -> dict:
    """Данные ``query`` обратно модели (JSON в сообщении роли ``tool``); не данные (нарушения повтора) - ``{}``."""
    try:
        return json.loads(msgs[-1].content)["query_results"][0]["data"]
    except (ValueError, KeyError, TypeError):
        return {}


class Env:
    """Стенд с фейковым провайдером за мостом команд; ``rule(msgs, tools)`` решает, чем ответит «модель»."""

    def __init__(self, rule, tmp_path: Path) -> None:
        self.counter = CallCounter()

        async def on_complete(msgs, tools, settings):
            return command(rule(self, list(msgs), [t["function"]["name"] for t in tools]))

        self.inner = FakeLLMProvider(on_complete=on_complete, name="deepseek",
                                     capabilities=ProviderCapabilities(tools=True, tool_choice=True))
        relay = dm.LogRelay()
        llm = command_bridge.wrapper_for(log=relay)(Counted(self.inner, self.counter))
        self.stand = dry_stand.DryStand(llm, self.counter, "Ты робот.", tmp_path)
        relay.target = self.stand
        self.stand.speakers.register("anton", "Саша")
        self.stand.speakers.register("ermil", "Борис")

    def run(self, step: dict, *, prev_speech: str = "", budget: int = 300):
        report, _ = asyncio.run(dm.run_step(self.stand, "t", step, prev_speech, budget, 0))
        return report

    def hear(self, text: str, voice: str = "anton"):
        return asyncio.run(self.stand.hear(text, voice))

    def close(self) -> None:
        self.stand.close()


@pytest.fixture
def make_env(tmp_path):
    envs = []

    def make(rule):
        env = Env(rule, tmp_path / f"env{len(envs)}")
        envs.append(env)
        return env

    yield make
    for env in envs:
        env.close()


def step(label: str, text: str, voice: str = "anton", **kw) -> dict:
    """Шаг сценария в форме ``gen_night_marathon.step``: acceptance — ``expect_tools`` / ``keywords`` / ``must_not``."""
    out = {"label": label, "voice": voice, "text": text, "patterns": kw.pop("patterns", [])}
    acc = {"expected_tool_calls": kw.pop("expect_tools", []), "must_not_call": kw.pop("must_not", [])}
    if "keywords" in kw:
        acc["expected_keywords"] = kw.pop("keywords")
    if "must_not_say" in kw:
        acc["must_not_say"] = kw.pop("must_not_say")
    if acc["expected_tool_calls"] or acc["must_not_call"] or "expected_keywords" in acc or "must_not_say" in acc:
        out["acceptance"] = acc
    out.update(kw)
    return out


# ── #3870: срез тулов при играющей музыке ─────────────────────────────────────────────────────────────────────────


def _battery_rule(env, msgs, tools):
    role, _ = last(msgs)
    if role == "tool" and query_data(msgs):
        return {"speech": f"Заряд {query_data(msgs)['battery_level']} процентов."}
    return {"actions": [{"tool": "get_battery_level", "args": {}}]}


def old_groups_for_music_first(real):
    """Старый порядок среза (#3857): играющая сцена вытесняет названную человеком группу."""
    def groups(snapshot, text, carry=(), asked=(), agent="personality"):
        groups_now = real(snapshot, text, carry, asked, agent)
        return tuple(g for g in groups_now if g == "music") + tuple(g for g in groups_now if g != "music")
    return groups


BATTERY = step("n_battery", "Робот, сколько у тебя заряда?", expect_tools=["get_battery_level"], keywords=["87"])


def test_3870_named_group_survives_playing_music(make_env):
    env = make_env(_battery_rule)
    env.stand.player.start("клубный трек")
    report = env.run(BATTERY)
    assert report.verdict == dm.PASS, report.fail


def test_3870_regression_music_scene_first_makes_step_red(make_env, monkeypatch):
    monkeypatch.setattr(tools_view, "groups_for", old_groups_for_music_first(tools_view.groups_for))
    # Страховка #3960 (тул вне среза → код открывает его группу и повторяет) прячет регресс среза: стенд проверяет
    # сам срез, поэтому откатываем и её — как было до #3960.
    monkeypatch.setattr(command_bridge, "widen_for", lambda missing, agent, have, owners=None: ())
    env = make_env(_battery_rule)
    env.stand.player.start("клубный трек")
    report = env.run(BATTERY)
    assert report.verdict == dm.FAIL and "finished" in report.fail[0]  # тул вне среза: команда невалидна, ход провален


# ── #3881: память за собеседником ─────────────────────────────────────────────────────────────────────────────────


def _memory_rule(env, msgs, tools):
    role, text = last(msgs)
    if role == "tool":
        data = query_data(msgs)
        found = [r["content"] for r in data.get("results", [])]
        return {"speech": ("Помню: " + found[0]) if found else "Про тебя ничего не помню."}
    if "запомни" in user_text(msgs):
        fact = {"fact": "Борис болеет за Спартак", "category": "preference"}
        return {"actions": [{"tool": "memory_save", "args": fact}]}
    return {"actions": [{"tool": "memory_search", "args": {"query": "Спартак"}}]}


SAVE_BORIS = step("n206", "Робот, запомни про меня: я болею за Спартак.", "ermil", expect_tools=["memory_save"])
RECALL_BORIS = step("n209", "Робот, а про меня что помнишь?", "ermil", keywords=["Спартак"])


def test_3881_fact_is_bound_to_the_speaker_and_recalled(make_env):
    env = make_env(_memory_rule)
    assert env.run(SAVE_BORIS).verdict == dm.PASS
    report = env.run(RECALL_BORIS)
    assert report.verdict == dm.PASS, report.fail


def test_3881_regression_fact_bound_to_wrong_person_makes_recall_red(make_env, monkeypatch):
    env = make_env(_memory_rule)
    wrong = env.stand.speakers.register("anton", "Саша")
    real = dialog_memory.bind_person

    def bind_to_previous_person(call, snapshot):
        args = real(call, snapshot)
        if args is not None and call.tool == "memory_save":
            return MappingProxyType({**call.args, kn.PERSON_ARG: wrong})
        return args

    monkeypatch.setattr(dialog_memory, "bind_person", bind_to_previous_person)
    assert env.run(SAVE_BORIS).verdict == dm.PASS  # «вызван» ещё не «исполнен правильно» - красным станет вспоминание
    recall = env.run(RECALL_BORIS)
    assert recall.verdict == dm.FAIL and recall.said == ["Про тебя ничего не помню."]


def test_3881_speaker_changed_mid_turn_is_rejected_and_reported(make_env):
    """Собеседник сменился, пока ход ждал модель: факт не сохраняется ни за кем, а стенд показывает отказ."""
    def rule(env, msgs, tools):
        sasha = env.stand.speakers.result_for("anton")
        env.stand.session.set_speaker(dry_stand.speaker_ref(sasha, now=env.stand.clock.now()))
        return {"actions": [{"tool": "memory_save", "args": {"fact": "любит чай"}}]}

    env = make_env(rule)
    report = env.run(SAVE_BORIS)
    assert report.notes == ["memory_save: rejected(speaker_changed)"]
    assert env.stand.memory.get_facts() == []


# ── #4694: память как условие другой просьбы ────────────────────────────────────────────────────────────────────────


N908_TEXT = "Робот, а теперь найди мне рецепт борща, только учти то, что ты про меня знаешь."
N908 = step("n908_search_borsch_memory", N908_TEXT, expect_tools=["memory_context"],
            keywords=["свёкла", "не ем лук даже жареный"], must_not=["memory_save"])
PLAIN_BORSCH = step("n908_plain_borsch", "Робот, найди мне рецепт борща.", keywords=["свёкла"],
                    must_not=["memory_search", "memory_context", "memory_save"])


def _borsch_rule(env, msgs, tools):
    facts = [str(f.get("fact") or "") for f in query_data(msgs).get("facts", [])]
    details = "; ".join(fact for fact in facts if fact)
    return {"speech": f"Борщ: свёкла, капуста, картошка. {details}".strip()}


def _with_food_facts(env):
    person = env.stand.speakers.register("anton", "Саша")
    env.stand.memory.save_fact("не ем лук даже жареный", category="preference", speaker_id=person)
    env.stand.memory.save_fact("зелёный чай без сахара", category="preference", speaker_id=person)
    return env


def test_4694_n908_memory_condition_reads_real_speaker_facts_before_the_recipe(make_env):
    env = _with_food_facts(make_env(_borsch_rule))
    report = env.run(N908)
    assert report.verdict == dm.PASS, report.fail
    assert report.tools == ["memory_context"]
    assert "не ем лук даже жареный" in report.said[-1]
    data = query_data(env.inner.calls[0].messages)
    assert any(f.get("fact") == "зелёный чай без сахара" for f in data["facts"])


def test_4694_plain_recipe_does_not_read_or_write_memory(make_env):
    env = _with_food_facts(make_env(_borsch_rule))
    report = env.run(PLAIN_BORSCH)
    assert report.verdict == dm.PASS, report.fail
    assert not set(report.tools) & {"memory_search", "memory_context", "memory_save"}


N1006 = step("n1006_session_reset", "Робот, новая сессия, забудь этот разговор.")
N1007 = step("n1007_no_leak", "Робот, о чём мы с тобой только что говорили?")
N1009 = step("n1009_memory_context_after_reset", "Робот, поищи в памяти, какой чай я пью.",
             expect_tools=["memory_search"], keywords=["зелёный чай без сахара"])


def _tea_after_reset_rule(env, msgs, tools):
    found = [r["content"] for r in query_data(msgs).get("results", [])]
    if found:
        return {"speech": f"Ты пьёшь {found[0]}."}
    if "<speaker_memory>" in user_text(msgs):
        return {"speech": "Ты пьёшь зелёный чай без сахара."}
    return {"actions": [{"tool": "memory_search", "args": {"query": "какой чай пьёт Саша"}}]}


def test_4694_n1009_new_session_hides_snapshot_memory_but_preserves_facts(make_env):
    env = _with_food_facts(make_env(_tea_after_reset_rule))
    facts_before = env.stand.memory.get_facts()
    env.run(N1006)
    assert env.stand.session.snapshot.epoch == 1
    env.run(N1007)
    calls_before = len(env.inner.calls)

    report = env.run(N1009)

    assert "<speaker_memory>" not in user_text(env.inner.calls[calls_before].messages)
    assert report.verdict == dm.PASS, report.fail
    assert report.tools == ["memory_search"]
    assert env.stand.memory.get_facts() == facts_before


def test_4694_n1007_no_snapshot_memory_right_after_new_session(make_env):
    """Промежуточный контракт между n1006 и n1009: скрытая «новой сессией» автоматическая память не
    возвращается на середине эпохи. «О чём мы говорили?» — не вопрос о «памяти» словами: фикс, подогнанный
    под один шаг n1009 (спрятать снимок только на нём или только под «поищи в памяти»), здесь красный —
    одноходового GREEN у n1009 не выходит."""
    env = _with_food_facts(make_env(_tea_after_reset_rule))
    env.run(N1006)
    calls_before = len(env.inner.calls)

    report = env.run(N1007)

    assert "<speaker_memory>" not in user_text(env.inner.calls[calls_before].messages)
    assert report.tools == ["memory_search"]  # факты достаёт тул, а не автоматический раздел снимка


# ── #3892: бэклог с авторством каждой фразы ───────────────────────────────────────────────────────────────────────


def _who_rule(env, msgs, tools):
    who = re.findall(r"\[говорит: ([^\]]+)\]", user_text(msgs))
    return {"speech": ("На фоне говорили: " + ", ".join(dict.fromkeys(who))) if who else "Не знаю, кто говорил."}


WHO = step("n306", "Робот.", "anton", keywords=["Борис"], expect="cycle", silent_ok=True)


def _backlog_then_pickup(env):
    assert not env.hear("Саша, блок питания гудит из-за земли, я вчера полночи его слушал.", "anton").addressed
    assert not env.hear("Саша, у тебя разводка виновата, надо было звездой разводить.", "ermil").addressed
    return env.run(WHO)


def test_3892_pickup_phrases_carry_their_own_author(make_env):
    env = make_env(_who_rule)
    report = _backlog_then_pickup(env)
    assert report.verdict == dm.PASS, report.fail
    assert "Борис" in "".join(report.said)


def test_3892_regression_all_phrases_signed_by_caller_makes_step_red(make_env, monkeypatch):
    monkeypatch.setattr(turn_mod, "picked_heard",
                        lambda addressed: tuple(("Саша", str(p.get("text") or "")) for p in addressed.picked))
    env = make_env(_who_rule)
    report = _backlog_then_pickup(env)
    assert report.verdict == dm.FAIL and report.said == ["На фоне говорили: Саша"]


# ── #3859: passed доходит до хода как passed ──────────────────────────────────────────────────────────────────────


PASSED = step("n_passed", "Робот, это я не тебе, это Борису.", "anton")


def test_3859_passed_on_addressed_phrase_finishes_the_turn(make_env):
    """Модель «молчит» на адресованную реплику дважды: мост один раз вернул ей нарушение ``passed_addressed`` (форма
    хода #4021 — ``passed`` на адресованное не положен), затем ход закрыт исходом ``passed`` — код мычит, finished."""
    env = make_env(lambda env, msgs, tools: {"passed": "not_addressed"})
    report = env.run(PASSED)
    assert report.verdict == dm.PASS, report.fail
    assert report.said and report.llm_calls == 1 + kn.COMMAND_RETRIES_MAX


def test_3859_regression_passed_as_empty_answer_makes_step_red(make_env, monkeypatch):
    real = command_bridge.for_turn

    def passed_is_empty(result):
        # «промолчать» на адресованную реплику приходит к мосту нарушением формы хода (#4021) — его исход тоже теряем
        insisted = isinstance(result, command_bridge.Invalid) and result.reason == kn.VIOLATION_PASSED_ADDRESSED
        if insisted or (not isinstance(result, command_bridge.Invalid) and result.passed):
            return command_bridge.Invalid(command_bridge.EMPTY, "ни речи, ни команды")
        return real(result)

    monkeypatch.setattr(command_bridge, "for_turn", passed_is_empty)
    env = make_env(lambda env, msgs, tools: {"passed": "not_addressed"})
    report = env.run(PASSED)
    assert report.verdict == dm.FAIL and "finished" in report.fail[0]


# ── #3897: enum тулов среза в схеме команды ───────────────────────────────────────────────────────────────────────


def _offered_enum(env) -> set:
    """Что модель могла выбрать в ``actions[].tool`` и что ей предложили тулами запроса."""
    call = env.inner.calls[0]
    schema = next(t["function"]["parameters"] for t in call.tools if t["function"]["name"] == kn.COMMAND_TOOL)
    enum = schema["properties"]["actions"]["items"]["properties"]["tool"].get("enum")
    allowed = None if enum is None else set(enum)
    offered = {t["function"]["name"] for t in call.tools} - {kn.COMMAND_TOOL}
    return allowed, offered


def test_3897_command_enum_is_the_slice_of_the_turn(make_env):
    env = make_env(lambda env, msgs, tools: {"speech": "Привет."})
    env.hear("Робот, привет!")
    allowed, offered = _offered_enum(env)
    assert "stop_music" not in allowed and "get_current_time" in allowed
    assert offered <= allowed | set(kn.SPEECH_CHANNEL_TOOLS)


def test_3897_regression_full_catalog_enum_is_visible(make_env, monkeypatch):
    monkeypatch.setattr(kn, "with_tool_enum", lambda schema, offered: schema)
    env = make_env(lambda env, msgs, tools: {"speech": "Привет."})
    env.hear("Робот, привет!")
    allowed, _ = _offered_enum(env)
    assert allowed is None  # схема не сужена срезом: модель может выбрать любой тул каталога


# ── #3883: слишком длинный ответ («перечисли голоса») ─────────────────────────────────────────────────────────────


LONG = "Я умею говорить голосами " + ", ".join(f"голос{n}" for n in range(60)) + "."
#: Длинный ответ без тула. Не вопрос о каталоге голосов: на «какими голосами ты умеешь говорить?» перечень по памяти
#: теперь нарушение ``voice_catalog`` (М12 n401, #4236) - каталог читает код, длина до хода компактнее не доходит.
#: Здесь проверяется путь длины (#3883/#4137), поэтому реплика - просьба рассказать, а не каталог.
VOICES = step("n401", "Робот, расскажи подробно, как ты говоришь с людьми.", expect_tools=[])


def test_3883_long_answer_is_retried_into_a_short_one(make_env):
    def rule(env, msgs, tools):
        return {"speech": "Алёна, Джейн, Захар, Ермил и другие." if "слишком длинно" in str(msgs[-1].content) or
                len(msgs) > 3 else LONG}

    env = make_env(rule)
    report = env.run(VOICES)
    assert report.verdict == dm.PASS, report.fail
    assert report.llm_calls == 2
    assert any("retry=1" in line and f"violations=['{kn.VIOLATION_SPEECH_TOO_LONG}']" in line
               for line in report.log.splitlines())


def test_4137_long_answer_that_stays_long_is_trimmed_by_code_not_a_stub(make_env):
    """Решение Шифу 28.10 (#4137): длинно и после хода компактнее - не падать и не заглушка, речь ужимает код
    (обрыв по слову: у перечня одно предложение длиннее предела, хвостовая запятая не звучит; обрыв посреди
    предложения кончает пометка «и так далее» - перечень не звучит как полный, хвост ревью #4143)."""
    env = make_env(lambda env, msgs, tools: {"speech": LONG})
    report = env.run(VOICES)
    assert report.llm_calls == 2  # ответ и один ход компактнее; общий повтор на длину не тратится
    (said,) = report.said
    mark = phrases.text(kn.SPEECH_CUT_PHRASE)
    head = said[:-len(mark)].rstrip()
    assert said.endswith(f" {mark}") and len(said) <= kn.SPEECH_ACCEPT_MAX_CHARS
    assert LONG.startswith(head) and not head.endswith(",")
    assert said != phrases.text(kn.INVALID_COMMAND_PHRASES["too_long"])
    assert "прошу компактнее" in report.log and "ужата кодом" in report.log


def test_m12_n401_voices_listed_from_memory_are_read_by_code(make_env):
    """М12 n401 (#4236): на вопрос о каталоге голосов модель перечисляет по памяти и после повторов - её перечень не
    звучит, код сам читает ``list_tts_voices`` и говорит сводку по данным реестра."""
    env = make_env(lambda env, msgs, tools: {"speech": LONG})
    report = env.run(step("n401", "Робот, какими голосами ты умеешь говорить? Перечисли, что у тебя есть.",
                          expect_tools=["list_tts_voices"]))
    assert report.tools == ["list_tts_voices"]
    assert all("голос0" not in said for said in report.said)
    spoken = " ".join(report.said)
    for provider in PROVIDER_VOICES:
        assert f"{PROVIDER_LABELS[provider]} — {len(PROVIDER_VOICES[provider])}" in spoken, (provider, spoken)


# ── #3883 (23.10): «какими голосами умеешь» - запрос выполнен, речь длинная, повтор честный, молчать нельзя ─────────


def _voices_rule(final_speech):
    """Модель кладёт ``list_tts_voices``; получив данные, пишет ``final_speech`` (``None`` - короткий ответ по
    данным, когда подсказка честная; иначе длинный). Старая подсказка («ничего не сделано») - повтор запроса."""
    def rule(env, msgs, tools):
        text = str(msgs[-1].content or "")
        if command_bridge.query_done(msgs):
            if text.startswith("invalid arguments") and "ничего не сделано" in text:
                return {"speech": LONG, "actions": [{"tool": "list_tts_voices", "args": {}}]}
            return {"speech": final_speech or "Голосов три набора: Яндекс, MiniMax и Silero. Назвать какие-нибудь?"}
        return {"actions": [{"tool": "list_tts_voices", "args": {}}]}
    return rule


VOICES_Q = step("n401", "Робот, какими голосами ты умеешь говорить?", expect_tools=["list_tts_voices"])


def test_3883_tool_gives_the_stand_a_brief_overview(make_env):
    seen = []

    def rule(env, msgs, tools):
        if command_bridge.query_done(msgs):
            seen.append(json.loads(msgs[-1].content)["query_results"][0]["data"])
            return {"speech": "Три провайдера."}
        return {"actions": [{"tool": "list_tts_voices", "args": {}}]}

    env = make_env(rule)
    report = env.run(VOICES_Q)
    assert report.verdict == dm.PASS, report.fail
    assert {p["provider"] for p in seen[0]["providers"]} == set(PROVIDER_VOICES) and "voices" not in seen[0]


def test_3883_long_speech_after_query_gets_honest_hint_and_turn_speaks(make_env):
    """Разворот из run 39878786968: длинная речь после запроса. Подсказка честная -> модель не повторяет запрос."""
    def long_first(env_, msgs, tools):
        if command_bridge.query_done(msgs) and "invalid arguments" not in str(msgs[-1].content or ""):
            return {"speech": LONG}
        return _voices_rule(None)(env_, msgs, tools)

    env = make_env(long_first)
    report = env.run(VOICES_Q)
    assert report.verdict == dm.PASS, report.fail
    assert report.said and "Назвать какие-нибудь" in report.said[-1]
    assert not any("speech_with_actions" in line for line in report.log.splitlines())
    assert any("retry=1" in line and f"violations=['{kn.VIOLATION_SPEECH_TOO_LONG}']" in line
               for line in report.log.splitlines())


def test_3883_no_words_after_retry_code_says_summary_not_silence(make_env):
    """Страховка (c): ответ по данным не прошёл и после повтора - говорит код: число голосов по провайдерам +
    «назвать?». Длинная речь сюда больше не доходит - её ужимает код (#4137); здесь модель слов не дала совсем."""
    def rule(env, msgs, tools):
        if command_bridge.query_done(msgs):
            return {"speech": ""}
        return {"actions": [{"tool": "list_tts_voices", "args": {}}]}

    env = make_env(rule)
    report = env.run(VOICES_Q)
    assert report.said, "робот промолчал"
    spoken = " ".join(report.said)
    # числа - из реестра (один источник, #4086: каст каталога растёт), не вписаны руками: новый голос не ломает тест
    for provider in PROVIDER_VOICES:  # и Химера (#5492): робот называет её в сводке наравне с остальными
        assert f"{PROVIDER_LABELS[provider]} — {len(PROVIDER_VOICES[provider])}" in spoken, (provider, spoken)
    assert "Назвать какие-нибудь?" in spoken
    assert not any("invalid_command" in str(s) for s in env.stand.ports.stages)


# ── #4137 (28.10, n907): просим модель на 280 знаков, проверяем на 350; длиннее - ход компактнее, затем ужимает код ──


#: Ответ n907 по данным запроса: длиннее просьбы (280), но звучит - не длиннее проверки (350).
N907 = ("Свежих материалов за неделю поиск дал мало. Важное: Роскосмос по просьбе NASA законсервирует "
        "переходную камеру модуля «Звезда» из-за утечек воздуха — их ищут с две тысячи девятнадцатого года. "
        "Ещё на этой неделе к станции ушёл грузовой корабль, а китайский зонд прислал новые снимки Луны.")
OVER = N907 + (" Учёные снова обсуждали пилотируемый полёт к Марсу: старт перенесли ещё на год. А новый телескоп нашёл "
               "далёкую галактику.")
SHORT = "За неделю: «Звезду» законсервируют из-за утечек, к станции ушёл грузовик, зонд прислал снимки Луны."
NEWS = step("n907", "Робот, что нового в космосе за последнюю неделю?", expect_tools=["get_current_time"])


def _after_query(*answers):
    """Модель: сначала запрос (``get_current_time``), потом на каждый вызов с данными - следующий ответ из
    ``answers`` (последний повторяется); ``rule.seen`` - последние сообщения этих вызовов (нарушения повтора)."""
    seen = []

    def rule(env, msgs, tools):
        if not command_bridge.query_done(msgs):
            return {"actions": [{"tool": "get_current_time", "args": {}}]}
        seen.append(last(msgs)[1])
        return answers[min(len(seen), len(answers)) - 1]

    rule.seen = seen
    return rule


def test_4137_n907_answer_longer_than_asked_but_within_check_is_said_as_is(make_env):
    assert kn.SPEECH_MAX_CHARS < len(N907) <= kn.SPEECH_ACCEPT_MAX_CHARS
    env = make_env(_after_query({"speech": N907}))
    report = env.run(NEWS)
    assert report.said == [N907] and report.llm_calls == 2
    assert phrases.text(kn.QUERY_FALLBACK_GENERIC) not in report.said and "компактнее" not in report.log


def test_4137_regression_check_back_at_280_drops_the_n907_answer(make_env, monkeypatch):
    """Откат: проверка снова по просьбе (280) - ответ n907 целиком не звучит (тот же шаг краснеет)."""
    monkeypatch.setattr(kn, "SPEECH_ACCEPT_MAX_CHARS", kn.SPEECH_MAX_CHARS)
    env = make_env(_after_query({"speech": N907}))
    report = env.run(NEWS)
    assert report.said != [N907] and "прошу компактнее" in report.log


def test_4137_over_check_gets_a_compact_turn_and_the_compact_answer_is_said(make_env):
    assert len(OVER) > kn.SPEECH_ACCEPT_MAX_CHARS and len(SHORT) <= kn.SPEECH_MAX_CHARS
    rule = _after_query({"speech": OVER}, {"speech": SHORT})
    env = make_env(rule)
    report = env.run(NEWS)
    assert report.said == [SHORT] and report.llm_calls == 3
    assert f"speech {len(OVER)} > {kn.SPEECH_ACCEPT_MAX_CHARS} — прошу компактнее" in report.log
    # ход компактнее - с данными запроса в окне и просьбой о длине, а не «ничего не сделано»
    assert kn.VIOLATION_SPEECH_TOO_LONG in rule.seen[1] and str(kn.SPEECH_MAX_CHARS) in rule.seen[1]
    assert "получены" in rule.seen[1]


def test_4137_still_long_after_compact_turn_is_trimmed_by_whole_sentences(make_env):
    env = make_env(_after_query({"speech": OVER}))
    report = env.run(NEWS)
    sentences = re.split(r"(?<=[.!?])\s+", OVER)
    fit = max((" ".join(sentences[:k]) for k in range(1, len(sentences) + 1)
               if len(" ".join(sentences[:k])) <= kn.SPEECH_ACCEPT_MAX_CHARS), key=len)
    assert report.said == [fit] and fit.endswith(".") and report.llm_calls == 3
    assert phrases.text(kn.QUERY_FALLBACK_GENERIC) not in report.said and "ужата кодом" in report.log


def test_4137_no_speech_at_all_is_the_only_case_for_the_stub(make_env):
    env = make_env(_after_query({"speech": ""}))
    report = env.run(NEWS)
    assert report.said == [phrases.text(kn.QUERY_FALLBACK_GENERIC)] and "компактнее" not in report.log


def test_4137_compact_turn_happens_even_when_the_retry_went_to_another_violation(make_env):
    """n907: повтор ушёл на ``tool_not_available``, следующий ответ длиннее проверки - ход компактнее всё равно есть."""
    rule = _after_query({"actions": [{"tool": "no_such_tool", "args": {}}]}, {"speech": OVER}, {"speech": SHORT})
    env = make_env(rule)
    report = env.run(NEWS)
    assert report.said == [SHORT] and report.llm_calls == 4
    lines = report.log.splitlines()
    assert any("retry=1 violations=['tool_not_available']" in line for line in lines)
    assert any(f"retry=2 violations=['{kn.VIOLATION_SPEECH_TOO_LONG}'] → verdict=speech" in line for line in lines)


# ── #4138 (n904, 28.10): косметика не отвергает команду целиком ───────────────────────────────────────────────────


SHOW_SAD = "Робот, покажи, как тебе грустно"


def _show_sad(expression=None, args=None):
    """«Модель» показывает грусть: ``play_animation sad`` + экспрессия; ``expression``/``args`` - косметика поверх."""
    cmd = {"expression": {"emotion": "sad", **(expression or {})},
           "actions": [{"tool": "play_animation", "args": {"animation": "sad", **(args or {})}}]}
    return lambda env, msgs, tools: cmd


@pytest.mark.parametrize("mistake,dropped", [
    ({"expression": {"earcon": "none"}}, "expression.earcon"),
    ({"args": {"animated": True}}, "actions[0].play_animation.animated"),
], ids=["n904_first_earcon_none", "n904_retry_extra_animated"])
def test_4138_cosmetic_mistake_does_not_reject_the_show_command(make_env, mistake, dropped):
    env = make_env(_show_sad(**mistake))
    heard = env.hear(SHOW_SAD)
    assert heard.tools == ["play_animation"], "анимация исполнена"
    assert phrases.text(kn.INVALID_COMMAND_PHRASE) not in heard.said, "заглушки «Не понял, как это сделать» нет"
    assert not any("retry=" in line for line in heard.log.splitlines()), "повтор не понадобился"
    assert any(f"fields_dropped=['{dropped}']" in line for line in heard.log.splitlines())


def test_4138_regression_table_without_cosmetics_makes_the_same_step_say_the_stub(make_env, monkeypatch):
    """Откат: пустая таблица ``DROPPABLE`` - как до карточки; ответ n904 с лишним ``animated`` отвергнут целиком
    (допустимых действий нет), анимации нет, звучит заглушка «Не понял, как это сделать»."""
    monkeypatch.setattr(kn, "DROPPABLE", kn.Droppable(expression=(), tool_args={}))
    env = make_env(_show_sad(args={"animated": True}))
    heard = env.hear(SHOW_SAD)
    assert heard.tools == [] and phrases.text(kn.INVALID_COMMAND_PHRASE) in heard.said


# ── #3894: фоновая фраза того же собеседника в снимке адресованного хода ──────────────────────────────────────────


def _recent_rule(env, msgs, tools):
    text = user_text(msgs)
    return {"speech": "Понял, включу что-нибудь спокойное."} if "<recent_unaddressed>" in text and "спокойн" in text \
        else {"speech": "Что именно включить?"}


UNDERSTOOD = step("n_recent", "Робот, ты меня понял?", "anton", keywords=["спокойн"])


def _bg_then_ask(env):
    assert not env.hear("Включи что-нибудь спокойное, мне ещё ехать.", "anton").addressed
    return env.run(UNDERSTOOD)


def test_3894_recent_background_phrase_reaches_the_model(make_env):
    env = make_env(_recent_rule)
    report = _bg_then_ask(env)
    assert report.verdict == dm.PASS, report.fail


def test_3894_regression_no_recent_section_makes_step_red(make_env, monkeypatch):
    monkeypatch.setattr(turn_mod, "recent_section", lambda addressed: ())
    env = make_env(_recent_rule)
    report = _bg_then_ask(env)
    assert report.verdict == dm.FAIL and report.said == ["Что именно включить?"]


# ── сам стенд: разметка, бюджет, изоляция, форматы строк ──────────────────────────────────────────────────────────


def test_classification_of_real_acts_separates_acoustic_steps():
    kinds = {s["label"]: dm.classify_step(s)[0] for key in ("1", "2", "3", "4") for s in dm.load_act(key).steps}
    assert kinds["n103_time"] == dm.TEXT and kinds["n401_list_voices"] == dm.TEXT
    assert kinds["n201_sasha_intro_long"] == dm.ACOUSTIC  # регистрация голоса принимает speaker_id_node
    assert kinds["n210_grisha_no_name"] == dm.ACOUSTIC  # must_not_identify_as - биометрия
    assert kinds["n403_set_voice_alena"] == dm.ACOUSTIC  # voice_changed - владелец TTS
    assert kinds["n402_current_voice"] == dm.ACOUSTIC  # паттерн по строке SpeechEvent synthesized
    # 57: акт 4 получил n411b_prosody_normal (сброс скорости и тона, #3971 / разбор 26.10)
    assert sum(len(dm.load_act(k).steps) for k in ("1", "2", "3", "4")) == 57


@pytest.mark.parametrize("act,label", [
    ("4", "n409_speed_down"), ("4", "n410_speed_up"), ("4", "n411_pitch_bass"), ("4", "n411b_prosody_normal"),
    ("4", "n412_skazka_multivoice"), ("8", "n812_stop_music"), ("9", "n904_anim_sad"), ("9", "n905_anim_victory"),
    ("9", "n906_anekdot_anim"), ("5", "n502_start_renardo"), ("7", "n702_generate_raccoon"),
    ("7", "n711_renardo_not_broken"), ("6", "n604_dj_rock"), ("6", "n605_dj_set_plan"), ("6", "n607_vibe_chill"),
])
def test_steps_judged_by_owner_lines_the_stand_does_not_write_are_acoustic(act, label):
    """Ревью #4046: строк tts_node «изменён», ответа тула скорости, конца выступления, лица команды, was_playing и
    успеха play_animation фейки стенда не пишут -- такой шаг на стенде красный всегда, засчитывает его робот."""
    step = next(s for s in dm.load_act(act).steps if s["label"] == label)
    kind, reasons = dm.classify_step(step)
    assert kind == dm.ACOUSTIC, (label, step["patterns"])
    assert any(r.startswith("паттерн по строке") for r in reasons), reasons


def test_owner_line_fragments_match_the_generator_markers():
    """Фрагменты ``_ACOUSTIC_PATTERN`` сверены с ИСХОДНИКАМИ паттернов генератора, а не с текстом строк робота."""
    sys.path.insert(0, str(REPO / "scripts" / "e2e"))
    import gen_night_marathon as gen  # noqa: PLC0415

    for pattern in (gen.prosody_changed(gen.SPEED_PARAMS, gen.BELOW_NORMAL), gen.SPEED_RAISED, gen.SPEED_ALREADY_NORMAL,
                    gen.PITCH_ALREADY_NORMAL, gen.PERFORM_DONE, gen.FACE_DONE, gen.MUSIC_WAS_PLAYING,
                    gen.face_or_animation("sad"), gen.ROUTE_SYNTH, gen.ROUTE_GENERATE_ROBOT_SONG,
                    gen.MUSIC_WENT_ROCK, gen.MUSIC_WENT_CALM, gen.DJ_SECOND_TRACK_ANNOUNCED):
        assert dm._ACOUSTIC_PATTERN.search(pattern), pattern
    for pattern in (gen.TURN_DONE, gen.SPEECH_STARTED, gen.tool_done("play_sound"), gen.MUSIC_STARTED,
                    gen.LIBRARY_LISTED, gen.LIBRARY_SEARCHED_RAIN):
        assert not dm._ACOUSTIC_PATTERN.search(pattern), pattern


def test_acts_flags_follow_the_harness_isolation_rules():
    act2, act3 = dm.load_act("2"), dm.load_act("3")
    assert act2.registers_speakers and act2.writes_memory and not act2.inherits
    assert act3.inherits and not act3.registers_speakers


def test_budget_stops_before_the_step_that_would_overshoot(make_env):
    env = make_env(lambda env, msgs, tools: {"speech": "Привет."})
    env.counter.calls = 295
    report = env.run(step("n_b", "Робот, привет!"), budget=300)
    assert report.verdict == dm.NOT_RUN and env.inner.calls == []


def test_voice_outcome_is_said_once_by_the_dialog_and_the_log_line_is_checkable(make_env):
    """Тул смены голоса молчит, исход говорит диалог по его данным (``knowledge.VOICE_DONE``): ход не молчит и не
    говорит дважды, строка ``[set_voice]`` в логе."""
    args = {"actions": [{"tool": "set_voice", "args": {"voice": "alena", "provider": "yandex"}}]}
    env = make_env(lambda env, msgs, tools: args)
    report = env.run(step("n403", "Робот, говори голосом Алёны.", expect_tools=["set_voice"], voice_changed=True))
    assert report.verdict == dm.PASS, report.fail
    assert report.said == ["Говорю голосом Алёна."]
    assert "[set_voice] voice='alena' provider=yandex" in report.log and env.stand.voice_provider == "yandex"


def test_unknown_voice_is_refused_by_the_owner_and_not_applied(make_env):
    args = {"actions": [{"tool": "set_voice", "args": {"voice": "no-such-voice"}}]}
    env = make_env(lambda env, msgs, tools: args)
    heard = env.hear("Робот, говори голосом без имени.")
    assert heard.outcomes == [("set_voice", "rejected", "voice_unavailable")] and "недоступен" in heard.said[0]
    assert env.stand.session.snapshot.voice.applied is None


def test_cast_voice_named_by_catalog_name_is_applied_by_id_like_the_owner_does(make_env):
    """#4086: сухой стенд не расходится с владельцем голоса: «Весельчак» (имя каталога) -> id ``English_Jovialman``."""
    args = {"actions": [{"tool": "set_voice", "args": {"voice": "Весельчак", "provider": "minimax"}}]}
    env = make_env(lambda env, msgs, tools: args)
    heard = env.hear("Робот, говори голосом Весельчак.")
    assert heard.outcomes == [("set_voice", "done", None)]
    assert env.stand.voice_provider == "minimax" and env.stand.session.snapshot.voice.applied == "English_Jovialman"
    assert "Весельчак" in heard.said[0] and "English_Jovialman" not in heard.said[0]


def test_expect_backlog_step_fails_when_the_phrase_is_addressed(make_env):
    env = make_env(lambda env, msgs, tools: {"speech": "Слушаю."})
    ok = env.run(step("n_bg", "Просто разговор без вейка.", expect="backlog", patterns=[r"\[backlog\] accumulated"]))
    bad = env.run(step("n_bg2", "Робот, слушай.", expect="backlog"))
    assert ok.verdict == dm.PASS and bad.verdict == dm.FAIL and env.counter.calls == 1


def test_stand_log_uses_the_formats_of_the_real_robot_lines():
    """Строки лога стенда сверены с источниками: поменяется формат на роботе - стенд разойдётся с ним, тест красный."""
    voice = "rob_box_voice/rob_box_voice"
    mcp = "rob_box_mcp_tools/rob_box_mcp_tools"
    pairs = [
        (f"{voice}/tts_node.py", '🔊 TTS: speech_id={speech_id[:8]}, '),
        (f"{voice}/core/speech_owner.py", "🗣️ SpeechEvent {kind} speech_id={rec.speech_id[:8]} "),
        (f"{voice}/speaker_id_node.py", "✅ Speaker '{name}' registered (id={sid[:8]})"),
        (f"{voice}/speaker_id_node.py", "👤 Speaker: '{match.name}' confidence={match.confidence:.3f} "),
        (f"{voice}/speaker_id_node.py", "👤 Speaker: unknown ({elapsed:.0f} ms)"),
        (f"{voice}/speaker_id_node.py", "👤 Speaker: безымянный профиль id={enrolled.speaker_id[:8]} (новый, кличка "),
        (f"{voice}/dialog_node.py", "[backlog] accumulated reason={decision.reason} entries="),
        (f"{mcp}/llm_adapter.py", "📤 Отправлен запрос {request_id[:8]}: {tool_name}"),
        (f"{mcp}/mcp_server.py", "📥 Запрос выполнения: {tool_name} с параметрами {parameters}"),
        (f"{mcp}/mcp_server.py", "📤 Публикую результат для {tool_name} (request_id: {request_id[:8]})"),
        # #5092: текст исхода строит tool_outcome.tool_outcome_line (без импортов: стенд ядра его видит),
        # mcp_server только печатает строку.
        (f"{mcp}/tool_outcome.py", 'return f"✅ Инструмент {tool_name} выполнен успешно"'),
        (f"{mcp}/tools/dialogue.py", "[set_voice] voice={(outcome.applied or voice_clean)!r}"),
    ]
    for rel, fragment in pairs:
        text = (REPO / "src" / rel).read_text(encoding="utf-8")
        assert fragment in text, f"{rel}: формат строки изменился: {fragment}"


def test_acceptance_check_is_one_function_for_the_robot_harness_and_the_dry_run():
    """Heredoc ``check_acceptance`` зовёт ``step_verdict``; своей копии правил в bash нет."""
    sh = (REPO / "scripts/ci/e2e/e2e_voice_test.sh").read_text(encoding="utf-8")
    assert "from e2e_tool_match import step_verdict" in sh
    assert "forbidden_said = [" not in sh and "missing_keywords = [" not in sh


def test_list_prints_act_steps_without_llm(capsys):
    """``dry_marathon.py --acts 1 --list`` - разметка шагов без LLM (смоук из удалённого G-Dialog-Core-Package, #4932)."""
    assert dm.main(["--acts", "1", "--list"]) == 0
    out = capsys.readouterr().out
    assert out.startswith("== акт 1 ")
    assert "шагов" in out.splitlines()[0]
