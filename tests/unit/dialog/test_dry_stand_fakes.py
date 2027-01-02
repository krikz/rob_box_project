"""Фейки сухого стенда судят шаги марафона как живой робот (карточка #4163, этап 1: сверка A с марафоном 28.10).

Расхождения сверки, которые шли от стенда, а не от модели:

* музыка (n312, n511, n602, n708, n709, n712): фейковый плеер не писал строк владельца ``🎵 [music] started`` /
  ``stop track_id=… reason=user_stop``, по которым шаг судит харнесс; поиск в библиотеке включал музыку;
* память акта 10 (n1001, n1003, n1004, n1008, n1009): акты 2b/2c стирали каст и память акта 2 (живой марафон стирает
  e2e-БД один раз, актом ``first``, #3972), и в акте 10 голос Саши был «unknown»; раздела ``speaker_memory`` хоста
  (#3919) у стенда не было вовсе.

Шаги - НАСТОЯЩИЕ шаги марафона (``dry_marathon.load_act``), модель - фейк за настоящим мостом команд.
"""

from __future__ import annotations

import asyncio
import json
import re
import sys
from pathlib import Path

import pytest

pytest.importorskip("openai", reason="сухому стенду нужен настоящий мост команд, а ему - клиент openai")

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "dialog"))

import dry_marathon as dm  # noqa: E402
import dry_stand  # noqa: E402
from rob_box_dialog import phrases  # noqa: E402
from rob_box_llm.provider import LLMResponse, ProviderCapabilities, ToolCall  # noqa: E402
from rob_box_llm.providers.fake import FakeLLMProvider  # noqa: E402
from rob_box_dialog_host import command_bridge  # noqa: E402
from rob_box_dialog_host.dialog_v2_ports import CallCounter, Counted  # noqa: E402

#: Паттерн шагов стопа марафона (``gen_night_marathon``): стоп с НАСТОЯЩИМ id трека и причиной человека.
STOP_PATTERN = re.compile(r"🎵 \[music\] stop track_id=[a-z0-9]\S* reason=user_stop")
STARTED_PATTERN = re.compile(r"🎵 \[music\] started track_id=")


def marathon_step(act: str, label: str) -> dict:
    return next(s for s in dm.load_act(act).steps if s["label"] == label)


def user_text(msgs) -> str:
    return next((str(m.content) for m in reversed(msgs) if m.role == "user"), "")


def query_data(msgs) -> dict:
    try:
        return json.loads(msgs[-1].content)["query_results"][0]["data"]
    except (ValueError, KeyError, TypeError):
        return {}


class Env:
    """Стенд с фейковой моделью за мостом команд; ``rule(env, msgs, tools)`` - ответ модели (аргументы ``command``)."""

    def __init__(self, rule, tmp_path: Path) -> None:
        self.counter = CallCounter()
        self.seen = []

        async def on_complete(msgs, tools, settings):
            self.seen.append(list(msgs))
            return LLMResponse(content="", finish_reason="tool_calls", tool_calls=(
                ToolCall("c1", "command", rule(self, list(msgs), [t["function"]["name"] for t in tools])),))

        inner = FakeLLMProvider(on_complete=on_complete, name="deepseek",
                                capabilities=ProviderCapabilities(tools=True, tool_choice=True))
        relay = dm.LogRelay()
        llm = command_bridge.wrapper_for(log=relay)(Counted(inner, self.counter))
        self.stand = dry_stand.DryStand(llm, self.counter, "Ты робот.", tmp_path)
        relay.target = self.stand

    def run(self, step: dict):
        return asyncio.run(dm.run_step(self.stand, "t", step, "", 300, 0))[0]

    def act(self, act: dm.Act, phase: str = dm.NO_PHASE):
        return asyncio.run(dm.run_act(self.stand, act, 300, 0, phase=phase))


@pytest.fixture
def make_env(tmp_path):
    envs = []

    def make(rule):
        env = Env(rule, tmp_path / f"env{len(envs)}")
        envs.append(env)
        return env

    yield make
    for env in envs:
        env.stand.close()


def call(tool: str, **args) -> dict:
    return {"actions": [{"tool": tool, "args": args}]}


def say(text: str) -> dict:
    return {"speech": text}


# ── Формат строк: те же, что пишет живой владелец ─────────────────────────────────────────────────────────────────


def test_music_owner_lines_are_the_formats_of_the_real_player_and_set():
    """Строки фейкового плеера сверены с источниками: поменяется формат у владельца - тест красный."""
    pairs = [
        ("rob_box_mcp_tools/rob_box_mcp_tools/engine/player_owner.py", '🎵 [music] started track_id={track_id} "'),
        ("rob_box_mcp_tools/rob_box_mcp_tools/engine/player_owner.py",
         "🎵 [music] stop track_id={last} reason={reason}"),
        ("rob_box_mcp_tools/rob_box_mcp_tools/engine/session.py", "🎧 [set] {self.set_id} stop reason={reason}"),
        ("rob_box_mcp_tools/rob_box_mcp_tools/tools/music.py", 'stop_deck("user_stop")'),
        ("rob_box_mcp_tools/rob_box_mcp_tools/engine/gen/library_play.py", 'f"gen_{track_id[:8]}_{int(clock())}"'),
        ("rob_box_mcp_tools/rob_box_mcp_tools/engine/engine_tools.py", 'set_id=f"req{seed % 100000:05d}"'),
    ]
    for rel, fragment in pairs:
        assert fragment in (REPO / "src" / rel).read_text(encoding="utf-8"), f"{rel}: формат изменился: {fragment}"


def test_player_lines_have_the_live_shape(make_env):
    env = make_env(lambda env, msgs, tools: say("Ок."))
    env.stand.emit("-")
    track = env.stand.player.request("ночной бит")
    env.stand.player.stop("user_stop")
    lines = env.stand._log.lines  # noqa: SLF001
    assert re.fullmatch(r"req\d{5}:01:A", track)
    assert any(line.startswith(f"🎵 [music] started track_id={track} ") and "phase_in_form=0" in line
               for line in lines), lines
    assert f"🎵 [music] stop track_id={track} reason=user_stop" in lines


# ── Стоп музыки: n312 / n511 / n709 / n712 ───────────────────────────────────────────────────────────────────────


def stop_rule(env, msgs, tools):
    return call("stop_music") if "stop_music" in tools else say("Хорошо.")


def test_n312_stop_of_playing_music_passes_by_the_live_patterns(make_env):
    """Живой n312 (28.10): PASS по строке ``stop track_id=<id> reason=user_stop``. Стенд пишет её так же."""
    env = make_env(stop_rule)
    track = env.stand.player.request("ночной бит")
    report = env.run(marathon_step("3", "n312_stop_music"))
    assert report.verdict == dm.PASS, report.fail
    assert f"🎵 [music] stop track_id={track} reason=user_stop" in report.log
    assert report.said == [phrases.text("music.stop_ok")] and not env.stand.player.playing


def test_stop_without_playing_track_writes_no_track_line_and_says_idle(make_env):
    """Стоп в тишине: строки с id трека нет (у живого ``PlayerOwner.stop`` пишет ``track_id=None``), шаг стопа
    красный по паттерну, фраза - «ничего не играет» по ``was_playing=False``."""
    env = make_env(stop_rule)
    report = env.run(marathon_step("3", "n312_stop_music"))
    assert not STOP_PATTERN.search(report.log), report.log
    assert "🎵 [music] stop track_id=None reason=user_stop" in report.log
    assert report.verdict == dm.FAIL and any("паттерны шага не найдены" in f for f in report.fail)
    assert report.said == [phrases.text("music.stop_idle")]


def test_tier1_stop_all_writes_the_stop_line_of_the_playing_track(make_env):
    """n511/n709: стоп Tier-1 кодом (``stop_all``) - тот же тул ``stop_music``, та же строка владельца."""
    env = make_env(lambda env, msgs, tools: say("Понял."))
    track = env.stand.player.request("бит")
    report = env.run(marathon_step("5", "n511_stop_music"))
    assert "tier1 kind=stop_all" in report.log
    assert f"🎵 [music] stop track_id={track} reason=user_stop" in report.log, report.log
    assert report.verdict == dm.PASS, report.fail


def test_stop_music_closes_the_set_with_its_line_then_the_deck(make_env):
    env = make_env(stop_rule)
    started = env.stand.player.start_set("дискотека")
    env.stand.emit("-")
    ok, data = env.stand.tools._t_stop_music({})  # noqa: SLF001
    lines = env.stand._log.lines  # noqa: SLF001
    assert ok and data == {"was_playing": True}
    assert lines[-2:] == [f"🎧 [set] {started['set_id']} stop reason=user_stop",
                          f"🎵 [music] stop track_id={started['track_id']} reason=user_stop"]


# ── Старт музыки: n602 / n708 ─────────────────────────────────────────────────────────────────────────────────────


def test_n602_dj_set_start_writes_started_and_dj_is_on_in_the_snapshot(make_env):
    """Живой n602: PASS на первой попытке (``dj_set`` + ``started``). У стенда раньше не было ``started`` - повтор шага
    шёл уже при «сете», и модель отвечала «сет уже включён»."""
    env = make_env(lambda env, msgs, tools: call("dj_set", action="start", theme="ночная дискотека")
                   if "dj_set" in tools else say("Хорошо."))
    report = env.run(marathon_step("6", "n602_dj_on"))
    assert report.verdict == dm.PASS and report.attempts == 1, report.fail
    assert re.search(r"🎵 \[music\] started track_id=set\d{5}:01:A ", report.log)
    assert env.stand.music_mem.section()["dj"] == "on"


def test_n608_stop_of_the_set_writes_the_set_line_and_the_stop_line_of_its_track(make_env):
    """«Хватит диджеить, выключай»: стоп Tier-1 закрывает сет (строка сета, затем стоп деки с id трека сета)."""
    env = make_env(lambda env, msgs, tools: say("Ок."))
    started = env.stand.player.start_set("дискотека")
    report = env.run(marathon_step("6", "n608_dj_off"))
    assert report.verdict == dm.PASS, report.fail
    assert f"🎧 [set] {started['set_id']} stop reason=user_stop" in report.log
    assert f"🎵 [music] stop track_id={started['track_id']} reason=user_stop" in report.log
    assert env.stand.music_mem.section()["dj"] == "off"


def test_dj_set_stop_reports_was_playing_like_the_tool(make_env):
    """``DjSetTool._stop``: сет идёт - ``was_playing=True``; сета нет - стоп деки, ``was_playing`` по её треку (фраза
    ``knowledge.DJ_STOP``: «Выключил» или «ничего не играет»)."""
    env = make_env(lambda env, msgs, tools: say("Ок."))
    tools = env.stand.tools
    env.stand.player.start_set("дискотека")
    assert tools._t_dj_set({"action": "stop"})[1]["was_playing"] is True  # noqa: SLF001
    ok, idle = tools._t_dj_set({"action": "stop"})  # noqa: SLF001
    assert ok and idle["was_playing"] is False and idle["track_id"] is None


def gen_play_rule(env, msgs, tools):
    """Модель n708: поиск по библиотеке, затем ``play`` найденного id (данные ``query`` - из ответа тула)."""
    if msgs[-1].role == "tool":
        found = query_data(msgs).get("tracks") or []
        return call("music_library", action="play", track_id=found[0]["id"]) if found else say("Не нашёл.")
    return call("music_library", action="search", query="енот") if "music_library" in tools else say("Ок.")


def test_n708_library_play_writes_started_after_search(make_env):
    env = make_env(gen_play_rule)
    song = env.stand.library.add("Песня про енота-механика", kind="song")
    report = env.run(marathon_step("7", "n708_gen_play"))
    assert report.verdict == dm.PASS and report.attempts == 1, report.fail
    assert report.tools == ["music_library", "music_library"]
    assert re.search(rf"🎵 \[music\] started track_id=gen_{song['id'][:8]}_\d+ ", report.log)


def test_library_list_search_info_do_not_start_music(make_env):
    """Старый фейк включал музыку на ЛЮБОЕ действие библиотеки: «что лежит в библиотеке» (n704) оставляло трек
    играть, и состояние «играет» протекало в следующие шаги. Играет только ``play``."""
    env = make_env(lambda env, msgs, tools: say("Ок."))
    tools = env.stand.tools
    env.stand.emit("-")
    ok_list, listed = tools._t_music_library({"action": "list"})  # noqa: SLF001
    ok_search, found = tools._t_music_library({"action": "search", "query": "дождь"})  # noqa: SLF001
    ok_info, info = tools._t_music_library({"action": "info", "track_id": found["tracks"][0]["id"]})  # noqa: SLF001
    assert ok_list and ok_search and ok_info
    assert listed["total"] == len(dry_stand.LIBRARY_SEED) and found["total"] == 1 and info["title"]
    assert not env.stand.player.playing and not any(STARTED_PATTERN.search(x) for x in env.stand._log.lines)  # noqa: SLF001
    ok_unknown, refused = tools._t_music_library({"action": "info", "track_id": "no-such-id"})  # noqa: SLF001
    assert not ok_unknown and refused["reason"] == "unknown_track"


# ── Предусловие акта: музыка не переживает акт (#3871, #4027) ─────────────────────────────────────────────────────


def test_act_start_stops_music_like_the_harness_and_keeps_the_step_log_clean(make_env):
    env = make_env(lambda env, msgs, tools: say("Тихо."))
    env.stand.player.start_set("дискотека")
    steps = [{"label": "n601", "voice": "anton", "text": "Робот, сейчас тихо?"}]
    act = dm.Act("6", "За пультом", Path("act6.json"), steps, True, False, False)
    assert dm.isolate_act_start(env.stand, act, dm.MIDDLE) == "stopped"
    assert not env.stand.player.busy() and env.stand.music_mem.section()["playing"] == "no"
    report = env.act(act, dm.MIDDLE)[0]
    assert "[music] stop" not in report.log and "[set]" not in report.log
    assert dm.isolate_act_start(env.stand, act, dm.MIDDLE) == "was_idle"


# ── Каст и память между актами марафона (#3972) ───────────────────────────────────────────────────────────────────


def test_marathon_phases_follow_the_runner():
    acts = [dm.load_act(k) for k in ("1", "2", "2b", "2c", "3", "10")]
    assert dm.marathon_phases(acts) == ["first", "middle", "middle", "middle", "middle", "last"]
    assert dm.marathon_phases(acts[:1]) == [dm.NO_PHASE]
    assert dm.marathon_phases(acts[4:]) == [dm.NO_PHASE, dm.NO_PHASE]  # план с наследующего акта - без фазы


def acquaintance_rule(env, msgs, tools):
    text = user_text(msgs)
    if msgs[-1].role == "tool":
        return say("Готово.")
    if "меня зовут Саша" in text and "register_speaker" in tools:
        return call("register_speaker", name="Саша")
    if "запомни" in text and "memory_save" in tools:
        return call("memory_save", fact="Саша пьёт только зелёный чай", category="preference")
    return say("Слушаю.")


def three_acts():
    def act(key, lines, inherits, registers, memory):
        steps = [{"label": f"n_{key}_{i}", "voice": v, "text": t} for i, (v, t) in enumerate(lines)]
        return dm.Act(key, key, Path(f"act{key}.json"), steps, inherits, registers, memory)

    return [act("2", [("anton", "Робот, привет, меня зовут Саша."), ("anton", "Робот, запомни: я пью зелёный чай.")],
                False, True, True),
            act("2b", [("ermil", "Робот, привет, меня зовут Борис.")], False, True, False),
            # вопрос к памяти, а не «как меня зовут?»: на него с М10 n723 отвечает код по голосу, модель не зовётся
            act("10", [("anton", "Робот, что ты обо мне помнишь?")], True, False, False)]


def test_voice_registered_in_an_earlier_act_is_recognized_with_its_facts_in_act_10(make_env):
    """Живой марафон 28.10: e2e-БД стёрты один раз (акт 1, ``first``), каст {'Саша', 'Борис'} дожил до акта 10, и
    голос Саши там узнан. Стенд: акт 2b (``register_speaker`` в сценарии) больше не стирает Сашу акта 2, а раздел
    ``speaker_memory`` хода несёт его факт - как у ``dialog_node`` (#3919)."""
    env = make_env(acquaintance_rule)
    acts = three_acts()
    reports = [env.act(a, p) for a, p in zip(acts, dm.marathon_phases(acts))]
    final = reports[-1][0]
    assert "👤 Speaker: 'Саша' confidence=0.880" in final.log, final.log
    assert re.search(r"🧠 \[speaker-memory\] person=\w+ dialog_count=\d+ facts=1 e2e=True", final.log), final.log
    snapshot = user_text(env.seen[-1])
    assert "Саша" in snapshot and "зелёный чай" in snapshot


def test_regression_wiping_the_cast_per_act_loses_the_voice_by_act_10(make_env):
    """Старое поведение (акт с ``register_speaker`` стирает каст сам, без фазы марафона) - Саша в акте 10 «unknown»:
    ровно расхождение n1001/n1003/n1004/n1008/n1009 сверки A."""
    env = make_env(acquaintance_rule)
    reports = [env.act(a, dm.NO_PHASE) for a in three_acts()]
    final = reports[-1][0]
    # голос стёртого каста - новый профиль без имени (#3858, фейк биометрии с #4314), Саша не узнан
    assert "👤 Speaker: безымянный профиль" in final.log and "👤 Speaker: 'Саша'" not in final.log
    assert "Саша" not in user_text(env.seen[-1])


def acts_with_mid_act_new_session():
    def act(key, lines, inherits, registers, memory):
        steps = [{"label": f"n_{key}_{i}", "voice": v, "text": t} for i, (v, t) in enumerate(lines)]
        return dm.Act(key, key, Path(f"act{key}.json"), steps, inherits, registers, memory)

    return [act("2", [("anton", "Робот, привет, меня зовут Саша."),
                      ("anton", "Робот, запомни: я пью зелёный чай."),
                      # фраза n1006: Tier-1 «новая сессия» прячет автоматическую память на эпоху акта 2
                      ("anton", "Робот, новая сессия, забудь этот разговор.")],
                False, True, True),
            act("2b", [("ermil", "Робот, привет, меня зовут Борис.")], False, True, False),
            act("10", [("anton", "Робот, что ты обо мне помнишь?")], True, False, False)]


def test_technical_reset_before_an_act_shows_speaker_memory_again(make_env):
    """#4694 n1009, межактовый контракт: «новая сессия» акта 2 прячет автоматическую память на свою эпоху, а
    служебный сброс сессии перед актом 2b (``/dialog/control reset`` харнесса = ``apply_control`` ядра) снова
    её показывает. Скрытие «и забыл» (режим живёт вечно) этот тест ловит: без возврата в акте 10 нет
    ``speaker_memory`` в снимке, хотя факт Саши в e2e-памяти цел."""
    env = make_env(acquaintance_rule)
    acts = acts_with_mid_act_new_session()
    reports = [env.act(a, p) for a, p in zip(acts, dm.marathon_phases(acts))]
    final = reports[-1][0]
    assert "👤 Speaker: 'Саша' confidence=0.880" in final.log, final.log
    assert re.search(r"🧠 \[speaker-memory\] person=\w+ dialog_count=\d+ facts=1 e2e=True", final.log), final.log
    snapshot = user_text(env.seen[-1])
    assert "Саша" in snapshot and "зелёный чай" in snapshot


# ── Срок давности окна диалога: #4258 ────────────────────────────────────────────────────────────────────────────


def _hear_and_window(env, text: str) -> str:
    """Реплика на сухом стенде; что ушло модели - одной строкой (окно истории + реплика)."""
    env.seen.clear()
    asyncio.run(env.stand.hear(text, gap_s=1.0, source="operator"))
    return "\n".join(str(m.content) for m in env.seen[-1])


def test_4258_window_is_empty_after_a_long_pause_and_after_an_e2e_switch(make_env):
    """Ход, сказанный в «вечер», не доживает до «утра» (пауза по модельному времени) и не переживает смену e2e."""
    from rob_box_dialog import knowledge as kn  # noqa: PLC0415

    env = make_env(lambda env, msgs, tools: say("Ок."))
    _hear_and_window(env, "Робот, меня зовут Саша")
    assert "Саша" in _hear_and_window(env, "Робот, как дела")  # внутри порога окно цело
    env.stand.clock.advance(kn.DIALOG_WINDOW_IDLE_RESET_S + 60)  # ночь
    assert "Саша" not in _hear_and_window(env, "Робот, расскажи анекдот")
    _hear_and_window(env, "Робот, я Дэнчик")
    env.stand.engine.reset_window("e2e_off")
    assert "Дэнчик" not in _hear_and_window(env, "Робот, расскажи анекдот")


# ── Выступление: n810 / n412 (владелец выступлений стенда) ─────────────────────────────────────────────────────────


RAP = ["Енот по крыше, лапы в саже,\nФонарь в глазах, он ночью стражник.",
       "Бак открыл, и снова тихо,\nХвост трубой, уходит лихо.",
       "Утром спит в листве у речки,\nНочь придёт, зажгутся свечки."]


def rap_rule(env, msgs, tools):
    return {"perform": {"kind": "rap", "backing": "beat", "segments": RAP}}


def test_n810_rap_is_taken_by_the_performer_and_its_segments_sound_once(make_env):
    """Сухой марафон 03.11: на n810 модель давала ``perform`` kind=rap (пробник: 2 из 2), а шаг краснел - у стенда
    не было владельца выступлений, ``V2Ports.perform`` отдавал ``None``, строки ``выступление старт kind=rap`` не
    было ни при каком ответе. Фейковый владелец берёт выступление: строка старта, сегменты звучат по разу."""
    env = make_env(rap_rule)
    env.stand.player.request("ночной бит")
    report = env.run(marathon_step("8", "n810_rap_over_music"))
    assert report.verdict == dm.PASS, report.fail
    assert re.search(r"выступление старт kind=rap backing=\S+ segments=3 → \{'status': 'pending'\}", report.log)
    assert report.said == RAP
    assert not env.stand.engine.log.performing(), "конец выступления не записан - просьба висит «идёт»"


def test_n810_regression_stand_without_performer_makes_the_step_red(make_env, monkeypatch):
    """Регресс: без владельца (как до фикса) та же команда модели - шаг красный по паттерну старта."""
    monkeypatch.setattr(dry_stand.DryPorts, "perform", dry_stand.V2Ports.perform)
    env = make_env(rap_rule)
    env.stand.player.request("ночной бит")
    report = env.run(marathon_step("8", "n810_rap_over_music"))
    assert report.verdict == dm.FAIL
    assert any("выступление старт kind=rap" in f for f in report.fail), report.fail


def test_n810_plain_speech_rap_without_perform_stays_red(make_env):
    """Рэп обычной речью (без ``perform``) - не выступление: шаг красный, фейк ничего не дорисовывает."""
    env = make_env(lambda env, msgs, tools: say("\n".join(RAP)))
    env.stand.player.request("ночной бит")
    report = env.run(marathon_step("8", "n810_rap_over_music"))
    assert report.verdict == dm.FAIL
    assert "выступление старт" not in report.log


def test_performer_speaks_role_voices_of_a_tale(make_env):
    """Сказка с ролями (n412): голос каждого сегмента - из ``voice_per_segment``, как у владельца на роботе."""
    env = make_env(lambda env, msgs, tools: say("Ок."))
    perf = type("P", (), {"segments": ("Жил-был кот.", "Мяу!"), "voice_per_segment": ("", "cat-voice"),
                          "kind": "tale"})()
    assert env.stand.ports.perform("t1", 0, perf, False) == {"status": "pending"}
    assert [(s.text, s.voice) for s in env.stand.speech.pending] == [("Жил-был кот.", ""), ("Мяу!", "cat-voice")]


# ── Правка играющей музыки, песня по имени «эта» и интернет (сухой марафон 31.12: восемь красных не по делу) ─────────


def test_edit_and_question_lines_are_the_formats_of_the_real_owners():
    """Строки правки и слова вопроса - у живых владельцев такие же: поменяются там - тест красный."""
    engine = REPO / "src" / "rob_box_mcp_tools" / "rob_box_mcp_tools"
    editor = (engine / "engine" / "track_edit.py").read_text(encoding="utf-8")
    assert "🎚️ [music] edit applied track_id={track_id} at_beat=" in editor
    assert "🎚️ [edit] {'слова' if named else 'слот'} {list(asked)} играет={target.kind}" in editor
    assert "error=str(data.get(\"message\")" in (engine / "engine" / "engine_tools.py").read_text(encoding="utf-8")
    library = (engine / "tools" / "gen_library.py").read_text(encoding="utf-8")
    assert "_refused(NEEDS_CONFIRMATION, library_delete_question_text(title)" in library


def edit_rule(env, msgs, tools):
    """Модель, которая хочет новый трек: правку от заказа отличает не она, а путь хода."""
    if "edit_music" in tools and "request_music" not in tools:
        return call("edit_music")
    return call("request_music", intent="track", text="другой бит") if "request_music" in tools else say("Хорошо.")


@pytest.mark.parametrize("label, said", [
    ("n504_add_bass", "добавил баса"), ("n505_vibe_dark", "мрачнее"), ("n506_faster", "108 BPM")])
def test_edit_of_the_playing_track_is_decided_by_the_route_not_by_the_model(make_env, label, said):
    """n504-n506: «добавь баса», «помрачнее», «ускорь» правят играющее - заказ нового закрыт формой хода, трек тот же."""
    env = make_env(edit_rule)
    track = env.stand.player.request("ночной бит")
    report = env.run(marathon_step("5", label))
    assert report.verdict == dm.PASS, report.fail
    assert "[edit] путь хода edit:" in report.log and report.tools == ["edit_music"]
    assert f"🎚️ [music] edit applied track_id={track} " in report.log and env.stand.player.track_id == track
    assert said in report.said[0]


def test_softer_under_a_set_changes_its_mood_and_not_the_track_alone(make_env):
    """«Помягче» под сетом (#4173): сет продолжается в другом стиле, второй раз - уже предел."""
    env = make_env(edit_rule)
    started = env.stand.player.start_set("дискотека")
    done = env.stand.player.edit(("softer",))
    assert done["ok"] and done["changes"] == ["softer"] and done["restyle"]
    assert env.stand.player.set_running and env.stand.player.track_id != started["track_id"]
    again = env.stand.player.edit(("softer",))
    assert again["limited"] == ["softer"] and "restyle" not in again


def test_silence_and_a_record_are_not_edited(make_env):
    """В тишине править нечего, готовую запись стенд, как и ``plan_edit``, не пересобирает: честный отказ со словами."""
    env = make_env(edit_rule)
    assert not env.stand.player.edit(("faster",))["ok"]
    env.stand.player.library(env.stand.library.add("Дождь")["id"], "Дождь")
    refused = env.stand.player.edit(("faster",))
    assert not refused["ok"] and refused["message"] and env.stand.player.playing


def delete_rule(env, msgs, tools):
    return call("music_library", action="delete") if "music_library" in tools else say("Хорошо.")


def test_n710_song_is_deleted_only_after_the_person_says_yes(make_env):
    """«Удали эту песню» - вопрос, песня цела; «да, удаляй» исполняет код, без модели."""
    env = make_env(delete_rule)
    song = env.stand.library.compose("Песня про енота", kind="robot_song", genre="")
    report = env.run(marathon_step("7", "n710_gen_delete"))
    assert report.verdict == dm.PASS, report.fail
    assert report.said == ["Удалить «Песня про енота»? Скажи «да, удаляй»."] and env.stand.library.get(song["id"])
    calls = env.counter.calls
    yes = asyncio.run(env.stand.hear("Робот, да, удаляй.", "anton"))
    assert env.stand.library.get(song["id"]) is None and env.counter.calls == calls
    assert "Удалил «Песня про енота»" in yes.said[0]


def test_n702_song_goes_to_generation_by_the_route(make_env):
    """n702: «сгенерируй песню» - путь пения решает код; строка пути есть, в библиотеке появилась песня."""
    env = make_env(lambda env, msgs, tools: call("generate_music", kind="robot_song", theme="енот-механик")
                   if "generate_music" in tools else say("Хорошо."))
    before = env.stand.library.count
    report = env.run(marathon_step("7", "n702_generate_raccoon"))
    assert re.search(r"\[source\] .*→ generate:robot_song:", report.log), report.log
    assert env.stand.library.count == before + 1 and env.stand.library.fresh()


def search_rule(env, msgs, tools):
    found = query_data(msgs).get("results")
    if found is not None:
        return say(found[0]["title"] if found else "Ничего не нашлось.")
    return call("search_web", query=user_text(msgs)[-60:]) if "search_web" in tools else say("Хорошо.")


def test_n907_space_news_come_from_the_web_of_the_stand(make_env):
    env = make_env(lambda env, msgs, tools: search_rule(env, msgs, tools) if query_data(msgs)
                   else call("search_web", query="новости космоса за неделю"))
    report = env.run(marathon_step("9", "n907_search_space"))
    assert report.verdict == dm.PASS, report.fail
    assert report.said == [dry_stand.WEB["косм"][0]["title"]] and report.fakes == ["speaker", "web"]


def test_web_of_the_stand_finds_nothing_it_does_not_have(make_env):
    """Чего в :data:`WEB` нет, того не нашлось: ноль строк, а не отказ и не выдумка (как ``WebSearch._found``)."""
    env = make_env(lambda env, msgs, tools: say("Ок."))
    ok, data = env.stand.tools._t_search_web({"query": "расписание автобусов"})  # noqa: SLF001
    assert ok and data["results"] == []
    onion = env.stand.tools._t_search_web({"query": "рецепт борща"})[1]["results"][0]["text"]  # noqa: SLF001
    assert "лук" in onion  # «без лука» робот вспоминает сам: n908


@pytest.mark.parametrize("label, fact", [
    ("n1003_memory_search_food", "Из памяти: вы совсем не едите лук, даже жареный."),
    ("n1009_memory_context_after_reset", "Зелёный чай, только без сахара.")])
def test_memory_answer_from_the_snapshot_is_enough_and_an_echo_is_not(make_env, label, fact):
    """n1003, n1009: факт в речи и есть память, тул не обязателен; эхо вопроса без факта - красный."""
    env = make_env(lambda env, msgs, tools: say(fact))
    assert env.run(marathon_step("10", label)).verdict == dm.PASS
    echo = make_env(lambda env, msgs, tools: say("Сейчас поищу в памяти, что вы едите и какой чай пьёте."))
    assert echo.run(marathon_step("10", label)).verdict == dm.FAIL
