"""#4079 — хост пути пения хода Личности (``engine.sing_route.SingRouteHost``): решение ``rob_box_music`` → форма хода.

Шов: путь пения решается ДО основной модели (решение Шифу 27.10: «явные слова сужают кодом, голое «спой» решает
чойсер по контексту с перевесом живому»), ход диалога v2 сужает по нему команду структурой (``command.Form.sing``).
Здесь — связка целиком без LLM: реплика → ``choose_sing`` → id → форма хода → срез тулов и валидатор.
"""

import asyncio
import logging
from types import SimpleNamespace

import pytest

from rob_box_dialog import knowledge as dkn
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Command, Form, current_form, parse, validate
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, TurnEngine
from rob_box_mcp_tools.engine.sing_route import GEN_KIND, NAMED_ROUTE, SingRouteHost, gen_health
from rob_box_music.choice import Choice, DeterministicChooser

pytestmark = pytest.mark.unit


class ModelCalled(BaseException):
    """Модель чойсера позвана, где решает код: ``BaseException`` проходит сквозь ``except Exception`` выбирателя
    (``AssertionError`` молча упал бы в детерминированный ответ — ревью #4071 круг 2 NIT-8)."""


class NoModel:
    def choose(self, question, *, deadline_ms=0):
        raise ModelCalled(f"модель чойсера позвана: {question.text}")


class Model:
    def __init__(self, pick):
        self.pick, self.questions = pick, []

    def choose(self, question, *, deadline_ms=0):
        self.questions.append(question)
        return Choice(self.pick, 0.8, "jev")


def _host(states=(), model=None):
    lines = []
    host = SingRouteHost(DeterministicChooser(model or NoModel()), lambda: list(states), lines.append)
    return host, lines


def _state(health):
    return SimpleNamespace(name="kie", kind=GEN_KIND, health=health)


@pytest.mark.parametrize("text,route", [
    ("Робот, спой под синт про енота", "live:song"),
    ("Робот, спой вживую", "live:song"),
    ("Робот, спой на синтезаторе", "live:song"),
    ("Робот, спой на Ренардо", "live:song"),
    ("Робот, сгенерируй песню про енота своим голосом", "generate:robot_song:V6"),
    ("Робот, запиши песню", "generate:song:V6"),
    ("Робот, спой про енота", "live:song"),  # голое «спой»: перевес живому без контекста
    ("Робот, сыграй на синтезаторе бит", ""),  # не пение: путь синтеза #4071, форма не меняется
    ("Робот, поставь синтвейв", ""),
    # вилка Шифу 27.10: синт назван + пение — живое пение кодом, даже рядом с «сгенерируй/сочини/запиши»
    ("Робот, сгенерируй песню на Ренардо", "live:song"),
    ("Робот, сочини песню на синтезаторе", "live:song"),
    ("Робот, запиши рэп на Ренардо", "live:rap"),
    ("Робот, сгенерируй песню вживую", "live:song"),
    ("Робот, а теперь под этот бит зачитай короткий рэп про енотика.", "live:rap"),  # акт 8 n810
    # ревью #4071 B1/B2: не пение и не генерация — форма хода не меняется
    ("Робот, поставь музыку без вокала", ""), ("Робот, мне нравится твой голос", ""),
    ("Робот, ответь своим голосом", ""), ("Робот, не рассказывай спойлеры", ""),
    ("Робот, сделай песню потише", ""), ("Робот, запиши, что я люблю песни", ""),
    ("Робот, расскажи про песни, которые написала нейросеть", ""),
    # ревью #4071 круг 2 (BLOCK-1..5, NIT-2): не пение и не генерация («… на полную громкость» до модели не доходит —
    # громкость берёт Tier-1, поэтому здесь, на хосте)
    ("Робот, сделай свой голос помягче", ""), ("Робот, запиши название песни", ""),
    ("Робот, сделай песню на полную громкость", ""), ("Робот, сделай эту песню на повтор", ""),
    ("Робот, создай плейлист песен", ""), ("Робот, напиши текст песни", ""),
    ("Робот, мне нравится твой голос в этой песне", ""), ("Робот, прочитай статью про рэп", ""),
    ("Робот, я хочу спеть караоке", ""), ("Робот, не пой больше", ""),
    ("Робот, пой про енота", "live:song"),  # NIT-3: «пой» — глагол пения словом
])
def test_host_decides_the_sing_route_and_logs_it_for_the_harness(text, route):
    host, lines = _host()
    assert host(text, (), False) == route
    if route:
        assert len(lines) == 1 and lines[0].startswith("🎚️ [source] пение ") and lines[0].endswith(
            f"→ {route} ({'chooser:deterministic' if text.endswith('енота') and 'пой про' in text else 'code'})")
        assert "кандидаты=[" in lines[0]
    else:
        assert lines == []


def test_host_gives_the_chooser_the_context_of_the_dialog():
    """Голое «спой» после «сохрани для Бориса»: разрыв мал — решает модель чойсера и видит контекст процесса диалога
    (реплики, музыка, здоровье генерации с доски провайдеров)."""
    model = Model("generate:song:V6")
    host, lines = _host([_state("ok")], model)
    assert host("Робот, спой про енота", ("сохрани для Бориса",), True) == "generate:song:V6"
    text = model.questions[0].text
    assert "сохрани для Бориса" in text and "играет музыка: да" in text and "генерация: ok" in text
    assert lines[0].endswith("→ generate:song:V6 (chooser:jev)")


@pytest.mark.parametrize("health,ids", [("quota", ["live:song"]), ("down", ["live:song"]), ("auth", ["live:song"]),
                                        ("ok", ["live:song", "generate:song:V6"]),
                                        ("degraded", ["live:song", "generate:song:V6"])])
def test_dead_generation_on_the_provider_board_leaves_only_live(health, ids):
    host, lines = _host([_state(health)])
    host("Робот, спой про енота", (), False)
    assert f"кандидаты=[{', '.join(ids)}]" in lines[0]
    assert (health in dkn.PROVIDER_USABLE_HEALTH) is (len(ids) == 2)


def test_gen_health_reads_the_music_gen_record_only():
    assert gen_health([SimpleNamespace(kind="llm", health="down"), _state("quota")]) == "quota"
    assert gen_health([SimpleNamespace(kind="tts", health="down")]) == ""


def test_named_voice_of_the_registry_makes_the_bare_sing_live_by_code():
    """Ревью #4153: «спой голосом Алисы» — голос назван (``voiced``), путь только живой, модель чойсера не зовётся
    (``NoModel``): генерация голос молча потеряла бы. Строка лога говорит, почему кандидат один."""
    host, lines = _host([_state("ok")])
    assert host("Робот, спой голосом Алисы про кабана", (), False, voiced=True) == "live:song"
    assert lines == ["🎚️ [source] пение song слова=— кандидаты=[live:song] → live:song (code) голос назван"]


def test_chat_host_is_the_same_route_with_its_own_log_mark():
    """Чат Telegram — тот же путь пения (выбиратель и доска провайдеров одни), а строка лога — с меткой чата: харнесс
    читает ``🎚️ [source] пение`` как голосовой путь Личности (ревью #4153)."""
    model = Model("generate:song:V6")
    host, lines = _host([_state("ok")], model)
    chat = host.for_log("💬 [tg-agent]")
    assert chat("спой про енота", ("сохрани для Бориса",), False) == "generate:song:V6"
    assert len(model.questions) == 1, "тот же выбиратель"
    assert lines[0].startswith("💬 [tg-agent] [source] пение ") and "🎚️" not in lines[0]


# -- третий путь: пьеса по имени (#3609) ------------------------------------------------------------------------


def _named_host(known=True):
    """Хост с портом к библиотекам музыки: порт помнит вопросы и на все отвечает ``known``."""
    lines, asked = [], []

    def port(text):
        asked.append(text)
        return known

    host = SingRouteHost(DeterministicChooser(NoModel()), lambda: [], lines.append, known=port)
    return host, lines, asked


def test_a_piece_the_robot_knows_is_ordered_by_code():
    host, lines, asked = _named_host()
    assert host("сыграй калинку", (), False) == NAMED_ROUTE == "play:named"
    assert asked == ["сыграй калинку"]
    assert lines == ["🎚️ [named] путь хода play:named: пьесу «калинку» робот знает, заказ — кодом"]


def test_a_piece_the_robot_does_not_know_is_left_to_the_model():
    host, lines, asked = _named_host(known=False)
    assert host("сыграй калинку", (), False) == ""
    assert asked == ["сыграй калинку"] and lines == []


@pytest.mark.parametrize("text", [
    "спой про калинку", "сгенерируй калинку",  # пение и генерация — свой путь
    "сыграй калинку и станцуй", "сыграй калинку, а потом расскажи анекдот",  # просят ещё что-то: ход собирает модель
    "сыграй калинку потише",
    "сыграй ещё что-нибудь", "сыграй калинку в стиле техно",  # не «ровно эту пьесу»
    "сделай бит потяжелее", "не играй", "расскажи про калинку", "поставь будильник на семь", "как дела?",
])
def test_the_library_is_not_asked_when_the_remark_is_not_just_a_piece(text):
    host, _lines, asked = _named_host()
    assert host(text, (), True) != NAMED_ROUTE and asked == []


def test_a_process_without_the_music_library_leaves_the_piece_to_the_model():
    host, lines = _host()
    assert host("сыграй калинку", (), False) == "" and lines == []


def test_the_chat_host_asks_the_same_library():
    host, lines, asked = _named_host()
    assert host.for_log("💬 [tg-agent]")("сыграй калинку", (), False) == NAMED_ROUTE
    assert asked == ["сыграй калинку"] and lines[0].startswith("💬 [tg-agent] [named] ")


# -- связка целиком: реплика → хост → форма хода → срез и валидатор ----------------------------------------------


class Ports:
    def __init__(self, answer):
        self.answer, self.asked, self.forms = answer, [], []

    async def ask(self, messages, tools, timeout_s):
        self.asked.append([t.name for t in tools])
        self.forms.append(current_form())
        return self.answer

    async def execute(self, actions, snapshot, turn_id):
        return []

    def say(self, *args, **kwargs):
        return "sp"

    def stage(self, *args, **kwargs):
        pass

    def cancel_speech(self, *args, **kwargs):
        pass

    def stop_perform(self, how):
        return False

    def intent(self, *args):
        pass

    def perform(self, turn_id, epoch, perf, edit):
        return {"status": "pending"}


def _form_of(text):
    host, _lines = _host()
    ports = Ports(Answer(Command(speech="…")))
    engine = TurnEngine(Session("personality"), ports, system_prompt="Ты робот.", sing=host)
    asyncio.run(engine.run(Addressed(text, VOICE)))
    return ports.forms[-1], ports.asked[-1]


def test_live_words_close_the_generation_and_require_singing_in_the_turn():
    form, tools = _form_of("Робот, спой под синт про енота")
    assert form.sing == "live:song" and "generate_music" not in tools and "request_music" not in tools
    gen = parse({"actions": [{"tool": "generate_music", "args": {"kind": "song", "theme": "енот"}}]})
    assert validate(gen, tools, form=form).reason == dkn.VIOLATION_SING_ROUTE
    song = validate(parse({"perform": {"kind": "song", "segments": ["Енот", "поёт"]}}), tools, form=form)
    assert isinstance(song, Command) and song.perform.backing == "beat"


def test_generation_words_require_the_generation_tool_in_the_turn():
    form, tools = _form_of("Робот, сгенерируй песню про енота своим голосом")
    assert form.sing == "generate:robot_song:V6" and "generate_music" in tools
    song = parse({"perform": {"kind": "song", "segments": ["Енот", "поёт"]}})
    assert validate(song, tools, form=form).reason == dkn.VIOLATION_SING_ROUTE


def test_play_on_the_synth_without_singing_keeps_the_turn_form_open():
    form, tools = _form_of("Робот, сыграй на синтезаторе бит")
    # реплика Личности может предложить поездку вопросом (trip_offer, ядро 0.7.131, #6159) - пения это не касается;
    # сделанное по цели маршрута (goal_done, ядро 0.7.163, #6270) - только пока идёт вереница с целью, сама цель (goal,
    # ядро 0.7.314) - только с числом, которое назвал человек
    assert form == Form(passed=False, voice=False, trip_offer=True, goal=False, goal_done=False)
    assert "request_music" in tools


@pytest.mark.parametrize("text", ["Робот, сгенерируй песню на Ренардо", "Робот, сочини песню на синтезаторе"])
def test_generate_a_song_on_the_synth_is_a_performance_not_a_generation(text):
    """Решение Шифу 27.10: «он должен на «Сгенерируй песню на Ренардо» сделать перформ» — генерация закрыта, выступление
    обязательно (KIE на Ренардо не играет); отказа нет."""
    form, tools = _form_of(text)
    assert form.sing == "live:song" and "generate_music" not in tools
    gen = parse({"actions": [{"tool": "generate_music", "args": {"kind": "song", "theme": "енот"}}]})
    assert validate(gen, tools, form=form).reason == dkn.VIOLATION_SING_ROUTE
    assert isinstance(validate(parse({"perform": {"kind": "song", "segments": ["Енот", "поёт"]}}), tools, form=form),
                      Command)


@pytest.mark.parametrize("text", ["Робот, мне нравится твой голос", "Робот, запиши, что я люблю песни",
                                  "Робот, поставь музыку без вокала"])
def test_false_singing_or_generation_keeps_the_music_tools_in_the_slice(text):
    """Ревью #4071 B1/B2: ложное пение не убирает ``request_music``/``generate_music`` из среза и не требует ``perform``
    («сделай песню потише» до модели не доходит вовсе — громкость берёт Tier-1; путь хоста — тест выше)."""
    form, _tools = _form_of(text)
    assert form.sing == "" and form.sing_form is None


#: Ревью #4071 круг 2 (BLOCK-1..5): реплика → ответ модели, который форма пения запрещала бы. Теперь формы пения нет —
#: ответ проходит валидатор, ``request_music``/``generate_music`` в срезе, ``perform`` не обязателен.
ROUND_2 = [
    ("Робот, сделай свой голос помягче", {"actions": [{"tool": "set_voice", "args": {"voice": "female-shaonv"}}]}),
    ("Робот, сделай твой голос женским", {"actions": [{"tool": "set_voice", "args": {"voice": "female-shaonv"}}]}),
    ("Робот, запиши название этой песни", {"speech": "Записал."}),
    ("Робот, создай плейлист песен",
     {"actions": [{"tool": "request_music", "args": {"intent": "track", "text": "плейлист песен"}}]}),
    ("Робот, придумай название для песни", {"speech": "Назову её Енот."}),
    ("Робот, мне нравится твой голос и твои песни", {"speech": "Спасибо!"}),
    ("Робот, включи рэп и прочитай новости",
     {"actions": [{"tool": "request_music", "args": {"intent": "track", "text": "рэп"}}]}),
    ("Робот, я хочу спеть караоке", {"speech": "Давай!"}),
]


@pytest.mark.parametrize("text,answer", ROUND_2)
def test_false_singing_or_generation_of_the_review_round_2_passes_the_turn_validator(text, answer):
    form, tools = _form_of(text)
    assert form.sing == "" and form.sing_form is None  # форма пения не закрывает тулов и не требует perform
    assert isinstance(validate(parse(answer), tools, form=form), Command)


@pytest.mark.parametrize("text", ["Робот, сгенерируй песню не на синтезаторе", "Робот, сгенерируй песню про Ренардо"])
def test_a_negated_or_theme_engine_keeps_the_generation_the_person_asked_for(text):
    """NIT-1: «не на синтезаторе», «про Ренардо» — генерация, как просили: ``generate_music`` обязателен, выступление
    вместо неё — нарушение формы (код больше не делает обратное просьбе)."""
    form, tools = _form_of(text)
    assert form.sing == "generate:song:V6" and "generate_music" in tools
    song = parse({"perform": {"kind": "song", "segments": ["Енот", "поёт"]}})
    assert validate(song, tools, form=form).reason == dkn.VIOLATION_SING_ROUTE


class OrderPorts(Ports):
    """Порты хода: исполненные вызовы запоминаются, заказ музыки отвечает фразой тула."""

    def __init__(self):
        super().__init__(None)
        self.executed, self.said = [], []

    async def execute(self, actions, snapshot, turn_id):
        self.executed += [(call.tool, dict(call.args)) for call in actions]
        return [ActionResult(f"{turn_id}/{at}", snapshot.epoch, snapshot.agent, call.tool, dkn.TOOL_CLASSES[call.tool],
                             "done", None, {"source_message": "Ставлю «Калинка»."}) for at, call in enumerate(actions)]

    def say(self, turn_id, epoch, text, *args, **kwargs):
        self.said.append(text)
        return "sp"


def test_the_turn_orders_a_known_piece_without_the_model():
    """Живой ход 23.12 20:18:11Z «сыграй калинку»: 3,4 с, из них 1,9 с — модель. Теперь её вызовов нет."""
    host, _lines, _asked = _named_host()
    ports = OrderPorts()
    engine = TurnEngine(Session("personality"), ports, system_prompt="Ты робот.", sing=host)
    done = asyncio.run(engine.run(Addressed("сыграй калинку", VOICE)))
    assert ports.asked == [] and done.llm_calls == 0
    assert ports.executed == [("request_music", {"intent": "melody", "text": "сыграй калинку"})]
    assert ports.said == ["Ставлю «Калинка»."]


def test_host_line_is_logged_once_per_sing_turn(caplog):
    host = SingRouteHost(DeterministicChooser(NoModel()), lambda: [], logging.getLogger("t").info)
    with caplog.at_level(logging.INFO):
        host("Робот, спой вживую", (), False)
    assert [r.getMessage() for r in caplog.records] == [
        "🎚️ [source] пение song слова=live кандидаты=[live:song] → live:song (code)"]
