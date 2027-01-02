"""Хост выступления в ноде v1 (ADR-0150 §5.6.3, PR-7c ч.3б #3700): эффекты ``PerformBlock`` → ``SpeechRequest`` /
``SpeechCancel`` / тулы музыки, события владельцев → блок. Нода — двойник с публикаторами, тулы — корутина-двойник
в настоящем asyncio-loop (как loop ноды)."""

from __future__ import annotations

import asyncio
import threading
import time
import types
from pathlib import Path
from typing import Any, Dict, List

import pytest

from rob_box_core.msg_stub import install_dialog_msgs_stub
from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog.command import Performance
from rob_box_llm.provider import ToolResult
from rob_box_voice.core.perform_host import RECITED_S, PerformHost, heard, recited

M = install_dialog_msgs_stub()
#: Тип ``builtin_interfaces/Time`` той сборки сообщений, что под рукой (rosidl в CI, заглушка без ROS).
TIME = type(M.SpeechEvent().stamp)


def plain_text(text: str) -> str:
    """Текст запроса: реплика несёт голый текст (ADR-0160 §2.3), обёртки нет."""
    return text.strip()


RAP = Performance(kind="rap", segments=("Я комар, звеню всю ночь. Ты не спишь.", "Прячусь за шторой. Жду темноты."),
                  backing="beat")
SONG = Performance(kind="song", segments=("Я комар, звеню всю ночь. Ты не спишь.", "Прячусь за шторой. Жду темноты."),
                   backing="beat")


class _Pub:
    def __init__(self) -> None:
        self.sent: List[Any] = []

    def publish(self, msg: Any) -> None:
        self.sent.append(msg)


class _Node:
    def __init__(self) -> None:
        self.pubs: Dict[str, _Pub] = {}
        self.now_s = 1000.0
        self.logs: List[str] = []

    def create_publisher(self, msg_type: Any, topic: str, depth: int) -> _Pub:
        return self.pubs.setdefault(topic, _Pub())

    def get_clock(self) -> Any:
        ns = int(self.now_s * 1e9)
        stamp = TIME(sec=ns // 10**9, nanosec=ns % 10**9)
        return types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=ns, to_msg=lambda: stamp))

    def get_logger(self) -> Any:
        return types.SimpleNamespace(info=self.logs.append)

    def requests(self) -> List[Any]:
        return list(self.pubs.get("/voice/speech/request", _Pub()).sent)

    def cancels(self) -> List[Any]:
        return list(self.pubs.get("/voice/speech/cancel", _Pub()).sent)


class _Tools:
    """Тулы музыки: ответ по сценарию, журнал вызовов."""

    def __init__(self, backing: Dict[str, Any], hold: bool = False) -> None:
        self.backing = backing
        self.calls: List[Any] = []
        #: ``hold`` - ответ ``request_music`` не уходит, пока тест не вызовет ``release.set()``: порядок «ответ тула
        #: после «стой»» задаёт тест, а не гонка потока цикла с главным потоком (хвост PR #4111, карточка #4085).
        self.release = threading.Event()
        if not hold:
            self.release.set()

    async def run(self, call: Any) -> ToolResult:
        self.calls.append(call)
        for _ in range(400):  # потолок 2 с: забытый ``release`` не вешает цикл
            if self.release.is_set():
                break
            await asyncio.sleep(0.005)
        data = self.backing if call.name == "request_music" else {"ok": True}
        return ToolResult(call.id, "ok", data=data)


@pytest.fixture
def loop():
    loop = asyncio.new_event_loop()
    thread = threading.Thread(target=loop.run_forever, daemon=True)
    thread.start()
    yield loop
    loop.call_soon_threadsafe(loop.stop)
    thread.join(timeout=2)


def _host(loop: Any, backing: Dict[str, Any], hold: bool = False) -> tuple:
    node, tools, events = _Node(), _Tools(backing, hold), []
    host = PerformHost(node, tools.run, lambda: loop, events.append, kn.SPEECH_OUTPUT_LATENCY_MS,
                       clock=lambda: node.now_s)
    return host, node, tools, events


def _lead(node: "_Node") -> Any:
    """Запрос вступления «Поехали!» (пред-синтез): уходит первым по исходу бита, следом — сегменты с тактом."""
    return next(r for r in node.requests() if plain_text(r.text) == phrases.text("perform.backing_started"))


def _settle(loop: Any) -> None:
    asyncio.run_coroutine_threadsafe(asyncio.sleep(0.05), loop).result(timeout=2)


def _wait_calls(tools: _Tools, count: int) -> None:
    """Ждать, пока тулы получат ``count`` вызовов (до 2 с): цепочка «ответ тула → снятие бита» идёт в цикле, и под
    нагрузкой её не уложить в фиксированные 50 мс ``_settle``."""
    for _ in range(400):
        if len(tools.calls) >= count:
            return
        time.sleep(0.005)


STARTED = {"ok": True, "started": True, "track_id": "trk1", "bpm": 120.0, "beat_at": 1002.0, "bar_beats": 4.0,
           "start_beat": 32.0, "form_beats": 64.0}


def test_start_presynthesizes_segments_and_orders_the_backing(loop):
    host, node, tools, events = _host(loop, STARTED)
    assert host.start(RAP, "t1")["status"] == "pending"
    assert node.requests() == []  # пред-синтез ждёт бит: его такт едет в реплике (#4241)
    _settle(loop)
    (order,) = tools.calls
    assert order.name == "request_music" and order.arguments["intent"] == "backing"
    assert order.arguments["mood"] == kn.PERFORM_BACKING_MOODS["beat"][0] and order.arguments["min_seconds"] > 0
    lead, *presynth = node.requests()  # бит встал — «Поехали!» и сегменты уходят в пред-синтез
    assert plain_text(lead.text) == phrases.text("perform.backing_started") and lead.commit is False
    assert lead.beat_s == 0.0  # фраза кода — без такта
    assert [(plain_text(r.text), r.commit, r.boundary, r.beat_s) for r in presynth] == [  # граница — для «хватит»
        (RAP.segments[0], False, 1, 2.0),
        ("Прячусь за шторой.\nЖду темноты.", False, 1, 2.0)]  # куплет сплошь уходит голосу строками (#5542)
    assert all(host.owns(r.speech_id) for r in presynth)
    assert events[0].kind == "block_start" and host.owns_backing


def test_segment_goes_on_the_bar_after_synthesis(loop):
    host, node, _, _ = _host(loop, STARTED)
    host.start(RAP, "t1")
    _settle(loop)
    lead = _lead(node)
    host.on_speech("synthesized", lead.speech_id, duration_ms=700)
    commit = node.requests()[-1]
    assert commit.speech_id == lead.speech_id and commit.commit is True
    assert commit.at == pytest.approx(1002.0)  # первая доля бита (самый ранний звук 1000 + 0.55 + 0.3 < 1002)


def test_3700_performance_orders_the_beat_through_the_executor_owned_path(loop):
    """Бит под выступление проходит исполнитель тулов ноды своим путём (``execute_owned``), хотя тот же вызов из хода
    LLM он отклоняет: заказ кода выступления не ломается сужением схемы."""
    from rob_box_voice.core.plan_tools import PlanToolExecutor

    tools = _Tools(STARTED)

    class _Underlying:
        async def execute(self, call: Any) -> ToolResult:
            return await tools.run(call)

    executor, node, events = PlanToolExecutor(_Underlying()), _Node(), []
    host = PerformHost(node, executor.execute_owned, lambda: loop, events.append, kn.SPEECH_OUTPUT_LATENCY_MS,
                       clock=lambda: node.now_s)
    host.start(RAP, "t1")
    _settle(loop)
    (order,) = tools.calls
    assert order.name == "request_music" and order.arguments["intent"] == kn.BACKING_INTENT
    assert host.owns_backing  # ответ тула дошёл до блока: started с сеткой


def test_busy_music_reads_over_it_without_a_second_try(loop):
    """Музыка встала между вопросом и заказом (``busy`` от движка): второй попытки нет, чтение поверх неё без
    фразы об отказе бита (музыка звучит — это не тишина)."""
    host, node, tools, _ = _host(loop, {"ok": False, "reason": "busy"})
    host.start(RAP, "t1")
    _settle(loop)
    assert len(tools.calls) == 1
    assert [r for r in node.requests() if r.commit] == [] and not host.owns_backing


def _asking(loop: Any, backing: Dict[str, Any]) -> tuple:
    """Играет чужая музыка: песня с beat спрашивает «выключить и зачитать?» — бит не заказан, окно — после вопроса.
    Рэп с beat поверх музыки больше не спрашивает (#4694), поэтому контроль AskReplace держим на песне."""
    node, tools, events, opened = _Node(), _Tools(backing), [], []
    host = PerformHost(node, tools.run, lambda: loop, events.append, kn.SPEECH_OUTPUT_LATENCY_MS,
                       clock=lambda: node.now_s, playing=lambda: "Still Dre", on_ask=opened.append)
    host.start(SONG, "t1")
    (question,) = [r for r in node.requests() if r.commit]
    assert plain_text(question.text) == phrases.text("perform.ask_replace_music", title="Still Dre")
    _settle(loop)
    assert tools.calls == [] and opened == []
    host.on_speech("started", question.speech_id, duration_ms=2500)
    host.on_speech("finished", question.speech_id)
    assert opened == ["Still Dre"]  # вопрос прозвучал — окно ответа открыто
    return host, node, tools


def test_yes_stops_the_playing_music_then_orders_the_beat(loop):
    host, node, tools = _asking(loop, STARTED)
    assert host.answer(True)
    _settle(loop)
    assert [c.name for c in tools.calls] == ["stop_music", "request_music"]
    assert tools.calls[0].arguments == {"boundary": "now"} and host.owns_backing


def test_no_reads_over_the_playing_music(loop):
    host, node, tools = _asking(loop, STARTED)
    assert host.answer(False)
    _settle(loop)
    assert tools.calls == [] and not host.owns_backing
    assert not host.answer(True)  # вопрос уже закрыт


def test_stop_finishes_the_sentence_halt_cuts_now(loop):
    host, node, _, _ = _host(loop, STARTED)
    host.start(RAP, "t1")
    _settle(loop)
    lead = _lead(node)
    host.on_speech("synthesized", lead.speech_id, duration_ms=700)
    host.on_speech("started", lead.speech_id, duration_ms=700)
    assert host.stop()
    (cancel_active, *_rest) = node.cancels()
    assert cancel_active.speech_id == lead.speech_id and cancel_active.boundary == M.SpeechCancel.BOUNDARY_AS_REQUESTED
    host2, node2, tools2, _ = _host(loop, STARTED)
    host2.start(RAP, "t2")
    _settle(loop)
    lead2 = _lead(node2)
    host2.on_speech("synthesized", lead2.speech_id, duration_ms=700)
    host2.on_speech("started", lead2.speech_id, duration_ms=700)
    assert host2.halt()
    assert node2.cancels()[0].boundary == M.SpeechCancel.BOUNDARY_NOW
    _settle(loop)
    # свой бит снимается по id (хвост ревью PR #4111): на деке чужая музыка - тул её не тронет
    assert [c.arguments for c in tools2.calls if c.name == "stop_music"] == [{"boundary": "now", "track_id": "trk1"}]
    assert host2.active_segment is None and not host2.halt()  # выступления больше нет


def test_nearly_finished_extends_the_beat(loop):
    host, node, tools, _ = _host(loop, STARTED)
    host.start(RAP, "t1")
    _settle(loop)
    host.on_music_event("nearly_finished", "trk1", {"form_end_beat": 34.0, "lead_beats": 8})
    _settle(loop)
    extend = [c for c in tools.calls if c.name == "request_music"][-1]
    assert len([c for c in tools.calls if c.name == "request_music"]) == 2 and extend.arguments["intent"] == "backing"


def test_rejected_comes_only_from_the_tool_result(loop):
    """Отказ подложки — из ответа тула; ``rejected`` из топика блок не получает (иначе второй экземпляр того же отказа
    съел бы вторую попытку)."""
    host, node, tools, _ = _host(loop, {"ok": False, "reason": "compose_error"})
    host.start(RAP, "t1")
    host.on_music_event("rejected", None, {"reason": "compose_error"})
    _settle(loop)
    assert len([c for c in tools.calls if c.name == "request_music"]) == 2  # вторая попытка — по ответу тула
    said = [plain_text(r.text) for r in node.requests() if r.commit]
    assert said == [phrases.text("perform.no_backing.error")]


def test_own_started_twice_is_one_start_and_foreign_started_ends_the_bars(loop):
    """Свой ``started`` из топика после ответа тула — повтор (вступление одно); чужой ``started`` — деку заняла другая
    музыка: тактов бита больше нет, дальше чтение без них (честный ``synced=false``)."""
    host, node, _, _ = _host(loop, STARTED)
    host.start(RAP, "t1")
    _settle(loop)
    host.on_music_event("started", "trk1", STARTED)
    leads = [r for r in node.requests() if plain_text(r.text) == phrases.text("perform.backing_started")]
    assert len(leads) == 1
    host.on_music_event("started", "someone_elses", {"bpm": 90.0, "beat_at": 1003.0, "bar_beats": 4.0})
    assert host.block.backing.grid is None and not host.owns_backing


def test_new_performance_over_a_running_one_merges_into_not_started_segments(loop):
    host, node, _, events = _host(loop, STARTED)
    host.start(RAP, "t1")
    again = host.start(Performance(kind="rap", segments=("Енот пришёл.", "Енот ушёл."), backing="beat"), "t2")
    assert again == {"status": "done"}
    assert [e.segment_no for e in events if e.kind == "segment_replaced"] == [1, 2]


def test_edit_pending_starts_at_the_first_not_released_segment_whatever_the_model_said(loop):
    """X3: с какого сегмента править, решает код (#3700, A20 22.10: DeepSeek называл звучащий) — номер в правке
    игнорируется, правятся не отданные на звучание."""
    host, node, _, events = _host(loop, STARTED)
    host.start(RAP, "t1")
    edit = host.edit(Performance(kind="rap", segments=("Енот пришёл.", "Енот ушёл."), backing="beat",
                                 from_segment=7))
    assert edit == {"status": "done"}
    assert [e.segment_no for e in events if e.kind == "segment_replaced"] == [1, 2]


def test_perform_with_backing_and_no_new_segments_adds_the_beat(loop):
    """A22 22.10 (#3700): «Робот, добавь бит» → DeepSeek шлёт ``perform{backing: beat, segments: []}`` поверх рэпа
    без бита — это «добавь бит» (#993): бит кодом, куплеты прежние."""
    host, node, tools, events = _host(loop, STARTED)
    host.start(Performance(kind="rap", segments=RAP.segments, backing="none"), "t1")
    _settle(loop)
    assert tools.calls == []
    out = host.start(Performance(kind="rap", segments=(), backing="beat"), "t2")
    _settle(loop)
    assert out == {"status": "done", "backing": True}
    assert [c.arguments["intent"] for c in tools.calls] == ["backing"]
    assert [e for e in events if e.kind == "segment_replaced"] == []
    again = host.edit(Performance(kind="rap", segments=(), backing="beat"))  # бит уже есть — второго нет
    _settle(loop)
    assert again["status"] == "rejected" and len(tools.calls) == 1


def test_edit_with_new_segments_and_backing_adds_the_beat_too(loop):
    """A22 22.10 a22_3: на «добавь бит» правка с новыми куплетами и ``backing: beat`` — куплеты правятся и бит есть."""
    host, node, tools, events = _host(loop, STARTED)
    host.start(Performance(kind="rap", segments=RAP.segments, backing="none"), "t1")
    out = host.edit(Performance(kind="rap", segments=("Бит пошёл.", "Комар в такт."), backing="beat"))
    _settle(loop)
    assert out == {"status": "done"} and [c.arguments["intent"] for c in tools.calls] == ["backing"]
    assert [e.segment_no for e in events if e.kind == "segment_replaced"] == [1, 2]


def _over(loop: Any, playing: str, own: Dict[str, Any] = STARTED) -> tuple:
    """Выступление без своего бита (``backing: none``); плеер сейчас играет ``playing`` (``""`` - тишина)."""
    node, tools, events = _Node(), _Tools(own), []
    host = PerformHost(node, tools.run, lambda: loop, events.append, kn.SPEECH_OUTPUT_LATENCY_MS,
                       clock=lambda: node.now_s, playing=lambda: playing)
    host.start(Performance(kind="rap", segments=RAP.segments, backing="none"), "t1")
    _settle(loop)
    assert tools.calls == [] and host.block.backing.state == "none"
    return host, tools, events


def test_4029_tail_edit_of_verses_over_the_persons_music_does_not_order_a_beat(loop):
    """Живой 28.10 01:19:53 (хвост #4029): рэп поверх трека человека (бита выступления нет), «и про комарика добавь!» -
    модель вернула в правке куплетов ``backing: beat``, хост заказал бит, плеер ответил ``busy``: лишний вызов и
    «бит не заиграл» в логе. Теперь правка куплетов подложку не просит: куплеты заменены, подложка прежняя (``none``)."""
    host, tools, events = _over(loop, "Renardo club")
    out = host.edit(Performance(kind="rap", segments=("А вот и комарик.", "Писклявый злодей."), backing="beat"))
    _settle(loop)
    assert out == {"status": "done"} and tools.calls == []
    assert [e.segment_no for e in events if e.kind == "segment_replaced"] == [1, 2]
    assert host.block.backing.state == "none" and not host.owns_backing
    again = host.start(Performance(kind="rap", segments=("Ещё куплет.",), backing="beat"), "t2")  # то же новым перформом
    _settle(loop)
    assert again == {"status": "done"} and tools.calls == [] and host.block.backing.state == "none"


def test_4029_tail_edit_of_verses_in_silence_still_orders_the_beat(loop):
    """Тишина - прежнее поведение (A22 #3700): правка с куплетами и ``backing: beat`` заказывает бит."""
    host, tools, _ = _over(loop, "")
    out = host.edit(Performance(kind="rap", segments=("Бит пошёл.", "Комар в такт."), backing="beat"))
    _settle(loop)
    assert out == {"status": "done"} and [c.arguments["intent"] for c in tools.calls] == ["backing"]


def test_4029_tail_the_beat_alone_stays_a_separate_request_over_the_persons_music(loop):
    """«Добавь бит» без куплетов (#993) - отдельная просьба человека, не правка куплетов: идёт к плееру, как и было
    (ответит ``busy`` - выступление прочтёт поверх чужого)."""
    host, tools, events = _over(loop, "Renardo club", {"ok": False, "reason": "busy"})
    out = host.edit(Performance(kind="rap", segments=(), backing="beat"))
    _settle(loop)
    assert out == {"status": "done", "backing": True} and [c.arguments["intent"] for c in tools.calls] == ["backing"]
    assert [e for e in events if e.kind == "segment_replaced"] == []


def test_context_while_performing_and_none_after(loop):
    host, node, _, _ = _host(loop, STARTED)
    assert host.context() is None and host.active_segment is None
    host.start(RAP, "t1")
    ctx = host.context()
    assert ctx["kind"] == "rap" and ctx["first_pending"] == 1 and ctx["segments_total"] == 2
    assert host.active_segment == 0


LINED_RAP = Performance(kind="rap", segments=("Я комар, звеню всю ночь,\nТы не спишь, а мне не лень.",
                                              "Прячусь за шторой,\nЖду темноты."), backing="beat")


def test_3901_verses_go_to_presynth_as_plain_lines_with_the_beat_grid_bar(loop):
    """Бит: куплеты уходят в пред-синтез после ``started`` — голыми строками (ADR-0160 §2.3) и с тактом сетки
    ``beat_s`` (120 BPM — 2 с); паузы по нему ставит адаптер голоса, провайдера хост не знает (#4241)."""
    host, node, _, _ = _host(loop, STARTED)
    host.start(LINED_RAP, "t1")
    assert node.requests() == []  # сетки ещё нет — пред-синтез ждёт бит
    _settle(loop)
    sent = [r for r in node.requests() if r.commit is False]
    assert plain_text(sent[0].text) == phrases.text("perform.backing_started")
    assert [(r.text, r.beat_s) for r in sent[1:]] == [(seg, 2.0) for seg in LINED_RAP.segments]
    assert any("perform: такт подложки 2.00 с" in line for line in node.logs)


def test_3901_without_backing_the_rap_reads_at_once_keeps_its_own_beat_and_says_so(loop):
    host, node, _, _ = _host(loop, STARTED)
    host.start(Performance(kind="rap", segments=LINED_RAP.segments, backing="none"), "t1")
    bar = pytest.approx(4 * 60 / kn.RAP_BPM)  # акапелла: сетка своя, от первого слова (ядро 0.7.281, #5542)
    assert [(r.text, r.beat_s) for r in node.requests()] == [(seg, bar) for seg in LINED_RAP.segments]
    assert any("perform: нет подложки — рэп держит свой такт" in line for line in node.logs)


def test_3901_a_tale_without_backing_has_no_beat(loop):
    host, node, _, _ = _host(loop, STARTED)
    host.start(Performance(kind="tale", segments=LINED_RAP.segments, backing="none"), "t1")
    assert {r.beat_s for r in node.requests()} == {0.0}
    assert any("perform: без такта (нет подложки)" in line for line in node.logs)


# --- #4085: выступление снимает только свою подложку ---------------------------------------------------------------

TALE = Performance(kind="tale", segments=("Жил-был енот у реки.", "Он мыл бельё по ночам.", "И всё у него сияло."),
                   backing="none")


def _read_to_the_end(host: PerformHost, node: _Node) -> None:
    """Владелец речи: пред-синтез готов, каждая отданная на звучание реплика звучит и кончается."""
    for request in [r for r in node.requests() if not r.commit]:
        host.on_speech("synthesized", request.speech_id, duration_ms=700)
    heard: set = set()
    for _ in range(50):
        host.tick()
        due = [r for r in node.requests() if r.commit and r.speech_id not in heard]
        if not due:
            return
        for request in due:
            heard.add(request.speech_id)
            host.on_speech("started", request.speech_id, duration_ms=700)
            host.on_speech("finished", request.speech_id)


def _wired(loop: Any, backing: Dict[str, Any]) -> tuple:
    """Как в ноде (``plan_host.make_tool_executor``): исполнитель тулов хода и хост выступления на нём."""
    from rob_box_voice.core.plan_tools import PlanToolExecutor

    tools = _Tools(backing)

    class _Underlying:
        async def execute(self, call: Any) -> ToolResult:
            return await tools.run(call)

    executor, node, events = PlanToolExecutor(_Underlying()), _Node(), []
    executor.performer = PerformHost(node, executor.execute_owned, lambda: loop, events.append,
                                     kn.SPEECH_OUTPUT_LATENCY_MS, clock=lambda: node.now_s)
    return executor, executor.performer, node, tools


def test_4085_music_ordered_during_a_beatless_tale_is_the_persons_and_plays_on_after_it(loop):
    """Прослушивание PR-14 27.10 (#4085): сказка без бита; посреди неё «Робот, поставь фоном спокойный бит на Ренардо»
    — LLM зовёт ``request_music(intent=track)``. Раньше исполнитель тулов подменял вызов битом выступления
    (``intent=backing``, ``mood=groove``, длина — до конца сказки), и конец сказки через секунду звал
    ``stop_music{bar}``. Теперь вызов уходит как просил человек, выступление трек не присваивает, конец сказки музыку
    не трогает."""
    from rob_box_llm.provider import ToolCall

    executor, host, node, tools = _wired(loop, {"ok": True, "started": True, "track_id": "req11344:02:A"})
    host.start(TALE, "t1")
    _settle(loop)
    assert tools.calls == [] and not host.owns_backing
    asked = ToolCall(id="c1", name="request_music",
                     arguments={"intent": "track", "text": "спокойный бит на Ренардо", "engine": "renardo",
                                "mood": "calm"})
    result = asyncio.run(executor.execute(asked))
    host.on_music_event("started", "req11344:02:A", {"bpm": 136.0, "beat_at": 1001.0, "bar_beats": 4.0})
    assert result.is_error is False and result.data == {"ok": True, "started": True, "track_id": "req11344:02:A"}
    assert [(c.name, c.arguments) for c in tools.calls] == [("request_music", asked.arguments)]
    assert not host.owns_backing and host.block.backing.state == "none"
    _read_to_the_end(host, node)
    _settle(loop)
    assert host.block.ended and host.block.end_reason == "done"
    assert [c.name for c in tools.calls] == ["request_music"]  # stop_music нет: трек человека играет дальше


def test_4085_own_beat_is_outroed_at_the_end_of_the_performance(loop):
    """Бит, который заказало само выступление (``Performance.backing``), снимается его концом — outro на такте."""
    executor, host, node, tools = _wired(loop, STARTED)
    host.start(RAP, "t1")
    _settle(loop)
    assert host.owns_backing
    _read_to_the_end(host, node)
    _settle(loop)
    assert host.block.ended and host.block.end_reason == "done"
    assert [(c.name, c.arguments.get("boundary")) for c in tools.calls][1:] == [("stop_music", "bar")]
    assert tools.calls[-1].arguments == {"boundary": "bar", "track_id": "trk1"}  # outro именно своего бита


def test_4111_beat_that_stood_after_the_halt_is_stopped_by_its_id_not_blindly(loop):
    """«Стой» до старта бита: деку не гасим вслепую (на ней мог оказаться трек человека). Ответ тула придёт с id и
    снимается по нему."""
    host, node, tools, _ = _host(loop, {"ok": False, "reason": "not_started", "track_id": "pending-beat"}, hold=True)
    host.start(RAP, "t1")
    assert host.halt()
    tools.release.set()  # ответ тула - уже после «стой»: на живом роботе так и бывает (бит ещё не встал)
    _wait_calls(tools, 2)
    # ответ тула: бит поставлен, но не встал (``not_started``) и может встать позже - отменяем именно его
    assert [(c.name, c.arguments) for c in tools.calls] == [
        ("request_music", tools.calls[0].arguments), ("stop_music", {"boundary": "now", "track_id": "pending-beat"})]


def test_4111_rejected_beat_without_id_stops_nothing(loop):
    """Отказ без id (``busy``: играет чужая музыка) - снимать нечего: стопа в списке вызовов нет."""
    host, node, tools, _ = _host(loop, {"ok": False, "reason": "busy"})
    host.start(RAP, "t1")
    assert host.halt()
    _settle(loop)
    assert [c.name for c in tools.calls] == ["request_music"]


def test_4085_foreign_started_before_the_tool_answer_is_not_the_beat(loop):
    """Плеер сообщил о чужом треке, пока бит выступления ещё не встал: исход своего запроса — только ответ тула
    (#4085: владение по ``track_id``), чужой трек своим не становится."""
    host, node, tools, _ = _host(loop, {"ok": False, "reason": "busy"})
    host.start(RAP, "t1")
    host.on_music_event("started", "person", {"bpm": 90.0, "beat_at": 1001.0, "bar_beats": 4.0})
    assert host.block.backing.track_id == "" and host.block.backing.grid is None
    _settle(loop)
    assert host.block.backing.state == "failed" and not host.owns_backing  # ответ тула: busy — читаем поверх
    _read_to_the_end(host, node)
    _settle(loop)
    assert host.block.ended and [c.name for c in tools.calls] == ["request_music"]


# --- ADR-0150 §5.6.4 (24.12): чтение уступает песне и пьесе, заказанным посреди него ---------------------------------


def _reading(loop: Any) -> tuple:
    """Рэп под свой бит, звучит первая реплика. Хост стоит в ноде: событие плеера приходит сообщением топика."""
    host, node, tools, _ = _host(loop, STARTED)
    node._tool_executor = types.SimpleNamespace(performer=host)
    host.start(RAP, "t1")
    _settle(loop)
    lead = _lead(node)
    host.on_speech("synthesized", lead.speech_id, duration_ms=700)
    host.on_speech("started", lead.speech_id, duration_ms=700)
    return host, node, tools, lead


def _music_came(node: Any, track_id: str, ts: float, **fields: Any) -> None:
    """``started`` чужой музыки - так, как его печатает владелец плеера."""
    from rob_box_dialog_host.music_player_state import build_music_event_payload
    from rob_box_voice.core import plan_host

    payload = build_music_event_payload("started", track_id, ts=ts, bpm=96.0, beat_at=ts + 0.5, bar_beats=4.0, **fields)
    plan_host.on_music_event(node, types.SimpleNamespace(data=payload))


def test_a_song_ordered_amid_the_reading_silences_it_at_once(loop):
    """24.12 12:53Z: робот читал рэп, «робот, хором спой эту песню» - хор встал, и 15 с звучали два голоса. Плеер
    сказал, что встала песня, - чтение замолкает сразу, саму песню конец чтения не трогает."""
    host, node, tools, lead = _reading(loop)
    node.now_s = 1003.0
    _music_came(node, "gen_05bf5fe1_1798116796", ts=1003.0, content="song")
    _settle(loop)
    assert host.block.ended and host.block.end_reason == "stopped"
    assert node.cancels()[0].speech_id == lead.speech_id
    assert {c.boundary for c in node.cancels()} == {M.SpeechCancel.BOUNDARY_NOW}
    assert [c.name for c in tools.calls] == ["request_music"]  # нашего бита на деке уже нет, песню не снимаем


def test_a_piece_in_place_of_the_beat_lets_the_sentence_finish(loop):
    """21.12 09:18Z: «возьми Продиджи произведение» - рэп читался ещё 40 с поверх «Firestarter». Пьеса сменила бит
    чтения: звучащее предложение договаривается, остальное не звучит, пьеса играет дальше."""
    host, node, tools, lead = _reading(loop)
    node.now_s = 1003.0
    _music_came(node, "classic:firestar:A:b3930000", ts=1003.0, content="piece")
    assert not host.block.ended
    first = node.cancels()[0]
    assert (first.speech_id, first.boundary) == (lead.speech_id, M.SpeechCancel.BOUNDARY_AS_REQUESTED)
    host.on_speech("finished", lead.speech_id)
    _settle(loop)
    assert host.block.ended and host.block.end_reason == "stopped"
    assert [r.speech_id for r in node.requests() if r.commit] == [lead.speech_id]
    assert [c.name for c in tools.calls] == ["request_music"]


@pytest.mark.parametrize("ts,fields", [
    (999.0, {"content": "song"}),  # встала раньше чтения: её заказала та же команда - «агитируй толпу под Калинку»
    (1003.0, {}),  # бит, сет, трек под настроение: фон
])
def test_earlier_song_and_background_music_do_not_stop_the_reading(loop, ts, fields):
    host, node, tools, _ = _reading(loop)
    node.now_s = 1003.0
    _music_came(node, "other", ts=ts, **fields)
    _settle(loop)
    assert node.cancels() == [] and not host.block.ended
    _read_to_the_end(host, node)
    assert host.block.ended and host.block.end_reason == "done"


# --- #5542: «хором спой эту песню» — о том, что робот читает или только что прочёл -------------------------------------

VERSES = Performance(kind="rap", segments=("Шифу держит плату<br/>Я держу провода", "Мы собрали хату. И зажгли города."),
                     backing="none")
LINES = "Шифу держит плату\nЯ держу провода\nМы собрали хату.\nИ зажгли города."


def test_what_is_read_is_told_by_lines(loop):
    """Строки — те же, что звучат: по переводам строк, а без них — по предложениям; фразы кода («Поехали!») не в счёт."""
    host, node, _, _ = _host(loop, STARTED)
    assert recited(host) is None and recited(None) is None
    host.start(VERSES, "t1")
    assert recited(host) == LINES
    host.start(RAP, "t2")  # другое выступление — о нём и речь
    _settle(loop)
    assert recited(host).startswith("Я комар, звеню всю ночь.")


def test_the_last_reading_is_remembered_for_a_while(loop):
    host, node, _, _ = _host(loop, STARTED)
    host.start(VERSES, "t1")
    _read_to_the_end(host, node)
    assert host.block.ended
    node.now_s += RECITED_S
    assert recited(host) == LINES
    node.now_s += 1.0
    assert recited(host) is None


def test_a_reading_cut_short_is_still_this_song(loop):
    """Посреди рэпа «хватит» или другая песня: спеть просят весь текст, а не его начало."""
    host, node, _, _ = _host(loop, STARTED)
    host.start(VERSES, "t1")
    assert host.halt() and host.block.ended
    assert recited(host) == LINES


# --- часы платы переставили посреди сказки --------------------------------------------------------------------------------

SPARROW = Performance(kind="tale", segments=("Жил старый воробей.", "Однажды он опоздал.", "Вот и вся сказка."), backing="none")
#: На столько chrony перевёл часы колонки в дороге 30.12.2026.
DAY_S = 83429.0


@pytest.mark.parametrize("told, end_reason", [(True, "done"), (False, "lost")], ids=["steady_clock", "as_it_was"])
def test_the_tale_outlives_the_clock_that_was_set(loop, told, end_reason):
    """Робота включили без сети, сеть дали посреди сказки: chrony ставит время, батарейки часов нет. Раньше сторож блока видел
    «нет событий 83429 с» и снимал сказку; теперь выступление едет вместе с часами."""
    node, tools, events = _Node(), _Tools({}), []
    steady = types.SimpleNamespace(now_s=5.0)
    host = PerformHost(node, tools.run, lambda: loop, events.append, kn.SPEECH_OUTPUT_LATENCY_MS,
                       clock=lambda: node.now_s, steady=(lambda: steady.now_s) if told else None)

    def wait(seconds: float) -> None:
        node.now_s += seconds
        steady.now_s += seconds
        host.tick()

    host.start(SPARROW, "t1")
    first = node.requests()[0]
    host.on_speech("synthesized", first.speech_id, duration_ms=2000)
    host.on_speech("started", first.speech_id, duration_ms=2000)
    wait(0.5)
    node.now_s += DAY_S  # сеть появилась
    wait(0.1)
    if told:
        wait(1.4)
        host.on_speech("finished", first.speech_id, spoken_chars=len(first.text))
        _read_to_the_end(host, node)
        assert [plain_text(r.text) for r in node.requests() if r.commit] == list(SPARROW.segments)
        assert any("часы переставили" in line for line in node.logs)
    assert host.block.ended and host.block.end_reason == end_reason


# --- звери в сказке подают голос: крики - из поставки робота (ADR-0175 §1.1) --------------------------------------------

TALE = Performance(kind="tale", segments=("Жил-был слон Тоша.", "Пришёл к нему енот.", "И стали они дружить.", "Вот и всё."),
                   backing="none")


@pytest.fixture
def cries(monkeypatch):
    monkeypatch.setenv("CHIMERA_PACKAGE_DIR", str(Path(__file__).resolve().parents[5] / "sound_pack" / "chimera"))


def test_the_elephant_of_the_tale_trumpets_after_its_paragraph(cries, loop):
    host, node, _, _ = _host(loop, {})
    host.start(TALE, "t1")
    _read_to_the_end(host, node)
    said = [(r.voice, r.text) for r in node.requests() if r.commit]
    assert said == [("", TALE.segments[0]), ("крик:слон", "(трубит слон)"), *(("", line) for line in TALE.segments[1:])]


def test_a_robot_without_cries_tells_the_tale_as_before(monkeypatch, tmp_path, loop):
    monkeypatch.setenv("CHIMERA_PACKAGE_DIR", str(tmp_path))
    host, node, _, _ = _host(loop, {})
    host.start(TALE, "t1")
    _read_to_the_end(host, node)
    assert [r.text for r in node.requests() if r.commit] == list(TALE.segments)


def test_a_cry_does_not_get_into_what_the_robot_said(cries, loop):
    """«Повтори» читает сказанное вслух: подпись «(трубит слон)» в него не идёт, и песней по ней не споют."""
    host, node, _, _ = _host(loop, {})
    host.start(TALE, "t1")
    _read_to_the_end(host, node)
    told = {r.text: heard(host, r.speech_id, 99) for r in node.requests() if r.commit}
    assert told.pop("(трубит слон)") is None and all(told.values())
    assert recited(host) == "\n".join(TALE.segments)
