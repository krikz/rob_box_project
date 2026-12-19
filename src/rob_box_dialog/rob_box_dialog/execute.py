"""Исполнение команды: действие → запрос владельцу → событие владельца → :class:`ActionResult` (ADR-0150 §5.2-5.3).

Успех — это событие владельца (плеер, владелец речи, исполнители экспрессии, звук, память, ``speaker_id_node``,
владелец голоса), а не публикация запроса и не слова LLM (ADR-0148). :class:`Executor` шлёт на каждое действие
команды :class:`ActionRequest` и ждёт :class:`OwnerEvent` с тем же ``turn_id`` запроса (или с ``event_ref``,
который владелец выдал раньше: ``track_id``, ``speech_id``, ``goal_id``). Нет события к дедлайну класса
(``knowledge.ACTION_CLASSES``) — честный ``timeout``; событие, которого никто не ждёт, — ``WARNING stale_event``.

Действия хода уходят владельцам разом (§5.2: совместимые — параллельно): ждать ли занятый ресурс и что после чего —
решает планировщик ресурсов у транспорта (``plan.runner``, PR-7b) по ``knowledge.COMPOSITION``. Событие
``pending`` (обещание: «Еду к…») закрывает ожидание статусом ``pending``; итог по его ``event_ref`` придёт позже —
в ``on_late``. Транспорт (ROS-топик, вызов MCP) — снаружи: модуль чистый, без ROS; сколько транспорт ждёт итог тула с
сроком класса и поздним итогом, решает :func:`transport_timeouts` (не меньше срока класса, у позднего итога - дольше).

Долгий тул (``knowledge.LATE_SPOKEN_TOOLS``: поездка к цели, rob_box_project#5632) едет минуты. Ход ждёт его только
окно старта: события владельца за окно нет - исполнитель сам закрывает ожидание обещанием ``pending`` (точку называют
слова вызова), а итог тула приходит позже тем же вызовом транспорта - в ``on_late``. Шаг вереницы обещанием не
закрывается (:func:`full_wait`): он ждёт настоящий итог, иначе следующий шаг начался бы в пути.

Эпоха (PR-9, §6.2): исполнитель с ``epoch`` (текущая эпоха сессии) отбрасывает исход запроса прошлой эпохи —
``WARNING stale_epoch``, в ход он приходит ``cancelled{stale_epoch}``, в ``on_late`` не попадает. Поздний итог, о
котором не говорят (прошлая эпоха, поездку остановил свой стоп), уходит в ``on_quiet`` — журналу хода, без слов:
иначе запись «идёт» стоит в окне, пока ход из него не выпадет (rob_box_project#5824). Отмена хода
(перебивание) запросы непрерываемых классов (``interrupt.survives``: память, голос, знакомство, движение) не рвёт:
их отправка доживает до события владельца; остальные отменяются вместе с ходом.
"""

from __future__ import annotations

import contextvars
import inspect
import logging
from contextlib import contextmanager
from dataclasses import dataclass, field
from types import MappingProxyType
from typing import TYPE_CHECKING, Any, Callable, Dict, Iterator, List, Mapping, Optional, Sequence, Set, Tuple

from rob_box_dialog import knowledge as kn
from rob_box_dialog import memory
from rob_box_dialog.interrupt import survives
from rob_box_dialog.respond import ActionResult

if TYPE_CHECKING:  # asyncio тянет socket: импорт пакета остаётся чистым (test_purity), цикл — при исполнении
    import asyncio

_LOG = logging.getLogger(__name__)
#: Итоговые статусы события владельца; ``pending`` — промежуточный (обещание), ``timeout`` ставит только исполнитель.
_FINAL = ("done", "rejected", "cancelled")


@dataclass(frozen=True)
class ActionRequest:
    """Запрос владельцу ресурса (§10.1 ``ActionRequest.msg``). ``turn_id`` — id ЭТОГО вызова (``<ход>/<n>``):
    по нему владелец отвечает событием и отбрасывает повтор (идемпотентность, ADR-0149 I6)."""

    turn_id: str
    epoch: int
    agent: str
    tool: str
    args: Mapping[str, Any]
    cls: str
    timeout_s: float
    #: Ожидание закроется обещанием (rob_box_project#5632): ``timeout_s`` - окно старта долгого тула
    #: (``knowledge.LATE_SPOKEN_TOOLS``), по нему ход получает ``pending``, а итог владельца - поздний исход.
    promise: bool = False


@dataclass(frozen=True)
class OwnerEvent:
    """Ответ владельца на запрос: ``ref`` — ``turn_id`` запроса или выданный ранее ``event_ref``."""

    ref: str
    status: str
    reason: Optional[str] = None
    data: Mapping[str, Any] = field(default_factory=lambda: MappingProxyType({}))
    event_ref: Optional[str] = None


Send = Callable[[ActionRequest], Any]
OnLate = Callable[[ActionResult], Any]
Epoch = Callable[[], int]


def owner_event(request: ActionRequest, result: Any) -> OwnerEvent:
    """Исход тула как событие владельца (перенесено из ``command_turn`` v1, #4354 A3b). Статус и причина — из данных
    результата (их кладёт тул по событию владельца: ``play_sound`` — ``SoundEvent``, ``register_speaker`` —
    ``pending``; план — ``timeout``/``rejected``); статуса нет — ошибка тула ``rejected``, иначе ``done``. Слоты фразы —
    аргументы вызова, данные результата поверх них. Фраза, которую построил сам тул (``ToolResult.message``), у
    выполненного ``query`` ложится в данные полем ``knowledge.TOOL_MESSAGE_FIELD``: по ней код ответит, если модель
    промолчит (#4157, ``turn.query_answer``). ``result`` — ``rob_box_llm.provider.ToolResult`` или утиный аналог
    (``data``, ``is_error``, ``content``, ``message``)."""
    data = dict(getattr(result, "data", None) or {})
    is_error = bool(getattr(result, "is_error", False))
    status = data.get("status")
    if status not in kn.ACTION_STATUSES:
        status = "rejected" if is_error else "done"
    message = getattr(result, "message", None)  # тулы и тесты отдают и утиные результаты без поля
    if message and status == "done" and getattr(request, "cls", None) == "query":
        data.setdefault(kn.TOOL_MESSAGE_FIELD, message)
    reason = data.get("reason") if isinstance(data.get("reason"), str) else None
    if reason is None and is_error:  # отказ MCP до тула (подпись, срез): причина — в тексте ошибки (#3853)
        reason = (getattr(result, "content", "") or "")[:200] or None
    ref = data.get("event_ref")
    return OwnerEvent(request.turn_id, status, reason, {**dict(request.args), **data},
                      event_ref=ref if isinstance(ref, str) and ref else None)


def deadline_s(cls: str) -> float:
    """Дедлайн события класса; у классов, где его задаёт владелец (речь, выступление), — потолок хода."""
    timeout = kn.ACTION_CLASSES[cls].timeout_s
    return float(timeout if timeout is not None else kn.TURN_CEILING_S)


#: Вызовы исполнителя в этом контексте ждут итог долгого тула до конца (:func:`full_wait`). Контекст, а не параметр
#: ``Ports.execute``: порты хостов (голос, чат, ТАРС) не меняются - так же ход передаёт мосту форму
#: (``command.current_form``).
_FULL_WAIT: "contextvars.ContextVar[bool]" = contextvars.ContextVar("rob_box_dialog_execute_full_wait", default=False)


@contextmanager
def full_wait() -> Iterator[None]:
    """Шаг вереницы (``turn.run_chain``): итог долгого тула ждут до конца, обещанием ожидание не закрывается -
    следующий шаг («съезди в столовую, потом скажи привет») начался бы в пути (rob_box_project#5632)."""
    token = _FULL_WAIT.set(True)
    try:
        yield
    finally:
        _FULL_WAIT.reset(token)


def promising() -> bool:
    """Долгий тул, вызванный сейчас, закроет ожидание обещанием по окну старта (ход), а не будет ждать итог
    (шаг вереницы, :func:`full_wait`)."""
    return not _FULL_WAIT.get()


def wait_s(tool: str, cls: str, promise: bool = False) -> float:
    """Сколько исполнитель ждёт событие вызова. Долгий тул (``knowledge.LATE_SPOKEN_TOOLS``: поездка,
    rob_box_project#5632) - весь срок тула с запасом (``TRIP_WAIT_S``), а с обещанием (``promise``) - только окно
    старта (``TRIP_START_WINDOW_S``); долгое чтение (``knowledge.LONG_QUERY_TOOLS``: наблюдение до 90 с,
    rob_box_project#6158) - свой срок; остальные тулы - срок класса (:func:`deadline_s`)."""
    if tool in kn.LATE_SPOKEN_TOOLS:
        return float(kn.TRIP_START_WINDOW_S if promise else kn.TRIP_WAIT_S)
    return float(kn.LONG_QUERY_TOOLS.get(tool, deadline_s(cls)))


def end_wait_s(cls: str, args: Mapping[str, Any]) -> float:
    """Сколько шаг вереницы ждёт конец действия после его начала (``knowledge.CHAIN_END_WAIT_CLASSES``, озвучка
    ``say_aloud``, rob_box_project#3868): реплика по длине текста (``SPEECH_CHARS_PER_S_GUESS``) с запасом конца
    реплики остановки (``STOP_SPEECH_SLACK_S``: голос медленнее оценки). Начало ждёт срок класса (:func:`wait_s`).
    Другим классам - 0."""
    if cls not in kn.CHAIN_END_WAIT_CLASSES:
        return 0.0
    chars = sum(len(value) for value in args.values() if isinstance(value, str))
    return chars / kn.SPEECH_CHARS_PER_S_GUESS + kn.STOP_SPEECH_SLACK_S


async def _until_end(executor: "Executor", request: ActionRequest, event: OwnerEvent) -> OwnerEvent:
    """Шаг вереницы (:func:`full_wait`), чьё действие ответило ``pending`` с ``event_ref`` (озвучка: реплика
    зазвучала), ждёт его конца - класс из ``knowledge.CHAIN_END_WAIT_CLASSES`` (rob_box_project#3868): событие конца
    приходит в ожидание шага, а не поздним итогом (``on_late``), и следующая поездка начинается, когда робот
    договорил. Не пришло за :func:`end_wait_s` - ``pending``, как раньше: запрос остаётся обещанием, итог придёт
    поздно. Ход (не шаг вереницы) и другие классы - событие как есть. Функция модуля, а не метод: класс исполнителя на
    пороге бюджета (``class_budget``)."""
    import asyncio  # noqa: PLC0415

    ref = event.event_ref
    if event.status != "pending" or not ref or promising() or request.cls not in kn.CHAIN_END_WAIT_CLASSES:
        return event
    loop = asyncio.get_running_loop()
    until = loop.time() + end_wait_s(request.cls, request.args)
    while True:
        future: "asyncio.Future[OwnerEvent]" = loop.create_future()
        executor._waiting[ref] = future
        try:
            final = await asyncio.wait_for(asyncio.shield(future), max(0.0, until - loop.time()))
        except asyncio.TimeoutError:
            executor._log.info(f"⏱ [execute] {request.tool} {request.turn_id}: конца {ref} шаг не дождался - обещание")
            return event
        finally:
            executor._waiting.pop(ref, None)
        if final.status in _FINAL:
            executor._requests.pop(ref, None)
            return final


def transport_timeouts() -> Mapping[str, float]:
    """Сколько транспорт тула (MCP-вызов v2, ``ROSMCPToolProvider``) ждёт его итог, по тулам: не меньше срока класса +
    ``ACTION_GRACE_S``, чтобы итог тула решал исполнитель, а не обрыв транспорта. Транспорт ждал 10 с
    (``default_timeout``) любой тул, и поездка дольше 10 с давала «Не могу поехать.», а робот ехал дальше и доезжал
    (#4344, HIL 04.11 21:45: обрыв на 10,0 с, Nav2 SUCCEEDED на 35,7 с, итог не прозвучал): срок ``action.motion`` -
    120 с. Тулам классов с поздним итогом (``LATE_SPOKEN_CLASSES``) - дольше срока класса, до потолка хода: срок класса
    закрывает ожидание хода честным ``timeout``, а итог, пришедший позже, транспорт ещё несёт исполнителю - в
    ``on_late`` (n809: трек заиграл через 1,4 с после срока, мост вернул «Timeout ожидания результата», «Включаю
    музыку.» не прозвучало). Долгий тул (поездка, rob_box_project#5632) транспорт ждёт весь его срок с запасом
    (:func:`wait_s`): ход закрывается обещанием по окну старта, а итог поездки транспорт несёт ещё минуты. Классы без
    своего срока (речь, выступление: срок задаёт владелец) транспорт ждёт как раньше (``default_timeout``)."""
    waits: Dict[str, float] = {}
    for tool, cls in kn.TOOL_CLASSES.items():
        if kn.ACTION_CLASSES[cls].timeout_s is None:
            continue
        wait = wait_s(tool, cls) + kn.ACTION_GRACE_S
        waits[tool] = max(wait, float(kn.TURN_CEILING_S)) if cls in kn.LATE_SPOKEN_CLASSES else wait
    return MappingProxyType(waits)


class Executor:
    """Исполнитель одного агента: запросы владельцам и сопоставление их событий с ожиданиями."""

    def __init__(self, send: Send, on_late: Optional[OnLate] = None, log: Optional[logging.Logger] = None,
                 epoch: Optional[Epoch] = None, on_quiet: Optional[OnLate] = None) -> None:
        self._send = send
        self._on_late = on_late
        self._on_quiet = on_quiet  # поздний итог, о котором не говорят: журналу хода (:func:`_tell`)
        self._epoch = epoch
        self._log = log or _LOG
        self._loop: Optional["asyncio.AbstractEventLoop"] = None
        self._waiting: Dict[str, "asyncio.Future[OwnerEvent]"] = {}
        self._requests: Dict[str, ActionRequest] = {}  # ref ожидания или обещания → запрос
        self._stopped: Set[str] = set()  # ref поездок, которые застал в пути стоп этого же агента

    async def run(self, actions: Sequence[Any], snapshot: Any, turn_id: str) -> List[ActionResult]:
        """Исполнить действия команды (``ToolCall`` с ``tool``/``args``) разом; результаты — в порядке команды."""
        import asyncio  # noqa: PLC0415

        self._loop = asyncio.get_running_loop()
        planned = [self._request(call, snapshot, f"{turn_id}/{n}") for n, call in enumerate(actions)]
        sent = iter(await asyncio.gather(*(self._one(r) for r, bound in planned if bound)))
        unbound = memory.unbound_reason(snapshot)  # нет собеседника или голос не подтверждён
        return [next(sent) if bound else _result(r, OwnerEvent(r.turn_id, "rejected", unbound))
                for r, bound in planned]

    @staticmethod
    def _request(call: Any, snapshot: Any, turn_id: str) -> Tuple[ActionRequest, bool]:
        """Запрос владельцу и «есть ли кому его слать»: тулы памяти получают собеседника из снимка вместо слов LLM,
        а без ``person_ref`` в снимке запроса нет (``memory.bind_person``)."""
        cls = kn.TOOL_CLASSES[call.tool]
        args = memory.bind_person(call, snapshot)
        promise = call.tool in kn.LATE_SPOKEN_TOOLS and promising()  # ход ждёт окно старта, шаг вереницы - итог
        request = ActionRequest(turn_id, snapshot.epoch, snapshot.agent, call.tool,
                                MappingProxyType(dict(call.args if args is None else args)), cls,
                                wait_s(call.tool, cls, promise), promise)
        return request, args is not None

    def expects(self, ref: str) -> bool:
        """Ждёт ли исполнитель событие с этим ``ref`` (запрос в полёте или обещание ``pending``): хост с несколькими
        исполнителями (чаты Telegram) отдаёт событие тому, кто его ждёт, а не всем."""
        return ref in self._waiting or ref in self._requests

    def promised(self) -> Tuple[str, ...]:
        """``event_ref`` обещаний ``pending``, итог которых ещё не пришёл (хост ставит им срок). Запрос, что пережил
        свой срок ожидания под своим ``turn_id`` (поздний итог музыки, обещание поездки), сюда не входит: его итог
        несёт транспорт самого вызова и срок ему ставит транспорт (:func:`transport_timeouts`) - срок хоста для
        реплик (``chats.ChatTurns.tick``) закрыл бы поездку ``timeout`` на второй минуте пути."""
        return tuple(ref for ref, request in self._requests.items()
                     if ref not in self._waiting and ref != request.turn_id)

    def trips(self) -> Tuple[ActionRequest, ...]:
        """Поездки в пути (rob_box_project#5524): вызовы тулов ``knowledge.LATE_SPOKEN_TOOLS``, итог которых ещё не
        пришёл - в окне старта, под обещанием или шагом вереницы; в порядке отправки. Эпоха запроса не важна: «хватит
        говорить» меняет эпоху, а тул едет дальше. Запросы читаются снимком: хост спрашивает и из потока моста команд
        (признак ``Busy.driving`` для валидатора), пока цикл исполнителя их меняет."""
        return tuple(request for request in tuple(self._requests.values()) if request.tool in kn.LATE_SPOKEN_TOOLS)

    def expire(self, ref: str) -> None:
        """Итог обещания не пришёл в срок: поздний результат ``timeout`` (из любого потока), обещание снимается."""
        loop = self._loop
        if loop is None or loop.is_closed():
            return
        loop.call_soon_threadsafe(self._expire, ref)

    def _expire(self, ref: str) -> None:
        request = self._requests.pop(ref, None)
        if request is None:
            return
        event = OwnerEvent(ref, "timeout")
        _tell(self._on_quiet if self._stale_epoch(request, event) else self._on_late, request, event)

    def on_event(self, event: OwnerEvent) -> None:
        """Событие владельца из любого потока (колбэк ROS); сопоставление — в цикле исполнителя."""
        loop = self._loop
        if loop is None or loop.is_closed():
            self._stale(event)
            return
        import asyncio  # noqa: PLC0415

        try:
            running = asyncio.get_running_loop()
        except RuntimeError:
            running = None
        if running is loop:
            self._deliver(event)
        else:
            loop.call_soon_threadsafe(self._deliver, event)

    async def _one(self, request: ActionRequest) -> ActionResult:
        """Вызов тула и его итог. Свой стоп поездки помечает поездки, что застал в пути (:meth:`_mark_trips`): пометка
        живёт, только если стоп отмену подтвердил (``knowledge.STOP_CONFIRMED``). Отказ, срок, обрыв хода - пометки
        этого стопа снимаются: поездка идёт дальше, и её итог скажется как обычно."""
        marks = self._mark_trips(request)
        confirmed = False
        try:
            result = await self._call(request)
            confirmed = result.data.get(kn.NAV_OUTCOME_FIELD) == kn.STOP_CONFIRMED
            return result
        finally:
            if marks and not confirmed:
                self._stopped.difference_update(marks)

    def _mark_trips(self, request: ActionRequest) -> Tuple[str, ...]:
        """Свой стоп (``knowledge.STOP_TOOL``): ref поездок в пути, которых не пометил стоп раньше, - итог поездки,
        которую этот стоп отменит, поздно не говорится (:meth:`_halted`). Помечаются до отправки стопа: итог поездки
        и ответ стопа идут от владельца врозь, и итог поездки может прийти первым. Не стоп - ``()``."""
        if request.tool != kn.STOP_TOOL:
            return ()
        fresh = tuple(ref for ref, trip in self._requests.items()
                      if trip.tool in kn.LATE_SPOKEN_TOOLS and ref not in self._stopped)
        self._stopped.update(fresh)
        return fresh

    async def _call(self, request: ActionRequest) -> ActionResult:
        import asyncio  # noqa: PLC0415

        assert self._loop is not None
        future: "asyncio.Future[OwnerEvent]" = self._loop.create_future()
        self._waiting[request.turn_id] = future
        self._requests[request.turn_id] = request
        survivor = False
        sending: Optional["asyncio.Future[Any]"] = None
        try:
            sending = self._start(request, future)
            event = await asyncio.wait_for(asyncio.shield(future), request.timeout_s)
        except asyncio.CancelledError:
            survivor = survives(request.cls)  # исход начатого непрерываемого дойдёт до _deliver (stale_epoch/on_late)
            if sending is not None and not survivor:
                sending.cancel()
            raise
        except asyncio.TimeoutError:
            if not future.done():
                # музыка заиграет позже срока, поездка едет дольше окна старта: итог - в on_late
                survivor = request.promise or request.cls in kn.LATE_SPOKEN_CLASSES
                return self._overdue(request)
            event = future.result()  # итог лёг в ожидание в такте срока (n809): он - ходу, а не в никуда
            self._log.info(f"⏱ [execute] {request.tool} {request.turn_id}: событие {event.status} - на сроке класса")
        except Exception as exc:  # noqa: BLE001 — запрос не ушёл: честный отказ, а не падение хода
            self._log.warning(f"⚠️ [execute] {request.tool} {request.turn_id}: запрос не отправлен: {exc}")
            return _result(request, OwnerEvent(request.turn_id, "rejected", "error"))
        finally:
            self._waiting.pop(request.turn_id, None)
            if not future.done() and not survivor:
                self._requests.pop(request.turn_id, None)
        if event.status == "pending" and event.event_ref:
            self._requests[event.event_ref] = request
        self._requests.pop(request.turn_id, None)
        event = await _until_end(self, request, event)  # шаг вереницы с озвучкой ждёт её конца (#3868)
        if self._stale_epoch(request, event):  # исход владельца до подмены - вереница засчитает доживший шаг честно
            honest = {kn.STALE_OUTCOME_KEY: _result(request, event).status}
            return _result(request, OwnerEvent(request.turn_id, "cancelled", "stale_epoch", MappingProxyType(honest)))
        return _result(request, event)

    def _overdue(self, request: ActionRequest) -> ActionResult:
        """Срок ожидания вышел, события владельца нет. Окно старта долгого тула (``ActionRequest.promise``,
        rob_box_project#5632) - обещание ``pending``: тул работает, итог придёт поздним исходом; в данных - слова вызова
        (точку называет фраза обещания). Иначе - честный ``timeout``."""
        if request.promise:
            self._log.info(f"⏳ [execute] {request.tool} {request.turn_id}: за окно старта {request.timeout_s:.0f} с "
                           f"итога нет - обещание, итог придёт поздним исходом")
            return _result(request, OwnerEvent(request.turn_id, "pending", None, request.args))
        self._log.warning(f"⏱ [execute] {request.tool} {request.turn_id}: нет события за {request.timeout_s:.0f} с")
        return _result(request, OwnerEvent(request.turn_id, "timeout"))

    def _start(self, request: ActionRequest, future: "asyncio.Future[OwnerEvent]") -> Optional["asyncio.Future[Any]"]:
        """Отправка запроса владельцу. Отправка, что исполняет тул до конца (MCP-вызов v2), идёт ЗАДАЧЕЙ рядом с
        ожиданием события: срок класса (``request.timeout_s``) считается от запроса, а не от конца вызова - иначе он
        не срабатывал бы никогда, а ход обрывал дедлайн (живой прогон 23.10: трек заиграл, робот сказал «повтори»)."""
        import asyncio  # noqa: PLC0415

        sent = self._send(request)
        if not inspect.isawaitable(sent):
            return None
        task = asyncio.ensure_future(sent)
        task.add_done_callback(lambda done: self._sent(done, request, future))
        return task

    def _sent(self, task: "asyncio.Future[Any]", request: ActionRequest, future: "asyncio.Future[OwnerEvent]") -> None:
        """Отправка закончилась: упала - честный отказ вместо вечного ожидания; отменена или вышла - ждём событие."""
        if task.cancelled() or task.exception() is None:
            return
        self._log.warning(f"⚠️ [execute] {request.tool} {request.turn_id}: запрос не отправлен: {task.exception()}")
        if not future.done():
            future.set_result(OwnerEvent(request.turn_id, "rejected", "error"))

    def _deliver(self, event: OwnerEvent) -> None:
        """Событие владельца в цикле исполнителя: ожидание хода, поздний итог (``on_late``) или ``stale_event``.
        Строка лога на входе - всегда: в n809 нельзя было понять, дошёл ли итог до исполнителя вообще."""
        request = self._requests.get(event.ref)
        self._log.info(f"📨 [execute] событие {request.tool if request else '?'} {event.ref} {event.status} "
                       f"{event.reason or '-'} ход_ждёт={event.ref in self._waiting} запрос={request is not None}")
        future = self._waiting.get(event.ref)
        if future is not None and not future.done():
            future.set_result(event)
            return
        if request is None or event.status not in _FINAL:
            self._stale(event)
            return
        self._requests.pop(event.ref, None)
        quiet = self._halted(request, event) or self._stale_epoch(request, event)
        _tell(self._on_quiet if quiet else self._on_late, request, event)

    def _halted(self, request: ActionRequest, event: OwnerEvent) -> bool:
        """Поздний итог поездки, которую остановил стоп этого же агента (``knowledge.STOP_TOOL`` позван, пока она
        шла) и которая кончилась отменой: поздно не говорится - о стопе уже сказал стоп («Останавливаюсь.»), а «Не
        доехал до точки …: движение отменили.» следом - упрёк человеку за его же просьбу (rob_box_project#5524).
        Слежение за человеком, которое кончил стоп, - так же (``knowledge.HALTED_OUTCOMES``, rob_box_project#6036).
        Поездка, что успела доехать до отмены, говорит свой итог как обычно."""
        marked = event.ref in self._stopped
        self._stopped.discard(event.ref)
        if not marked or event.data.get(kn.NAV_OUTCOME_FIELD) not in kn.HALTED_OUTCOMES:
            return False
        self._log.info(f"🛑 [execute] {request.tool} {event.ref}: поездку остановил свой стоп - её итог не говорю")
        return True

    def _stale_epoch(self, request: ActionRequest, event: OwnerEvent) -> bool:
        """Исход запроса прошлой эпохи (перебили стопом, новая сессия): в ход не идёт, только строка лога."""
        current = None if self._epoch is None else self._epoch()
        if current is None or request.epoch >= current:
            return False
        self._log.warning(f"⚠️ [execute] stale_epoch {request.tool} {request.turn_id} epoch={request.epoch} "
                          f"now={current} status={event.status}")
        return True

    def _stale(self, event: OwnerEvent) -> None:
        self._log.warning(f"⚠️ [execute] stale_event ref={event.ref} status={event.status} reason={event.reason}")


def _tell(sink: Optional[OnLate], request: ActionRequest, event: OwnerEvent) -> None:
    """Поздний итог - приёмнику хоста, если он есть: ``on_late`` (итог говорят) или ``on_quiet`` (не говорят: поездку
    остановил свой стоп - о нём сказал стоп; исход прошлой эпохи - слова ушли бы после «стоп»). Итог без слов хост
    пишет в журнал хода: действие-то кончилось, а без этого запись «идёт» стоит в окне, пока ход из него не выпадет,
    хотя снимок хода уже говорит, что робот стоит (rob_box_project#5824). Хост без ``on_quiet`` - как раньше, такой
    итог пропадает. Функция модуля, а не метод: класс исполнителя на пороге бюджета (``class_budget``)."""
    if sink is not None:
        sink(_result(request, event))


def _result(request: ActionRequest, event: OwnerEvent) -> ActionResult:
    known = event.status in kn.ACTION_STATUSES
    status, reason = (event.status, event.reason) if known else ("rejected", "bad_event")
    if status == "done" and not memory.has_evidence(request.tool, event.data):  # успех без доказательства владельца
        status, reason = "rejected", kn.NO_EVIDENCE_REASON
    return ActionResult(
        turn_id=request.turn_id, epoch=request.epoch, agent=request.agent, tool=request.tool, cls=request.cls,
        status=status, reason=reason or None,
        data=MappingProxyType(dict(event.data)),
        event_ref=event.event_ref,
    )


__all__ = ["ActionRequest", "Executor", "OwnerEvent", "deadline_s", "end_wait_s", "full_wait", "promising",
           "transport_timeouts", "wait_s"]
