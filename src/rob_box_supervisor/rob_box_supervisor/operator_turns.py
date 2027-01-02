"""ТАРС на общем движке диалога (ADR-0150 §9.3, решение В7; PR-13 #3708) — единственный путь супервизора.

Оператор говорит с тем же движком, что Личность (:class:`rob_box_dialog.turn.TurnEngine`): своя сессия
``agent="operator"`` со своим окном ходов, грамматика Tier-1 и срез тулов — из ``AgentSpec(operator)``, те же
``Command`` / ``Executor`` / ``phrase_from_result``. Ответ оператору (``/avatar/command_result``: панель шлема, чат) строит
код из хода: слова модели, что звучат по правилу §4.1, и фраза кода об исходе по событию владельца; ``tool_calls`` —
исполненные действия с их исходом, а не имена из ответа модели (пустой ``tool_calls`` у «не вышло» больше невозможен:
отказ без действия не исполнен — фразы о нём нет).

``say`` — действие ``action.speak_aloud``: тул ждёт только начала реплики (``pending`` с ``event_ref=speech_id``), итог
«Озвучил (N с)» приходит позже событием ``SpeechEvent finished`` (:meth:`OperatorHost.on_speech`) и уходит вторым
``command_result`` того же запроса (:attr:`OperatorPorts.on_late`). Сроки обещаний — те же, что у чата
(:class:`rob_box_dialog.chats.ChatTurns`: одна реализация). Путь v1 (``AgentCore``) удалён (#4354 A3).

Модуль без ROS: LLM-цепочку, MCP-тулы и публикации даёт ``supervisor_node``.
"""

from __future__ import annotations

import asyncio
import logging
import re
import threading
import uuid
from dataclasses import dataclass
from typing import Any, Callable, Dict, List, Mapping, Optional, Sequence, Tuple

from rob_box_dialog.address import SOURCE_OPERATOR, Addressed
from rob_box_dialog.chats import ChatTurns
from rob_box_dialog.respond import ActionResult, phrase_from_result

_LOG = logging.getLogger(__name__)
#: Агент ТАРС в ``knowledge.AGENTS``.
OPERATOR = "operator"
#: Строка лога хода ТАРС v2.
LOG_MARK = "🛰 [tars-v2]"
#: ``summary`` хода без слов (Tier-1 стоп, громкость без фразы): пусто — в шлем не звучит, консоль и чат молчат.
NO_REPLY = ""
#: Сколько поток ROS ждёт ход сверх его потолка (``TURN_CEILING_S``, В31): потолок хода ставит сам движок.
RUN_SLACK_S = 10.0
#: Транспорты команды ТАРС (``/avatar/command.source``), чья реплика для движка - реплика оператора
#: (``address.SOURCE_OPERATOR``): шлем и консоль площадки шлют ``quest``. Telegram остаётся Telegram.
OPERATOR_TRANSPORTS: Tuple[str, ...] = ("quest", "")
#: Поздний итог действия: ``(request_id команды, результат, фраза кода)``.
OnLate = Callable[[str, ActionResult, str], None]


@dataclass(frozen=True)
class OperatorReply:
    """Итог хода ТАРС для ``/avatar/command_result``: ``ok`` — ход дошёл до конца, ``summary`` — что сказано,
    ``tool_calls`` — исполненные действия ``{name, status, reason}``."""

    ok: bool
    summary: str
    tool_calls: Tuple[Dict[str, Any], ...]


#: Поля данных тула, что уходят оператору в ``command_result.tool_calls`` сверх имени, статуса и причины: черновик
#: задания личности для экрана ТАРС 2 (#5917, ``personality_task``: ``task`` до 3000 знаков, ``chars``, ``outcome``,
#: ``question``, ``summary``, ``amend``). Только эти ключи этих тулов: параметры и данные остальных на шлем не идут.
TOOL_CALL_DATA: Mapping[str, Tuple[str, ...]] = {
    "personality_task": ("task", "chars", "outcome", "question", "summary", "amend"),
}


def address_source(transport: str) -> str:
    """Источник реплики для движка по транспорту команды ТАРС (#5917, живой сеанс владельца 16.12.2026 07:50Z).

    Шлем шлёт ``source=quest``, а ответ на вопрос тула («да, отправляй» на «Отправляю личности задание …?») движок
    принимает только от голоса с вейком, Telegram и оператора (``tool_ask.ANSWER_SOURCES``). С ``quest`` ответ уходил
    модели, модель звала тул с ``confirm``, ядро его снимало - и ТАРС спрашивал снова: владелец шесть раз сказал
    «да, отправляй», задание не ушло. Шлем и консоль - это оператор.
    """
    return SOURCE_OPERATOR if (transport or "") in OPERATOR_TRANSPORTS else transport


#: Первое слово команды и знаки после него: «тарс, мы наедине» → («тарс», «мы наедине»).
_LEADING_WORD = re.compile(r"^\s*([\w-]+)[\s,.:;!?—–-]*")


def without_wake(text: str, wake_words: Sequence[str]) -> str:
    """Текстовая команда ТАРС без ведущего слова вызова (#5972, проверка после выкатки №17, 16.12.2026 11:35Z):
    фразы шлема его срезает stt_node (``core.operator_wake``), а текст с консоли и пробы шёл в ход как есть -
    «тарс, мы наедине» не узнавал Tier-1 (фраза целиком: «тарс» в ней лишнее слово) и уходил модели. Срезается
    только слово в начале; голое «тарс» - текст как был (пустой команды нет), «тарс» в середине фразы - смысл."""
    match = _LEADING_WORD.match(text or "")
    words = {word.lower().replace("ё", "е") for word in wake_words}
    if match is None or match.group(1).lower().replace("ё", "е") not in words:
        return text
    return text[match.end():].strip() or text


def tool_call(result: ActionResult) -> Dict[str, Any]:
    call: Dict[str, Any] = {"name": result.tool, "status": result.status, "reason": result.reason or ""}
    data = result.data or {}
    for key in TOOL_CALL_DATA.get(result.tool, ()):
        if key == "amend" and not isinstance(data.get(key), bool):
            continue
        if data.get(key) is not None:
            call[key] = data[key]
    return call


def reply_of(status: str, said: Sequence[str], results: Sequence[ActionResult]) -> OperatorReply:
    """Итог хода из хода, а не из слов модели: ``status`` агрегата хода, сказанное (модель и код), исходы действий."""
    text = " ".join(t.strip() for t in said if t and t.strip())
    return OperatorReply(status == "finished", text or NO_REPLY, tuple(tool_call(r) for r in results))


class OperatorPorts:
    """Порты хода ТАРС: LLM, исполнение и отмена речи — общие порты v2 (``base``); реплика — текст ответа оператору
    (голос в шлем публикует супервизор по источнику команды). Лицо и кольцо робота стадии ТАРС не трогают: оператор
    говорит не с роботом вслух; выступления у ТАРС нет."""

    def __init__(self, base: Any, log: Callable[[str], None] = _LOG.info) -> None:
        self._base = base
        self._log = log
        self.request_id = ""
        self._said: List[str] = []
        self._results: List[ActionResult] = []
        self._owners: Dict[str, str] = {}  # turn_id запроса обещания -> request_id команды оператора
        self.on_late: Optional[OnLate] = None

    def begin(self, request_id: str) -> None:
        self.request_id, self._said, self._results = request_id, [], []

    def reply(self, status: str) -> OperatorReply:
        return reply_of(status, self._said, self._results)

    def ask(self, messages: Sequence[Any], tools: Sequence[Any], timeout_s: float) -> Any:
        return self._base.ask(messages, tools, timeout_s)

    async def execute(self, actions: Sequence[Any], snapshot: Any, turn_id: str) -> List[ActionResult]:
        results = await self._base.execute(actions, snapshot, turn_id)
        self._results.extend(results)
        self._owners.update({r.turn_id: self.request_id for r in results if r.status == "pending"})
        return results

    def late(self, result: ActionResult) -> None:
        """Поздний итог (``Executor.on_late``): фраза кода по событию владельца — оператору тем же запросом."""
        said = phrase_from_result(result)
        request_id = self._owners.pop(result.turn_id, "")
        self._log(f"{LOG_MARK} итог {result.tool} {result.status} {result.reason or '-'} request={request_id or '-'}")
        if self.on_late is not None:
            self.on_late(request_id, result, said.text if said is not None else "")

    def say(self, turn_id: str, epoch: int, text: str, voice: Optional[str] = None,
            emotion: Optional[str] = None) -> str:
        self._said.append(text)
        return uuid.uuid4().hex

    def stage(self, turn_id: str, epoch: int, stage: str, status: str, reason: str = "", cls: Optional[str] = None,
              llm_calls: int = 0, provider: str = "", source: str = "") -> None:
        if status != "started":
            self._log(f"{LOG_MARK} turn={turn_id} stage={stage} status={status} reason={reason or '-'} "
                      f"llm_calls={llm_calls} provider={provider or '-'}")

    def cancel_speech(self, epoch: int, reason: str, boundary: str = "as_requested") -> None:
        self._base.cancel_speech(epoch, reason, boundary)

    def stop_perform(self, how: str) -> bool:
        return False

    def perform(self, turn_id: str, epoch: int, perf: Any, edit: bool) -> None:
        """Выступлений у ТАРС нет: сегменты звучат репликами хода."""
        return None

    def intent(self, turn_id: str, epoch: int, kind: str) -> None:
        self._base.intent(turn_id, epoch, kind)


def wire_late(base: Any, engine: Any, ports: OperatorPorts) -> None:
    """Поздние итоги действий ТАРС - и журналу его хода, а не только оператору (#5824).

    ``say`` отвечает обещанием (``pending``), «Озвучил (N с)» приходит поздним итогом и уходил оператору вторым
    ``command_result`` (:meth:`OperatorPorts.late`), а запись хода оставалась ``pending``: в журнале супервизора
    03.11.2026 строка ``[ответ действием: say — идёт]`` стоит в окне каждого следующего хода. Теперь поздний итог
    сначала заменяет запись в окне (``TurnLog.late``, как у Личности - ``dialog_node.late_outcome``), потом идёт
    оператору. Итог, о котором не говорят (исход прошлой эпохи, поездку остановил свой стоп, ``V2Ports.on_quiet``,
    ядро 0.7.71), - только журналу. Функция модуля: её зовёт ``build_host`` после сборки движка."""
    from rob_box_dialog.turn import note_late  # noqa: PLC0415

    def journal(result: ActionResult) -> None:
        note_late(engine, result)  # журнал хода и событие итога в ленту (ядро 0.7.81, #5895)

    def late(result: ActionResult) -> None:
        journal(result)
        ports.late(result)

    base.on_late = late
    base.on_quiet = journal


class OperatorHost:
    """Ходы ТАРС по очереди в своём asyncio-цикле (поток): обещания ``say`` ждут ``SpeechEvent`` и после команды."""

    def __init__(self, engine: Any, ports: OperatorPorts, executor: Any, log: Callable[[str], None] = _LOG.info,
                 loop: Optional[asyncio.AbstractEventLoop] = None, wake_words: Sequence[str] = ()) -> None:
        self.engine = engine
        self._wake_words = tuple(wake_words)  # слова вызова ТАРС (профиль ``wake_operator``) - :func:`without_wake`
        self.ports = ports
        self._log = log
        self._promises = ChatTurns(lambda _channel: engine, (), log)  # только сроки и итоги обещаний речи
        self._promises.adopt(executor)
        self._loop = loop or asyncio.new_event_loop()
        self._lock: Optional[asyncio.Lock] = None
        self._thread = threading.Thread(target=self._loop.run_forever, name="tars_v2_loop", daemon=True)
        self._thread.start()

    def run(self, request_id: str, text: str, source: str, timeout_s: float) -> OperatorReply:
        """Один ход оператора до конца (блокирует вызывающий поток ROS не дольше ``timeout_s``)."""
        future = asyncio.run_coroutine_threadsafe(self._turn(request_id, text, source), self._loop)
        return future.result(timeout_s)

    async def _turn(self, request_id: str, text: str, source: str) -> OperatorReply:
        self._lock = self._lock or asyncio.Lock()
        async with self._lock:
            self.ports.begin(request_id)
            agg = await self.engine.run(Addressed(text=without_wake(text, self._wake_words),
                                                  source=address_source(source)))
            reply = self.ports.reply(agg.status)
            self._log(f"{LOG_MARK} request={request_id} status={agg.status} latency_ms={agg.latency_ms} "
                      f"llm_calls={agg.llm_calls} tools={[c['name'] for c in reply.tool_calls]}")
            return reply

    def run_payload(self, payload: Mapping[str, Any]) -> Dict[str, Any]:
        """Ход команды ``/avatar/command`` в форме v1-пути супервизора (``{ok, summary, tool_calls, …}``): отказ —
        честный ``ok=false`` с кодом, а не исключение в колбэке ROS."""
        from rob_box_dialog import knowledge as kn  # noqa: PLC0415

        text = str(payload.get("text", "") or "").strip()
        meta = {"source": str(payload.get("source", "") or ""), "client_id": str(payload.get("client_id", "") or "")}
        if not text:
            return {"ok": False, "summary": "empty_input", "tool_calls": [], **meta}
        try:
            reply = self.run(str(payload.get("request_id", "") or ""), text, meta["source"],
                             kn.TURN_CEILING_S + RUN_SLACK_S)
        except Exception as exc:  # noqa: BLE001 — упавший ход не роняет супервизор, но громко
            self._log(f"{LOG_MARK} ход упал: {type(exc).__name__}: {exc}")
            return {"ok": False, "summary": f"llm_error: {type(exc).__name__}", "tool_calls": [], "error": str(exc),
                    **meta}
        return {"ok": reply.ok, "summary": reply.summary, "tool_calls": list(reply.tool_calls), **meta}

    def on_speech(self, event: Any) -> bool:
        """``SpeechEvent`` реплики агента ``operator``: итог ``say`` тому обещанию, что его ждёт."""
        return self._promises.on_speech(event)

    def tick(self) -> None:
        self._promises.tick()

    def shutdown(self) -> None:
        self._loop.call_soon_threadsafe(self._loop.stop)
        self._thread.join(timeout=5.0)


def build_operator_llm(node: Any) -> Any:
    """LLM грипа: та же цепочка, что у ТАРС (``build_llm_chain``).

    Метод сняли в #2291, а грип продолжал его звать — AttributeError
    валил ноду на первом grip (issue #4763, 17.11.2026).
    Функция модуля, не метод ``AvatarSupervisor``: класс уже на потолке
    WMC (ADR-0145). Провайдера не выдумываем. Любой сбой — ``None``,
    вызывающий код говорит дословно, нода жива (ADR-0148).
    """
    try:
        return _build_operator_llm(node)
    except Exception as exc:  # noqa: BLE001 — нет LLM не валит ноду
        node._log.warning(f"build_operator_llm: failed ({type(exc).__name__}: {exc})")
        return None


def _build_operator_llm(node: Any) -> Any:
    """Собрать цепочку или бросить. Снаружи ловит :func:`build_operator_llm`."""
    from rob_box_dialog.knowledge import COMMAND_PROVIDERS_DEFAULT  # noqa: PLC0415
    from rob_box_harness.core.assembly import AgentSpec, build_llm_chain  # noqa: PLC0415

    chain = node._parse_provider_chain(node._param_str("llm_providers", COMMAND_PROVIDERS_DEFAULT))
    spec = AgentSpec(
        name=OPERATOR,
        provider_chain=chain,
        settings=node._build_operator_llm_settings(),
    )
    return build_llm_chain(spec)


def build_host(node: Any) -> Tuple[Any, Any]:
    """ТАРС v2 у супервизора — та же дорога, что у ``dialog_node``: цепочка ``build_llm_chain`` в режиме команд моста
    (валидатор знает агента ``operator``), MCP-тулы оператора, ``V2Ports`` с исполнителем. ``(хост, None)``; сбой
    сборки — ``(None, None)`` (``agent_unavailable``, а не падение ноды)."""
    import time  # noqa: PLC0415

    from rob_box_dialog import knowledge as kn  # noqa: PLC0415
    from rob_box_dialog.session import Session  # noqa: PLC0415
    from rob_box_dialog.turn import TurnEngine  # noqa: PLC0415
    from rob_box_dialog_msgs.msg import Intent, SpeechEvent  # noqa: PLC0415
    from rob_box_dialog.prompts import operator_rules  # noqa: PLC0415
    from rob_box_harness.core.assembly import AgentSpec, build_llm_chain  # noqa: PLC0415
    from rob_box_voice import robot_profile  # noqa: PLC0415
    from rob_box_dialog_host import command_bridge  # noqa: PLC0415
    from rob_box_dialog_host.dialog_v2_ports import CallCounter, V2Ports, counted_wrapper  # noqa: PLC0415
    from rob_box_dialog_host.now_section import now_section  # noqa: PLC0415

    from rob_box_supervisor.operator_prompt import operator_prompt  # noqa: PLC0415
    from rob_box_voice.core import mind_feed  # noqa: PLC0415
    from std_msgs.msg import String  # noqa: PLC0415

    tools = node._build_operator_tools()
    if tools is None:
        return (None, None)
    log = node.get_logger().info
    chain = node._parse_provider_chain(node._param_str("llm_providers", kn.COMMAND_PROVIDERS_DEFAULT))
    counter = CallCounter()
    # Профиль робота (ADR-0167 Ш1б), как у dialog_node: таблица вейков личности - ей грамматика Tier-1 ТАРС снимает
    # «Робот, …» с команды оператора; персона оператора - кто ТАРС (Ш1б-4); владельцы тулов - срез сессии, мост и
    # раздел инструментов промпта (Ш1в). Нет профиля - ТАРС не поднимается (``_safe_build`` пишет причину).
    profile = robot_profile.load()
    log(robot_profile.tool_catalog_line())  # каталог тулов продукта (#4932 шаг 3), как у dialog_node
    bridge = command_bridge.wrapper_for(log=log, agent=OPERATOR, owners=profile.owners)
    spec = AgentSpec(name=OPERATOR, provider_chain=chain, settings=node._build_operator_llm_settings(),
                     wrap_provider=counted_wrapper(bridge, counter))
    session = Session(OPERATOR, clock=time.time, wake_words=profile.wake_personality, owners=profile.owners)
    # «стой» оператора (Tier-1) гасит и движение: интент ``stop_motion`` владельцу движения (command_node)
    intent_pub = node.create_publisher(Intent, "/dialog/intent", 10)
    base = V2Ports(node, build_llm_chain(spec), counter, tools, agent=OPERATOR, intent_pub=intent_pub, log=log,
                   epoch=lambda: session.snapshot.epoch)
    ports = OperatorPorts(base, log)
    node._operator_journal = node._build_operator_journal()
    # #5895: лента «что в голове у робота» - ходы ТАРС тем же форматом, что у личности
    mind_pub = node.create_publisher(String, mind_feed.TOPIC, 10)
    mind = mind_feed.MindFeed(lambda message: mind_pub.publish(String(data=message)), OPERATOR,
                              log=node.get_logger().warning)
    # #5895 часть 2: что делает Личность сейчас — доска задач её хода (``/dialog/tasks``), раздел ``robot_tasks``
    # снимка хода ТАРС (ядро 0.7.82): «тарс, какие задачи» - по нему, а не «списка задач нет». Подписка - со старта
    # ноды (:func:`watch_robot_tasks`), здесь она уже есть.
    robot_tasks = watch_robot_tasks(node)
    engine = TurnEngine(session, ports,
                        system_prompt=operator_prompt(operator_rules(profile.operator_persona), owners=profile.owners),
                        log=node.get_logger(),
                        sections=lambda _snap, text: {**now_section(text), "operator_journal": node._render_journal_context(),
                                                       "robot_tasks": robot_tasks.section()},
                        events=mind)
    wire_late(base, engine, ports)  # поздний итог - журналу хода и оператору (#5824)
    alone_feed = wire_alone_mode(node, session)  # «наедине» (#5972): тема режима для stt_node и мостика
    host = OperatorHost(engine, ports, base.executor, log, wake_words=profile.wake_operator)
    ports.on_late = lambda rid, result, text: node._publish_command_result(
        rid or uuid.uuid4().hex, {"ok": result.status == "done", "summary": text, "tool_calls": [tool_call(result)]})
    node.create_subscription(SpeechEvent, "/voice/speech/event",
                             lambda msg: msg.agent == OPERATOR and host.on_speech(msg), 10)
    node.create_timer(5.0, host.tick)
    node.create_timer(5.0, alone_feed.update)  # срок режима вышел сам - тема «выключен» (expire хост не зовёт)
    log(f"{LOG_MARK} ТАРС на общем движке: providers={chain} prompt=operator_persona профиля {profile.root}")
    return (host, None)


def wire_alone_mode(node: Any, session: Any) -> Any:
    """Тема режима «наедине» ТАРС (#5972, ``alone_feed.TARS_TOPIC``, защёлкнутая): издатель по кадру сессии ТАРС.
    Сразу - «выключен»: после перезапуска супервизора stt_node не держит прежний «включён»."""
    from std_msgs.msg import String  # noqa: PLC0415

    from rob_box_voice.core import alone_feed  # noqa: PLC0415

    publisher = node.create_publisher(String, alone_feed.TARS_TOPIC, alone_feed.latched_qos())
    return alone_feed.follow(session, alone_feed.to_topic(publisher, String))


def watch_robot_tasks(node: Any) -> Any:
    """Доска задач Личности (``/dialog/tasks``, защёлкнутая) для раздела ``robot_tasks`` хода ТАРС; одна на ноду.

    Подписка - при старте ноды (``AvatarSupervisor.__init__``), не при сборке ТАРС: сборка идёт на первой команде, и та же
    команда сразу становится ходом, а защёлкнутое сообщение доходит до подписчика не мгновенно. Проба на роботе
    16.12.2026 00:40Z (rob_box_project#5917): первая команда после старта супервизора «тарс, какие задачи у личности?»
    - «Раздел с задачами в этом ходе не пришёл», повтор через минуту - «Задач у личности нет»."""
    latest = getattr(node, "_robot_tasks", None)
    if latest is not None:
        return latest
    from rob_box_voice.core import task_board  # noqa: PLC0415
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: PLC0415
    from std_msgs.msg import String  # noqa: PLC0415

    latest = task_board.Latest()
    # история по умолчанию - KEEP_LAST (глубина задана): та же защёлка, что у издателя доски
    latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, task_board.TOPIC, latest.on_message, latched)
    node._robot_tasks = latest
    return latest


def agent_path(node: Any) -> Tuple[Callable[[], Tuple[Any, Any]], Callable[[Any, Mapping[str, Any]], Any]]:
    """Сборка и ход агента ТАРС на общем движке: ``(сборка хоста, ход хоста)``."""
    return (lambda: _safe_build(node)), (lambda host, payload: host.run_payload(payload))


def _safe_build(node: Any) -> Tuple[Any, Any]:
    try:
        return build_host(node)
    except Exception as exc:  # noqa: BLE001 — нет движка: agent_unavailable в ответе, нода живёт (ADR-0018)
        node.get_logger().warning(f"{LOG_MARK} сборка ТАРС v2 не удалась: {type(exc).__name__}: {exc}")
        return (None, None)


__all__ = ["LOG_MARK", "NO_REPLY", "OPERATOR", "OperatorHost", "OperatorPorts", "OperatorReply", "agent_path",
           "build_host", "reply_of", "tool_call", "watch_robot_tasks", "wire_alone_mode", "without_wake"]
