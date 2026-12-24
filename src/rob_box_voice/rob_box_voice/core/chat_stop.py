"""Стоп чата и чужой стоп движения — сторона ROS-хоста диалога (#4243, #7002, #3868; ADR-0165 §6, §9.3).

Чат начинает на роботе дела, которые живут дольше своего хода: вереница ездит по точкам, озвучка ждёт динамиков.
Поэтому «стоп» снимает не только ходы:

* кнопка чата (``/dialog/chat/stop``, :func:`on_chat_stop`) — ходы чата в работе и в очереди, его озвучки
  ``say_aloud``, его вереницы и движение робота, если повёл его этот чат;
* ясный стоп словами (:func:`interrupt_chat`) — ходы и озвучки; вереницы чата и движение гасит сам ход стопа (Tier-1);
* движение остановили не отсюда — «Робот, стой» голосом, «СТОП» с мостика, стоп другого чата, ТАРС: все они публикуют
  ``stop_motion`` в ``/dialog/intent`` (:func:`on_motion_stop`). Колёса одни на все разговоры, поэтому гаснут вереницы,
  чей следующий шаг поехал бы дальше, — у каждого чата и у Личности. Ходы и речь чужой стоп не трогает.
"""

from __future__ import annotations

import uuid
from contextlib import contextmanager
from typing import Any, Dict, Iterator, NamedTuple, Optional, Set, Tuple

from rob_box_core import speech_client
from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog.chats import LOG_MARK, channel_ref, chat_of, step_label, step_outcome
from rob_box_dialog.interrupt import on_interrupt
from rob_box_dialog.turn import cut_chains
from rob_box_dialog_host.command_intent import command_from_intent
from rob_box_dialog_host.command_parser import IntentType
from rob_box_voice.core import chat_reply


class TurnSteps:
    """Что успели начать открытые ходы чатов — по подписям шагов, которые ход шлёт в индикатор.

    Подпись шага тула значит, что действие уже отдано владельцу и отменить его нельзя (:meth:`acted`); подписи стадий
    самого хода («Думаю…», «Делаю…») об этом не говорят. Поездка — другое дело: от «Еду…» до её итога робота везёт
    этот ход (:meth:`moving`), и ``stop_motion`` её остановит. Отметки живут, пока ход открыт: вереница шлёт подписи
    и после него, но её гасит ``ChatTurns.cut_chains``.

    Ключ — чат и ссылка на сообщение человека; у реплик без ссылки она пустая и общая, поэтому ходы считаются.
    Пишет только цикл ноды, поток ROS читает.
    """

    def __init__(self) -> None:
        self._stages = {phrases.text(f"chat.progress.{stage}") for stage in kn.CHAT_PROGRESS_STAGES}
        self._going = {step_label(tool) for tool in kn.MOTION_TOOLS}
        self._gone = {step_outcome(tool, status) for tool in kn.MOTION_TOOLS for status in ("done", "failed")}
        self._open: Dict[Tuple[str, str], int] = {}
        self._acted: Set[Tuple[str, str]] = set()
        self._moving: Set[Tuple[str, str]] = set()

    @contextmanager
    def turn(self, channel: str, ref: str) -> Iterator[None]:
        """Ход открыт, пока исполняется тело ``with``."""
        key = (channel, ref)
        self._open[key] = self._open.get(key, 0) + 1
        try:
            yield
        finally:
            self._open[key] -= 1
            if not self._open[key]:
                del self._open[key]
                self._acted.discard(key)
                self._moving.discard(key)

    def note(self, channel: str, ref: str, label: str) -> None:
        """Ход (или его вереница) показал в индикаторе подпись ``label``."""
        key = (channel, ref)
        if key not in self._open or label in self._stages:
            return
        if label in self._going:
            self._moving.add(key)
            return
        if label in self._gone:
            self._moving.discard(key)
        self._acted.add(key)

    def acted(self, channel: str, ref: str) -> bool:
        """Ход начал действие, которое стоп уже не отменит."""
        return (channel, ref) in self._acted

    def moving(self, channel: str, ref: str) -> bool:
        """Ход везёт робота прямо сейчас."""
        return (channel, ref) in self._moving


class Stopped(NamedTuple):
    """Что снял стоп чата. Ни одного хода — ложь: останавливать было нечего."""

    turns: int = 0
    #: Среди снятых ходов был тот, что как раз вёз робота.
    moving: bool = False

    def __bool__(self) -> bool:
        return self.turns > 0


def stop_chat_turns(node: Any, chat_id: int) -> Stopped:
    """Отменить идущий и ждущие ходы чата и сказать об этом фразой кода; ходов нет — молчим.

    Отмена задачи хода — тот же путь, что у перебивания голосом: движок закрывает ход как ``cancelled``. Действие,
    уже отданное владельцу, отменить нельзя; если ход успел его начать, фраза говорит об этом прямо. Поездка не в
    счёт: её остановит ``stop_motion``.
    """
    running = node._chat_turns.take(chat_id)
    if not running:
        return Stopped()
    channel = channel_ref(chat_id)
    steps = node._chat_send.steps
    refs = [ref for ref, _future in running]
    acted = any(steps.acted(channel, ref) for ref in refs)
    moving = any(steps.moving(channel, ref) for ref in refs)
    # Сначала снять очередь с хвоста, последним — ход, держащий замок чата. Между двумя cancel()
    # цикл asyncio может отработать отмену: отпусти замок первым — следующий ход уже уйдёт к модели.
    for _ref, future in reversed(running):
        future.cancel()
    said = chat_reply.STOPPED_AFTER_ACTION_TEXT if acted else chat_reply.STOPPED_TEXT
    node._chat_send(channel, said, refs[0] or uuid.uuid4().hex, kind=chat_reply.STOPPED_KIND)
    node.get_logger().info(
        f"{LOG_MARK} {channel} стоп: отменено ходов {len(running)}, действие начато: {acted}, вёл робота: {moving}"
    )
    return Stopped(len(running), moving)


def hush_chat(node: Any, chat_id: int, reason: str) -> int:
    """Снять у владельца речи озвучки ``say_aloud`` этого чата: и звучащую, и ту, что ждёт динамиков.

    Обрываем сразу: границ, по которым её можно резать, у озвучки нет, и по запрошенным она дозвучала бы до конца.
    Звать до отмены ходов: после неё исполнитель чата своего запроса уже не помнит (``ChatTurns.aloud``).
    """
    refs = node._chats.aloud(chat_id)
    for ref in refs:
        speech_client.cancel(
            node, agent=kn.TEXT_CHANNEL_AGENT, speech_id=ref, reason=f"{reason}:{chat_id}", boundary="now"
        )
    return len(refs)


def halt(node: Any, why: str, chat_id: Optional[int] = None, moving: bool = False) -> None:
    """Погасить вереницы и остановить колёса; зовётся в цикле движков.

    С ``chat_id`` стоп нажат в этом чате: гаснут все его вереницы. Без него движение остановил кто-то другой: гаснут
    вереницы с движением у всех чатов и у Личности. ``moving`` — снятый ход чата вёз робота.

    Идущий шаг погашенной вереницы доживает у владельца движения, его кончает ``stop_motion``. При чужом стопе такое
    сообщение уже было, но владелец мог получить его раньше, чем вереница погасла здесь, и та успела начать следующую
    поездку, — поэтому после гашения оно уходит ещё раз. Своё сообщение вернётся в :func:`on_motion_stop`: гасить
    будет уже нечего, и на этом круг кончится.
    """
    cut = node._chats.cut_chains(why, chat_id)
    if chat_id is None:
        cut += cut_chains(node._engine, why)
    if cut or moving:
        node._ports.intent("", node._session.snapshot.epoch, "stop_motion")
        node.get_logger().info(f"🛑 [halt] {why}: погашено верениц {cut}, движение остановлено")


def on_chat_stop(node: Any, msg: Any) -> None:
    """Кнопка «стоп» чата (#4243): под индикатором хода и под маршрутом, который едет. Останавливать нечего —
    молчим: человек и так видит ответ."""
    chat_id = chat_of(str(getattr(msg, "data", "") or ""))
    if chat_id is None:
        return
    hushed = hush_chat(node, chat_id, "chat_stop")
    stopped = stop_chat_turns(node, chat_id)
    node.get_logger().info(
        f"{LOG_MARK} {channel_ref(chat_id)} кнопка «стоп»: ходов {stopped.turns}, озвучек {hushed}"
    )
    why = f"«стоп» в чате {channel_ref(chat_id)}"
    node._loop.call_soon_threadsafe(halt, node, why, chat_id, stopped.moving)


def interrupt_chat(node: Any, chat_id: int, text: str) -> None:
    """«Стоп» словами в чате (#7002) перебивает ходы этого чата до постановки хода стопа — как голосом у Личности.

    Ходы одного чата идут по очереди. Без перебивания «стоп», написанный, пока чат думает или ждёт действия, сам ждал
    конца того хода, и робот всё это время ехал. Что считать ясным стопом, решает то же правило, что у голоса
    (``interrupt.on_interrupt``); спорный стоп («спой песню про стоп») и обычная реплика ход не рвут. Снимок — сессии
    Личности: движок чата живёт в цикле ноды, создавать его отсюда (поток ROS) нельзя, а вейки и музыка робота общие.
    """
    if on_interrupt(text, node._session.snapshot, node._wake).interrupts:
        hush_chat(node, chat_id, "chat_stop_words")
        stop_chat_turns(node, chat_id)


def on_motion_stop(node: Any, msg: Any) -> None:
    """``stop_motion`` в ``/dialog/intent`` от кого угодно, в том числе от своего хода стопа (#3868)."""
    command = command_from_intent(msg)
    if command is not None and command.intent is IntentType.STOP:
        node._loop.call_soon_threadsafe(halt, node, "движение остановлено")
