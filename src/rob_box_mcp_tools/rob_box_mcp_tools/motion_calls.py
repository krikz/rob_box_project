"""Когда начатый тул движения обязан кончиться: «стой» и новая команда кончают вызов целиком, а не цель (#7025).

``motion_owner`` решает, кому можно начать движение; этот модуль - когда начатое движение кончено.

Разбор 23.12.2026: «стой» снимал то, что едет прямо сейчас, - цели Nav2, поворот, шаг, контроллер. А тул живёт дольше
своей цели: ``find_person`` доехал до места, смотрит 2,5 с, поворачивается, смотрит ещё - и едет к следующему. «Стой» в
такой миг снимать было нечего, поиск слал следующую цель, и робот снова ехал. С новой командой хуже: «езжай в холл» во
время осмотра уходила в Nav2, а через 2-3 с старый поиск вытеснял её своей целью - молча.

Правила:

* **«Стой»** (``/dialog/intent`` с ``stop_motion``, тул ``stop_navigation``) кончает все идущие вызовы: исход
  ``canceled``, новых целей вызов не шлёт, идущая цель снимается сразу, цель в полёте - как только Nav2 её примет.
* **Новая команда** кончает вызовы, начатые раньше неё, в тот миг, когда сама берёт руль (:meth:`MotionCalls.claim` -
  прямо перед своей целью): исход ``preempted``, о нём ядро молчит. Команда, которая до цели не дошла (точки нет, руль
  занят), чужую поездку не трогает.
* Старый вызов руль у нового не отбирает: перед целью он видит, что кончен, и получает отказ.

Прежнюю поездку Nav2 меняет на новую сам, без остановки. Поворот и шаг (``behavior_server``) - нет: другое действие
пошло бы рядом с ними, и робота вели бы двое, поэтому их цель новая команда снимает сама (``nav2_replaces``).

Модуль без ROS: типы и подписка - в :func:`attach`. Вызов узнаёт сам себя по :data:`_CURRENT`: тул исполняется в потоке
своего запроса. Тул, запущенный мимо ``mcp_server`` (тест, прямой вызов), учёта не имеет и работает как раньше.
"""

from __future__ import annotations

import logging
import threading
from contextlib import contextmanager
from contextvars import ContextVar
from typing import Any, Callable, Iterable, Iterator, List, Optional, Tuple

from rob_box_dialog import knowledge as kn

from .core.action_outcome import (
    NAV_CANCELED,
    NAV_GOAL_STALLED,
    NAV_LOCALIZATION_GUARD,
    NAV_PREEMPTED,
    nav_data,
    nav_outcome,
)

_LOG = logging.getLogger(__name__)

#: Решённые диалогом команды (ADR-0150); отсюда нужен только ``stop_motion``. Цели Nav2 по нему снимает
#: ``command_node``.
INTENT_TOPIC = "/dialog/intent"
#: Поле данных: чем кончился бы остановленный вызов без «стой» (вид исхода, а его нет - текст ошибки).
STOPPED_FROM_FIELD = "stopped_from"
#: Чем доказано вытеснение (поле ``preempted_by``): целью или вызовом тула этого же процесса.
PREEMPTED_BY_TOOL = "tool_goal"
#: Исходы, которые «стой» не переименовывает: уже «отменено», уже вытеснен - или цель снял сторож, и причина важнее.
_KEPT_AFTER_STOP: Tuple[str, ...] = (NAV_CANCELED, NAV_PREEMPTED, NAV_LOCALIZATION_GUARD, NAV_GOAL_STALLED)
#: Поле «прервано препятствием» (``nav_behaviors._blocked``): быстро снятый поворот на него похож, а ядро по этому полю
#: сказало бы «тесно» вместо «остановился».
_BLOCKED_FIELD = "blocked"


class MotionCall:
    """Один идущий вызов тула движения. Сравнение - по тождеству: два одинаковых вызова - разные."""

    __slots__ = ("tool", "ended", "cancel", "nav2_replaces")

    def __init__(self, tool: str) -> None:
        self.tool = tool
        #: Чем вызов кончили снаружи: ``canceled`` («стой»), ``preempted`` (новая команда); ``None`` - идёт.
        self.ended: Optional[str] = None
        #: Отмена цели, которую вызов ждёт сейчас; ``None`` - цели нет.
        self.cancel: Optional[Callable[[], Any]] = None
        #: Цель новой поездки сменит эту сама (``NavigateToPose``); поворот и шаг - нет.
        self.nav2_replaces = False


#: Вызов, внутри которого исполняется этот поток.
_CURRENT: ContextVar[Optional[MotionCall]] = ContextVar("rob_box_motion_call", default=None)


def _request_cancel(cancels: Iterable[Callable[[], Any]]) -> None:
    """Попросить снять цели; сбой отмены не мешает ни «стой», ни новой команде - цель снимет и ``command_node``."""
    for cancel in cancels:
        try:
            cancel()
        except Exception as exc:  # noqa: BLE001 - отмена вторична, вызов уже кончен
            _LOG.warning("#7025 отмена цели кончившегося вызова не ушла: %s", exc)


class MotionCalls:
    """Учёт идущих вызовов тулов движения, в порядке начала.

    Потокобезопасен: запросы ``/mcp/execute`` исполняются в потоках ``MultiThreadedExecutor``, «стой» приходит в своём.
    Отмена целей зовётся вне замка.
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._calls: List[MotionCall] = []

    @contextmanager
    def running(self, tool: str) -> Iterator[MotionCall]:
        """Вызов тула от начала до конца: он на учёте и виден своему потоку."""
        call = MotionCall(tool)
        with self._lock:
            self._calls.append(call)
        token = _CURRENT.set(call)
        try:
            yield call
        finally:
            _CURRENT.reset(token)
            with self._lock:
                self._calls.remove(call)

    def ended(self) -> Optional[str]:
        """Чем кончен вызов этого потока; ``None`` - идёт (или учёта нет: тест, прямой вызов тула)."""
        call = _CURRENT.get()
        return None if call is None else call.ended

    def claim(self) -> Optional[str]:
        """Взять руль перед своей целью. ``None`` - можно слать цель; иначе - чем вызов уже кончен, цель не слать.

        Вызовы, начатые раньше, с этого мига вытеснены: следующую цель они не отправят.
        """
        call = _CURRENT.get()
        if call is None:
            return None
        cancels: List[Callable[[], Any]] = []
        with self._lock:
            if call.ended is not None:
                return call.ended
            for older in self._calls:
                if older is call:
                    break
                if older.ended is not None:
                    continue
                older.ended = NAV_PREEMPTED
                if older.cancel is not None and not older.nav2_replaces:
                    cancels.append(older.cancel)
        _request_cancel(cancels)
        return None

    def stop(self) -> List[str]:
        """«Стой»: кончить все идущие вызовы и снять их цели. Возвращает тулы, которые остановил этот «стой»."""
        stopped: List[str] = []
        cancels: List[Callable[[], Any]] = []
        with self._lock:
            for call in self._calls:
                if call.ended is None:
                    call.ended = NAV_CANCELED
                    stopped.append(call.tool)
                if call.cancel is not None:
                    cancels.append(call.cancel)
        _request_cancel(cancels)
        return stopped

    @contextmanager
    def cancel_on_end(self, cancel: Callable[[], Any], nav2_replaces: bool = False) -> Iterator[None]:
        """Пока вызов ждёт итог своей цели: кончат вызов - цель снимается сразу.

        Вызов кончили, пока цель летела к Nav2 (отмена «всех целей» её ещё не видела) - цель снимается на входе.
        """
        call = _CURRENT.get()
        if call is None:
            yield
            return
        with self._lock:
            call.cancel, call.nav2_replaces = cancel, nav2_replaces
            late = call.ended is not None
        if late:
            _request_cancel([cancel])
        try:
            yield
        finally:
            with self._lock:
                call.cancel = None


#: Один на процесс ``mcp_server``: ведёт :func:`run`, спрашивают тулы движения, «стой» приходит в :func:`attach`.
CALLS = MotionCalls()


def run(tool: str, execute: Callable[[], Any]) -> Any:
    """Исполнить тул движения под учётом (:data:`CALLS`)."""
    with CALLS.running(tool):
        result = execute()
        return _as_stopped(result, CALLS.ended())


def _as_stopped(result: Any, ended: Optional[str]) -> Any:
    """Неуспех остановленного вызова - ``canceled``, чем бы он ни кончился сам.

    «Стой» мог прийти, когда тул смотрел, а не ехал («не нашёл»), или Nav2 закрыл снятую цель как ABORTED. Человек
    сказал «стой» - это и есть исход; прежний вид остаётся в :data:`STOPPED_FROM_FIELD`. Успех (доехал раньше) и исход
    вытесненного вызова - как есть.
    """
    if ended != NAV_CANCELED or getattr(result, "success", None) is not False:
        return result
    data = result.data or {}
    kind = data.get(kn.NAV_OUTCOME_FIELD)
    if kind in _KEPT_AFTER_STOP:
        return result
    outcome = nav_outcome(NAV_CANCELED)
    kept = {name: value for name, value in data.items() if name != _BLOCKED_FIELD}
    result.data = {**kept, **nav_data(NAV_CANCELED), STOPPED_FROM_FIELD: kind or result.error}
    result.error, result.message = outcome.error, outcome.message
    return result


def attach(node: Any) -> Any:
    """Подписка узла на :data:`INTENT_TOPIC`: ``stop_motion`` кончает идущие вызовы.

    Группа обратных вызовов своя: у узла по умолчанию она одна на всех, и «стой» ждал бы чужой обработчик.
    """
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup  # noqa: PLC0415 - ROS-типы только в рантайме узла
    from rob_box_dialog_host.command_intent import command_from_intent  # noqa: PLC0415
    from rob_box_dialog_host.command_parser import IntentType  # noqa: PLC0415
    from rob_box_dialog_msgs.msg import Intent  # noqa: PLC0415

    def on_intent(message: Any) -> None:
        command = command_from_intent(message)
        if command is None or command.intent is not IntentType.STOP:
            return
        stopped = CALLS.stop()
        if stopped:
            node.get_logger().info(f"🛑 #7025 «стой»: кончаю {', '.join(stopped)}")

    return node.create_subscription(
        Intent, INTENT_TOPIC, on_intent, 10, callback_group=MutuallyExclusiveCallbackGroup()
    )
