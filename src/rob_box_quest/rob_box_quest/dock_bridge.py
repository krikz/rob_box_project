"""«НА СТАНЦИЮ» / «СО СТАНЦИИ» из шлема → opennav_docking (Nav2 1.5) ``DockRobot`` / ``UndockRobot`` (#6302).

Тот же уклад, что у nav-цели (``nav2_goal.py``, #3151): одно действие за раз, события ``dock_status`` — всем сеансам
через ``emit`` (в проде — ``WSSServer.broadcast_json_event``), колбэки несут токен действия, события вытесненного
молча отбрасываются. ``send`` / ``cancel`` зовутся из потока сервера (команды шлема), колбэки future и обратной
связи — из исполнителя ROS; общее состояние — под локом.

Обратная связь ``DockRobot`` — шаг стыковки (``Feedback.state``: подъезд к точке ожидания, первое восприятие станции,
заезд, ожидание заряда, повтор), сколько она идёт и сколько было повторов; шлему — не чаще 2 раз в секунду. Подъезд
к точке ожидания — обычная цель Nav2, сервер стыковки в это время молчит, поэтому срок молчания консоли —
``DOCK_RESULT_TIMEOUT_S`` (подъезд с запасом), у съезда — ``UNDOCK_RESULT_TIMEOUT_S``.

Причина отказа — код итога (``error_code``) по имени константы установленного ``nav2_msgs``
(``core.dock.dock_error_names``), сообщение сервера — в журнал.

Тестируется без rclpy: клиенты действий и фабрики целей приходят снаружи (test/unit/test_dock_bridge.py).
"""

from __future__ import annotations

import logging
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable, Mapping, Optional

from .core.dock import (
    ACTION_DOCK,
    ACTION_UNDOCK,
    DEFAULT_DOCK_ID,
    DEFAULT_DOCK_TYPE,
    DOCK_ACTION_NAME,
    DOCK_MAX_STAGING_TIME_S,
    DOCK_REJECTED_REASON,
    DOCK_RESULT_TIMEOUT_S,
    DOCK_TIMEOUT_REASON,
    NACK_DOCK_BUSY,
    NACK_DOCK_UNAVAILABLE,
    UNDOCK_ACTION_NAME,
    UNDOCK_MAX_TIME_S,
    UNDOCK_RESULT_TIMEOUT_S,
    dock_error_names,
    dock_error_reason,
    dock_status_event,
    dock_step_names,
    duration_s,
)
from .core.nav_goal import (
    STATE_ABORTED,
    STATE_ACCEPTED,
    STATE_ACTIVE,
    STATE_REJECTED,
    STATE_SUCCEEDED,
    TERMINAL_STATES,
    RateGate,
    state_from_goal_status,
)

log = logging.getLogger(__name__)

#: ``dock_status{state:"active"}`` не чаще раза в столько секунд: сервер шлёт обратную связь на каждом шаге управления.
DOCK_FEEDBACK_MIN_PERIOD_S: float = 0.5


@dataclass
class _Active:
    seq: int
    action: str
    token: int
    timeout_s: float
    handle: Any = None
    cancel_requested: bool = False
    accepted_emitted: bool = False
    last_progress_at: float = 0.0


class DockBridge:
    """Одно действие стыковки за раз; события → ``emit(dict)``."""

    def __init__(
        self,
        dock_client: Any,
        undock_client: Any,
        make_dock_goal: Callable[[], Any],
        make_undock_goal: Callable[[], Any],
        emit: Callable[[dict[str, Any]], Any],
        *,
        step_names: Optional[Mapping[int, str]] = None,
        error_names: Optional[Mapping[int, str]] = None,
        clock: Callable[[], float] = time.monotonic,
        wall_ms: Callable[[], int] = lambda: int(time.time() * 1000),
    ) -> None:
        self._clients = {ACTION_DOCK: dock_client, ACTION_UNDOCK: undock_client}
        self._make_goal = {ACTION_DOCK: make_dock_goal, ACTION_UNDOCK: make_undock_goal}
        self._timeouts = {ACTION_DOCK: DOCK_RESULT_TIMEOUT_S, ACTION_UNDOCK: UNDOCK_RESULT_TIMEOUT_S}
        self._emit = emit
        self._step_names: Mapping[int, str] = dict(step_names or {})
        self._error_names: Mapping[int, str] = dict(error_names or {})
        self._clock = clock
        self._wall_ms = wall_ms
        self._lock = threading.Lock()
        self._active: Optional[_Active] = None
        self._token = 0
        self._feedback_gate = RateGate(DOCK_FEEDBACK_MIN_PERIOD_S)

    # --- вызовы из обработчиков команд шлема ---------------------------------

    def refusal(self, action: str) -> Optional[str]:
        """Почему ``send`` сейчас откажет (``dock_unavailable`` / ``dock_busy``), без побочных действий.

        Хост спрашивает до того, как снять свою nav-цель: отказ стыковки не должен останавливать робота.
        """
        if not self._clients[action].server_is_ready():
            return NACK_DOCK_UNAVAILABLE
        with self._lock:
            return NACK_DOCK_BUSY if self._active is not None else None

    def send(self, seq: int, action: str) -> Optional[str]:
        """Встать на станцию или съехать. ``None`` — ушло в сервер стыковки, иначе причина ``dock_nack``."""
        client = self._clients[action]
        if not client.server_is_ready():
            return NACK_DOCK_UNAVAILABLE
        with self._lock:
            if self._active is not None:
                return NACK_DOCK_BUSY
            self._token += 1
            token = self._token
            self._active = _Active(
                seq=seq, action=action, token=token, timeout_s=self._timeouts[action], last_progress_at=self._clock()
            )
            self._feedback_gate.reset()
        try:
            goal = self._make_goal[action]()
            future = client.send_goal_async(goal, feedback_callback=lambda fb: self._on_feedback(token, fb))
        except Exception as exc:  # noqa: BLE001 — цель не ушла: шлему честный отказ, мост свободен
            with self._lock:
                if self._active is not None and self._active.token == token:
                    self._active = None
            log.warning("quest dock: %s seq=%d не ушла в сервер стыковки: %s", action, seq, exc)
            return NACK_DOCK_UNAVAILABLE
        future.add_done_callback(lambda f: self._on_goal_response(token, f))
        log.info("quest dock: %s seq=%d → сервер стыковки", action, seq)
        return None

    def cancel(self) -> bool:
        """Отменить стыковку или съезд. ``False`` — отменять нечего."""
        with self._lock:
            active = self._active
            if active is None:
                return False
            active.cancel_requested = True
            handle = active.handle
        # Ответа сервера ещё нет — отмену отправит _on_goal_response, как только появится handle.
        if handle is not None:
            handle.cancel_goal_async()
        log.info("quest dock: cancel %s seq=%d", active.action, active.seq)
        return True

    def server_ready(self) -> Optional[bool]:
        """Виден ли узлу сервер стыковки (действие ``/dock_robot``); ``None`` — спросить не вышло (узел закрывается)."""
        try:
            ready = self._clients[ACTION_DOCK].server_is_ready()
        except Exception:  # noqa: BLE001 — граф недоступен: это «не знаю», а не «нет»
            return None
        return ready if isinstance(ready, bool) else None

    def has_active(self) -> bool:
        with self._lock:
            return self._active is not None

    def check_timeout(self) -> None:
        """Тик таймера хоста: сервер стыковки молчит дольше срока — честно ``aborted{dock_timeout}``."""
        with self._lock:
            active = self._active
            if active is None or self._clock() - active.last_progress_at < active.timeout_s:
                return
            token, handle = active.token, active.handle
        if handle is not None:
            try:
                handle.cancel_goal_async()
            except Exception as exc:  # noqa: BLE001 — отмена не важнее итога
                log.warning("quest dock: отмена по сроку не ушла: %s", exc)
        self._finish(token, STATE_ABORTED, reason=DOCK_TIMEOUT_REASON)

    # --- колбэки исполнителя ROS ----------------------------------------------

    def _current(self, token: int) -> Optional[_Active]:
        with self._lock:
            active = self._active
            return active if active is not None and active.token == token else None

    def _on_goal_response(self, token: int, future: Any) -> None:
        active = self._current(token)
        if active is None:
            self._cancel_orphan(future)
            return
        try:
            handle = future.result()
        except Exception as exc:  # noqa: BLE001 — сбой транспорта действия
            self._finish(token, STATE_REJECTED, reason=f"send_failed: {exc}")
            return
        if handle is None or not getattr(handle, "accepted", False):
            self._finish(token, STATE_REJECTED, reason=DOCK_REJECTED_REASON)
            return
        with self._lock:
            active.handle = handle
            active.last_progress_at = self._clock()
            cancel_now = active.cancel_requested
            announce = not active.accepted_emitted
            active.accepted_emitted = True
        if announce:
            self._emit_state(active, STATE_ACCEPTED)
        handle.get_result_async().add_done_callback(lambda f: self._on_result(token, f))
        if cancel_now:
            handle.cancel_goal_async()

    def _cancel_orphan(self, future: Any) -> None:
        """Сервер принял цель, от которой консоль уже отказалась (срок вышел раньше ответа): робот не должен
        стыковаться сам по себе, пока шлем показывает «сдался» — отменяем."""
        try:
            handle = future.result()
        except Exception:  # noqa: BLE001 — цель не ушла, отменять нечего
            return
        if handle is not None and getattr(handle, "accepted", False):
            log.warning("quest dock: сервер принял цель после срока консоли — отменяю")
            try:
                handle.cancel_goal_async()
            except Exception as exc:  # noqa: BLE001
                log.warning("quest dock: отмена запоздавшей цели не ушла: %s", exc)

    def _on_feedback(self, token: int, feedback_msg: Any) -> None:
        active = self._current(token)
        if active is None:
            return
        now = self._clock()
        feedback = getattr(feedback_msg, "feedback", None)
        with self._lock:
            active.last_progress_at = now
            announce = not active.accepted_emitted
            active.accepted_emitted = True
        if announce:
            # Обратная связь обогнала ответ на саму цель (разные каналы, порядок не обещан — как у Nav2).
            self._emit_state(active, STATE_ACCEPTED)
        if not self._feedback_gate.admit(now):
            return
        state = getattr(feedback, "state", None)
        retries = getattr(feedback, "num_retries", None)
        self._emit_state(
            active,
            STATE_ACTIVE,
            step=self._step_names.get(state) if isinstance(state, int) else None,
            retries=retries if isinstance(retries, int) and not isinstance(retries, bool) else None,
            elapsed_s=duration_s(getattr(feedback, "docking_time", None)),
        )

    def _on_result(self, token: int, future: Any) -> None:
        active = self._current(token)
        if active is None:
            return
        reason: Optional[str] = None
        response: Any = None
        try:
            response = future.result()
            state = state_from_goal_status(response.status)
        except Exception as exc:  # noqa: BLE001
            state, reason = None, f"result_failed: {exc}"
        if state not in TERMINAL_STATES:
            state = STATE_ABORTED
        result = getattr(response, "result", None)
        if state == STATE_SUCCEEDED and getattr(result, "success", True) is False:
            # Сервер закрыл цель успехом, а в итоге «не встал» — верим итогу.
            state = STATE_ABORTED
        if state == STATE_ABORTED and reason is None:
            reason = dock_error_reason(result, self._error_names)
            message = getattr(result, "error_msg", "")
            if reason is not None or message:
                log.warning(
                    "quest dock: %s seq=%d — сервер стыковки сдался: %s%s",
                    active.action, active.seq, reason or "без кода", f" — {str(message)[:300]}" if message else "",
                )
        retries = getattr(result, "num_retries", None)
        self._finish(
            token,
            state,
            reason=reason,
            retries=retries if isinstance(retries, int) and not isinstance(retries, bool) and retries > 0 else None,
        )

    def _finish(self, token: int, state: str, *, reason: Optional[str] = None, retries: Optional[int] = None) -> None:
        with self._lock:
            active = self._active
            if active is None or active.token != token:
                return
            self._active = None
        log.info(
            "quest dock: %s seq=%d → %s%s", active.action, active.seq, state, f" ({reason})" if reason else ""
        )
        self._emit_state(active, state, reason=reason, retries=retries)

    def _emit_state(self, active: _Active, state: str, **fields: Any) -> None:
        event = dock_status_event(active.seq, active.action, state, ts_ms=self._wall_ms(), **fields)
        try:
            self._emit(event)
        except Exception as exc:  # noqa: BLE001 — статус не должен ронять колбэк ROS
            log.warning("quest dock: dock_status не разослан: %s", exc)


def build_dock_goal(goal_cls: Any, dock_id: str) -> Any:
    """``DockRobot.Goal`` по имени станции из базы сервера, с подъездом к точке ожидания."""
    goal = goal_cls()
    goal.use_dock_id = True
    goal.dock_id = dock_id
    goal.navigate_to_staging_pose = True
    goal.max_staging_time = float(DOCK_MAX_STAGING_TIME_S)
    return goal


def build_undock_goal(goal_cls: Any, dock_type: str) -> Any:
    """``UndockRobot.Goal``: тип станции — по нему сервер знает, куда отъехать, если стыковал не он."""
    goal = goal_cls()
    goal.dock_type = dock_type
    goal.max_undocking_time = float(UNDOCK_MAX_TIME_S)
    return goal


def create_dock_bridge(
    node: Any,
    *,
    emit: Callable[[dict[str, Any]], Any],
    dock_id: str = DEFAULT_DOCK_ID,
    dock_type: str = DEFAULT_DOCK_TYPE,
) -> Optional[DockBridge]:
    """Собрать мост поверх настоящих клиентов действий rclpy.

    ``None`` — в образе нет ``DockRobot`` (``nav2_msgs`` Humble или нет ``rclpy.action``): команды ``dock`` тогда
    честно отвергаются ``dock_unavailable``, а узел не падает.
    """
    try:
        from nav2_msgs.action import DockRobot, UndockRobot  # type: ignore[import-not-found]
        from rclpy.action import ActionClient  # type: ignore[import-not-found]
    except ImportError as exc:
        log.warning("quest dock: DockRobot/UndockRobot недоступны (%s) — команда dock будет nack", exc)
        return None
    step_names = dock_step_names(DockRobot.Feedback)
    error_names = dock_error_names(DockRobot.Result, UndockRobot.Result)
    log.info(
        "quest dock: станция %r (тип %r), действия /%s и /%s; шагов %d, причин отказа %d",
        dock_id, dock_type, DOCK_ACTION_NAME, UNDOCK_ACTION_NAME, len(step_names), len(error_names),
    )
    return DockBridge(
        ActionClient(node, DockRobot, DOCK_ACTION_NAME),
        ActionClient(node, UndockRobot, UNDOCK_ACTION_NAME),
        lambda: build_dock_goal(DockRobot.Goal, dock_id),
        lambda: build_undock_goal(UndockRobot.Goal, dock_type),
        emit,
        step_names=step_names,
        error_names=error_names,
    )
