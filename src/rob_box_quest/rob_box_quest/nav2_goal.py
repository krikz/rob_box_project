"""Nav-цель из VR → Nav2 ``NavigateToPose`` (issue #3151, волна 2).

Почему action, а не ``/goal_pose``. bt_navigator слушает ``goal_pose``
(PoseStamped) и сам заворачивает его в NavigateToPose — это проще, но
оператор тогда слепой: ни «Nav2 принял/отверг», ни «сколько осталось», ни
«доехал/сдался», ни отмены (``goal_pose`` отменить нельзя — только новой
целью). Мостик обещает статус-строку на HUD и кнопку отмены, поэтому —
action client ``navigate_to_pose`` (то же имя, что у
``rob_box_mcp_tools.tools.navigation``; bt_navigator запущен без ROS
namespace в ``docker/main/scripts/nav2/start_nav2_direct.sh``, а
zenoh-namespace ``robots/$ROBOT_ID`` у quest и nav2 общий —
``ros_with_namespace.sh`` в обоих compose).

Потоки. ``send_goal`` / ``cancel`` зовутся из aiohttp-потока (хендлеры
JSON_CMD), колбэки future/feedback — из ROS executor. Общее состояние
(«какая цель текущая») — под локом; ``emit`` обязан быть потокобезопасным
(в проде — ``WSSServer.broadcast_json_event``).

Вытеснение. Новая цель поверх активной — штатно для Nav2: bt_navigator
вытесняет старую, её result приходит как ABORTED. Этот «ABORTED» — не
провал, а замена, поэтому колбэки несут токен цели и события устаревших
целей молча отбрасываются.

Сверка прибытия (issue #5741). Ответ Nav2 SUCCEEDED — ещё не «доехал»: цель,
чей ``follow_path`` отменили извне (гашение контроллера тулом поездки, сторож
сирот, ``stop_navigation``), Nav2 Humble тоже закрывает успехом — узел дерева
на «отменено» отвечает SUCCESS. На стенде 14.12.2026 цель с карты мостика
получила «доехал» за 0,0 с в 5,4 м от точки. Поэтому успех принимается, только
если робот у цели: поза — из последней обратной связи этой цели
(``current_pose``, её Nav2 берёт тем же tf, что и проверку допуска), а если
обратной связи не было — из ``robot_pose`` (у узла это
``/rtabmap/localization_pose``). Дальше допуска — ``aborted`` с причиной
``far_from_goal`` и расстоянием. Свежей позы нет — сверять не с чем, ответ
Nav2 остаётся как есть.

Причина отказа. Nav2 1.5 (Lyrical) называет её сам: в итоге цели лежат ``error_code`` и ``error_msg`` —
код действия, на котором дерево поведения сдалось (планировщик не нашёл пути, контроллер не видит хода…).
Мост переводит код в причину ``nav_status`` по таблице из установленного ``nav2_msgs``
(``core.nav_goal.nav2_error_names``), сообщение Nav2 пишет в журнал. У Nav2 Humble итог пуст — причины
нет, как и раньше: оператор видит «сдался» без пояснения.

Тестируется без rclpy: ``Nav2GoalBridge`` принимает action-клиент и
фабрику goal-сообщений извне (см. test/unit/test_nav2_goal.py).
"""

from __future__ import annotations

import logging
import math
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable, Mapping, Optional

from .core.nav_goal import (
    ABORT_FAR_FROM_GOAL,
    ARRIVAL_POSE_MAX_AGE_S,
    NACK_NAV2_UNAVAILABLE,
    NAV_GOAL_FRAME,
    STATE_ABORTED,
    STATE_ACCEPTED,
    STATE_ACTIVE,
    STATE_REJECTED,
    STATE_SUCCEEDED,
    TERMINAL_STATES,
    NavGoalRequest,
    RateGate,
    distance_to_goal,
    is_far_from_goal,
    nav2_error_message,
    nav2_error_names,
    nav2_error_reason,
    nav_status_event,
    state_from_goal_status,
    yaw_to_quaternion_zw,
)
from .core.nav_activity import goal_key

log = logging.getLogger(__name__)

#: Имя action-сервера bt_navigator (см. шапку модуля).
NAV2_ACTION_NAME: str = "navigate_to_pose"
#: nav_status{state:"active"} не чаще раза в столько секунд (≤ 2 Гц):
#: bt_navigator шлёт feedback на каждом тике BT (bt_loop_duration 10 мс).
NAV_FEEDBACK_MIN_PERIOD_S: float = 0.5
#: Честный обрыв «зависшей» цели (#3151): если Nav2 умирает между accept и
#: result, ``get_result_async()`` future никогда не завершится, и клиент
#: висит на «ЕДЕТ»/«ПРИНЯТО» вечно. Если с момента последнего прогресса
#: (send/accept/feedback) не было вестей столько секунд — честно aborted.
#: Покрывает и «accepted без единого feedback» — таймер стартует уже с
#: send_goal.
NAV2_RESULT_TIMEOUT_S: float = 15.0
#: nav_status{state:"aborted", reason:...} при срабатывании таймаута выше.
NAV2_TIMEOUT_REASON: str = "nav2_timeout"


@dataclass
class _ActiveGoal:
    req: NavGoalRequest
    token: int
    handle: Any = None
    cancel_requested: bool = False
    #: Клиенту уже ушло «принято». Его шлёт тот, кто пришёл первым: ответ Nav2 на цель или обратная связь по ней
    #: (см. ``_on_feedback``).
    accepted_emitted: bool = False
    #: monotonic-время последнего прогресса (send/accept/feedback) — основа
    #: для check_timeout().
    last_progress_at: float = 0.0
    #: Поза робота в ``map`` из последней обратной связи этой цели и когда она пришла — для сверки
    #: прибытия (#5741). ``None`` — обратной связи с позой не было.
    last_pose_xy: Optional[tuple[float, float]] = None
    last_pose_at: float = 0.0


def feedback_pose_xy(feedback: Any) -> Optional[tuple[float, float]]:
    """Поза робота из обратной связи NavigateToPose (``current_pose``), если она в ``map``.

    bt_navigator кладёт туда позу в своём ``global_frame``; не нашёл tf — оставляет пустой кадр. Позу не в
    ``map`` с целью не сравнить, поэтому она не годится.
    """
    current = getattr(feedback, "current_pose", None)
    frame = getattr(getattr(current, "header", None), "frame_id", None)
    if not isinstance(frame, str) or frame.lstrip("/") != NAV_GOAL_FRAME:
        return None
    position = getattr(getattr(current, "pose", None), "position", None)
    x, y = getattr(position, "x", None), getattr(position, "y", None)
    for value in (x, y):
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            return None
    return float(x), float(y)


def reason_from_nav2(response: Any, error_names: Mapping[int, str], seq: int) -> Optional[str]:
    """Причина отказа из итога цели, если Nav2 назвал её сам (``error_code``); сообщение Nav2 — в журнал.

    ``None`` — кода в итоге нет (Nav2 Humble) или он нулевой: причина осталась неизвестной.
    """
    result = getattr(response, "result", None)
    reason = nav2_error_reason(result, error_names)
    if reason is None:
        return None
    message = nav2_error_message(result)
    log.warning(
        "quest nav: goal seq=%d — Nav2 сдался: %s (код %d)%s",
        seq, reason, result.error_code, f" — {message}" if message else "",
    )
    return reason


class Nav2GoalBridge:
    """Одна активная nav-цель за раз; события → ``emit(dict)``."""

    def __init__(
        self,
        action_client: Any,
        make_goal: Callable[[NavGoalRequest], Any],
        emit: Callable[[dict[str, Any]], Any],
        *,
        on_terminal: Optional[Callable[[], None]] = None,
        robot_pose: Optional[Callable[[], Optional[tuple[float, float, float]]]] = None,
        error_names: Optional[Mapping[int, str]] = None,
        clock: Callable[[], float] = time.monotonic,
        wall_ms: Callable[[], int] = lambda: int(time.time() * 1000),
        result_timeout_s: float = NAV2_RESULT_TIMEOUT_S,
    ) -> None:
        """``robot_pose`` — поза робота в ``map`` и её возраст: ``(x, y, возраст_с)`` или ``None``, если
        позы нет. Нужна для сверки прибытия, когда у цели не было обратной связи (#5741).

        ``error_names`` — «код ошибки Nav2 → причина» (``core.nav_goal.nav2_error_names``); без неё код
        уходит клиенту числом.
        """
        self._client = action_client
        self._make_goal = make_goal
        self._emit = emit
        self._on_terminal = on_terminal
        self._robot_pose = robot_pose
        self._error_names: Mapping[int, str] = dict(error_names or {})
        self._clock = clock
        self._wall_ms = wall_ms
        self._result_timeout_s = float(result_timeout_s)
        self._lock = threading.Lock()
        self._active: Optional[_ActiveGoal] = None
        self._token = 0
        self._feedback_gate = RateGate(NAV_FEEDBACK_MIN_PERIOD_S)

    # --- вызовы из ws-хендлеров ------------------------------------------

    def send_goal(self, req: NavGoalRequest) -> Optional[str]:
        """Отправить цель. ``None`` — ушла в Nav2, иначе причина nack."""
        if not self._client.server_is_ready():
            return NACK_NAV2_UNAVAILABLE
        goal = self._make_goal(req)
        with self._lock:
            self._token += 1
            token = self._token
            self._active = _ActiveGoal(req=req, token=token, last_progress_at=self._clock())
            self._feedback_gate.reset()
        future = self._client.send_goal_async(
            goal, feedback_callback=lambda fb: self._on_feedback(token, fb)
        )
        future.add_done_callback(lambda f: self._on_goal_response(token, f))
        log.info(
            "quest nav: goal seq=%d → Nav2 (x=%.2f y=%.2f yaw=%.2f)",
            req.seq, req.x, req.y, req.yaw,
        )
        return None

    def cancel(self) -> bool:
        """Отменить текущую цель. ``False`` — отменять нечего."""
        with self._lock:
            active = self._active
            if active is None:
                return False
            active.cancel_requested = True
            handle = active.handle
        # Ответ Nav2 на send_goal ещё не пришёл — отмену отправит
        # _on_goal_response, как только появится handle.
        if handle is not None:
            handle.cancel_goal_async()
        log.info("quest nav: cancel seq=%d", active.req.seq)
        return True

    def has_active_goal(self) -> bool:
        with self._lock:
            return self._active is not None

    def active_goal_key(self) -> Optional[str]:
        """Идентификатор цели консоли, которую Nav2 принял (``goal_id.uuid`` строкой, как у ``nav_activity``);
        цели нет или ответа Nav2 ещё нет — ``None``. По нему «ГОЛОВА» называет цель «с пульта»."""
        with self._lock:
            handle = self._active.handle if self._active is not None else None
        return goal_key(handle) if handle is not None else None

    def check_timeout(self) -> None:
        """Дёргать периодически (host timer): честно оборвать зависшую цель.

        Если Nav2 умер между accept и result, ``get_result_async()`` future
        не завершится никогда — клиент застрянет на «ЕДЕТ»/«ПРИНЯТО».
        Нет прогресса (send/accept/feedback) дольше ``result_timeout_s`` →
        aborted{reason:nav2_timeout} + best-effort cancel (ADR-0018: честный
        FAIL лучше тишины).
        """
        token, handle = self._stale_goal()
        if token is None:
            return
        if handle is not None:
            try:
                handle.cancel_goal_async()
            except Exception as exc:  # noqa: BLE001 — cancel не важнее aborted
                log.warning("quest nav: best-effort cancel on timeout failed: %s", exc)
        self._finish(token, STATE_ABORTED, reason=NAV2_TIMEOUT_REASON)

    def _stale_goal(self) -> tuple[Optional[int], Any]:
        with self._lock:
            active = self._active
            if active is None:
                return None, None
            if self._clock() - active.last_progress_at < self._result_timeout_s:
                return None, None
            return active.token, active.handle

    # --- колбэки ROS executor ---------------------------------------------

    def _current(self, token: int) -> Optional[_ActiveGoal]:
        with self._lock:
            active = self._active
            return active if active is not None and active.token == token else None

    def _on_goal_response(self, token: int, future: Any) -> None:
        active = self._current(token)
        if active is None:
            return  # цель уже вытеснена новой
        try:
            handle = future.result()
        except Exception as exc:  # noqa: BLE001 — сбой транспорта action
            self._finish(token, STATE_REJECTED, reason=f"send_failed: {exc}")
            return
        if handle is None or not getattr(handle, "accepted", False):
            self._finish(token, STATE_REJECTED, reason="nav2_rejected")
            return
        with self._lock:
            active.handle = handle
            active.last_progress_at = self._clock()
            cancel_now = active.cancel_requested
            announce = not active.accepted_emitted
            active.accepted_emitted = True
        if announce:
            self._emit_state(active.req, STATE_ACCEPTED)
        handle.get_result_async().add_done_callback(lambda f: self._on_result(token, f))
        if cancel_now:
            handle.cancel_goal_async()

    def _on_feedback(self, token: int, feedback_msg: Any) -> None:
        active = self._current(token)
        if active is None:
            return
        now = self._clock()
        feedback = getattr(feedback_msg, "feedback", None)
        pose_xy = feedback_pose_xy(feedback)
        with self._lock:
            active.last_progress_at = now
            # Позу запоминаем с каждой обратной связи, а не только с той, что ушла клиенту: сверке
            # прибытия нужна последняя (#5741).
            if pose_xy is not None:
                active.last_pose_xy = pose_xy
                active.last_pose_at = now
            announce = not active.accepted_emitted
            active.accepted_emitted = True
        if announce:
            # Обратная связь обогнала ответ Nav2 на саму цель: это разные каналы, порядок между ними не обещан
            # (проба линка 19.12.2026 — у 3 целей из 12). Шлёт её только сервер, принявший цель, поэтому
            # «принято» уходит клиенту сейчас, первым: иначе строка NAV шла бы «ЕДЕТ → ПРИНЯТО → ЕДЕТ».
            self._emit_state(active.req, STATE_ACCEPTED)
        # Робот жив — таймаут отложен, даже если emit ниже дросселируется.
        if not self._feedback_gate.admit(now):
            return
        distance = getattr(feedback, "distance_remaining", None)
        self._emit_state(
            active.req,
            STATE_ACTIVE,
            distance_remaining=float(distance) if isinstance(distance, (int, float)) else None,
        )

    def _on_result(self, token: int, future: Any) -> None:
        active = self._current(token)
        if active is None:
            return  # цель уже вытеснена новой
        reason: Optional[str] = None
        response: Any = None
        try:
            response = future.result()
            state = state_from_goal_status(response.status)
        except Exception as exc:  # noqa: BLE001
            state, reason = None, f"result_failed: {exc}"
        if state not in TERMINAL_STATES:
            # Result без терминального статуса — не выдумываем успех.
            state = STATE_ABORTED
        distance: Optional[float] = None
        if state == STATE_ABORTED and reason is None:
            reason = reason_from_nav2(response, self._error_names, active.req.seq)
        elif state == STATE_SUCCEEDED:
            robot_xy, source = self._robot_xy_now(active)
            distance = distance_to_goal(active.req, robot_xy)
            if is_far_from_goal(distance):
                # Nav2 сказал «доехал», а робот не у цели: follow_path отменили извне (#5741).
                log.warning(
                    "quest nav: goal seq=%d — Nav2 ответил SUCCEEDED в %.2f м от цели (поза: %s); это не прибытие",
                    active.req.seq, distance, source,
                )
                state, reason = STATE_ABORTED, ABORT_FAR_FROM_GOAL
            else:
                if distance is None:
                    log.info(
                        "quest nav: goal seq=%d — SUCCEEDED принят без сверки расстояния: свежей позы нет",
                        active.req.seq,
                    )
                # У «доехал» расстояния в событии нет, как и раньше.
                distance = None
        self._finish(token, state, reason=reason, distance_remaining=distance)

    def _robot_xy_now(self, active: _ActiveGoal) -> tuple[Optional[tuple[float, float]], str]:
        """Где робот сейчас, для сверки прибытия: ``(x, y)`` в ``map`` и откуда поза; ``None`` — свежей нет."""
        with self._lock:
            pose_xy, pose_at = active.last_pose_xy, active.last_pose_at
        if pose_xy is not None and self._clock() - pose_at <= ARRIVAL_POSE_MAX_AGE_S:
            return pose_xy, "обратная связь Nav2"
        if self._robot_pose is None:
            return None, "нет"
        try:
            snapshot = self._robot_pose()
        except Exception as exc:  # noqa: BLE001 — источник позы не должен ронять ROS-колбэк
            log.warning("quest nav: поза робота для сверки прибытия не прочитана: %s", exc)
            return None, "нет"
        if snapshot is None:
            return None, "нет"
        x, y, age_s = snapshot
        if not (isinstance(age_s, (int, float)) and 0.0 <= age_s <= ARRIVAL_POSE_MAX_AGE_S):
            return None, "нет"
        return (x, y), "локализация"

    def _finish(
        self,
        token: int,
        state: str,
        *,
        reason: Optional[str] = None,
        distance_remaining: Optional[float] = None,
    ) -> None:
        with self._lock:
            active = self._active
            if active is None or active.token != token:
                return
            self._active = None
        log.info("quest nav: goal seq=%d → %s%s", active.req.seq, state, f" ({reason})" if reason else "")
        self._emit_state(active.req, state, distance_remaining=distance_remaining, reason=reason)
        if self._on_terminal is not None:
            self._on_terminal()

    def _emit_state(
        self,
        req: NavGoalRequest,
        state: str,
        *,
        distance_remaining: Optional[float] = None,
        reason: Optional[str] = None,
    ) -> None:
        event = nav_status_event(
            req,
            state,
            ts_ms=self._wall_ms(),
            distance_remaining=distance_remaining,
            reason=reason,
        )
        try:
            self._emit(event)
        except Exception as exc:  # noqa: BLE001 — статус не должен ронять ROS-колбэк
            log.warning("quest nav: nav_status emit failed: %s", exc)


def build_navigate_to_pose_goal(goal_cls: Any, req: NavGoalRequest, stamp: Any) -> Any:
    """NavigateToPose.Goal из проверенного запроса (кадр ``map``)."""
    goal = goal_cls()
    goal.pose.header.frame_id = NAV_GOAL_FRAME
    goal.pose.header.stamp = stamp
    goal.pose.pose.position.x = req.x
    goal.pose.pose.position.y = req.y
    goal.pose.pose.position.z = 0.0
    qz, qw = yaw_to_quaternion_zw(req.yaw)
    goal.pose.pose.orientation.z = qz
    goal.pose.pose.orientation.w = qw
    return goal


def create_nav2_goal_bridge(
    node: Any,
    *,
    emit: Callable[[dict[str, Any]], Any],
    on_terminal: Optional[Callable[[], None]] = None,
    robot_pose: Optional[Callable[[], Optional[tuple[float, float, float]]]] = None,
) -> Optional[Nav2GoalBridge]:
    """Собрать мост поверх настоящего rclpy ActionClient.

    ``None`` — в образе нет ``nav2_msgs`` (или ``rclpy.action``): nav-цели
    тогда честно отвергаются ``nav2_unavailable``, а не падает нода.
    """
    try:
        import nav2_msgs.action as nav2_actions  # type: ignore[import-not-found]
        from nav2_msgs.action import NavigateToPose  # type: ignore[import-not-found]
        from rclpy.action import ActionClient  # type: ignore[import-not-found]
    except ImportError as exc:
        log.warning("quest nav: nav2_msgs/rclpy.action недоступны (%s) — nav_goal будет nack", exc)
        return None
    client = ActionClient(node, NavigateToPose, NAV2_ACTION_NAME)
    error_names = nav2_error_names(nav2_actions)
    log.info(
        "quest nav: причин отказа, которые называет сам Nav2 (error_code итога цели): %d%s",
        len(error_names), "" if error_names else " — у этого Nav2 итог цели без кода",
    )

    def make_goal(req: NavGoalRequest) -> Any:
        return build_navigate_to_pose_goal(
            NavigateToPose.Goal, req, node.get_clock().now().to_msg()
        )

    return Nav2GoalBridge(
        client, make_goal, emit, on_terminal=on_terminal, robot_pose=robot_pose, error_names=error_names
    )
