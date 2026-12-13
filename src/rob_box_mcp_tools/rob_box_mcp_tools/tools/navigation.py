#!/usr/bin/env python3
"""
navigation.py - Инструменты навигации и движения робота

Инструменты:
- NavigateToWaypointTool: Навигация к именованной точке (из БД)
- NavigateToCoordinatesTool: Навигация к произвольным координатам
- MoveDirectionTool: Движение в направлении (вперёд/назад/влево/вправо)
- StopNavigationTool: Остановка движения
- ListWaypointsTool: Получить список доступных точек (из БД)
- SaveWaypointTool: Сохранить текущую позицию как именованную точку
- DeleteWaypointTool: Удалить именованную точку
- ClearWaypointsTool: Удалить все точки текущей карты
- GetCurrentPoseTool: Получить текущую позицию робота
"""

from typing import Any, Callable, List, Optional, TYPE_CHECKING
import math
import threading
import time
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from action_msgs.srv import CancelGoal
from action_msgs.msg import GoalInfo

if TYPE_CHECKING:
    from ..waypoint_adapter import WaypointAdapter
    from ..waypoint_store import WaypointStore

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType, wait_future
from ..core.action_outcome import (
    CANCEL_CONFIRMED,
    CANCEL_NO_ACTIVE_GOAL,
    NAV_LOCALIZATION_LOST,
    NAV_LOCK_HELD,
    NAV_LOCK_UNKNOWN,
    NAV_NO_RESPONSE,
    NAV_REJECTED,
    NAV_SERVER_UNAVAILABLE,
    NAV_SUCCEEDED,
    NAV_TIMEOUT,
    classify_cancel_response,
    classify_nav_status,
    classify_service_call,
    nav_data,
    nav_outcome,
    start_distance,
)
from rob_box_core.follow_path_halt import FOLLOW_PATH_CANCEL_SRV, ZERO_TWIST_REPEATS, HaltTwist
from rob_box_dialog import knowledge as kn
from .. import waypoint_names
from ..localization_watch import LocalizationWatch
from ..map_pose import LEGACY_WAYPOINT_FRAME, MapPose, MapPoseSource, OnDemandTf

_CANCEL_ALL_LABEL = "Nav2 cancel_goal"
_CANCEL_ALL_TIMEOUT_SEC = 5.0

# #4435: «сирота» FollowPath. Nav2 Humble ``BtActionNode`` при таймауте подтверждения цели
# (``default_server_timeout``) сбрасывает future и возвращает FAILURE без goal handle, а его
# ``halt()`` отменяет только цель с handle. Запрос цели уже ушёл: controller_server принимает
# её позже и ведёт робота, хотя NavigateToPose давно ABORTED. Поэтому при любом исходе ≠ успех
# наш слой сам гасит контроллер: отмена всех целей ``follow_path`` + нулевая скорость от имени Nav2
# (``HaltTwist``: на вход сглаживателя скорости, когда он в цепочке команды, иначе прямо в ``/cmd_vel`` — #5455).
_FOLLOW_PATH_CANCEL_SRV = FOLLOW_PATH_CANCEL_SRV
_FOLLOW_PATH_CANCEL_LABEL = "controller_server follow_path cancel_goal"
_HALT_CANCEL_TIMEOUT_SEC = 2.0
# Второй раунд ловит позднее подтверждение: запрос FollowPath мог дойти до сервера уже после
# нашей первой отмены (отмена «всех» гасит только цели, принятые к моменту отмены).
_HALT_ROUNDS_ON_FAILURE = 2
_HALT_ROUND_GAP_SEC = 1.0
_ZERO_TWIST_REPEATS = ZERO_TWIST_REPEATS

# #4694: twist_mux глушит cmd_vel (priority 10), пока любой из замков True. timeout 0.0 — залипшее
# значение держится и без новых сообщений, поэтому «не видел» ≠ «свободно».
JOYSTICK_LOCK_TOPIC = "/joystick_lock"
TELEOP_LOCK_TOPIC = "/teleop_lock"
# Тот же потолок ожидания первого сообщения, что у GetRobotStatusTool (system.py), не таймаут Nav2.
_LOCK_FIRST_MSG_TIMEOUT_SEC = 2.0


def lock_block(joystick: Optional[bool], teleop: Optional[bool]) -> Optional[str]:
    """Что сказать до цели по последним Bool замков.

    ``None`` в аргументе — сообщения не было. Любой True — ``NAV_LOCK_HELD``.
    Нет хоть одного сообщения — ``NAV_LOCK_UNKNOWN`` (не «свободно»). Оба False — ехать можно.
    """
    if joystick is None or teleop is None:
        return NAV_LOCK_UNKNOWN
    if joystick or teleop:
        return NAV_LOCK_HELD
    return None


class TwistMuxLocks:
    """Последние ``/joystick_lock`` и ``/teleop_lock`` (``std_msgs/Bool``).

    Оба True глушат Nav2 в twist_mux. Сообщения ещё не было — замок неизвестен:
    ни «свободно», ни «занято» (#4694). ``block`` ждёт первое сообщение не дольше
    ``_LOCK_FIRST_MSG_TIMEOUT_SEC`` (как холодный старт статуса робота).
    Нет ``std_msgs`` (CI без ROS) — подписок нет, ``block`` честно ``NAV_LOCK_UNKNOWN``.
    """

    def __init__(self, node, wait_timeout_sec: float = _LOCK_FIRST_MSG_TIMEOUT_SEC):
        self._wait_timeout_sec = wait_timeout_sec
        self._values: dict = {}
        self._seen = threading.Event()
        try:
            from std_msgs.msg import Bool  # noqa: PLC0415 — лениво: модуль импортируется в CI без ROS

            node.create_subscription(Bool, JOYSTICK_LOCK_TOPIC, self._on(JOYSTICK_LOCK_TOPIC), 10)
            node.create_subscription(Bool, TELEOP_LOCK_TOPIC, self._on(TELEOP_LOCK_TOPIC), 10)
        except Exception as exc:  # noqa: BLE001 — нет пакета = замка не видно, цель не слать
            node.get_logger().warning(f"#4694 замки twist_mux без подписок: {exc}")

    def _on(self, topic: str):
        def callback(msg) -> None:
            self._values[topic] = bool(msg.data)
            if JOYSTICK_LOCK_TOPIC in self._values and TELEOP_LOCK_TOPIC in self._values:
                self._seen.set()

        return callback

    def block(self) -> Optional[str]:
        """``NAV_LOCK_HELD`` / ``NAV_LOCK_UNKNOWN`` / ``None`` (оба False — цель можно слать)."""
        if not self._seen.is_set():
            self._seen.wait(timeout=self._wait_timeout_sec)
        joy = self._values.get(JOYSTICK_LOCK_TOPIC)
        teleop = self._values.get(TELEOP_LOCK_TOPIC)
        return lock_block(joy, teleop)


def _nav_failure(kind: str, status: Optional[int] = None) -> MCPToolResult:
    """Неуспех навигации: ошибку и фразу строит код (ADR-0148), не LLM."""
    outcome = nav_outcome(kind, status)
    return MCPToolResult(success=False, error=outcome.error, message=outcome.message, data=nav_data(outcome.kind))


def _with_target(result: MCPToolResult, target: str, **extra: Any) -> MCPToolResult:
    """Данные исхода с точкой словами (слот ``{target}`` фразы кода, #4344) и полями тула поверх."""
    result.data = {**(result.data or {}), kn.NAV_TARGET_FIELD: target, **extra}
    return result


def _lock_refusal(tool, what: str) -> Optional[MCPToolResult]:
    """Отказ до цели, пока замок ``twist_mux`` глушит ``cmd_vel`` (#4694, #5643); ``None`` — ехать можно.

    Проверку делает каждый тул, который шлёт цель в Nav2: при занятом руле Nav2 цель принимает и командует
    впустую до срока тула (стенд 13.12, #5634: 20 с команд, на выходе ``twist_mux`` ни одной ненулевой).
    Замки читает ``tool.twist_locks`` (ставит ``__init__``); нет атрибута — тул собран в обход конструктора,
    проверки нет. ``what`` — начало строки журнала: что не начато.
    """
    locks = getattr(tool, "twist_locks", None)
    blocked = locks.block() if locks is not None else None
    if blocked is None:
        return None
    tool.log_warning(f"{what}: {blocked}")
    return _nav_failure(blocked)


def _distance_feedback(distances: List[float]):
    """Обратная связь Nav2 → ``distance_remaining`` в ``distances`` (путь до цели в начале поездки, #4344)."""

    def on_feedback(message) -> None:
        value = getattr(getattr(message, "feedback", None), "distance_remaining", None)
        if isinstance(value, (int, float)):
            distances.append(float(value))

    return on_feedback


def _cancel_all_goals(client, label: str, timeout_sec: float):
    """Отменить ВСЕ цели action-сервера (нулевые uuid и время). Возвращает ``(исход вызова, ответ)``."""
    ready = client.wait_for_service(timeout_sec=0.5)
    response, completed, error = None, False, None
    if ready:
        request = CancelGoal.Request()
        request.goal_info = GoalInfo()  # нулевые uuid и время — отменить все цели
        future = client.call_async(request)
        completed = wait_future(future, timeout_sec=timeout_sec)
        response, error = _future_response(future, completed)
    call = classify_service_call(ready=ready, completed=completed, response=response, label=label, error=error)
    return call, response


class ControllerHalt:
    """Гарантированная остановка controller_server после NavigateToPose (#4435).

    ``halt(reason, rounds)`` отменяет все цели ``follow_path`` и публикует нулевую скорость.
    Возвращает вид исхода отмены (``action_outcome``): ``CANCEL_CONFIRMED`` — «сирота» была
    и погашена, ``CANCEL_NO_ACTIVE_GOAL`` — контроллер и так стоял, иначе — сбой вызова.

    Ноль идёт туда же, куда пишет Nav2 (``rob_box_core.follow_path_halt.HaltTwist``, #5455, #5481): со
    сглаживателем скорости в цепочке — на его вход ``/cmd_vel_nav``, без него — прямо в ``/cmd_vel``.
    Ноль, опубликованный в ``/cmd_vel`` рядом с потоком сглаживателя, жил бы до его следующего сообщения
    (≤ 50 мс): на входе ``twist_mux`` получалось «ноль — снова ход — ноль».
    """

    def __init__(self, node):
        self._node = node
        self._cancel_client = node.create_client(CancelGoal, _FOLLOW_PATH_CANCEL_SRV)
        self._halt_twist = HaltTwist(node, Twist)

    def __call__(self, reason: str, rounds: int = _HALT_ROUNDS_ON_FAILURE) -> str:
        kinds = []
        for i in range(max(1, rounds)):
            if i:
                time.sleep(_HALT_ROUND_GAP_SEC)
            kinds.append(self._cancel_round())
            zero_topic = self._halt_twist.publish()
        kind = CANCEL_CONFIRMED if CANCEL_CONFIRMED in kinds else kinds[-1]
        log = self._node.get_logger()
        line = f"#4435 halt контроллера ({reason}): отмена follow_path {kinds} -> {kind}, ноль в {zero_topic}"
        (log.warning if kind == CANCEL_CONFIRMED else log.info)(line)
        return kind

    def _cancel_round(self) -> str:
        call, response = _cancel_all_goals(self._cancel_client, _FOLLOW_PATH_CANCEL_LABEL, _HALT_CANCEL_TIMEOUT_SEC)
        if not call.success:
            return call.kind
        return classify_cancel_response(response).kind


def _halt_after(result: MCPToolResult, halt: Optional[Callable[..., str]], reason: str) -> MCPToolResult:
    """Неуспех навигации → погасить контроллер; исход остановки — в ``data`` (для логов и HIL)."""
    if halt is not None:
        result.data = {**(result.data or {}), "controller_halt": halt(reason)}
    return result


def _cancel_goal_best_effort(goal_handle, logger) -> None:
    """Таймаут не должен оставлять робота ехать дальше, пока мы говорим «не доехал»."""
    try:
        goal_handle.cancel_goal_async()
    except Exception as exc:  # noqa: BLE001 - отмена вторична, ответ об исходе важнее
        logger.warning(f"Не удалось отменить цель Nav2 после таймаута: {exc}")


def _confirm_localization(result: MCPToolResult, track) -> MCPToolResult:
    """#4495: успех Nav2 → «приехал» только если поза за поездку не теряла опору (``core.localization_check``).

    Nav2 судит о прибытии по позе в ``map``; если ICP-одометрия была потеряна или карта прыгнула,
    эта поза ничего не говорит о мире. Тогда исход — ``NAV_LOCALIZATION_LOST``, фразу строит код.
    Вердикт кладётся в ``data["localization"]`` при любом исходе (для логов и HIL).
    """
    if track is None:
        return result
    verdict = track.verdict()
    extra = {"localization": verdict.status, "localization_detail": verdict.detail}
    if result.success and not verdict.trusted:
        result = _nav_failure(NAV_LOCALIZATION_LOST)
    result.data = {**(result.data or {}), **extra}
    return result


def relative_goal_in_map(
    pose_source: Callable[[], MapPose], x: float, y: float, theta: float
):
    """#5160: относительная точка ``base_footprint`` → точка ``map`` ровно один раз.

    Nav2 ищет ``base_footprint``→``map`` на штамп цели при каждом
    перепланировании. Цель в ``base_footprint`` старше истории TF падает
    с ``Extrapolation Error`` (живой прогон 23.11: планировщик приступил
    через 18,4 с). Кэш TF планировщика — дефолт tf2, 10 с: ключ
    ``tf_buffer_duration`` в yaml узел не читает (#5151). Точка мира от штампа не зависит.

    Возвращает ``(x, y, theta, frame_id)`` в ``map`` или ``MCPToolResult`` отказа.
    Трансформа нет — отказ; цель в ``base_footprint`` «как раньше» не шлётся
    (ADR-0148).
    """
    pose = pose_source()
    if not pose.ok:
        return _pose_failure(pose, "Не поехал: не знаю, где стою на карте")
    yaw = pose.theta or 0.0
    return (
        pose.x + x * math.cos(yaw) - y * math.sin(yaw),
        pose.y + x * math.sin(yaw) + y * math.cos(yaw),
        yaw + theta,
        pose.frame_id,
    )


def _send_nav_goal(
    nav_client,
    node,
    x: float,
    y: float,
    theta: float,
    frame_id: str = "map",
    timeout: float = 120.0,
    halt: Optional[Callable[..., str]] = None,
    localization: Optional[LocalizationWatch] = None,
):
    """Поездка к цели с проверкой локализации (#4495): сигналы слушаются только на время поездки.

    ``localization`` (``LocalizationWatch``) — для целей в кадре карты; без него — как раньше.
    Остальное — :func:`_drive_to_goal`.
    """
    track = localization.start() if localization is not None else None
    try:
        result = _drive_to_goal(nav_client, node, x, y, theta, frame_id=frame_id, timeout=timeout, halt=halt)
    finally:
        if localization is not None:
            localization.stop(track)
    return _confirm_localization(result, track)


def _drive_to_goal(
    nav_client,
    node,
    x: float,
    y: float,
    theta: float,
    frame_id: str = "map",
    timeout: float = 120.0,
    halt: Optional[Callable[..., str]] = None,
):
    """Shared helper: send a NavigateToPose goal and block until completion.

    Успех — только если Nav2 вернул ``GoalStatus.STATUS_SUCCEEDED`` (#3789):
    ``ABORTED``/``CANCELED``/таймаут/отказ в приёме цели — честный неуспех.
    Данные успеха — как достигнута цель (``action_outcome.nav_data``, #4344): время от
    принятия цели до ответа Nav2 и путь до цели по обратной связи.

    #4435: если цель ушла в Nav2 и исход ≠ успех (ABORTED/CANCELED/неизвестный статус,
    таймаут результата, нет ответа на отправку) — ``halt`` гасит controller_server
    (``ControllerHalt``). Без сервера и при отказе в приёме цели гасить нечего.

    Returns ``MCPToolResult``.
    """
    if not nav_client.wait_for_server(timeout_sec=1.0):
        return _nav_failure(NAV_SERVER_UNAVAILABLE)

    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = frame_id
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    # #5160: кадр цели в лог — HIL-вердикт читает эту строку, не угадывает map.
    node.get_logger().info(
        f"[navigate_to_pose] цель: frame_id={frame_id} x={x:.3f} y={y:.3f} theta={theta:.3f}"
    )
    goal.pose.pose.position.x = x
    goal.pose.pose.position.y = y
    goal.pose.pose.position.z = 0.0
    goal.pose.pose.orientation.z = math.sin(theta / 2.0)
    goal.pose.pose.orientation.w = math.cos(theta / 2.0)

    distances: List[float] = []
    send_future = nav_client.send_goal_async(goal, feedback_callback=_distance_feedback(distances))
    if not wait_future(send_future, timeout_sec=10.0) or send_future.result() is None:
        return _halt_after(_nav_failure(NAV_NO_RESPONSE), halt, NAV_NO_RESPONSE)

    goal_handle = send_future.result()
    if not goal_handle.accepted:
        return _nav_failure(NAV_REJECTED)

    started = time.monotonic()
    result_future = goal_handle.get_result_async()
    if not wait_future(result_future, timeout_sec=timeout) or result_future.result() is None:
        _cancel_goal_best_effort(goal_handle, node.get_logger())
        return _halt_after(_nav_failure(NAV_TIMEOUT), halt, NAV_TIMEOUT)

    status = getattr(result_future.result(), "status", None)
    outcome = classify_nav_status(status)
    if not outcome.success:
        return _halt_after(_nav_failure(outcome.kind, status), halt, outcome.kind)
    return MCPToolResult(
        success=True, data=nav_data(NAV_SUCCEEDED, time.monotonic() - started, start_distance(distances))
    )


def _arrived_message(result: MCPToolResult, where: str) -> str:
    """Подсказка тула модели (v1) по тому же исходу, что и фраза кода диалога: уже стоял или доехал."""
    if (result.data or {}).get(kn.NAV_ARRIVAL_FIELD) == kn.NAV_ALREADY_THERE:
        return f"Уже стою на {where}"
    return f"Приехал к {where}"


def _future_response(future, completed: bool):
    """``(ответ, текст ошибки)`` будущего вызова сервиса; ``result()`` rclpy может бросить."""
    if not completed:
        return None, None
    try:
        return future.result(), None
    except Exception as exc:  # noqa: BLE001 - исключение будущего = вызов не удался
        return None, str(exc) or type(exc).__name__


def _pose_failure(pose: MapPose, message: str) -> MCPToolResult:
    """Отказ по позе на карте: причину строит код из статуса (#4390, ADR-0148), не одометрия молча."""
    return MCPToolResult(
        success=False,
        error=f"Не могу определить позицию робота на карте: {pose.reason}",
        message=message,
        data={"pose_status": pose.status, "frame_id": pose.frame_id},
    )


# ============================================================
# NavigateToWaypointTool — reads from WaypointStore (DB)
# ============================================================


class NavigateToWaypointTool(MCPTool):
    """Навигация к именованной точке из базы данных вейпоинтов."""

    event_source = "action:/navigate_to_pose"
    #: #4495: сторож локализации; ставит ``__init__`` (без него — тул собран в обход конструктора, проверки нет).
    localization_watch: Optional[LocalizationWatch] = None
    #: #4694: замки twist_mux; ставит ``__init__``. Нет атрибута — тул собран в обход, проверки нет.

    def __init__(self, node, waypoint_store: "WaypointAdapter"):
        super().__init__(node)
        self.nav_client = ActionClient(node, NavigateToPose, "navigate_to_pose")
        self.controller_halt = ControllerHalt(node)
        self.localization_watch = LocalizationWatch(node)
        self.twist_locks = TwistMuxLocks(node)
        self.waypoint_store = waypoint_store
        self.current_goal_handle = None

    @property
    def name(self) -> str:
        return "navigate_to_waypoint"

    @property
    def description(self) -> str:
        return (
            "Навигация робота к именованной точке (waypoint) из базы. "
            "Используй для команд типа 'иди к кухне', 'поезжай в зал'. "
            "Сначала проверь доступные точки через list_waypoints."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="waypoint",
                type="string",
                description="Название точки назначения (например 'кухня', 'зал')",
                required=True,
            )
        ]

    @property
    def slice(self) -> str:
        # ADR-0052 / issue #1998 §6.2: navigation, personality.
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.LONG

    def _find(self, said: str):
        """Точка реестра по сказанному: точное имя, иначе то же слово в другом падеже (#5705).

        Возвращает ``(имя, координаты, пояснение)``; координат нет - точка не найдена или подходят несколько.
        """
        coords = self.waypoint_store.get_waypoint(said)
        if coords is not None:
            return said, coords, ""
        names = [point["name"] for point in self.waypoint_store.list_waypoints()]
        match = waypoint_names.resolve(said, names)
        if match.name is not None:
            self.log_info(f"🧭 Точка '{said}' - это '{match.name}' из реестра")
            return match.name, self.waypoint_store.get_waypoint(match.name), ""
        if match.candidates:
            return said, None, "Подходят несколько точек: " + ", ".join(match.candidates)
        return said, None, "Доступные точки: " + (", ".join(names) if names else "нет сохранённых точек")

    def execute(self, waypoint: str) -> MCPToolResult:
        """Выполнить навигацию к точке из БД."""
        self.log_info(f"Навигация к точке: {waypoint}")

        said = waypoint
        waypoint, coords, hint = self._find(said)
        if coords is None:
            return MCPToolResult(
                success=False,
                error=f"Неизвестная точка '{said}'",
                message=hint,
                data={**nav_data(kn.NAV_UNKNOWN_TARGET), kn.NAV_TARGET_FIELD: said},
            )

        # Цель — в кадре точки (#4390). Точка до #4390 без frame_id — как и раньше в ``map``,
        # но помечена: её писали из /odom, совпадение с картой не гарантировано.
        frame_id = coords.get("frame_id") or LEGACY_WAYPOINT_FRAME
        frame_assumed = not coords.get("frame_id")
        if frame_assumed:
            self.log_warning(f"Точка '{waypoint}' без кадра (записана до #4390 из /odom) — цель в '{frame_id}'")
        self.log_info(
            f"📍 Координаты: x={coords['x']:.2f}, y={coords['y']:.2f}, θ={coords['theta']:.2f} [{frame_id}]"
        )

        # До цели: залипший замок глушит cmd_vel, «еду» было бы ложью (#4694).
        refusal = _lock_refusal(self, f"Навигация к {waypoint} не начата")
        if refusal is not None:
            return _with_target(refusal, waypoint, waypoint=waypoint)

        result = _send_nav_goal(
            self.nav_client,
            self.node,
            coords["x"],
            coords["y"],
            coords["theta"],
            frame_id=frame_id,
            timeout=120.0,
            halt=self.controller_halt,
            localization=self.localization_watch,
        )
        _with_target(
            result, waypoint, waypoint=waypoint, coordinates=coords, frame_id=frame_id, frame_assumed=frame_assumed
        )
        if result.success:
            result.message = _arrived_message(result, f"точке {waypoint}")
            self.log_info(f"✅ Навигация к {waypoint} завершена: {result.data.get(kn.NAV_ARRIVAL_FIELD)}")
        return result


# ============================================================
# NavigateToCoordinatesTool — navigate to arbitrary (x, y, θ)
# ============================================================


class NavigateToCoordinatesTool(MCPTool):
    """Навигация к произвольным координатам в map frame."""

    event_source = "action:/navigate_to_pose"
    #: #4495: сторож локализации; ставит ``__init__`` (без него — тул собран в обход конструктора, проверки нет).
    localization_watch: Optional[LocalizationWatch] = None
    #: #5643: замки twist_mux, как у точки (#4694); ставит ``__init__``.

    def __init__(self, node):
        super().__init__(node)
        self.nav_client = ActionClient(node, NavigateToPose, "navigate_to_pose")
        self.controller_halt = ControllerHalt(node)
        self.localization_watch = LocalizationWatch(node)
        self.twist_locks = TwistMuxLocks(node)

    @property
    def name(self) -> str:
        return "navigate_to_coordinates"

    @property
    def description(self) -> str:
        return (
            "Навигация робота к произвольным координатам (x, y, theta) в системе координат карты. "
            "Используй для возвращения на сохранённую позицию (после get_current_pose)."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(name="x", type="number", description="Координата X в метрах", required=True),
            MCPToolParameter(name="y", type="number", description="Координата Y в метрах", required=True),
            MCPToolParameter(
                name="theta",
                type="number",
                description="Ориентация в радианах (по умолчанию 0.0)",
                required=False,
                default=0.0,
            ),
        ]

    @property
    def slice(self) -> str:
        # ADR-0052 / issue #1998 §6.2: navigation, personality.
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.LONG

    def execute(self, x: float, y: float, theta: float = 0.0) -> MCPToolResult:
        self.log_info(f"Навигация к координатам: x={x:.2f}, y={y:.2f}, θ={theta:.2f}")
        target = f"({x:.1f}, {y:.1f})"

        refusal = _lock_refusal(self, f"Навигация к ({x:.2f}, {y:.2f}) не начата")
        if refusal is not None:
            return _with_target(refusal, target, x=x, y=y, theta=theta)

        result = _send_nav_goal(
            self.nav_client,
            self.node,
            x,
            y,
            theta,
            timeout=120.0,
            halt=self.controller_halt,
            localization=self.localization_watch,
        )
        _with_target(result, target, x=x, y=y, theta=theta)
        if result.success:
            result.message = _arrived_message(result, f"точке ({x:.1f}, {y:.1f})")
            self.log_info(f"✅ Навигация к ({x:.2f}, {y:.2f}) завершена")
        return result


# ============================================================
# MoveDirectionTool — relative movement
# ============================================================


class MoveDirectionTool(MCPTool):
    """Инструмент для движения в направлении."""

    event_source = "action:/navigate_to_pose"
    #: #5160: источник позы на карте; ставит ``__init__``.
    #: Нет атрибута — тул собран в обход, цели нет.
    _pose_source: Optional[Callable[[], MapPose]] = None

    DIRECTIONS = {
        "вперёд": {"x": 1.0, "y": 0.0, "theta": 0.0},
        "назад": {"x": -1.0, "y": 0.0, "theta": 0.0},
        "налево": {"x": 0.0, "y": 0.0, "theta": math.pi / 2},
        "направо": {"x": 0.0, "y": 0.0, "theta": -math.pi / 2},
    }

    def __init__(self, node, pose_source: Optional[Callable[[], MapPose]] = None):
        super().__init__(node)
        self.nav_client = ActionClient(node, NavigateToPose, "navigate_to_pose")
        self.controller_halt = ControllerHalt(node)
        # #5643: замки twist_mux, как у точки (#4694).
        self.twist_locks = TwistMuxLocks(node)
        # #5160: тот же сеанс TF, что у «где ты» (mcp_server.map_pose_source).
        # Без него — свой на один запрос: постоянный слушатель /tf в этой ноде
        # жёг ~45 % CPU (map_pose.py).
        self._pose_source = (
            pose_source if pose_source is not None else MapPoseSource(lambda: OnDemandTf(node))
        )

    @property
    def name(self) -> str:
        return "move_direction"

    @property
    def description(self) -> str:
        return "Движение робота в указанном направлении. Используй для команд 'вперёд', 'назад', 'поверни налево'."

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="direction",
                type="string",
                description="Направление движения",
                required=True,
                enum=list(self.DIRECTIONS.keys()),
            ),
            MCPToolParameter(
                name="distance",
                type="number",
                description="Расстояние в метрах (по умолчанию 1.0). Только для движения вперёд/назад.",
                required=False,
                default=1.0,
            ),
        ]

    @property
    def slice(self) -> str:
        # ADR-0052 / issue #1998 §6.2: navigation, personality.
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.LONG

    def execute(self, direction: str, distance: float = 1.0) -> MCPToolResult:
        """Выполнить движение в направлении."""
        self.log_info(f"Движение: {direction}, дистанция: {distance}м")

        if direction not in self.DIRECTIONS:
            return MCPToolResult(success=False, error=f"Неизвестное направление: {direction}")

        coords = self.DIRECTIONS[direction].copy()
        if direction in ["вперёд", "назад"]:
            coords["x"] *= distance

        # До цели и до запроса позы: при занятом руле робот не поедет, считать точку незачем (#5643).
        refusal = _lock_refusal(self, f"Движение {direction} не начато")
        if refusal is not None:
            return refusal

        # #5160: один раз base_footprint → map в момент отправки. Дальше цель не
        # пересчитывается ни при одном перепланировании: штамп цели Nav2
        # больше не нужен.
        pose_source = self._pose_source
        if pose_source is None:
            return MCPToolResult(
                success=False,
                error="нет источника позы на карте: тул собран в обход конструктора",
                message="Не поехал: не знаю, где стою на карте",
            )
        world = relative_goal_in_map(pose_source, coords["x"], coords["y"], coords["theta"])
        if isinstance(world, MCPToolResult):
            return world
        goal_x, goal_y, goal_theta, frame_id = world

        result = _send_nav_goal(
            self.nav_client,
            self.node,
            goal_x,
            goal_y,
            goal_theta,
            frame_id=frame_id,
            timeout=60.0,
            halt=self.controller_halt,
        )
        if result.success:
            result.data = {
                **(result.data or {}),
                "direction": direction,
                "distance": distance,
                "relative_coords": coords,
                "goal_frame_id": frame_id,
                "goal_x": goal_x,
                "goal_y": goal_y,
            }
            result.message = f"Приехал: {direction} {distance}м"
            self.log_info(f"✅ Движение {direction} завершено")
        return result


# ============================================================
# StopNavigationTool
# ============================================================


class StopNavigationTool(MCPTool):
    """Инструмент для остановки навигации."""

    event_source = "srv:/navigate_to_pose/_action/cancel_goal"

    def __init__(self, node):
        super().__init__(node)
        self.cancel_client = node.create_client(CancelGoal, "/navigate_to_pose/_action/cancel_goal")
        self.controller_halt = ControllerHalt(node)

    @property
    def name(self) -> str:
        return "stop_navigation"

    @property
    def description(self) -> str:
        return "Остановить текущую навигацию робота. Используй для команд 'стоп', 'остановись', 'отмени движение'."

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return []

    @property
    def slice(self) -> str:
        # ADR-0052 / issue #1998 §6.2: stop, personality.
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.FAST

    def execute(self) -> MCPToolResult:
        self.log_info("Остановка навигации")

        call, response = _cancel_all_goals(self.cancel_client, _CANCEL_ALL_LABEL, _CANCEL_ALL_TIMEOUT_SEC)
        # #4435: контроллер гасим всегда — «сирота» FollowPath едет и без активной NavigateToPose.
        halt_kind = self.controller_halt("stop_navigation", rounds=1)

        # Успех — только по ответу сервера отмены (#3789, ADR-0148): фразу строит код.
        if not call.success:
            self.log_warning(f"⚠️ {call.error}")
            return MCPToolResult(
                success=False,
                error=call.error,
                message="Не уверен, что остановился: отмена навигации не подтверждена",
                data={"outcome": call.kind},
            )

        outcome = classify_cancel_response(response)
        if not outcome.success:
            self.log_warning(f"⚠️ {outcome.error}")
            return MCPToolResult(
                success=False, error=outcome.error, message=outcome.message, data={"outcome": outcome.kind}
            )
        self.log_info(f"Отмена подтверждена: {outcome.kind}")
        kind, message = outcome.kind, outcome.message
        if kind == CANCEL_NO_ACTIVE_GOAL and halt_kind == CANCEL_CONFIRMED:
            # Цели навигации не было, а контроллер ещё вёл робота (#4435): это остановка, не «и так стою».
            kind, message = CANCEL_CONFIRMED, "Останавливаюсь"
        return MCPToolResult(success=True, message=message, data={"outcome": kind, "controller_halt": halt_kind})


# ============================================================
# ListWaypointsTool — reads from WaypointStore
# ============================================================


class ListWaypointsTool(MCPTool):
    """Список доступных точек из базы данных."""

    def __init__(self, node, waypoint_store: "WaypointAdapter"):
        super().__init__(node)
        self.waypoint_store = waypoint_store

    @property
    def name(self) -> str:
        return "list_waypoints"

    @property
    def description(self) -> str:
        return "Получить список всех сохранённых точек (waypoints) для навигации на текущей карте."

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return []

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.INSTANT

    def execute(self) -> MCPToolResult:
        waypoints = self.waypoint_store.list_waypoints()
        active_map = self.waypoint_store.get_active_map()
        map_name = (active_map["name"] or "без имени") if active_map else "карта не задана"

        if not waypoints:
            return MCPToolResult(
                success=True,
                data={"waypoints": [], "map_name": map_name},
                message=f"Нет сохранённых точек (карта: {map_name}). Скажи 'запомни это место как [имя]' чтобы добавить.",
            )

        return MCPToolResult(
            success=True,
            data={"waypoints": waypoints, "map_name": map_name},
            message=f"Карта '{map_name}': {', '.join(w['name'] for w in waypoints)} ({len(waypoints)} точек)",
        )


# ============================================================
# SaveWaypointTool — saves current robot pose as a named waypoint
# ============================================================


class SaveWaypointTool(MCPTool):
    """Сохранить текущую позицию робота как именованную точку."""

    event_source = "inproc:waypoint_store"

    def __init__(self, node, waypoint_store: "WaypointAdapter", pose_source: Callable[[], MapPose], mapping_state=None):
        super().__init__(node)
        self.waypoint_store = waypoint_store
        self._pose_source = pose_source
        self.mapping_state = mapping_state

    @property
    def name(self) -> str:
        return "save_waypoint"

    @property
    def description(self) -> str:
        return (
            "Сохранить текущую позицию робота как именованную точку. "
            "Используй когда пользователь говорит 'запомни это место как кухня', "
            "'это зал', 'сохрани точку спальня'. "
            "Если точка с таким именем уже есть — координаты обновятся."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="name",
                type="string",
                description="Название точки (например 'кухня', 'зал', 'спальня')",
                required=True,
            )
        ]

    @property
    def slice(self) -> str:
        # ADR-0052 / issue #1998 §6.2: save waypoint, personality.
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.FAST

    def execute(self, name: str) -> MCPToolResult:
        self.log_info(f"Сохранение точки: {name}")

        # Нельзя сохранять точки пока идёт картографирование
        if self.mapping_state is not None and self.mapping_state.is_mapping():
            return MCPToolResult(
                success=False,
                error="Сейчас идёт картографирование. Завершите картографирование командой 'завершить картографирование', потом сохраняйте точки.",
            )

        pose = self._pose_source()
        if not pose.ok:
            self.log_warning(f"Точку '{name}' не сохранил: {pose.status} {pose.detail}")
            return _pose_failure(pose, f"Позиция на карте неизвестна — точку '{name}' не сохранил.")

        self.waypoint_store.save_waypoint(name, pose.x, pose.y, pose.theta, frame_id=pose.frame_id)
        self.log_info(f"✅ Точка '{name}' сохранена: ({pose.x:.2f}, {pose.y:.2f}, {pose.theta:.2f}) [{pose.frame_id}]")

        return MCPToolResult(
            success=True,
            data={"name": name, **pose.as_dict()},
            message=f"Запомнил! Точка '{name}' сохранена ({pose.x:.1f}, {pose.y:.1f})",
        )


# ============================================================
# DeleteWaypointTool — removes a named waypoint
# ============================================================


class DeleteWaypointTool(MCPTool):
    """Удалить именованную точку."""

    event_source = "inproc:waypoint_store"

    def __init__(self, node, waypoint_store: "WaypointAdapter"):
        super().__init__(node)
        self.waypoint_store = waypoint_store

    @property
    def name(self) -> str:
        return "delete_waypoint"

    @property
    def description(self) -> str:
        return (
            "Удалить сохранённую точку по имени. "
            "Используй когда пользователь говорит 'удали зал', 'забудь кухню'."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="name",
                type="string",
                description="Название точки для удаления",
                required=True,
            )
        ]

    @property
    def slice(self) -> str:
        # ADR-0052 / issue #1998 §6.2: delete waypoint, personality.
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.INSTANT

    def execute(self, name: str) -> MCPToolResult:
        self.log_info(f"Удаление точки: {name}")

        if self.waypoint_store.delete_waypoint(name):
            return MCPToolResult(success=True, message=f"Точка '{name}' удалена")
        else:
            return MCPToolResult(
                success=False,
                error=f"Точка '{name}' не найдена",
                message=f"Нет такой точки. Проверь список через list_waypoints.",
            )


# ============================================================
# ClearWaypointsTool — removes ALL waypoints for the active map
# ============================================================


class ClearWaypointsTool(MCPTool):
    """Удалить все точки текущей карты."""

    event_source = "inproc:waypoint_store"

    def __init__(self, node, waypoint_store: "WaypointAdapter"):
        super().__init__(node)
        self.waypoint_store = waypoint_store

    @property
    def name(self) -> str:
        return "clear_waypoints"

    @property
    def description(self) -> str:
        return (
            "Удалить ВСЕ сохранённые точки на текущей карте. "
            "Используй когда пользователь говорит 'очисти все точки', 'удали все точки'."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return []

    @property
    def slice(self) -> str:
        # ADR-0052 / issue #1998 §6.2: clear waypoints, personality.
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.INSTANT

    def execute(self) -> MCPToolResult:
        self.log_info("Очистка всех точек")
        count = self.waypoint_store.clear_waypoints()
        return MCPToolResult(
            success=True,
            data={"deleted_count": count},
            message=f"Удалено {count} точек" if count > 0 else "Нет точек для удаления",
        )


# ============================================================
# GetCurrentPoseTool — returns robot's current map position
# ============================================================


class GetCurrentPoseTool(MCPTool):
    """Получить текущую позицию робота на карте."""

    def __init__(self, node, pose_source: Callable[[], MapPose]):
        super().__init__(node)
        self._pose_source = pose_source

    @property
    def name(self) -> str:
        return "get_current_pose"

    @property
    def description(self) -> str:
        return (
            "Получить текущую позицию робота (x, y, theta) в системе координат карты. "
            "Используй перед 'миссиями' чтобы запомнить точку возврата, "
            "или когда пользователь спрашивает 'где ты?'."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return []

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.FAST

    def execute(self) -> MCPToolResult:
        self.log_info("Запрос текущей позиции")

        pose = self._pose_source()
        if not pose.ok:
            self.log_warning(f"Позиция на карте недоступна: {pose.status} {pose.detail}")
            return _pose_failure(pose, "Позиция на карте неизвестна")

        self.log_info(f"📍 Позиция: x={pose.x:.2f}, y={pose.y:.2f}, θ={pose.theta:.2f} [{pose.frame_id}]")
        return MCPToolResult(
            success=True,
            data=pose.as_dict(),
            message=f"Позиция: ({pose.x:.2f}, {pose.y:.2f}), угол {math.degrees(pose.theta):.0f}°",
        )
