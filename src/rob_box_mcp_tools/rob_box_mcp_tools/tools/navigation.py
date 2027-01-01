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

from typing import Any, Callable, Dict, List, Optional, TYPE_CHECKING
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
    GOAL_STATUS_ABORTED,
    GOAL_STATUS_ACCEPTED,
    GOAL_STATUS_CANCELED,
    GOAL_STATUS_CANCELING,
    GOAL_STATUS_EXECUTING,
    GOAL_STATUS_SUCCEEDED,
    NAV_ABORTED,
    NAV_CANCELED,
    NAV_GOAL_STALLED,
    NAV_LOCALIZATION_GUARD,
    NAV_LOCALIZATION_LOST,
    NAV_LOCK_HELD,
    NAV_LOCK_UNKNOWN,
    NAV_NO_RESPONSE,
    NAV_PREEMPTED,
    NAV_REJECTED,
    NAV_SERVER_UNAVAILABLE,
    NAV_SUCCEEDED,
    NAV_TIMEOUT,
    arrival_refuted,
    classify_cancel_response,
    classify_nav_status,
    classify_service_call,
    guard_outcome_supported,
    nav_data,
    nav_outcome,
    stall_outcome_supported,
    start_distance,
    trip_ceiling_s,
    trip_deadline_s,
)
from rob_box_dialog import knowledge as kn
from rob_box_nav_common.follow_path_halt import FOLLOW_PATH_CANCEL_SRV, ZERO_TWIST_REPEATS, HaltTwist
from .. import hil_pace, map_hold, trip_left_topic, waypoint_names
from ..core.localization_check import stall_fields
from ..localization_watch import LocalizationWatch
from ..motion_calls import CALLS, PREEMPTED_BY_TOOL
from . import nav_behaviors as nb
from ..map_pose import LEGACY_WAYPOINT_FRAME, MapPose, MapPoseSource, OnDemandTf

_CANCEL_ALL_LABEL = "Nav2 cancel_goal"
_CANCEL_ALL_TIMEOUT_SEC = 5.0

# #4435: «сирота» FollowPath. Nav2 Humble ``BtActionNode`` при таймауте подтверждения цели
# (``default_server_timeout``) сбрасывал future и возвращал FAILURE без goal handle, а его
# ``halt()`` отменял только цель с handle. Запрос цели уже ушёл: controller_server принимал
# её позже и вёл робота, хотя NavigateToPose давно ABORTED. Nav2 1.5.4 (``bt_action_node.hpp``) по таймауту
# сам шлёт «отменить все цели» действия, а ``halt()`` ждёт ответа в пределах срока.
# Стенд HIL 22.12.2026 (набор №8, опись уборки §12.2): провокация ``default_server_timeout`` 10 мс — 11 таймаутов
# подтверждения (follow_path, compute_path_to_pose, spin) на трёх целях; каждый раз дерево отменило все цели,
# controller_server остановился, сироты не было. Поэтому круг гашения один: второй ловил позднее подтверждение
# Humble и стоил +1 с к каждому неуспеху. Сам круг остаётся общим «стоп контроллера» тулов поездки (navigation,
# approach, follow, find_person, face_group): при любом исходе ≠ успех — отмена всех целей ``follow_path`` + нулевая
# скорость от имени Nav2
# (``HaltTwist``: на вход сглаживателя скорости, когда он в цепочке команды, иначе прямо в ``/cmd_vel`` — #5455).
_FOLLOW_PATH_CANCEL_SRV = FOLLOW_PATH_CANCEL_SRV
_FOLLOW_PATH_CANCEL_LABEL = "controller_server follow_path cancel_goal"
_HALT_CANCEL_TIMEOUT_SEC = 2.0
_HALT_ROUNDS_ON_FAILURE = 1
_HALT_ROUND_GAP_SEC = 1.0
_ZERO_TWIST_REPEATS = ZERO_TWIST_REPEATS

# #4694: twist_mux глушит cmd_vel (priority 10), пока любой из замков True. timeout 0.0 — залипшее
# значение держится и без новых сообщений, поэтому «не видел» ≠ «свободно».
JOYSTICK_LOCK_TOPIC = "/joystick_lock"
TELEOP_LOCK_TOPIC = "/teleop_lock"
# Тот же потолок ожидания первого сообщения, что у GetRobotStatusTool (system.py), не таймаут Nav2.
_LOCK_FIRST_MSG_TIMEOUT_SEC = 2.0
# #5720: оба замка их издатели публикуют 20 Гц (узел пульта - пока открыт порт приёмника, арбитр - всегда). False,
# которого не слышно дольше этого срока, уже не «свободно»: издатель замолчал (приёмник пульта вынули, узел умер).
# True срока не имеет: twist_mux держит его без новых сообщений, и тул тоже.
_LOCK_STALE_AFTER_SEC = 2.0

# Ожидания тула вокруг самой поездки. Вместе с гашением контроллера это всё, что тул тратит сверх срока поездки
# (``trip_overhead_s``): ядро диалога ждёт тул «потолок срока + запас», и запас обязан их покрывать (#5632).
_SERVER_WAIT_SEC = 1.0
_GOAL_ACCEPT_TIMEOUT_SEC = 10.0
_HALT_SERVICE_WAIT_SEC = 0.5
# Срок по длине пути пересчитывается, пока едем: Nav2 отдаёт путь обратной связью и может перестроить его длиннее.
_TRIP_WAIT_SLICE_SEC = 1.0

# #5632: цель, которую сняла следующая. Состояние целей action-сервера NavigateToPose видно всем клиентам.
NAV_STATUS_TOPIC = "/navigate_to_pose/_action/status"
_ACTIVE_GOAL_STATUSES = (GOAL_STATUS_ACCEPTED, GOAL_STATUS_EXECUTING)
# Итог прежней цели и состояние новой идут разными каналами (ответ action и тема): даём теме догнать.
_PREEMPT_STATUS_GRACE_SEC = 0.3
_PREEMPT_STATUS_POLL_SEC = 0.05
# #5379, #6753: отменённая поездка ждёт состояние сторожа локализации и срабатывание сторожа продвижения (они и итог
# Nav2 идут разными путями).
_GUARD_GRACE_SEC = 0.5

#: Дерево поведения цели ``NavigateToPose`` (поле ``behavior_tree``): пусто - дерево Nav2 по умолчанию
#: (``default_nav_to_pose_bt_xml``). Своё дерево шлёт слежение (``follow.FOLLOW_TREE``).
DEFAULT_TREE = ""
# Смена дерева (#6302, C5). Nav2 вытесняет идущую цель новой, только если дерево у них одно
# (``NavigateToPoseNavigator::onPreempt``, так и в Humble 1.1.20): иначе новая цель - ABORTED с кодом 0, а идущая едет
# дальше. Поэтому при другом дереве идущая цель сначала снимается, и своя уходит, когда у Nav2 не осталось
# незавершённых.
# Снимаемая (CANCELING) тоже занята: пока она не закрыта, новая цель для Nav2 - вытеснение, и он отверг бы её так же.
NAV_CANCEL_SRV = "/navigate_to_pose/_action/cancel_goal"
_BUSY_GOAL_STATUSES = (GOAL_STATUS_ACCEPTED, GOAL_STATUS_EXECUTING, GOAL_STATUS_CANCELING)
_DONE_GOAL_STATUSES = (GOAL_STATUS_SUCCEEDED, GOAL_STATUS_CANCELED, GOAL_STATUS_ABORTED)
# Сколько последних завершённых целей помнит сторож: снятые смена дерева ждёт по идентификаторам из ответа отмены.
_DONE_GOALS_MEMORY = 64
_TREE_SWITCH_CANCEL_TIMEOUT_SEC = 2.0
# Стенд C5 (Nav2 1.5.4, 20.12.2026): отмена закрывала цель за доли секунды; срок - с запасом на нагрузку Main Pi.
_TREE_SWITCH_WAIT_SEC = 3.0


def trip_overhead_s() -> float:
    """Сколько секунд тул поездки может работать сверх срока самой поездки (худший случай - исход ``timeout``).

    До цели: замки ``twist_mux``, ожидание action-сервера, снятие цели с другим деревом (:func:`_switch_tree`), приём
    цели. После срока: гашение контроллера в :data:`_HALT_ROUNDS_ON_FAILURE` круга с паузой между ними.
    """
    switch = _HALT_SERVICE_WAIT_SEC + _TREE_SWITCH_CANCEL_TIMEOUT_SEC + _TREE_SWITCH_WAIT_SEC
    before = _LOCK_FIRST_MSG_TIMEOUT_SEC + _SERVER_WAIT_SEC + switch + _GOAL_ACCEPT_TIMEOUT_SEC
    halt = _HALT_ROUNDS_ON_FAILURE * (_HALT_SERVICE_WAIT_SEC + _HALT_CANCEL_TIMEOUT_SEC)
    return before + halt + (_HALT_ROUNDS_ON_FAILURE - 1) * _HALT_ROUND_GAP_SEC


def lock_block(joystick: Optional[bool], teleop: Optional[bool]) -> Optional[str]:
    """Что сказать до цели по последним Bool замков.

    ``None`` в аргументе — сообщения не было или замок замолчал (#5720). Любой True — ``NAV_LOCK_HELD``.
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
    ни «свободно», ни «занято» (#4694). ``block`` ждёт сообщение не дольше
    ``_LOCK_FIRST_MSG_TIMEOUT_SEC`` (как холодный старт статуса робота).
    Нет ``std_msgs`` (CI без ROS) — подписок нет, ``block`` честно ``NAV_LOCK_UNKNOWN``.

    Замок, который замолчал (#5720). Последнее False старше ``_LOCK_STALE_AFTER_SEC`` — тоже «неизвестен»: узел
    пульта перестаёт публиковать ``/joystick_lock``, когда порт приёмника потерян, и помнить его прежнее «свободно»
    значило бы ехать без приёмника пульта (опыт 14.12.2026: через 3 с без сообщений ``block`` отвечал «ехать
    можно»). Перед таким ответом ``block`` ждёт свежее сообщение тот же срок, что и первое: издатели шлют 20 Гц, и
    короткая задержка обратных вызовов узла тулов не должна стоить поездки. Последнее True держится без срока — как
    в twist_mux, который глушит ``cmd_vel``, пока не придёт False.
    """

    def __init__(
        self,
        node,
        wait_timeout_sec: float = _LOCK_FIRST_MSG_TIMEOUT_SEC,
        stale_after_sec: float = _LOCK_STALE_AFTER_SEC,
        clock: Callable[[], float] = time.monotonic,
    ):
        self._wait_timeout_sec = wait_timeout_sec
        self._stale_after_sec = stale_after_sec
        self._clock = clock
        self._values: dict = {}
        self._heard_at: dict = {}
        self._heard = threading.Condition()
        try:
            from std_msgs.msg import Bool  # noqa: PLC0415 — лениво: модуль импортируется в CI без ROS

            from .. import telemetry_feed  # noqa: PLC0415 — модуль хоста робота, как Bool выше

            # Через подачу телеметрии сервера (#6604): замки — 2×20 Гц, в исполнителе сервера это 40 пробуждений в
            # секунду с перебором всех его сущностей — главный поток mcp_server на роботе 16,3 % после #6608.
            telemetry_feed.subscribe(node, Bool, JOYSTICK_LOCK_TOPIC, self._on(JOYSTICK_LOCK_TOPIC), 10)
            telemetry_feed.subscribe(node, Bool, TELEOP_LOCK_TOPIC, self._on(TELEOP_LOCK_TOPIC), 10)
        except Exception as exc:  # noqa: BLE001 — нет пакета = замка не видно, цель не слать
            node.get_logger().warning(f"#4694 замки twist_mux без подписок: {exc}")

    def _on(self, topic: str):
        def callback(msg) -> None:
            with self._heard:
                self._values[topic] = bool(msg.data)
                self._heard_at[topic] = self._clock()
                self._heard.notify_all()

        return callback

    def _current(self, topic: str, now: float) -> Optional[bool]:
        """Значение замка для решения «ехать ли»: True, свежее False или ``None`` (не слышали или замолчал)."""
        value = self._values.get(topic)
        if value is False and now - self._heard_at.get(topic, now) > self._stale_after_sec:
            return None
        return value

    def block(self) -> Optional[str]:
        """``NAV_LOCK_HELD`` / ``NAV_LOCK_UNKNOWN`` / ``None`` (оба False и оба свежие — цель можно слать).

        Пока ответ «неизвестен» (замка не слышали или он замолчал), ждёт сообщение, но не дольше
        ``wait_timeout_sec``; «занято» и «свободно» отдаёт сразу.
        """
        deadline = self._clock() + self._wait_timeout_sec
        with self._heard:
            while True:
                answer = self._answer()
                remaining = deadline - self._clock()
                if answer != NAV_LOCK_UNKNOWN or remaining <= 0:
                    return answer
                if not self._heard.wait(timeout=remaining):
                    return self._answer()  # срок вышел, сообщений не было

    def _answer(self) -> Optional[str]:
        now = self._clock()
        return lock_block(self._current(JOYSTICK_LOCK_TOPIC, now), self._current(TELEOP_LOCK_TOPIC, now))


#: Замки по узлам: ``id(узла) -> (узел, замки)``; узел в паре держит свой ``id`` занятым (#6035).
_TWIST_LOCKS: dict = {}


def twist_mux_locks(node) -> TwistMuxLocks:
    """Замки ``twist_mux`` узла: одна пара подписок на узел, сколько бы тулов поездки их ни просило (#6035).

    Оба замка публикуются 20 Гц, а обратный вызов rclpy стоит около миллисекунды ЦП (#5473): своя пара подписок у
    каждого тула поездки - 40 вызовов в секунду на тул впустую, ответ у всех один и тот же. Подписки - через подачу
    телеметрии сервера (``telemetry_feed``, #6604), не в его исполнителе.
    """
    known = _TWIST_LOCKS.get(id(node))
    if known is None:
        known = _TWIST_LOCKS[id(node)] = (node, TwistMuxLocks(node))
    return known[1]


#: Остановка от имени Nav2 по узлам: ``id(узла) -> (узел, HaltTwist)`` — как замки выше.
_HALT_TWISTS: dict = {}


def halt_twist(node) -> HaltTwist:
    """Нулевая скорость от имени Nav2 (``HaltTwist``): одна пара издателей ``/cmd_vel`` и ``/cmd_vel_nav`` на узел.

    Своя пара у каждого тула поездки (``ControllerHalt``) давала узлу ``mcp_server`` по девять издателей на обе темы
    (рантайм-аудит 21.12.2026, прогон 50912142237; 12.12 — по четыре): девять писателей в графе для одного и того же
    нуля. Издатели создаются сразу (первое сообщение нового издателя теряется), поэтому кэш, а не создание по месту.
    """
    known = _HALT_TWISTS.get(id(node))
    if known is None:
        known = _HALT_TWISTS[id(node)] = (node, HaltTwist(node, Twist))
    return known[1]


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


#: #5760: цель, вытеснившая прежнюю, первые обратные связи несёт с остатком пути ПРЕЖНЕЙ цели: Nav2 считает
#: ``distance_remaining`` по пути на доске дерева поведения, а новый путь планировщик кладёт туда раз в секунду.
#: Стенд 14.12.2026: до «вахты» 12.4 м, а тул записал 41.272 м и срок 427.7 с. Пока поездка начинается
#: (``_START_SETTLE_SEC`` от первой обратной связи - период планировщика с запасом на расчёт пути), остаток пути,
#: упавший скачком больше ``_START_JUMP_M``, - это смена пути, а не езда: под Nav2 робот за это время проезжает
#: не больше 0.6 м (``velocity_smoother.max_velocity`` 0.2 м/с). Позже окна путь мог сократиться и по делу (сняли
#: объезд) - там остаётся наибольшее: срок считается от старта, и длинный путь робот уже ехал.
_START_SETTLE_SEC = 3.0
_START_JUMP_M = 1.0
#: До цели больше стольких метров пути - робот поехал, и диалогу пора говорить «Еду к точке …». Ближе он доедет раньше,
#: чем договорит: там звучит один итог («Я уже на точке …», «Приехал …»), как и без этого слова.
_ON_THE_WAY_M = 1.0


def _distance_feedback(
    distances: List[float], latest: Optional[List[float]] = None, on_way: Callable[[], None] = lambda: None
):
    """Обратная связь Nav2 → ``distance_remaining`` в ``distances`` (путь до цели в начале поездки, #4344).

    В списке остаётся одно число — наибольшее из пришедших (его и берёт ``start_distance``): обратная связь идёт с
    частотой дерева навигации (``bt_loop_duration`` 10 мс), а поездка с #5632 длится до потолка срока.
    Исключение — начало поездки (#5760): остаток, упавший скачком, заменяет наибольшее — оно было путём прежней цели.
    ``latest`` (#5741) — последняя обратная связь: ``[остаток пути, момент прихода по часам модуля]``.
    ``on_way`` — «поехал», один раз: первый остаток больше ``_ON_THE_WAY_M``. Пока путь не посчитан, Nav2 шлёт ноль.
    """
    first_at: List[float] = []
    going: List[bool] = []

    def on_feedback(message) -> None:
        value = getattr(getattr(message, "feedback", None), "distance_remaining", None)
        if not isinstance(value, (int, float)):
            return
        now = time.monotonic()
        if latest is not None:
            latest[:] = [float(value), now]
        if value > _ON_THE_WAY_M and not going:
            going.append(True)
            on_way()
        if not distances:
            distances.append(float(value))
            first_at.append(now)
        elif value > distances[0]:
            distances[0] = float(value)
        elif distances[0] - value > _START_JUMP_M and now - first_at[0] <= _START_SETTLE_SEC:
            distances[0] = float(value)

    return on_feedback


class GoalLedger:
    """Порядок целей ``NavigateToPose``, отправленных тулами этого процесса (#5632).

    Три тула (точка, координаты, направление) шлют цели одному action-серверу, а он ведёт одну: приняв следующую,
    Nav2 (Humble и 1.5.4) завершает прежнюю статусом ABORTED. Для прежнего вызова тула это не отказ навигации, а
    вытеснение.
    Метка ставится при отправке, до ответа сервера: итог прежней цели приходит через миллисекунды после приёма
    новой, и вызов, который ждал прежнюю, успевает проснуться раньше вызова, который отправил новую. Цель, которую
    Nav2 не принял (отказ, нет ответа), метку снимает - она никого не вытеснила.

    Память: метка нужна, пока не вернулся вызов старше неё; вернулись все - учёт пуст.

    С меткой учёт помнит дерево поведения цели (#6302, C5): по нему :func:`_switch_tree` решает, снимать ли идущую цель.
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._last = 0
        self._open: set = set()  # вызовы, что ещё не вернулись
        self._standing: set = set()  # цели, которые Nav2 не отверг: приняты или ответа ещё нет
        self._trees: dict = {}  # метка -> дерево поведения цели

    def sent(self, tree: str = DEFAULT_TREE) -> int:
        """Цель с деревом ``tree`` уходит в Nav2: её метка."""
        with self._lock:
            self._last += 1
            self._open.add(self._last)
            self._standing.add(self._last)
            self._trees[self._last] = tree
            return self._last

    def running_tree(self, exclude: int) -> Optional[str]:
        """Дерево самой новой цели тулов этого процесса, которую Nav2 может вести сейчас: вызов не вернулся, цель не
        отвергнута. ``None`` - такой нет. ``exclude`` - своя метка.

        Дерево - свойство открытого вызова, а не «стоящей» метки: ``_standing`` отвечает на вопрос «кто кого вытеснил»
        и чистится под него. Слежение, пережившее чужую поездку, из ``_standing`` уходит, когда её вызов вернулся, а
        идёт по-прежнему (ревью Баюна, #6492).
        """
        with self._lock:
            live = [mark for mark in self._open if mark != exclude and mark in self._trees]
            return self._trees[max(live)] if live else None

    def withdrawn(self, mark: int) -> None:
        """Nav2 цель не принял."""
        with self._lock:
            self._standing.discard(mark)
            self._trees.pop(mark, None)  # вести её Nav2 не может

    def superseded(self, mark: int) -> bool:
        """После цели ``mark`` тулы отправили ещё одну, и Nav2 её не отверг."""
        with self._lock:
            return any(other > mark for other in self._standing)

    def closed(self, mark: int) -> None:
        """Вызов с целью ``mark`` вернулся."""
        with self._lock:
            self._open.discard(mark)
            self._trees.pop(mark, None)
            oldest = min(self._open, default=None)
            self._standing = set() if oldest is None else {other for other in self._standing if other > oldest}


#: Один учёт на процесс: у каждого тула свой ``ActionClient``, а сервер у них общий.
_GOAL_LEDGER = GoalLedger()


_GOAL_UUID_BYTES = 16


def _uuid_bytes(holder) -> Optional[bytes]:
    """Идентификатор цели байтами (``holder.goal_id.uuid``); нет поля или в нём не 16 байт - ``None``."""
    try:
        value = bytes(bytearray(int(item) for item in holder.goal_id.uuid))
    except Exception:  # noqa: BLE001 - без идентификатора свою цель от чужой не отличить, это не сбой поездки
        return None
    return value if len(value) == _GOAL_UUID_BYTES else None


class NavGoalWatch:
    """Цели ``NavigateToPose`` в работе у Nav2 по теме состояния action-сервера (#5632).

    Нужен для цели, пришедшей мимо тулов: карта мостика шлёт ``NavigateToPose`` своим клиентом
    (``rob_box_quest.nav2_goal``), ``bt_navigator`` слушает ``/goal_pose``. :class:`GoalLedger` таких не видит.
    Нет ``rclpy.qos`` (CI без ROS) или подписка не создалась - сторожа нет, чужая цель не распознаётся, как до #5632.

    Смена дерева (#6302, C5, :func:`_switch_tree`): сторож знает, есть ли у Nav2 незавершённая цель (принята,
    выполняется или снимается), и снимает все цели клиентом сервиса отмены (один на узел, как и сам сторож).
    """

    def __init__(self, node) -> None:
        self._lock = threading.Lock()
        self._active: tuple = ()
        self._busy: tuple = ()
        self._done: dict = {}  # последние завершённые цели: идентификатор -> True, по порядку прихода
        self._cancel_client = None
        try:
            self._cancel_client = node.create_client(CancelGoal, NAV_CANCEL_SRV)
        except Exception as exc:  # noqa: BLE001 - без клиента отмены цель с другим деревом не снимается, как до C5
            node.get_logger().warning(f"#6302 отмена целей NavigateToPose без клиента: {exc}")
        try:
            from action_msgs.msg import GoalStatusArray  # noqa: PLC0415 - лениво: модуль импортируется в CI без ROS
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: PLC0415

            # Как у сторожа сирот FollowPath (#4458): поздний подписчик сразу получает последнее состояние.
            qos = QoSProfile(
                depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
            )
            node.create_subscription(GoalStatusArray, NAV_STATUS_TOPIC, self.on_status, qos)
        except Exception as exc:  # noqa: BLE001 - без сторожа тулы работают, как до #5632
            node.get_logger().warning(f"#5632 состояние целей NavigateToPose без подписки: {exc}")

    def on_status(self, message) -> None:
        active, busy, done = [], [], []
        for entry in getattr(message, "status_list", ()):
            status = getattr(entry, "status", None)
            if status not in _BUSY_GOAL_STATUSES and status not in _DONE_GOAL_STATUSES:
                continue
            goal = _uuid_bytes(getattr(entry, "goal_info", None))
            if goal is None:  # цель без читаемого идентификатора за чужую не считаем
                continue
            if status in _DONE_GOAL_STATUSES:
                done.append(goal)
                continue
            busy.append(goal)
            if status in _ACTIVE_GOAL_STATUSES:
                active.append(goal)
        with self._lock:
            self._active = tuple(active)
            self._busy = tuple(busy)
            for goal in done:
                self._done[goal] = True
            while len(self._done) > _DONE_GOALS_MEMORY:
                self._done.pop(next(iter(self._done)))

    def busy(self) -> bool:
        """У Nav2 есть незавершённая цель: принята, выполняется или ещё снимается."""
        with self._lock:
            return bool(self._busy)

    def wait_idle(self, wait_sec: float, goals=()) -> bool:
        """Ждать, пока у Nav2 не останется незавершённых целей, а цели ``goals`` (идентификаторы байтами) не придут
        завершёнными; не дольше ``wait_sec``. ``True`` - дождались.

        ``goals`` - снятые отменой: если её приняли раньше, чем тема состояния успела показать цель, «незавершённых нет»
        было бы ложью, и своя цель ушла бы, пока прежняя ещё снимается (ревью Баюна, #6492).
        """
        deadline = time.monotonic() + max(0.0, wait_sec)
        while not self._idle(goals):
            if time.monotonic() >= deadline:
                return False
            time.sleep(_PREEMPT_STATUS_POLL_SEC)
        return True

    def _idle(self, goals) -> bool:
        with self._lock:
            return not self._busy and all(goal in self._done for goal in goals)

    def cancel_all(self):
        """Снять все цели ``NavigateToPose``: ``(исход вызова, ответ)``; клиента нет - ``None``."""
        if self._cancel_client is None:
            return None
        return _cancel_all_goals(self._cancel_client, _CANCEL_ALL_LABEL, _TREE_SWITCH_CANCEL_TIMEOUT_SEC)

    def other_active(self, own: Optional[bytes], wait_sec: float = 0.0) -> bool:
        """У Nav2 в работе есть цель, кроме ``own``. Ждёт состояние не дольше ``wait_sec``.

        ``own`` неизвестен - своей цели от чужой не отличить, ответ «нет» (лишнее гашение безопаснее пропущенного).
        """
        if own is None:
            return False
        deadline = time.monotonic() + max(0.0, wait_sec)
        while True:
            with self._lock:
                if any(goal != own for goal in self._active):
                    return True
            if time.monotonic() >= deadline:
                return False
            time.sleep(_PREEMPT_STATUS_POLL_SEC)


#: Сторожа по узлам: ``id(узла) -> (узел, сторож)``; узел в паре держит свой ``id`` занятым.
_GOAL_WATCHES: dict = {}


def nav_goal_watch(node) -> NavGoalWatch:
    """Сторож целей узла: один на узел, сколько бы тулов его ни просило."""
    known = _GOAL_WATCHES.get(id(node))
    if known is None:
        known = _GOAL_WATCHES[id(node)] = (node, NavGoalWatch(node))
    return known[1]


#: Чем доказано вытеснение (поле ``preempted_by`` данных исхода): следующей целью тула этого процесса
#: (``motion_calls.PREEMPTED_BY_TOOL``) или целью, пришедшей мимо тулов (мостик, ``/goal_pose``).
PREEMPTED_BY_FOREIGN = "foreign_goal"


def _preempted_by(mark: int, goal_handle, watch: Optional[NavGoalWatch], kind: str) -> Optional[str]:
    """Чем доказано, что цель сняла следующая (#5632); ``None`` - не доказано, исход остаётся отказом.

    Цель тула этого процесса - по :class:`GoalLedger`, сразу и при любом неуспехе. Поворот или шаг нового вызова цели
    ``NavigateToPose`` не шлёт и в учёте целей не виден: он снимает поездку сам (``_clear_navigation``), и CANCELED
    вытесненного вызова - его рук дело (#7025). Чужая цель - по состоянию action-сервера и только при ABORTED: так Nav2
    завершает прежнюю цель, принимая новую; CANCELED - это отмена.
    """
    if _GOAL_LEDGER.superseded(mark):
        return PREEMPTED_BY_TOOL
    if kind == NAV_CANCELED and CALLS.ended() == NAV_PREEMPTED:
        return PREEMPTED_BY_TOOL
    if watch is not None and kind == NAV_ABORTED:
        if watch.other_active(_uuid_bytes(goal_handle), wait_sec=_PREEMPT_STATUS_GRACE_SEC):
            return PREEMPTED_BY_FOREIGN
    return None


def _cancel_all_goals(client, label: str, timeout_sec: float):
    """Отменить ВСЕ цели action-сервера (нулевые uuid и время). Возвращает ``(исход вызова, ответ)``."""
    ready = client.wait_for_service(timeout_sec=_HALT_SERVICE_WAIT_SEC)
    response, completed, error = None, False, None
    if ready:
        request = CancelGoal.Request()
        request.goal_info = GoalInfo()  # нулевые uuid и время — отменить все цели
        future = client.call_async(request)
        completed = wait_future(future, timeout_sec=timeout_sec)
        response, error = _future_response(future, completed)
    call = classify_service_call(ready=ready, completed=completed, response=response, label=label, error=error)
    return call, response


def _tree_label(tree: str) -> str:
    """Дерево для журнала: имя файла, пустое - «по умолчанию»."""
    return tree.rsplit("/", 1)[-1] if tree else "по умолчанию"


def _switch_refusal(cause: str, detail: str) -> MCPToolResult:
    """Своя цель не ушла: идущую цель с другим деревом снять не удалось. Фраза - «Навигация недоступна»."""
    result = _nav_failure(NAV_NO_RESPONSE)
    result.error = f"Не снял идущую цель Nav2 с другим деревом поведения: {detail}"
    result.data = {**(result.data or {}), "tree_switch": cause}
    return result


def _switch_tree(watch: Optional[NavGoalWatch], tree: str, mark: int, logger) -> Optional[MCPToolResult]:
    """Взять руль перед своей целью с деревом ``tree`` (метка ``mark`` уже в учёте целей).

    Вызов, который кончили («стой») или обогнали (новая команда), цель не шлёт: иначе поиск человека после «стой» ехал к
    следующему месту, а после «езжай в холл» вытеснял новую поездку своей целью (#7025, ``motion_calls``). Живой вызов
    вытесняет начатые раньше и снимает идущую цель с другим деревом (:func:`_cancel_other_tree`); «стой» мог прийти и
    за это время.

    Возвращает ``None`` - своя цель может уходить, иначе отказ.
    """
    refused = nb.ended_refusal(CALLS.claim(), logger)
    if refused is not None:
        return refused
    refused = _cancel_other_tree(watch, tree, mark, logger)
    if refused is not None:
        return refused
    return nb.ended_refusal(CALLS.ended(), logger)


def _cancel_other_tree(watch: Optional[NavGoalWatch], tree: str, mark: int, logger) -> Optional[MCPToolResult]:
    """Снять идущую цель с другим деревом перед своей с деревом ``tree``.

    Nav2 вытесняет идущую цель новой, только если у них одно дерево (``NavigateToPoseNavigator::onPreempt``, в Humble
    1.1.20 так же): иначе новая цель - ABORTED с кодом 0 и пустым текстом, а идущая едет дальше. Тул счёл бы это
    вытеснением и промолчал: «иди за мной» во время поездки и «езжай в холл» во время слежения робот пропускал. Стенд
    C5 (#6302, 20.12.2026, Nav2 1.5.4): так в обе стороны.

    Дерево идущей цели - по учёту целей этого процесса (:class:`GoalLedger`); цели тулов там нет, а у Nav2 цель есть -
    это цель мимо тулов (карта мостика, ``/goal_pose``), у неё дерево по умолчанию. Дерево то же - ничего не делаем,
    Nav2 вытеснит сам, без остановки. Другое - отмена всех целей и ожидание, пока у Nav2 не останется незавершённых,
    а снятые отменой не придут завершёнными; прежний вызов тула видит свою метку вытесненной (метка новой цели уже в
    учёте) и молчит. Сторожа или клиента отмены нет (тул собран в обход конструктора) - как до C5.

    Возвращает ``None`` - своя цель может уходить, иначе отказ (``NAV_NO_RESPONSE``, причина в ``tree_switch``).
    """
    if watch is None:
        return None
    running = _GOAL_LEDGER.running_tree(exclude=mark)
    if running is None and watch.busy():
        running = DEFAULT_TREE
    if running is None or running == tree:
        return None
    logger.info(f"#6302 смена дерева Nav2: идёт {_tree_label(running)}, нужно {_tree_label(tree)} - снимаю идущую цель")
    cancel = watch.cancel_all()
    if cancel is None:
        return None
    call, response = cancel
    if not call.success:
        return _switch_refusal(call.kind, call.error or call.kind)
    outcome = classify_cancel_response(response)
    if outcome.kind not in (CANCEL_CONFIRMED, CANCEL_NO_ACTIVE_GOAL):
        return _switch_refusal(outcome.kind, outcome.error or outcome.kind)
    canceled = [goal for goal in map(_uuid_bytes, getattr(response, "goals_canceling", None) or ()) if goal is not None]
    if not watch.wait_idle(_TREE_SWITCH_WAIT_SEC, canceled):
        return _switch_refusal("still_busy", f"прежняя цель не закрылась за {_TREE_SWITCH_WAIT_SEC:.0f} с")
    return None


class ControllerHalt:
    """Гарантированная остановка controller_server после NavigateToPose (#4435).

    ``halt(reason, rounds)`` отменяет все цели ``follow_path`` и публикует нулевую скорость.
    Возвращает вид исхода отмены (``action_outcome``): ``CANCEL_CONFIRMED`` — «сирота» была
    и погашена, ``CANCEL_NO_ACTIVE_GOAL`` — контроллер и так стоял, иначе — сбой вызова.

    Ноль идёт туда же, куда пишет Nav2 (``rob_box_nav_common.follow_path_halt.HaltTwist``, #5455, #5481): со
    сглаживателем скорости в цепочке — на его вход ``/cmd_vel_nav``, без него — прямо в ``/cmd_vel``.
    Ноль, опубликованный в ``/cmd_vel`` рядом с потоком сглаживателя, жил бы до его следующего сообщения
    (≤ 50 мс): на входе ``twist_mux`` получалось «ноль — снова ход — ноль».
    """

    def __init__(self, node):
        self._node = node
        self._cancel_client = node.create_client(CancelGoal, _FOLLOW_PATH_CANCEL_SRV)
        self._halt_twist = halt_twist(node)  # одна пара издателей на узел, сколько бы тулов ни было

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
        # Важность — двумя строками вызова: rclpy помнит её за местом вызова и на смену бросает ValueError
        # «Logger severity cannot be changed between calls» (стенд 15.12: stop_navigation в пути упал после halt без цели).
        if kind == CANCEL_CONFIRMED:
            log.warning(line)
        else:
            log.info(line)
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
    elif _canceled(result) and track.guard_lost_reason() is not None and guard_outcome_supported():
        # #5379: цель снял сторож локализации, а не человек — «потерял, где нахожусь на карте, — стою».
        guarded = _nav_failure(NAV_LOCALIZATION_GUARD)
        guarded.data = {**(result.data or {}), **(guarded.data or {}), "guard_reason": track.guard_lost_reason()}
        result = guarded
    elif _canceled(result) and track.goal_stalled() is not None and stall_outcome_supported():
        # #6753: цель снял сторож продвижения — путь до неё не сокращался (за стеной): «к точке не пробраться».
        stalled = _nav_failure(NAV_GOAL_STALLED)
        stalled.data = {**(result.data or {}), **(stalled.data or {}), **stall_fields(track.goal_stalled())}
        result = stalled
    result.data = {**(result.data or {}), **extra}
    return result


def _canceled(result: MCPToolResult) -> bool:
    """Исход поездки — отмена цели Nav2 (CANCELED)."""
    return not result.success and (result.data or {}).get(kn.NAV_OUTCOME_FIELD) == NAV_CANCELED


def _await_guard(track, seconds: float = _GUARD_GRACE_SEC) -> None:
    """Отменённая поездка: подождать до ``seconds`` состояние сторожа локализации или срабатывание сторожа продвижения.

    Сторожа шлют своё до отмены цели, но тема и итог Nav2 идут разными путями: сообщение может прийти чуть позже
    итога. Пока ждём, подписки поездки живы (их снимает :func:`_send_nav_goal` после этого ожидания).
    """
    deadline = time.monotonic() + seconds
    while track.guard_lost_reason() is None and track.goal_stalled() is None and time.monotonic() < deadline:
        time.sleep(0.05)


def _guards_supported() -> bool:
    """Ядро знает хоть один вид исхода «цель снял сторож» — отмену стоит сверить со сторожами."""
    return guard_outcome_supported() or stall_outcome_supported()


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
    ceiling: Optional[float] = None,
    watch: Optional[NavGoalWatch] = None,
):
    """Поездка к цели с проверкой локализации (#4495): сигналы слушаются только на время поездки.

    ``localization`` (``LocalizationWatch``) — для целей в кадре карты; без него — как раньше.
    Остальное — :func:`_drive_to_goal`.
    """
    track = localization.start() if localization is not None else None
    accepted = getattr(track, "on_goal_accepted", None)
    try:
        result = _drive_to_goal(
            nav_client,
            node,
            x,
            y,
            theta,
            frame_id=frame_id,
            timeout=timeout,
            halt=halt,
            ceiling=ceiling,
            watch=watch,
            on_accepted=accepted,
        )
        if track is not None and _canceled(result) and _guards_supported():
            _await_guard(track)
    finally:
        if localization is not None:
            localization.stop(track)
    return _confirm_localization(result, track)


def _wait_trip(
    result_future, distances: List[float], started: float, timeout: float, ceiling: Optional[float],
    on_slice: Optional[Callable[[], None]] = None,
):
    """Ждать исход цели: ``(дождались, срок в секундах, который действовал)``.

    Без ``ceiling`` срок — ``timeout``, как до #5632. С ним срок считается по длине пути
    (``action_outcome.trip_deadline_s``) и пересчитывается, пока едем: путь становится известен с первой обратной
    связью Nav2 и растёт, если Nav2 перестроил его длиннее; ``ceiling`` — потолок. ``on_slice`` — раз в секунду такого
    ожидания.
    """
    done = threading.Event()
    result_future.add_done_callback(lambda _: done.set())
    while True:
        deadline = timeout if ceiling is None else trip_deadline_s(start_distance(distances), ceiling)
        deadline *= hil_pace.PACE.factor()  # стенд HIL: сим медленнее стены - срок длиннее (в бою множитель 1)
        remaining = deadline - (time.monotonic() - started)
        if remaining <= 0.0:
            return False, deadline
        if done.wait(timeout=remaining if ceiling is None else min(remaining, _TRIP_WAIT_SLICE_SEC)):
            return True, deadline
        if on_slice is not None:
            on_slice()


def _tell_left(tell: Callable[[Optional[float]], None], latest: List[float], started: float) -> None:
    """Остаток пути по последней обратной связи Nav2 — диалогу («далеко ещё?», ADR-0165 §9.5).

    Начало поездки молчим: там остаток посчитан по пути прежней цели (``_START_SETTLE_SEC``, #5760). Молчит и Nav2 —
    старое число за новое не выдаём.
    """
    now = time.monotonic()
    remaining, age = _last_feedback(latest, now)
    if age is not None and age <= _TRIP_WAIT_SLICE_SEC and now - started > _START_SETTLE_SEC:
        tell(remaining)


def _trip_fields(deadline: float, distances: List[float]) -> dict:
    """Срок, который действовал, и путь, по которому он посчитан, — в данные исхода (журнал, стенд)."""
    path = start_distance(distances)
    return {"deadline_s": round(deadline, 1), "start_distance_m": None if path is None else round(path, 3)}


def _drive_to_goal(
    nav_client,
    node,
    x: float,
    y: float,
    theta: float,
    frame_id: str = "map",
    timeout: float = 120.0,
    halt: Optional[Callable[..., str]] = None,
    ceiling: Optional[float] = None,
    watch: Optional[NavGoalWatch] = None,
    on_accepted: Optional[Callable[[str], None]] = None,
):
    """Shared helper: send a NavigateToPose goal and block until completion.

    Успех — только если Nav2 вернул ``GoalStatus.STATUS_SUCCEEDED`` (#3789):
    ``ABORTED``/``CANCELED``/таймаут/отказ в приёме цели — честный неуспех.
    Данные успеха — как достигнута цель (``action_outcome.nav_data``, #4344): время от
    принятия цели до ответа Nav2 и путь до цели по обратной связи.

    #4435: если цель ушла в Nav2 и исход ≠ успех (ABORTED/CANCELED/неизвестный статус,
    таймаут результата, нет ответа на отправку) — ``halt`` гасит controller_server
    (``ControllerHalt``). Без сервера и при отказе в приёме цели гасить нечего.

    #5632: срок — ``timeout``, а с ``ceiling`` — по длине пути до этого потолка (:func:`_wait_trip`). Цель, которую
    сняла следующая (:func:`_preempted_by`), — исход ``NAV_PREEMPTED`` без гашения: контроллер уже ведёт новую цель,
    отмена «всех целей ``follow_path``» остановила бы её.

    #6302 C5: цель идёт с деревом по умолчанию; идущую цель с другим деревом (слежение) сначала снимает
    :func:`_switch_tree`. Штамп цели ставится после этого - перед самой отправкой.

    #7025: там же вызов, который уже кончили («стой», новая команда), получает отказ - цель не уходит.

    #6753: ``on_accepted`` получает hex ``goal_id`` принятой цели - по нему трек поездки узнаёт срабатывание сторожа
    продвижения о своей цели.

    Returns ``MCPToolResult``.
    """
    if not nav_client.wait_for_server(timeout_sec=_SERVER_WAIT_SEC):
        return _nav_failure(NAV_SERVER_UNAVAILABLE)

    goal = NavigateToPose.Goal()
    goal.behavior_tree = DEFAULT_TREE  # #6302 C5: дерево по умолчанию — явно, как в учёте целей
    goal.pose.header.frame_id = frame_id
    # #5160: кадр цели в лог — HIL-вердикт читает эту строку, не угадывает map.
    node.get_logger().info(
        f"[navigate_to_pose] цель: frame_id={frame_id} x={x:.3f} y={y:.3f} theta={theta:.3f}"
    )
    goal.pose.pose.position.x = x
    goal.pose.pose.position.y = y
    goal.pose.pose.position.z = 0.0
    goal.pose.pose.orientation.z = math.sin(theta / 2.0)
    goal.pose.pose.orientation.w = math.cos(theta / 2.0)

    mark = _GOAL_LEDGER.sent(DEFAULT_TREE)
    try:
        # #7025: вызов уже кончили - цель не шлём. #6302 C5: идёт цель с другим деревом (слежение) - сначала снять
        # её, иначе Nav2 отвергнет эту.
        refused = _switch_tree(watch, DEFAULT_TREE, mark, node.get_logger())
        if refused is not None:
            _GOAL_LEDGER.withdrawn(mark)
            return refused
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        return _await_goal(nav_client, node, goal, mark, timeout, halt, ceiling, watch, on_accepted)
    finally:
        _GOAL_LEDGER.closed(mark)


def _await_goal(
    nav_client, node, goal, mark: int, timeout: float, halt, ceiling: Optional[float], watch, on_accepted=None
):
    """Отправить цель с меткой ``mark`` и дождаться исхода; правила — в :func:`_drive_to_goal`."""
    distances: List[float] = []
    latest: List[float] = []
    # Шаг на метр и поворот (срока по длине пути у них нет) - не дорога: ни «поехал», ни остатка пути о них не говорим.
    tell_left = trip_left_topic.teller(node) if ceiling is not None else (lambda left_m, started=False: None)
    feedback = _distance_feedback(distances, latest, lambda: tell_left(None, started=True))
    send_future = nav_client.send_goal_async(goal, feedback_callback=feedback)
    if not wait_future(send_future, timeout_sec=_GOAL_ACCEPT_TIMEOUT_SEC) or send_future.result() is None:
        _GOAL_LEDGER.withdrawn(mark)
        return _halt_after(_nav_failure(NAV_NO_RESPONSE), halt, NAV_NO_RESPONSE)

    goal_handle = send_future.result()
    if not goal_handle.accepted:
        _GOAL_LEDGER.withdrawn(mark)
        return _nav_failure(NAV_REJECTED)
    uuid = _uuid_bytes(goal_handle)
    if on_accepted is not None and uuid is not None:
        on_accepted(uuid.hex())

    started = time.monotonic()
    result_future = goal_handle.get_result_async()
    try:
        # #7025: «стой», пока цель летела к Nav2, застал бы её непринятой - снимаем сразу после приёма.
        with CALLS.cancel_on_end(lambda: goal_handle.cancel_goal_async(), nav2_replaces=True):
            finished, deadline = _wait_trip(
                result_future, distances, started, timeout, ceiling, lambda: _tell_left(tell_left, latest, started)
            )
    finally:
        tell_left(None)
    if not finished or result_future.result() is None:
        _cancel_goal_best_effort(goal_handle, node.get_logger())
        result = _halt_after(_nav_failure(NAV_TIMEOUT), halt, NAV_TIMEOUT)
        result.data = {**(result.data or {}), **_trip_fields(deadline, distances)}
        return result

    status = getattr(result_future.result(), "status", None)
    outcome = classify_nav_status(status)
    if not outcome.success:
        proof = _preempted_by(mark, goal_handle, watch, outcome.kind)
        if proof is not None:
            node.get_logger().info(
                f"#5632 цель снята новой ({proof}, статус Nav2 {status!r}): контроллер не гашу, он ведёт новую цель"
            )
            result = _nav_failure(NAV_PREEMPTED)
            result.data = {**(result.data or {}), "preempted_by": proof}
            return result
        return _halt_after(_nav_failure(outcome.kind, status), halt, outcome.kind)
    now = time.monotonic()
    remaining, age = _last_feedback(latest, now)
    if arrival_refuted(remaining, age):
        result = _refuted_arrival(node, status, remaining, age)
        result.data = {**result.data, "elapsed_s": round(now - started, 3), **_trip_fields(deadline, distances)}
        return result
    # Строка журнала на каждый приезд: по ней видно, с каким запасом работает правило #5741 на живых поездках.
    node.get_logger().info(f"[navigate_to_pose] SUCCEEDED за {now - started:.1f} с, {_feedback_note(remaining, age)}")
    data = nav_data(NAV_SUCCEEDED, now - started, start_distance(distances))
    return MCPToolResult(success=True, data={**data, "deadline_s": round(deadline, 1)})


def _last_feedback(latest: List[float], now: float):
    """``(остаток пути, возраст в секундах)`` последней обратной связи Nav2; её не было — ``(None, None)``."""
    seen = list(latest)
    if len(seen) != 2:
        return None, None
    return seen[0], max(0.0, now - seen[1])


def _feedback_note(remaining: Optional[float], age: Optional[float]) -> str:
    """Последняя обратная связь Nav2 словами — для журнала узла."""
    if remaining is None or age is None:
        return "обратной связи не было"
    return f"последняя обратная связь: до цели {remaining:.2f} м пути, за {age:.2f} с до результата"


def _refuted_arrival(node, status, remaining: float, age: float):
    """#5741: Nav2 ответил успехом, а его же свежая обратная связь — что до цели ещё ехать: исход ``aborted``.

    Так Nav2 закрывает цель, чей ``follow_path`` отменили извне. Контроллер не гасится: робота остановил тот, кто
    отменил, а отмена «всех целей ``follow_path``» сняла бы поездку, которая могла начаться следом.
    """
    said = f"Nav2 ответил SUCCEEDED, хотя за {age:.2f} с до этого сообщал: до цели {remaining:.1f} м пути"
    node.get_logger().warning(f"#5741 {said} (follow_path отменён извне?): исход aborted, контроллер не гашу")
    result = _nav_failure(NAV_ABORTED, status)
    result.error = said
    result.data = {
        **(result.data or {}),
        "refuted_success": True,
        "remaining_m": round(remaining, 3),
        "feedback_age_s": round(age, 3),
    }
    return result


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
    #: #5632: сторож чужих целей Nav2 (``goal_watch``); ставит ``__init__``. Нет атрибута — чужая цель не распознаётся.

    def __init__(self, node, waypoint_store: "WaypointAdapter"):
        super().__init__(node)
        self.nav_client = ActionClient(node, NavigateToPose, "navigate_to_pose")
        self.controller_halt = ControllerHalt(node)
        self.localization_watch = LocalizationWatch(node)
        self.twist_locks = twist_mux_locks(node)
        self.goal_watch = nav_goal_watch(node)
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
            halt=self.controller_halt,
            localization=self.localization_watch,
            # #5632: срок по длине пути; потолок задаёт ядро диалога (без него в пине - прежние 120 с).
            ceiling=trip_ceiling_s(),
            watch=getattr(self, "goal_watch", None),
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
    #: #5632: сторож чужих целей Nav2 (``goal_watch``), как у точки; ставит ``__init__``.

    def __init__(self, node):
        super().__init__(node)
        self.nav_client = ActionClient(node, NavigateToPose, "navigate_to_pose")
        self.controller_halt = ControllerHalt(node)
        self.localization_watch = LocalizationWatch(node)
        self.twist_locks = twist_mux_locks(node)
        self.goal_watch = nav_goal_watch(node)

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
            halt=self.controller_halt,
            localization=self.localization_watch,
            ceiling=trip_ceiling_s(),  # #5632: срок по длине пути, как у точки
            watch=getattr(self, "goal_watch", None),
        )
        _with_target(result, target, x=x, y=y, theta=theta)
        if result.success:
            result.message = _arrived_message(result, f"точке ({x:.1f}, {y:.1f})")
            self.log_info(f"✅ Навигация к ({x:.2f}, {y:.2f}) завершена")
        return result


# ============================================================
# MoveDirectionTool — relative movement
# ============================================================


#: #6137: поворот на месте ``move_direction`` - угол по умолчанию и пределы, градусы.
DEFAULT_TURN_DEG = 90.0
MIN_TURN_DEG = 5.0
MAX_TURN_DEG = 180.0
#: Поле данных исхода ``move_direction``: поворот на месте или проезд (фраза ядра по нему).
MOVE_KIND_FIELD = "kind"
MOVE_KIND_TURN = "turn"
MOVE_KIND_MOVE = "move"


def clamp_turn_degrees(value: Any) -> float:
    """Угол поворота из аргумента модели: не число - 90°, знак отбрасывается (сторону задаёт направление), в [5, 180]."""
    try:
        degrees = abs(float(value))
    except (TypeError, ValueError):
        return DEFAULT_TURN_DEG
    if math.isnan(degrees):
        return DEFAULT_TURN_DEG
    return min(MAX_TURN_DEG, max(MIN_TURN_DEG, degrees))


def clear_navigation(tool: Any, name: str, label: str) -> None:
    """Снять идущую поездку перед поворотом или шагом тула ``tool``: контроллер и behavior_server не должны вести робота разом."""
    client = getattr(tool, "nav_cancel_client", None)
    if client is None:
        return
    call, response = _cancel_all_goals(client, _CANCEL_ALL_LABEL, _CANCEL_ALL_TIMEOUT_SEC)
    if call.success and classify_cancel_response(response).kind == CANCEL_CONFIRMED:
        tool.log_warning(f"{label}: шла поездка — снял её перед поворотом/шагом")
        tool.controller_halt(name, rounds=1)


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
    #: #6137: поворот на месте - на ``angle`` градусов (по умолчанию прежние 90). Стенд 17.12: «повернись налево на
    #: пятьдесят градусов» - угол модели девать было некуда, робот повернул на 81° и сказал «Приехал.».
    TURN_DIRECTIONS = ("налево", "направо")

    def __init__(self, node, pose_source: Optional[Callable[[], MapPose]] = None):
        super().__init__(node)
        self.nav_client = ActionClient(node, NavigateToPose, "navigate_to_pose")
        self.controller_halt = ControllerHalt(node)
        # #5643: замки twist_mux, как у точки (#4694).
        self.twist_locks = twist_mux_locks(node)
        # #5632: цель «вперёд на метр» тоже снимают следующей; срок у неё прежний, постоянный.
        self.goal_watch = nav_goal_watch(node)
        # #5379: сторож локализации снимает и «вперёд на метр» — тул говорит «потерял, где нахожусь на карте», а не
        # «движение отменили». Фразы без точки — ключи класса motion.rejected.localization_* (ядро 0.7.87, core#119).
        self.localization_watch = LocalizationWatch(node)
        # #5160: тот же сеанс TF, что у «где ты» (mcp_server.map_pose_source).
        # Без него — свой на один запрос: постоянный слушатель /tf в этой ноде
        # жёг ~45 % CPU (map_pose.py).
        self._pose_source = (
            pose_source if pose_source is not None else MapPoseSource(lambda: OnDemandTf(node))
        )
        # #6137: поворот и короткий шаг — действиями behavior_server (spin, drive_on_heading, backup) до самого угла и
        # пути; перед ними снимается идущая поездка (две цепочки команд в cmd_vel_nav разом нельзя).
        self.behaviors = nb.BehaviorRunner(node)
        self.nav_cancel_client = node.create_client(CancelGoal, "/navigate_to_pose/_action/cancel_goal")

    @property
    def name(self) -> str:
        return "move_direction"

    @property
    def description(self) -> str:
        return (
            "Движение робота: вперёд/назад на N метров или поворот на месте налево/направо на N градусов "
            "(по умолчанию 90). Используй для команд 'вперёд', 'назад', 'поверни налево', "
            "'повернись направо на 45 градусов'."
        )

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
            MCPToolParameter(
                name="angle",
                type="number",
                description=(
                    "Угол поворота в градусах (по умолчанию 90, от 5 до 180). Только для налево/направо: "
                    "«повернись налево на 45 градусов» - 45, «развернись» - 180."
                ),
                required=False,
                default=DEFAULT_TURN_DEG,
            ),
        ]

    @property
    def slice(self) -> str:
        # ADR-0052 / issue #1998 §6.2: navigation, personality.
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.LONG

    def execute(self, direction: str, distance: float = 1.0, angle: Any = DEFAULT_TURN_DEG) -> MCPToolResult:
        """Выполнить движение в направлении."""
        turning = direction in self.TURN_DIRECTIONS
        turn_deg = clamp_turn_degrees(angle) if turning else None
        if turning:
            self.log_info(f"Поворот: {direction} на {turn_deg:.0f}°")
        else:
            self.log_info(f"Движение: {direction}, дистанция: {distance}м")

        if direction not in self.DIRECTIONS:
            return MCPToolResult(success=False, error=f"Неизвестное направление: {direction}")

        coords = self.DIRECTIONS[direction].copy()
        if direction in ["вперёд", "назад"]:
            coords["x"] *= distance
        if turning:
            coords["theta"] = math.copysign(math.radians(turn_deg), coords["theta"])

        # До цели и до запроса позы: при занятом руле робот не поедет, считать точку незачем (#5643).
        refusal = _lock_refusal(self, f"Движение {direction} не начато")
        if refusal is not None:
            return refusal

        # #6137: поворот и шаг до nb.STRAIGHT_MAX_M — действием behavior_server, без допуска цели Nav2.
        behaved = self._behave(direction, distance, turn_deg)
        if behaved is not None:
            return behaved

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
            localization=getattr(self, "localization_watch", None),
            watch=getattr(self, "goal_watch", None),
        )
        goal = {"relative_coords": coords, "goal_frame_id": frame_id, "goal_x": goal_x, "goal_y": goal_y}
        return self._finish(result, direction, distance, turn_deg, goal)

    def _behave(self, direction: str, distance: float, turn_deg: Optional[float]) -> Optional[MCPToolResult]:
        """#6137: поворот — ``spin``, шаг до :data:`nav_behaviors.STRAIGHT_MAX_M` — ``drive_on_heading``/``backup``.

        ``None`` — движение не для действия (длинный проезд) или тул собран в обход конструктора: тогда цель
        ``NavigateToPose``, как до #6137. Вызов, который уже кончили («стой», новая команда), не едет (#7025).
        """
        runner = getattr(self, "behaviors", None)
        turning = turn_deg is not None
        if runner is None or (not turning and abs(float(distance)) > nb.STRAIGHT_MAX_M):
            return None
        refused = nb.ended_refusal(CALLS.claim(), self.node.get_logger())
        if refused is not None:
            return self._finish(refused, direction, distance, turn_deg, {})
        self._clear_navigation(direction)
        if turning:
            sign = 1.0 if direction == "налево" else -1.0
            result = runner.spin(nb.turn_yaw(sign, turn_deg))
        else:
            result = runner.straight(abs(float(distance)), backward=direction == "назад")
        return self._finish(result, direction, distance, turn_deg, {"via": (result.data or {}).get("behavior")})

    def _clear_navigation(self, direction: str) -> None:
        clear_navigation(self, "move_direction", f"#6137 {direction}")

    def _finish(self, result: MCPToolResult, direction: str, distance: float, turn_deg: Optional[float],
                extra: Dict[str, Any]) -> MCPToolResult:
        """Данные исхода и подсказка модели: вид движения (#6137: «Повернулся.», а не «Приехал.»), угол или путь."""
        turning = turn_deg is not None
        result.data = {
            **(result.data or {}),
            "direction": direction,
            "distance": distance,
            MOVE_KIND_FIELD: MOVE_KIND_TURN if turning else MOVE_KIND_MOVE,
            **extra,
        }
        if turning:
            result.data["turn_deg"] = turn_deg
        if result.success:
            result.message = f"Повернулся: {direction} на {turn_deg:.0f}°" if turning else f"Приехал: {direction} {distance}м"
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
        # #6137: поворот и шаг move_direction идут действиями behavior_server — «стой» снимает и их.
        self.behavior_halt = nb.BehaviorHalt(node)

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
        # #7025: первым кончаем сами вызовы тулов движения - иначе тот, что сейчас смотрит, а не едет (поиск человека),
        # пошлёт следующую цель уже после отмены.
        stopped = CALLS.stop()
        if stopped:
            self.log_info(f"#7025 кончаю идущие вызовы: {', '.join(stopped)}")

        call, response = _cancel_all_goals(self.cancel_client, _CANCEL_ALL_LABEL, _CANCEL_ALL_TIMEOUT_SEC)
        # #4435: контроллер гасим всегда — «сирота» FollowPath едет и без активной NavigateToPose.
        halt_kind = self.controller_halt("stop_navigation", rounds=1)
        # #6137: поворот и шаг move_direction — действия behavior_server, их снимает своя отмена.
        behavior_halt = getattr(self, "behavior_halt", None)
        behavior_kind = behavior_halt("stop_navigation") if behavior_halt is not None else None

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
        if kind == CANCEL_NO_ACTIVE_GOAL and (stopped or CANCEL_CONFIRMED in (halt_kind, behavior_kind)):
            # Цели навигации не было, а контроллер (#4435) или поворот/шаг (#6137) ещё вёл робота, или вызов тула стоял
            # между своими целями (#7025): это остановка.
            kind, message = CANCEL_CONFIRMED, "Останавливаюсь"
        data = {"outcome": kind, "controller_halt": halt_kind}
        if behavior_kind is not None:
            data["behavior_halt"] = behavior_kind
        if stopped:
            data["stopped_calls"] = stopped
        return MCPToolResult(success=True, message=message, data=data)


# ============================================================
# ListWaypointsTool — reads from WaypointStore
# ============================================================


class ListWaypointsTool(MCPTool):
    """Список точек текущей карты, где робот стоит и сколько до каждой точки.

    Без позы робота модель не знает, у какой точки он стоит: в прогоне владельца 16.12 15:32Z личность начала маршрут
    «в холл», стоя в холле, — ``already_there`` за 0,9 с, и вереница кончилась без движения. Поэтому в ответе —
    ``here`` и ``distance_m`` (по прямой от робота), а в сообщении точки идут от ближней к дальней.
    """

    #: «Робот у точки»: шире допуска цели Nav2 (``NAV_XY_TOLERANCE_M`` = 0,25 м). Приехав, робот встаёт в 0,22–0,32 м
    #: от точки (маршрут этажа, Criteria.arrive_m = 0,32 м); до 0,5 м место для человека и модели — то же.
    HERE_RADIUS_M = 0.5

    def __init__(self, node, waypoint_store: "WaypointAdapter", pose_source: Optional[Callable[[], MapPose]] = None):
        super().__init__(node)
        self.waypoint_store = waypoint_store
        self._pose_source = pose_source

    @property
    def name(self) -> str:
        return "list_waypoints"

    @property
    def description(self) -> str:
        return (
            "Получить список всех сохранённых точек (waypoints) для навигации на текущей карте и где робот стоит сейчас: "
            "here — точка, у которой он стоит (до 0,5 м), distance_m у каждой точки — расстояние от робота по прямой, "
            "метры (стены не учтены). В сообщении точки идут от ближней к дальней."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return []

    @property
    def execution_type(self) -> ToolExecutionType:
        # Поза — сеанс TF на запрос (до 1,5 с, map_pose.DEFAULT_TIMEOUT_SEC), как у get_current_pose.
        return ToolExecutionType.FAST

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

        pose = self._pose_source() if self._pose_source is not None else None
        if pose is None or not pose.ok:
            where = "где стою — неизвестно" + (f": {pose.reason}" if pose is not None else "")
            return MCPToolResult(
                success=True,
                data={"waypoints": waypoints, "map_name": map_name, "here": None, "pose_known": False},
                message=(
                    f"Карта '{map_name}': {', '.join(w['name'] for w in waypoints)} ({len(waypoints)} точек); {where}"
                ),
            )

        placed = [{**w, "distance_m": round(math.hypot(w["x"] - pose.x, w["y"] - pose.y), 1)} for w in waypoints]
        nearest = min(placed, key=lambda w: w["distance_m"])
        here = nearest["name"] if nearest["distance_m"] <= self.HERE_RADIUS_M else None
        others = sorted((w for w in placed if w["name"] != here), key=lambda w: w["distance_m"])
        head = f"ты у точки «{here}»" if here else "ни у одной точки не стоишь"
        listed = ", ".join(f"{w['name']} {w['distance_m']:.1f} м" for w in others)
        return MCPToolResult(
            success=True,
            data={"waypoints": placed, "map_name": map_name, "here": here, "pose_known": True},
            message=f"Карта '{map_name}': {head}. По прямой от тебя: {listed} ({len(placed)} точек)",
        )


# ============================================================
# SaveWaypointTool — saves current robot pose as a named waypoint
# ============================================================


class SaveWaypointTool(MCPTool):
    """Сохранить текущую позицию робота как именованную точку. Можно и посреди съёмки карты: точка держится за узлы графа
    рядом (``map_hold``) и встаёт на место вместе с ними, когда карта дописана."""

    event_source = "inproc:waypoint_store"

    #: Граф карты (``mapping.MapGraph``); ``None`` - держаться не за что, точка остаётся, где назвали.
    map_graph = None

    def __init__(self, node, waypoint_store: "WaypointAdapter", pose_source: Callable[[], MapPose], map_graph=None):
        super().__init__(node)
        self.waypoint_store = waypoint_store
        self._pose_source = pose_source
        self.map_graph = map_graph

    @property
    def name(self) -> str:
        return "save_waypoint"

    @property
    def description(self) -> str:
        return (
            "Сохранить текущую позицию робота как именованную точку. "
            "Используй когда пользователь говорит 'запомни это место как кухня', "
            "'это зал', 'тут у нас спальня': назвал место - сохраняй сразу, не переспрашивай. "
            "Работает и посреди съёмки карты. "
            "Если точка с таким именем уже есть — координаты обновятся."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="name",
                type="string",
                description="Название точки словами человека, номер - цифрами (например 'кухня', 'детская', 'аудитория 205')",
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

        pose = self._pose_source()
        if not pose.ok:
            self.log_warning(f"Точку '{name}' не сохранил: {pose.status} {pose.detail}")
            return _pose_failure(pose, f"Позиция на карте неизвестна — точку '{name}' не сохранил.")

        self.waypoint_store.save_waypoint(name, pose.x, pose.y, pose.theta, frame_id=pose.frame_id)
        self.log_info(f"✅ Точка '{name}' сохранена: ({pose.x:.2f}, {pose.y:.2f}, {pose.theta:.2f}) [{pose.frame_id}]")
        if self.map_graph is not None:
            # rtabmap посреди съёмки отвечает не сразу, а человек ждёт «запомнил»
            threading.Thread(target=self._hold, args=(name, pose), daemon=True).start()

        return MCPToolResult(
            success=True,
            data={"name": name, **pose.as_dict()},
            message=f"Запомнил! Точка '{name}' сохранена ({pose.x:.1f}, {pose.y:.1f})",
        )

    def _hold(self, name: str, pose: MapPose) -> None:
        """Записать точке узлы графа рядом с ней."""
        nodes = self.map_graph.near(pose.x, pose.y)
        holders = map_hold.hold((pose.x, pose.y, pose.theta), nodes) if nodes else None
        if holders is None:
            self.log_warning(f"⚠️ Точке '{name}' держаться не за что: узлов карты рядом нет")
        else:
            self.waypoint_store.hold_waypoint(name, pose.x, pose.y, holders)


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
