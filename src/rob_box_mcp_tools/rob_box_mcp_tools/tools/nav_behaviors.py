#!/usr/bin/env python3
"""nav_behaviors.py - поворот на месте и короткий шаг действиями ``behavior_server`` Nav2 (#6137).

Стенд HIL 17.12.2026 (#6137): «повернись налево на 50 градусов» - +41,5° по истине Gazebo, «направо» - −80,7°,
«вперёд на полметра» - 0,27 м. Поворот и шаг были целью ``NavigateToPose``, а у неё допуски ``general_goal_checker``
(``yaw_goal_tolerance`` 0,22 рад, ``xy_goal_tolerance`` 0,25 м): робот вставал, едва войдя в допуск.

Теперь ``move_direction`` поворачивает действием ``spin`` (``target_yaw`` - угол относительно текущего курса) и
шагает действием ``drive_on_heading`` / ``backup`` (``target.x`` - путь): их ведёт ``behavior_server`` по одометрии
до самого угла или пути, без допуска цели. Плагины включены в ``behavior_server`` (``nav2_params.yaml``), команда идёт
той же цепочкой, что у контроллера (``cmd_vel_nav`` → сглаживатель → ``twist_mux`` с замками), проверка столкновения
у них общая (``simulate_ahead_time``). Длинный проезд остаётся целью ``NavigateToPose`` (объезд препятствий).

Клиенты действий постоянные (:class:`BehaviorRunner`, по одному на действие, с первого вызова): клиент на время вызова
снимался под ногами у исполнителя mcp_server и ронял его (стенд HIL 19.12.2026). Слушают они статусы и обратную связь
``behavior_server`` только пока идёт поворот или шаг - вне их действий сервер молчит. Отмену всех трёх действий для
«стой» делает :class:`BehaviorHalt` - сервисами отмены, без подписок.
"""

from __future__ import annotations

import math
import threading
import time
from typing import Any, Callable, Dict, Optional, Tuple

from action_msgs.msg import GoalInfo
from action_msgs.srv import CancelGoal
from rclpy.action import ActionClient

from ..base import MCPToolResult, wait_future
from ..core.action_outcome import (
    CANCEL_CONFIRMED,
    CANCEL_NO_ACTIVE_GOAL,
    NAV_ABORTED,
    NAV_NO_RESPONSE,
    NAV_PREEMPTED,
    NAV_REJECTED,
    NAV_SERVER_UNAVAILABLE,
    NAV_TIMEOUT,
    classify_cancel_response,
    classify_nav_status,
    classify_service_call,
    nav_data,
    nav_outcome,
)
from ..motion_calls import CALLS, PREEMPTED_BY_TOOL

SPIN_ACTION = "spin"
DRIVE_ACTION = "drive_on_heading"
BACKUP_ACTION = "backup"
BEHAVIOR_ACTIONS: Tuple[str, ...] = (SPIN_ACTION, DRIVE_ACTION, BACKUP_ACTION)

#: Шаг вперёд/назад не длиннее, м, - действием ``drive_on_heading``/``backup`` (прямо, без объезда). Длиннее - цель
#: ``NavigateToPose``: там уже нужен объезд, а допуск 0,25 м на таком пути мал.
STRAIGHT_MAX_M = 1.5
#: Скорость шага, м/с: ниже предела сглаживателя (0,2 м/с) - он не режет команду, тормозной путь ~2 см.
STRAIGHT_SPEED_MPS = 0.15
#: Нижняя скорость поворота ``behavior_server`` (``min_rotational_vel``), рад/с: по ней - срок поворота.
SPIN_MIN_VEL_RAD_S = 0.2
#: Запас срока действия сверх расчётного (разгон, торможение, задержка TF), с.
BEHAVIOR_SLACK_S = 10.0
#: Действие прервано раньше этой доли срока - не время вышло, а ``behavior_server`` увидел препятствие на пути
#: поворота или шага («Collision Ahead - Exiting Spin»): стенд 19.12.2026 09:10Z, поворот к гостям у двери аудитории
#: прерван через 1,0 с при сроке 16,5 с, а исход говорил «Nav2 прервал навигацию».
BLOCKED_SHARE = 0.5
#: Что сказать, когда тесно: поворот или шаг прерван препятствием (поле ``blocked`` в данных исхода).
BLOCKED_MESSAGES = {
    "spin": "Не развернулся: тесно, в развороте препятствие",
    "drive_on_heading": "Не проехал: впереди препятствие",
    "backup": "Не отъехал: сзади препятствие",
}
#: Сколько ждать сервер действия и приём цели, с.
SERVER_WAIT_S = 1.0
ACCEPT_WAIT_S = 5.0
#: Ответ на итог ждём дольше срока самого действия: срок сторожит ``behavior_server`` (``time_allowance``), а мы -
#: пропажу ответа.
RESULT_GRACE_S = 5.0
#: Отмена всех целей одного действия: ожидание сервиса и ответа, с.
CANCEL_SERVICE_WAIT_S = 0.5
CANCEL_ANSWER_S = 2.0


def spin_allowance_s(yaw_rad: float) -> float:
    """Срок поворота: угол на нижней скорости и запас."""
    return abs(yaw_rad) / SPIN_MIN_VEL_RAD_S + BEHAVIOR_SLACK_S


def straight_allowance_s(distance_m: float, speed_mps: float = STRAIGHT_SPEED_MPS) -> float:
    """Срок шага: путь на скорости шага и запас."""
    return abs(distance_m) / max(1e-3, abs(speed_mps)) + BEHAVIOR_SLACK_S


def _failure(kind: str, status: Optional[int] = None, **extra: Any) -> MCPToolResult:
    """Неуспех действия - как у поездки: вид исхода Nav2 в данных, фраза - кодом ядра."""
    outcome = nav_outcome(kind, status)
    return MCPToolResult(
        success=False, error=outcome.error, message=outcome.message, data={**nav_data(outcome.kind), **extra}
    )


def ended_refusal(ended: Optional[str], log: Any = None, **extra: Any) -> Optional[MCPToolResult]:
    """Отказ вызову, который кончили снаружи (#7025): ``ended`` - чем (``motion_calls``); ``None`` - идёт, отказа нет.

    ``log`` - журнал узла, если из-за этого не ушла цель: строка о ней могла быть уже записана, и без этой журнал
    говорил бы, что робот поехал после «стой». Вытесненному - ``preempted_by``, как поездке, чью цель сняла
    следующая (``navigation._preempted_by``).
    """
    if ended is None:
        return None
    if log is not None:
        log.info(f"#7025 цель не ушла: вызов уже кончен ({ended})")
    if ended == NAV_PREEMPTED:
        extra["preempted_by"] = PREEMPTED_BY_TOOL
    return _failure(ended, **extra)


def _set_allowance(goal: Any, seconds: float) -> None:
    whole = int(seconds)
    goal.time_allowance.sec = whole
    goal.time_allowance.nanosec = int((seconds - whole) * 1e9)


def _blocked(result: MCPToolResult, allowance_s: float) -> MCPToolResult:
    """Прервано задолго до срока - препятствие на пути поворота или шага: внятная фраза и ``blocked`` в данных.

    Вид исхода (``outcome``/``reason`` = ``aborted``) остаётся: по нему ядро берёт свою фразу отказа.
    """
    data = result.data or {}
    if result.success or data.get("outcome") != NAV_ABORTED:
        return result
    if data.get("elapsed_s", allowance_s) > allowance_s * BLOCKED_SHARE:
        return result
    message = BLOCKED_MESSAGES.get(str(data.get("behavior")))
    return MCPToolResult(
        success=False, error=result.error, message=message or result.message, data={**data, "blocked": True}
    )


class BehaviorRunner:
    """Одно действие ``behavior_server`` до итога.

    Клиенты постоянные, по одному на действие, заводятся при первом вызове. Клиент на время вызова снимался из потока
    тула, пока исполнитель mcp_server ждал его статус в другом потоке, — rclpy Humble ронял исполнитель («action client
    pointer is invalid», стенд HIL 19.12.2026 02:28Z, см. ``approach.RosPathCheck``).
    """

    def __init__(self, node: Any, make_client: Optional[Callable[[Any, str], Any]] = None) -> None:
        self._node = node
        self._make_client = make_client if make_client is not None else (lambda kind, name: ActionClient(node, kind, name))
        self._clients: Dict[str, Any] = {}
        self._lock = threading.Lock()

    def _client(self, kind: Any, name: str) -> Any:
        with self._lock:
            if name not in self._clients:
                self._clients[name] = self._make_client(kind, name)
            return self._clients[name]

    def spin(self, yaw_rad: float) -> MCPToolResult:
        """Повернуться на ``yaw_rad`` от текущего курса (плюс - налево)."""
        from nav2_msgs.action import Spin  # noqa: PLC0415 - ROS-типы только в рантайме ноды

        goal = Spin.Goal()
        goal.target_yaw = float(yaw_rad)
        allowance = spin_allowance_s(yaw_rad)
        _set_allowance(goal, allowance)
        return _blocked(self._run(Spin, SPIN_ACTION, goal, allowance), allowance)

    def straight(self, distance_m: float, backward: bool = False,
                 speed_mps: float = STRAIGHT_SPEED_MPS) -> MCPToolResult:
        """Проехать прямо ``distance_m`` вперёд (``drive_on_heading``) или назад (``backup``)."""
        from nav2_msgs.action import BackUp, DriveOnHeading  # noqa: PLC0415

        kind, name = (BackUp, BACKUP_ACTION) if backward else (DriveOnHeading, DRIVE_ACTION)
        goal = kind.Goal()
        goal.target.x = abs(float(distance_m))
        goal.target.y = 0.0
        goal.target.z = 0.0
        goal.speed = abs(float(speed_mps))
        allowance = straight_allowance_s(distance_m, speed_mps)
        _set_allowance(goal, allowance)
        return _blocked(self._run(kind, name, goal, allowance), allowance)

    def _run(self, kind: Any, name: str, goal: Any, allowance_s: float) -> MCPToolResult:
        return self._await(self._client(kind, name), name, goal, allowance_s)

    def _await(self, client: Any, name: str, goal: Any, allowance_s: float) -> MCPToolResult:
        log = self._node.get_logger()
        if not client.wait_for_server(timeout_sec=SERVER_WAIT_S):
            return _failure(NAV_SERVER_UNAVAILABLE, behavior=name)
        # #7025: «стой» или новая команда пришли, пока снимали прежнюю поездку, - поворот уже не нужен.
        refused = ended_refusal(CALLS.ended(), log, behavior=name)
        if refused is not None:
            return refused
        sent = client.send_goal_async(goal)
        if not wait_future(sent, ACCEPT_WAIT_S) or sent.result() is None:
            return _failure(NAV_NO_RESPONSE, behavior=name)
        handle = sent.result()
        if not handle.accepted:
            return _failure(NAV_REJECTED, behavior=name)
        started = time.monotonic()
        answer = handle.get_result_async()
        with CALLS.cancel_on_end(lambda: handle.cancel_goal_async()):
            answered = wait_future(answer, allowance_s + RESULT_GRACE_S)
        if not answered or answer.result() is None:
            try:
                handle.cancel_goal_async()
            except Exception as exc:  # noqa: BLE001 - отмена вторична, честный исход важнее
                log.warning(f"#6137 {name}: отмена после таймаута не ушла: {exc}")
            return _failure(NAV_TIMEOUT, behavior=name)
        elapsed = round(time.monotonic() - started, 2)
        status = getattr(answer.result(), "status", None)
        outcome = classify_nav_status(status)
        log.info(f"#6137 [{name}] итог: {outcome.kind} за {elapsed} с")
        if outcome.success:
            return MCPToolResult(success=True, data={**nav_data(outcome.kind, elapsed), "behavior": name})
        if CALLS.ended() == NAV_PREEMPTED:
            # Снял новый вызов (отменой или своим поворотом: второй spin прерывает первый) - это не «тесно».
            return ended_refusal(NAV_PREEMPTED, behavior=name, elapsed_s=elapsed)
        return _failure(outcome.kind, status, behavior=name, elapsed_s=elapsed)


class BehaviorHalt:
    """Отмена всех целей ``spin``, ``backup``, ``drive_on_heading`` - для «стой» (#6137).

    Возвращает вид исхода: ``CANCEL_CONFIRMED`` - хоть одно действие шло и снято, ``CANCEL_NO_ACTIVE_GOAL`` - ни одно не
    шло; иначе - вид сбоя вызова (сервис не ответил), если ни один сервис не ответил.
    """

    def __init__(self, node: Any) -> None:
        self._node = node
        self._clients: Dict[str, Any] = {
            name: node.create_client(CancelGoal, f"/{name}/_action/cancel_goal") for name in BEHAVIOR_ACTIONS
        }

    def __call__(self, reason: str) -> str:
        kinds = {name: self._cancel(client, name) for name, client in self._clients.items()}
        if CANCEL_CONFIRMED in kinds.values():
            kind = CANCEL_CONFIRMED
        elif CANCEL_NO_ACTIVE_GOAL in kinds.values():
            kind = CANCEL_NO_ACTIVE_GOAL
        else:
            kind = next(iter(kinds.values()))
        line = f"#6137 отмена действий behavior_server ({reason}): {kinds} -> {kind}"
        # Важность - двумя строками вызова (rclpy помнит её за местом вызова, см. ControllerHalt).
        if kind == CANCEL_CONFIRMED:
            self._node.get_logger().warning(line)
        else:
            self._node.get_logger().info(line)
        return kind

    @staticmethod
    def _cancel(client: Any, name: str) -> str:
        ready = client.wait_for_service(timeout_sec=CANCEL_SERVICE_WAIT_S)
        response, completed, error = None, False, None
        if ready:
            request = CancelGoal.Request()
            request.goal_info = GoalInfo()  # нулевые uuid и время - отменить все цели
            future = client.call_async(request)
            completed = wait_future(future, timeout_sec=CANCEL_ANSWER_S)
            if completed:
                try:
                    response = future.result()
                except Exception as exc:  # noqa: BLE001
                    error = str(exc)
        call = classify_service_call(
            ready=ready, completed=completed, response=response, label=f"{name} cancel_goal", error=error
        )
        if not call.success:
            return call.kind
        return classify_cancel_response(response).kind


def turn_yaw(direction_sign: float, degrees: float) -> float:
    """Угол ``spin`` в радианах: знак - сторона (налево плюс), величина - градусы."""
    return math.copysign(math.radians(abs(degrees)), direction_sign)
