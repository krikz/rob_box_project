"""Куда робот едет на самом деле — цель Nav2 от любого источника (экран «ГОЛОВА», «ИСПОЛНЯЕТСЯ»).

Замечание владельца из шлема 18.12.2026 07:33Z: «голова не всегда показывает текущие цели робота: он ещё ехал в холл,
а в целях было уже пусто». «ЗАДАЧИ» и «ИСПОЛНЯЕТСЯ» на «ГОЛОВЕ» знают только то, что делает диалог (`/dialog/tasks`,
`/dialog/mind`), а «ЦЕЛЬ» в таблице статуса — только цели самой консоли. Цель, отправленная мимо диалога (скрипт стенда
через mcp `navigate_to_waypoint`, тул из Telegram, `/goal_pose`), или цель, которую Nav2 ещё ведёт после того, как
диалог свою закрыл, на мостике не видны. Здесь консоль смотрит на сам Nav2:

* ``/navigate_to_pose/_action/status`` (``action_msgs/GoalStatusArray``, защёлкнутая) — есть ли цель в работе; та же
  тема, что у сторожа целей mcp (``NavGoalWatch``, #5632);
* ``/navigate_to_pose/_action/feedback`` — остаток пути (``distance_remaining``) и сколько раз Nav2 выручал себя
  (``number_of_recoveries``);
* ``/plan`` — конец пути Nav2: по нему цель называется именем ближайшей точки реестра (не дальше
  :data:`WAYPOINT_MATCH_M`).

Через шлюз площадки эти темы уже идут: действие ``/navigate_to_pose`` в белом списке целиком (``_action/**``).

Клиентам — событие ``nav_activity``: при смене цели сразу, пока цель в работе — не реже раза в :data:`HEARTBEAT_S`
(остаток пути), и одно ``active: false``, когда целей не осталось. Цель, которую дала сама консоль (план мостика, руль
автопилоту: ``nav2_goal.Nav2GoalBridge``; подъезд к станции стыковки, начатой с мостика, #6302), помечена
``source: "console"`` — на «ГОЛОВЕ» она «с пульта» (разбор записи
шлема 18.12.2026, bridgeqa: «показывать текущую цель и источник»). Чистая логика без ROS: поля сообщений читаются через
``getattr``, тесты подсовывают простые объекты. Отдельный модуль, а не методы ``QuestNode``: класс-бюджет ADR-0145.
"""

from __future__ import annotations

import math
import time
from typing import Any, Callable, Optional, Sequence

STATUS_TOPIC = "/navigate_to_pose/_action/status"
FEEDBACK_TOPIC = "/navigate_to_pose/_action/feedback"
PLAN_TOPIC = "/plan"
#: ``action_msgs/GoalStatus``: принята, исполняется, отменяется — цель ещё в работе.
ACTIVE_STATUSES = frozenset({1, 2, 3})
#: Конец пути ближе этого к точке реестра — цель называется её именем, м.
WAYPOINT_MATCH_M = 0.75
#: Пока цель в работе, событие уходит не реже, с: остаток пути на экране не стоит.
HEARTBEAT_S = 1.0
#: Остаток пути старше — не показываем: обратная связь Nav2 идёт ~10 раз в секунду.
FEEDBACK_STALE_S = 5.0
#: Путь, пришедший раньше цели больше чем на столько, — от прошлой цели: имени по нему не даём, с.
PLAN_SLACK_S = 2.0
#: Остаток пути новой цели не показываем, пока не пришла обратная связь после её пути, но не дольше, с: первая обратная
#: связь Nav2 считает остаток по прошлому пути (стенд 18.12.2026: «едет → холл · 0,2 м» на первой секунде, потом 17,2 м).
#: Без темы /plan остаток покажется по этому сроку.
FEEDBACK_SETTLE_S = 5.0
#: Остаток не больше этого, м, — «пути нет»: во время выручки Nav2 шлёт 0 («едет → деканат · 0,0 м», стенд 18.12.2026).
DISTANCE_NO_PATH_M = 0.01
_UUID_BYTES = 16
_MAP_FRAMES = ("map", "/map")


def _finite(value: Any) -> Optional[float]:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return number if math.isfinite(number) else None


def goal_key(holder: Any) -> Optional[str]:
    """Идентификатор цели (``goal_id.uuid``, 16 байт) строкой; нет или не 16 байт — ``None``."""
    try:
        raw = bytes(bytearray(int(item) for item in holder.goal_id.uuid))
    except Exception:  # noqa: BLE001 — без идентификатора цель не различить, это не сбой
        return None
    return raw.hex() if len(raw) == _UUID_BYTES else None


def active_goals(message: Any) -> list[str]:
    """Цели в работе из ``GoalStatusArray`` по порядку списка (последняя — самая новая)."""
    goals: list[str] = []
    for entry in getattr(message, "status_list", None) or ():
        if getattr(entry, "status", None) not in ACTIVE_STATUSES:
            continue
        key = goal_key(getattr(entry, "goal_info", None))
        if key is not None and key not in goals:
            goals.append(key)
    return goals


def _seconds(duration: Any) -> Optional[float]:
    sec = _finite(getattr(duration, "sec", None))
    nanosec = _finite(getattr(duration, "nanosec", 0))
    if sec is None or nanosec is None:
        return None
    return sec + nanosec / 1e9


def nearest_waypoint(x: float, y: float, points: Sequence[dict[str, Any]]) -> Optional[str]:
    """Имя точки реестра не дальше :data:`WAYPOINT_MATCH_M` от (x, y); ближайшей из таких."""
    best: Optional[tuple[float, str]] = None
    for point in points:
        px = _finite(point.get("x")) if isinstance(point, dict) else None
        py = _finite(point.get("y")) if isinstance(point, dict) else None
        name = point.get("name") if isinstance(point, dict) else None
        if px is None or py is None or not isinstance(name, str) or not name:
            continue
        distance = math.hypot(px - x, py - y)
        if distance <= WAYPOINT_MATCH_M and (best is None or distance < best[0]):
            best = (distance, name)
    return best[1] if best else None


class NavActivityRelay:
    """Связка тем Nav2 с клиентами мостика: колбэки подписок и таймера."""

    def __init__(
        self,
        broadcast: Callable[[dict[str, Any]], Any],
        log_warning: Callable[[str], Any],
        waypoints: Callable[[], Sequence[dict[str, Any]]],
        now: Callable[[], float] = time.time,
    ) -> None:
        self._broadcast = broadcast
        self._log_warning = log_warning
        self._waypoints = waypoints
        self._now = now
        self._goal: Optional[str] = None
        self._goal_since: Optional[float] = None
        self._distance: Optional[float] = None
        self._recoveries: Optional[int] = None
        self._feedback_at: Optional[float] = None
        self._plan_end: Optional[tuple[float, float]] = None
        self._plan_at: Optional[float] = None
        self._sent: Optional[dict[str, Any]] = None
        self._sent_at = 0.0
        #: Идентификатор цели консоли, принятой Nav2 (``Nav2GoalBridge.active_goal_key``); мост к Nav2 узел заводит
        #: позже этого объекта, поэтому — атрибут, а не параметр конструктора.
        self.own_goal: Optional[Callable[[], Optional[str]]] = None
        #: Идёт стыковка, начатая из консоли (плитка «СТАНЦИЯ», #6302; ``DriveGoals.dock_active``). Подъезд к станции —
        #: цель Nav2 сервера стыковки, её идентификатора консоль не знает: пока стыковка идёт, цель в работе — тоже
        #: «с пульта».
        self.console_docking: Optional[Callable[[], bool]] = None

    def on_status(self, message: Any) -> None:
        """Колбэк ``_action/status``: сменилась цель в работе — событие сразу."""
        goals = active_goals(message)
        goal = goals[-1] if goals else None
        if goal == self._goal:
            return
        self._goal = goal
        self._goal_since = self._now() if goal is not None else None
        self._distance = None
        self._recoveries = None
        self._feedback_at = None
        self._send_if_due(force=True)

    def on_feedback(self, message: Any) -> None:
        """Колбэк ``_action/feedback``: остаток пути той цели, что в работе."""
        if self._goal is None or goal_key(message) != self._goal:
            return
        feedback = getattr(message, "feedback", None)
        distance = _finite(getattr(feedback, "distance_remaining", None))
        recoveries = getattr(feedback, "number_of_recoveries", None)
        self._distance = distance if distance is not None and distance > DISTANCE_NO_PATH_M else None
        self._recoveries = recoveries if isinstance(recoveries, int) and not isinstance(recoveries, bool) else None
        self._feedback_at = self._now()

    def on_plan(self, message: Any) -> None:
        """Колбэк ``/plan``: конец пути в ``map`` — по нему цель получает имя точки."""
        header = getattr(message, "header", None)
        if getattr(header, "frame_id", None) not in _MAP_FRAMES:
            return
        poses = getattr(message, "poses", None) or ()
        if not poses:
            return
        position = getattr(getattr(poses[-1], "pose", None), "position", None)
        x = _finite(getattr(position, "x", None))
        y = _finite(getattr(position, "y", None))
        if x is None or y is None:
            return
        self._plan_end = (x, y)
        self._plan_at = self._now()

    def on_timer(self) -> None:
        """Колбэк таймера 1 Гц: пока цель в работе — остаток пути."""
        self._send_if_due(force=False)

    def state(self) -> dict[str, Any]:
        """Что сейчас: ``active`` и, пока цель в работе, имя точки, конец пути, остаток, выручки, сколько идёт."""
        if self._goal is None or self._goal_since is None:
            return {"active": False}
        now = self._now()
        state: dict[str, Any] = {"active": True, "age_s": round(max(0.0, now - self._goal_since), 1)}
        if self._console_drives():
            state["source"] = "console"
        end = self._plan_end
        if end is not None and self._plan_at is not None and self._plan_at >= self._goal_since - PLAN_SLACK_S:
            state["x"] = round(end[0], 2)
            state["y"] = round(end[1], 2)
            state["target"] = nearest_waypoint(end[0], end[1], self._waypoints() or ())
        if self._feedback_at is not None and now - self._feedback_at <= FEEDBACK_STALE_S:
            if self._distance is not None and self._distance_settled(now):
                state["distance_m"] = round(self._distance, 1)
            if self._recoveries is not None:
                state["recoveries"] = self._recoveries
        return state

    def _console_drives(self) -> bool:
        """Цель в работе поставила консоль: своя цель Nav2 или подъезд её стыковки."""
        if self.own_goal is not None and self.own_goal() == self._goal:
            return True
        return self.console_docking is not None and bool(self.console_docking())

    def _distance_settled(self, now: float) -> bool:
        """Остатку новой цели можно верить: обратная связь пришла после пути этой цели или цель идёт дольше срока."""
        since = self._goal_since
        if since is None:
            return False
        plan_at = self._plan_at
        fresh_plan = plan_at is not None and plan_at >= since - PLAN_SLACK_S
        after_plan = fresh_plan and self._feedback_at is not None and self._feedback_at >= plan_at
        return after_plan or now - since >= FEEDBACK_SETTLE_S

    def _send_if_due(self, force: bool) -> None:
        state = self.state()
        if not state["active"] and (self._sent is None or not self._sent["active"]):
            return
        now = self._now()
        same = self._sent is not None and _without_age(state) == _without_age(self._sent)
        if not force and same and (not state["active"] or now - self._sent_at < HEARTBEAT_S):
            return
        self._sent = state
        self._sent_at = now
        try:
            self._broadcast({"type": "nav_activity", **state, "ts_ms": int(now * 1000)})
        except Exception as error:  # noqa: BLE001 — сбой рассылки не должен ронять узел
            self._log_warning(f"🧭 nav_activity не разослан: {error}")


def _without_age(state: dict[str, Any]) -> dict[str, Any]:
    return {key: value for key, value in state.items() if key != "age_s"}


def subscribe_nav_activity(node: Any, relay: NavActivityRelay) -> list[Any]:
    """Подписки узла на темы Nav2 для :class:`NavActivityRelay`.

    Состояние целей — защёлкнутое (TRANSIENT_LOCAL, как у action-сервера): консоль, вставшая посреди поездки, узнаёт о
    цели сразу. Имена тем — строками в вызовах: по ним шлюз площадки сверяет белый список с узлом
    (`tests/unit/docker/test_site_gateway.py`). Нет ``nav2_msgs``/``action_msgs`` (стенд без Nav2) — подписок нет и
    строка в журнал; узел работает.
    """
    try:
        from action_msgs.msg import GoalStatusArray  # noqa: PLC0415 — лениво: модуль читается и без ROS
        from nav2_msgs.action import NavigateToPose  # noqa: PLC0415
        from nav_msgs.msg import Path  # noqa: PLC0415
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy  # noqa: PLC0415
    except ImportError as error:
        node.get_logger().warning(f"🧭 nav_activity: без подписок на Nav2 — {error}")
        return []
    status_qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    feedback = NavigateToPose.Impl.FeedbackMessage
    return [
        node.create_subscription(GoalStatusArray, "/navigate_to_pose/_action/status", relay.on_status, status_qos),
        node.create_subscription(feedback, "/navigate_to_pose/_action/feedback", relay.on_feedback, 10),
        node.create_subscription(Path, "/plan", relay.on_plan, 10),
    ]
