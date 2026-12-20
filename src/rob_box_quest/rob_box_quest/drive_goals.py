"""Цели, которые консоль ставит роботу сама: nav-цель Nav2 (#3151) и стыковка со станцией (#6302).

Обе ведут робота без оператора, поэтому у них общие правила: аварийный замок их не пускает, аварийный стоп отменяет
обе, одна снимает другую (подъезд к станции — цель Nav2: она вытеснила бы цель оператора, а новая цель оператора —
стыковку), сторож моста считает их «консоль управляла роботом». Вынесено из ``QuestBridge`` (ADR-0145: большой класс
не растёт): мост узла держит объект как ``bridge.goals``; команды стыковки берут его оттуда же
(``server/dock_cmd.py``), как экран «ЛИЦА» — ``bridge.faces``.

Тестируется без rclpy: мосты Nav2 и стыковки приходят снаружи (test/unit/test_drive_goals.py).
"""

from __future__ import annotations

from typing import Any, Callable, Optional

from .core.dock import NACK_DOCK_UNAVAILABLE
from .core.nav_goal import NACK_EMERGENCY, NACK_NAV2_UNAVAILABLE, NavGoalRequest
from .core.service_watch import ServiceWatch


class DriveGoals:
    """Nav-цель и стыковка консоли. ``nav2`` / ``dock`` — ``None``, пока узел их не завёл (или в образе их нет)."""

    def __init__(self, logger: Any, is_emergency: Callable[[], bool]) -> None:
        self._log = logger
        self._is_emergency = is_emergency
        self.nav2: Optional[Any] = None
        self.dock: Optional[Any] = None
        # Виден ли сервер стыковки робота: то же правило, что у службы руля (#5817) — ``missing`` после трёх
        # проверок подряд при слышном роботе, ``unknown`` — спросить нечем или робот не слышен.
        self._dock_watch = ServiceWatch()

    # --- nav-цель (#3151) ------------------------------------------------------

    def nav_goal(self, client_id: str, req: NavGoalRequest) -> Optional[str]:
        """Аварийный замок → nack; иначе цель в Nav2. Своя стыковка снимается: оператор передумал."""
        if self._is_emergency():
            return NACK_EMERGENCY
        if self.nav2 is None:
            return NACK_NAV2_UNAVAILABLE
        self._log.info(f"🧭 nav_goal от {client_id}: seq={req.seq} map=({req.x:.2f}, {req.y:.2f}) yaw={req.yaw:.2f}")
        if self.dock is not None and self.dock.cancel():
            self._log.info("⚓ стыковка отменена: оператор поставил цель")
        return self.nav2.send_goal(req)

    def nav_cancel(self, client_id: str) -> bool:
        """``False`` — активной цели не было."""
        if self.nav2 is None:
            return False
        self._log.info(f"🧭 nav_cancel от {client_id}")
        return self.nav2.cancel()

    # --- стыковка (#6302) --------------------------------------------------------

    def dock_request(self, client_id: str, seq: int, action: str) -> Optional[str]:
        """Встать на станцию или съехать. ``None`` — ушло в сервер стыковки, иначе причина ``dock_nack``.

        Своя nav-цель снимается, только если стыковка уйдёт: отказ (``dock_unavailable`` / ``dock_busy``) робота не
        останавливает. Снимаем сами, а не ждём, пока подъезд к станции вытеснит её в Nav2: шлем увидел бы
        «NAV: сдался» вместо «отменена».
        """
        if self._is_emergency():
            return NACK_EMERGENCY
        if self.dock is None:
            return NACK_DOCK_UNAVAILABLE
        refusal = self.dock.refusal(action)
        if refusal is not None:
            return refusal
        self._log.info(f"⚓ {action} от {client_id}: seq={seq}")
        if self.nav2 is not None and self.nav2.cancel():
            self._log.info("⚓ nav-цель консоли отменена: оператор выбрал станцию")
        return self.dock.send(seq, action)

    def dock_cancel(self, client_id: str) -> bool:
        """``False`` — стыковки не было."""
        if self.dock is None:
            return False
        self._log.info(f"⚓ dock_cancel от {client_id}")
        return self.dock.cancel()

    @property
    def dock_service(self) -> str:
        """``ok`` / ``missing`` / ``unknown`` — для ``robot_status.dock_service``."""
        return self._dock_watch.state

    def observe_dock_server(self, robot_heard: bool, now: float) -> Any:
        """Раз в секунду: виден ли сервер стыковки. Возвращает событие перемены (``ServiceWatchEvent``) или ``None``."""
        visible = self.dock.server_ready() if self.dock is not None else None
        return self._dock_watch.observe(visible, robot_heard, now)

    def dock_active(self) -> bool:
        """Идёт стыковка или съезд, начатые из консоли (сторож моста: консоль управляла роботом)."""
        return self.dock is not None and self.dock.has_active()

    # --- общее -------------------------------------------------------------------

    def stop_all(self) -> list[str]:
        """Аварийный стоп: отменить цель и стыковку. Возвращает, что было отменено, — для журнала."""
        stopped: list[str] = []
        if self.nav2 is not None and self.nav2.cancel():
            stopped.append("nav-цель")
        if self.dock is not None and self.dock.cancel():
            stopped.append("стыковка")
        return stopped

    def check_timeout(self) -> None:
        """Тик таймера узла: оборвать цель или стыковку, если их сервер молчит дольше срока."""
        for goal in (self.nav2, self.dock):
            if goal is not None:
                goal.check_timeout()


def report_dock_service(goals: DriveGoals, robot_heard: bool, status: Any, logger: Any, now: float) -> None:
    """Таймер статуса узла (1 Гц): сервер стыковки робота виден? Итог — в ``robot_status.dock_service``, перемена — в
    журнал. Пока станции нет, «не виден» — норма, поэтому строка информационная, не предупреждение."""
    event = goals.observe_dock_server(robot_heard, now)
    status.set_dock_service(goals.dock_service)
    if event is None:
        return
    if event.kind == "lost":
        logger.info("quest dock: сервер стыковки (/dock_robot) узлу не виден — плитка «СТАНЦИЯ» не даёт нажать «НА СТАНЦИЮ»")
    else:
        logger.info(f"quest dock: сервер стыковки снова виден (не был виден {event.missing_s:.0f} с)")
