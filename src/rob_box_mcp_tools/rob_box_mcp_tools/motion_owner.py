"""Кто сейчас ведёт робота: скрипт не снимает чужую поездку (разбор записи шлема 18.12.2026, bridgeqa), а просьба из чата не стронет его с
провода зарядки.

Сцена владельца, 07:28:11Z: владелец голосом начал ``find_person`` (доклад Петру Сергеевичу), а в 07:28:21.843Z харнесс
стенда прислал по ``/mcp/execute`` ``navigate_to_waypoint(холл)``. Тулы движения ставят цель одному action-серверу Nav2
(``event_source`` ``action:/navigate_to_pose``) - последняя цель побеждает: поиск снят (``preempted``), доклада не было.
Человеку так и надо («стой, езжай в холл» - новая цель), скрипту без человека - нет.

Правило: тул движения от отправителя-скрипта (:data:`SCRIPTED_SENDERS`: стенд, e2e, живые проверки подписывают запросы
как ``harness``) при живой поездке другого отправителя (голос, ТАРС, агент Telegram) - отказ с причиной, пока запрос не
просит перехват явно (``"takeover": true``, :data:`TAKEOVER_FIELD`). Стоп (``stop_navigation``) и тулы без движения
проходят всегда; человек снимает поездку скрипта, как и раньше; две поездки одного скрипта друг другу не мешают.

Второе правило - о проводе. Кто просит вслух, стоит рядом и провод видит. Из чата (:data:`REMOTE_SENDERS`) просят издалека - хоть той же
кнопкой «Найди и пришли фото» под сообщением о писке, - а робот как раз дома на зарядке: поедет и потянет провод за собой. Поэтому на
проводе тул движения из чата - отказ с причиной. Дела на потом ждут провода сами (``rob_box_dialog.later``).

Модуль без ROS: что считать движением, решает ``is_motion`` (сервер - по ``event_source`` тула), часы подставляются.
"""

from __future__ import annotations

import itertools
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable, Dict, FrozenSet, Iterable, Optional, Tuple

from . import motion_calls
from .mcp_auth import TELEGRAM_SENDER

#: Отправители-скрипты: подпись ``harness`` (``scripts/ci/e2e/e2e_voice_lib.sh``, проверки и стенд HIL).
SCRIPTED_SENDERS: FrozenSet[str] = frozenset({"harness"})
#: Поле запроса ``/mcp/execute``: скрипт осознанно перехватывает чужую поездку.
TAKEOVER_FIELD = "takeover"
#: ``data.reason`` отказа.
MOTION_BUSY = "motion_busy"
#: Кто просит издалека и провода зарядки может не видеть.
REMOTE_SENDERS: FrozenSet[str] = frozenset({TELEGRAM_SENDER})
#: ``data.reason`` и слова отказа на проводе.
ON_CABLE = "on_cable"
ON_CABLE_SAID = "Не поеду: я на проводе зарядки и потяну его за собой. Отключите провод и попросите ещё раз."
#: Источник событий тулов, что ставят цель Nav2.
NAV_ACTION_SOURCE = "action:/navigate_to_pose"


@dataclass(frozen=True)
class Trip:
    """Живая поездка: какой тул, чей запрос и с какого момента (часы :class:`MotionOwner`)."""

    sender: str
    tool: str
    request_id: str
    started: float


class MotionOwner:
    """Учёт живых поездок тулов движения и отказ скрипту, который снял бы чужую.

    Потокобезопасен: ``mcp_server`` исполняет запросы в потоках ``MultiThreadedExecutor``.
    """

    def __init__(
        self,
        is_motion: Callable[[str], bool],
        scripted: Iterable[str] = SCRIPTED_SENDERS,
        clock: Callable[[], float] = time.monotonic,
        on_cable: Callable[[], bool] = lambda: False,
    ) -> None:
        self._is_motion = is_motion
        self._on_cable = on_cable
        self._scripted = frozenset(scripted)
        self._clock = clock
        self._trips: Dict[int, Trip] = {}
        self._tickets = itertools.count(1)
        self._lock = threading.Lock()

    def admit(self, sender: str, tool: str, request_id: str = "", takeover: bool = False) -> Tuple[Optional[int], Optional[Trip]]:
        """``(билет, мешающая поездка)``. Мешает - не исполнять; билет - вернуть в :meth:`release` по окончании тула.

        Тул без движения - ``(None, None)``: исполнять, учитывать нечего.
        """
        if not self._is_motion(tool):
            return None, None
        with self._lock:
            if sender in self._scripted and not takeover:
                busy = self._foreign_trip()
                if busy is not None:
                    return None, busy
            ticket = next(self._tickets)
            self._trips[ticket] = Trip(sender, tool, request_id, self._clock())
        return ticket, None

    def run(
        self,
        sender: str,
        tool: str,
        request_id: str,
        takeover: bool,
        execute: Callable[[], Any],
        refuse: Callable[[str, Dict[str, object]], Any],
    ) -> Any:
        """Исполнить тул под учётом поездок: мешает чужая поездка или провод - ``refuse(причина, данные)`` вместо исполнения.

        Поездка снимается с учёта, как бы тул ни кончился: успех, отказ, вытеснение, исключение. Когда начатый вызов
        обязан кончиться («стой», новая команда), решает ``motion_calls`` (#7025).
        """
        if sender in REMOTE_SENDERS and self._is_motion(tool) and self._on_cable():
            return refuse(ON_CABLE_SAID, {"reason": ON_CABLE, "summary": ON_CABLE_SAID})
        ticket, busy = self.admit(sender, tool, request_id, takeover)
        if busy is not None:
            busy_s = self.busy_for(busy)
            return refuse(refusal_message(busy, busy_s), refusal_data(busy, busy_s))
        try:
            return execute() if ticket is None else motion_calls.run(tool, execute)
        finally:
            self.release(ticket)

    def release(self, ticket: Optional[int]) -> None:
        """Поездка по билету закончилась (успех, отказ, вытеснение - всё равно)."""
        if ticket is None:
            return
        with self._lock:
            self._trips.pop(ticket, None)

    def busy_for(self, trip: Trip) -> float:
        """Сколько секунд идёт поездка."""
        return max(0.0, self._clock() - trip.started)

    def _foreign_trip(self) -> Optional[Trip]:
        """Самая свежая живая поездка не-скрипта."""
        foreign = [trip for trip in self._trips.values() if trip.sender not in self._scripted]
        return max(foreign, key=lambda trip: trip.started) if foreign else None


def nav_goal_tools(registry: Any) -> Callable[[str], bool]:
    """«Тул движения» по реестру тулов: ``event_source`` - action-сервер Nav2 (:data:`NAV_ACTION_SOURCE`)."""

    def is_motion(tool: str) -> bool:
        found = registry.get_tool(tool) if isinstance(tool, str) else None
        return getattr(found, "event_source", "") == NAV_ACTION_SOURCE

    return is_motion


def refusal_message(trip: Trip, busy_s: float) -> str:
    """Причина отказа скрипту - для журнала и ``error`` результата."""
    return (
        f"Не поехал: робот занят поездкой «{trip.tool}» ({trip.sender}, {busy_s:.0f} с) - чужую цель скрипт не снимает; "
        f"стоп - stop_navigation, осознанный перехват - \"{TAKEOVER_FIELD}\": true в запросе"
    )


def refusal_data(trip: Trip, busy_s: float) -> Dict[str, object]:
    """Поля данных отказа."""
    return {
        "reason": MOTION_BUSY,
        "busy_tool": trip.tool,
        "busy_sender": trip.sender,
        "busy_request_id": trip.request_id,
        "busy_for_s": round(busy_s, 1),
    }
