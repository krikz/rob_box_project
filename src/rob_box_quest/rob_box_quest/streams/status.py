"""robot_status aggregator (1 Hz): собирает battery/wifi/vel → msgpack payload.

Источник истины: docs/architecture/meta-quest-api.md §4 (robot_status 0x1201).

Phase 1.4: только odom-velocity + фиксированный mode. Батарея/Wi-Fi —
Phase 1.6 (источники: BatteryState + diagnostics msgs).
"""

from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Any, Optional

from ..protocol.topics import encode_robot_status
from .battery import battery_state_fields


@dataclass
class StatusAggregator:
    """Хранит свежие данные для формирования robot_status payload.

    Обновляется из ROS-подписок (см. quest_node.py).
    Периодический tick (1 Hz) → publish encode_robot_status(...).
    """

    # Из /odom (nav_msgs/Odometry): линейная и угловая скорость.
    vel_linear: float = 0.0
    vel_angular: float = 0.0

    # Mode — выставляется quest_node из FSM (Phase 1: "teleop_active"|"idle"|"emergency").
    mode: str = "idle"

    # Battery — из /battery_state (основной источник, #5558); запасные — JSON-снапшот
    # (/device/snapshot) и VESC (voltage_input). wifi — из /proc/net/wireless машины, где работает узел:
    # у консоли площадки это не робот, там источник выключен (streams/wifi.py, #5768).
    battery_pct: Optional[int] = None
    battery_v: Optional[float] = None
    wifi_rssi: Optional[int] = None
    # Основной источник уже дал заряд: запасные его больше не перебивают.
    battery_from_primary: bool = False
    # Когда от робота пришло последнее сообщение одометрии (time.monotonic()); None — ещё не приходило (#5768).
    robot_seen_monotonic: Optional[float] = None
    # Видна ли узлу служба /supervisor/execute: "ok" | "missing" | "unknown" (core/service_watch.py, #5817).
    supervisor_service: str = "unknown"
    # Видит ли узел сервер стыковки робота (/dock_robot): те же слова (drive_goals.report_dock_service, #6302).
    dock_service: str = "unknown"
    # Темы и службы, по которым консоль и робот не слышат друг друга из-за разных версий сообщения
    # (core/type_watch.py, #6302).
    type_mismatch: tuple[str, ...] = ()

    def update_velocity(self, linear: float, angular: float, now_monotonic: Optional[float] = None) -> None:
        """Сообщение одометрии: скорость и отметка «робот на связи».

        Одометрия — самое частое сообщение робота, на которое узел подписан всегда. По времени её прихода
        мостик показывает, как давно робот на связи: у консоли площадки он слышен только через линк Wi-Fi.
        """
        self.vel_linear = float(linear)
        self.vel_angular = float(angular)
        self.robot_seen_monotonic = time.monotonic() if now_monotonic is None else float(now_monotonic)

    def robot_age_ms(self, now_monotonic: Optional[float] = None) -> int:
        """Сколько миллисекунд назад пришла одометрия; ``-1`` — от робота ещё ничего не было."""
        if self.robot_seen_monotonic is None:
            return -1
        now = time.monotonic() if now_monotonic is None else float(now_monotonic)
        return max(0, int(round((now - self.robot_seen_monotonic) * 1000)))

    def set_mode(self, mode: str) -> None:
        self.mode = str(mode)

    def set_supervisor_service(self, state: str) -> None:
        """Видимость службы руля и режимов, как её сосчитал ``ServiceWatch`` (#5817)."""
        self.supervisor_service = str(state)

    def set_dock_service(self, state: str) -> None:
        """Видимость сервера стыковки робота (плитка «СТАНЦИЯ», #6302)."""
        self.dock_service = str(state)

    def set_type_mismatch(self, topics: tuple[str, ...]) -> None:
        """Темы и службы с разными версиями сообщения у консоли и робота, как их нашёл ``TypeWatcher`` (#6302)."""
        self.type_mismatch = tuple(topics)

    def link_health(self, now_monotonic: Optional[float] = None) -> dict[str, Any]:
        """Слышен ли робот и видна ли служба руля — поле ``robot`` в ``/healthz`` консоли.

        Его читает сторож площадки (#5847, ``docker/site/scripts/site_gate_watchdog.py``): связь шлюза с воротами
        есть, а робот консоли не слышен или служба руля не видна — ворота перезапускаются. Админку роутера сторож
        не опрашивает: её опрос во время объявлений вешает zenohd 1.10 (eclipse-zenoh/zenoh#2581).

        ``type_mismatch`` — темы и службы, которые молча не работают из-за разных версий сообщения (#6302). Сторож
        его не читает: это оператору, после замены образа консоли или плат.

        ``dock_service`` — виден ли консоли сервер стыковки робота (``/dock_robot``, плитка «СТАНЦИЯ»), те же слова, что
        у ``supervisor_service``. Сторож его тоже не читает: так проверка после выкатки видит станцию без шлема.
        """
        return {
            "age_ms": self.robot_age_ms(now_monotonic),
            "supervisor_service": self.supervisor_service,
            "dock_service": self.dock_service,
            "type_mismatch": list(self.type_mismatch),
        }

    def update_battery(
        self, pct: Optional[float] = None, volts: Optional[float] = None, primary: bool = False
    ) -> None:
        """Обновить заряд. ``None`` не затирает уже известное значение —
        источники приходят вразнобой (проценты из BMS, вольты из VESC).

        ``primary`` — значение из ``/battery_state``. После первого такого значения запасные
        источники заряд не трогают: у них своя оценка процентов, и цифра в шлеме прыгала бы.
        """
        if not primary and self.battery_from_primary:
            return
        if primary and (pct is not None or volts is not None):
            self.battery_from_primary = True
        if pct is not None:
            self.battery_pct = int(round(float(pct)))
        if volts is not None:
            self.battery_v = float(volts)

    def on_battery_state(self, msg: Any) -> None:
        """Обработчик подписки ``/battery_state`` (``sensor_msgs/BatteryState``): основной источник заряда."""
        pct, volts = battery_state_fields(getattr(msg, "percentage", None), getattr(msg, "voltage", None))
        self.update_battery(pct=pct, volts=volts, primary=True)

    def update_wifi(self, rssi: Optional[int]) -> None:
        """Обновить RSSI. ``None`` — источник недоступен (нет /proc/net/wireless)."""
        self.wifi_rssi = int(rssi) if rssi is not None else None

    def payload(self, now_monotonic: Optional[float] = None) -> bytes:
        """Сформировать msgpack-payload. Неопциональные поля заполняются
        значениями по умолчанию если source ещё не подключен."""
        return encode_robot_status(
            robot_age_ms=self.robot_age_ms(now_monotonic),
            supervisor_service=self.supervisor_service,
            type_mismatch_count=len(self.type_mismatch),
            dock_service=self.dock_service,
            battery_pct=self.battery_pct if self.battery_pct is not None else -1,
            battery_v=self.battery_v,
            wifi_rssi=self.wifi_rssi if self.wifi_rssi is not None else 0,
            mode=self.mode,
            vel_linear=self.vel_linear,
            vel_angular=self.vel_angular,
            ts_ms=int(time.time() * 1000),
        )
