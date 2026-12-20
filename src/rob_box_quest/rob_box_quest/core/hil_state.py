"""«Стенд HIL» на мостике (ADR-0178 §4, Э2: «сервис показывает в консоли замок HIL»).

Пока робот на стенде, колёса стоят, `cmd_vel_quest` с площадки уходит в симулятор, камера — Gazebo. Оператор на
мостике должен это видеть, а не гадать, почему робот «едет» на экране и стоит в мастерской.

Издатель — узел сима `clock_relay` (живёт ровно пока HIL включён; `vector`, доска 18.12 01:01Z): раз в 2 с тема
``/hil/state`` (``std_msgs/String``, volatile)::

    {"v": 1, "on": true, "world": "building_recess", "since": 1797550000.0, "rtf": 0.91}

``rtf`` — сколько сим-секунд идёт за секунду стены (необязательное). Когда HIL выключают, контейнер сима
останавливается вместе с узлом, ``on: false`` не гарантирован: признак «стенд» — ``on: true`` моложе
:data:`HIL_STALE_S`.

Консоль шлёт клиентам событие ``hil_state`` на каждое сообщение со стенда (раз в 2 с — вошедший позже узнаёт не
позже чем через 2 с) и одно ``on: false``, когда тема замолчала или пришло ``on: false``.

То же отдаётся полем ``hil`` ответа ``/healthz`` (:meth:`HilStateRelay.health`, #6565): по нему сторож площадки
(``docker/site/scripts/site_gate_watchdog.py``) знает, что одометрия робота молчит по замыслу стенда — ``ros2-control``
робота остановлен, — и ворота не перезапускает. 20.12.2026 13:17:42Z сторож перезапустил их во время ``hil.sh on``.

Отдельный модуль, а не методы ``QuestNode``: класс-бюджет ADR-0145.
"""

from __future__ import annotations

import json
import math
import re
import time
from typing import Any, Callable, Optional

#: Стенд считается включённым, пока ``on: true`` моложе, с (издатель шлёт раз в 2 с).
HIL_STALE_S = 6.0
#: Имя мира — короткое имя SDF или файла.
_WORLD_RE = re.compile(r"[A-Za-z0-9_.\-]{1,48}")


def _number(value: Any) -> Optional[float]:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        return None
    return float(value)


def parse_hil_state(raw: Any) -> tuple[Optional[dict[str, Any]], Optional[str]]:
    """JSON ``/hil/state`` → ``{on, world, since, rtf}`` и замечание для журнала (``None`` — замечаний нет)."""
    try:
        data = json.loads(raw) if isinstance(raw, (str, bytes)) else None
    except ValueError:
        data = None
    if not isinstance(data, dict) or data.get("v") != 1 or not isinstance(data.get("on"), bool):
        return None, "/hil/state: не версия 1 или нет on"
    world = data.get("world")
    since = _number(data.get("since"))
    rtf = _number(data.get("rtf"))
    return {
        "on": data["on"],
        "world": world if isinstance(world, str) and _WORLD_RE.fullmatch(world) else None,
        "since": round(since, 1) if since is not None and since > 0 else None,
        "rtf": round(rtf, 2) if rtf is not None and 0 < rtf < 100 else None,
    }, None


class HilStateRelay:
    """Связка ``/hil/state`` с клиентами мостика: колбэки подписки и таймера (ADR-0145 — вне QuestNode)."""

    def __init__(
        self,
        broadcast: Callable[[dict[str, Any]], Any],
        log_warning: Callable[[str], Any],
        now: Callable[[], float] = time.time,
    ) -> None:
        self._broadcast = broadcast
        self._log_warning = log_warning
        self._now = now
        self._last_on: Optional[float] = None
        self._last_note: Optional[str] = None
        self._world: Optional[str] = None
        self._since: Optional[float] = None

    def _note(self, note: Optional[str]) -> None:
        if note is not None and note != self._last_note:
            self._log_warning(f"🧪 [ADR-0178] стенд HIL: {note}")
        self._last_note = note

    def _send(self, state: dict[str, Any]) -> None:
        try:
            self._broadcast({"type": "hil_state", **state, "ts_ms": int(self._now() * 1000)})
        except Exception as error:  # noqa: BLE001 — сбой рассылки не должен ронять узел
            self._note(f"hil_state не разослан: {error}")

    def _off(self) -> None:
        if self._last_on is None:
            return
        self._last_on = None
        self._send({"on": False, "world": None, "since": None, "rtf": None})

    def on_message(self, msg: Any) -> None:
        """Колбэк ``/hil/state``: стенд включён — событие клиентам; ``on: false`` — одно событие «выключен»."""
        state, note = parse_hil_state(getattr(msg, "data", None))
        self._note(note)
        if state is None:
            return
        if not state["on"]:
            self._off()
            return
        self._last_on = self._now()
        self._world = state["world"]
        self._since = state["since"]
        self._send(state)

    def on_timer(self) -> None:
        """Колбэк таймера 1 Гц: тема со стенда замолчала дольше :data:`HIL_STALE_S` — стенда нет."""
        if self._last_on is not None and self._now() - self._last_on > HIL_STALE_S:
            self._off()

    def health(self) -> dict[str, Any]:
        """Поле ``hil`` ответа ``/healthz`` (#6565): ``on`` — ``on: true`` со стенда моложе :data:`HIL_STALE_S`.

        Зовётся из потока сервера ``/healthz``, пишется из потока ROS: читаются только ссылки на неизменяемые значения.
        """
        last_on = self._last_on
        on = last_on is not None and self._now() - last_on <= HIL_STALE_S
        return {"on": on, "world": self._world if on else None, "since": self._since if on else None}
