"""Карта для консоли, которая встала позже rtabmap (issue #5657).

Консоль площадки (ADR-0178) получает ``/rtabmap/map`` только новыми публикациями: историю защёлкнутой темы шлюз
не отдаёт (``from_robot_latched_no_history``) — большой ответ с историей в медленный линк задерживал бы издателя
на роботе (§2.4). А rtabmap на стоящем роботе карту заново не издаёт. Поэтому после перезапуска консоли пол
мостика оставался пустым, пока карту не переиздавали руками (``map_republish``).

Теперь консоль, пока карты нет, сама просит её у rtabmap вызовом ``get_map`` (``nav_msgs/srv/GetMap``): один ответ
только консоли, роботу без переиздания темы для всех её подписчиков. Первый раз — через несколько секунд после
старта (консоль на роботе к этому времени уже получила защёлкнутую карту и ничего не просит), дальше — не чаще
раза в ``RETRY_AFTER_S``, пока карта не придёт любым путём: темой или ответом.

``MapStartFetch`` — чистое правило «когда просить», без ROS. ``MapStartFetcher`` — клиент службы и таймер на узле.
"""

from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Any, Callable, Optional

#: Служба rtabmap с текущей решёткой (узел ``rtabmap`` в пространстве ``rtabmap``). Та же строка стоит в
#: ``create_client`` ниже и в ``services`` белого списка шлюза: их сверяет tests/unit/docker/test_site_gateway.py.
GET_MAP_SERVICE = "/rtabmap/rtabmap/get_map"

#: Первая просьба — не раньше: консоль на роботе за это время получает защёлкнутую карту и не просит.
FIRST_REQUEST_AFTER_S = 5.0
#: Повтор, пока карты нет. Решётка — от 10 КБ (мастерская) до ~0,7 МБ (этаж стенда): чаще гонять линк незачем.
RETRY_AFTER_S = 20.0
#: Ответа нет столько — просьба считается потерянной, следующую можно слать по обычному сроку.
REPLY_TIMEOUT_S = 15.0
#: Как часто узел сверяется с правилом, с.
TICK_PERIOD_S = 1.0
#: Служба не видна — пишем в журнал не каждую попытку, а каждую такую.
UNAVAILABLE_LOG_EVERY = 6


def usable_grid(grid: Any) -> bool:
    """Решётка годится для мостика: размеры есть и данных ровно на них."""
    try:
        width = int(grid.info.width)
        height = int(grid.info.height)
        return width > 0 and height > 0 and len(grid.data) == width * height
    except (AttributeError, TypeError, ValueError):
        return False


@dataclass
class MapStartFetch:
    """Когда просить карту: только пока её нет, не раньше ``first_after_s`` и не чаще ``retry_after_s``."""

    started_at: float
    first_after_s: float = FIRST_REQUEST_AFTER_S
    retry_after_s: float = RETRY_AFTER_S
    reply_timeout_s: float = REPLY_TIMEOUT_S
    pending_since: Optional[float] = None
    last_attempt_at: Optional[float] = None
    attempts: int = 0

    def should_request(self, now: float, has_map: bool) -> bool:
        """Пора ли просить карту сейчас."""
        if has_map:
            self.pending_since = None
            return False
        if self.pending_since is not None and now - self.pending_since < self.reply_timeout_s:
            return False
        self.pending_since = None
        if now - self.started_at < self.first_after_s:
            return False
        return self.last_attempt_at is None or now - self.last_attempt_at >= self.retry_after_s

    def note_attempt(self, now: float, sent: bool) -> None:
        """Попытка: ``sent`` — просьба ушла и ждёт ответа; ``False`` — службы не видно, ждать нечего."""
        self.last_attempt_at = now
        self.attempts += 1
        self.pending_since = now if sent else None

    def note_reply(self) -> None:
        """Ответ пришёл (какой угодно): ждать больше нечего."""
        self.pending_since = None


class MapStartFetcher:
    """Клиент ``get_map`` и таймер на узле консоли: просит карту, пока её нет, и отдаёт ответ в ``on_map``.

    Узел зовёт ``note_map()`` на каждой карте, откуда бы она ни пришла: темой или ответом службы.
    """

    def __init__(
        self,
        node: Any,
        on_map: Callable[[Any], None],
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        # Импорт здесь, а не в начале модуля: правило выше проверяется без ROS, а заглушки ROS в тестах узла
        # консоли (test/unit/conftest.py) службы nav_msgs не знают.
        from nav_msgs.srv import GetMap

        self._request_type = GetMap.Request
        self._received = False
        self._on_map = on_map
        self._clock = clock
        self._log = node.get_logger()
        self._policy = MapStartFetch(started_at=clock())
        self._client = node.create_client(GetMap, "/rtabmap/rtabmap/get_map")
        self._timer = node.create_timer(TICK_PERIOD_S, self.tick)

    @property
    def policy(self) -> MapStartFetch:
        return self._policy

    def note_map(self) -> None:
        """Карта у консоли есть: просить больше нечего."""
        self._received = True

    def tick(self) -> None:
        """Раз в секунду: карты нет и срок подошёл — попросить."""
        now = self._clock()
        if not self._policy.should_request(now, self._received):
            return
        if not self._client.service_is_ready():
            self._policy.note_attempt(now, sent=False)
            if self._policy.attempts % UNAVAILABLE_LOG_EVERY == 1:
                self._log.warning(
                    f"🗺️ [#5657] карты нет, а служба {GET_MAP_SERVICE} не видна (попытка {self._policy.attempts}) — "
                    f"повтор через {RETRY_AFTER_S:.0f} с"
                )
            return
        self._policy.note_attempt(now, sent=True)
        self._log.info(f"🗺️ [#5657] карты нет — прошу у rtabmap: {GET_MAP_SERVICE}, попытка {self._policy.attempts}")
        future = self._client.call_async(self._request_type())
        future.add_done_callback(self._on_reply)

    def _on_reply(self, future: Any) -> None:
        self._policy.note_reply()
        try:
            response = future.result()
        except Exception as exc:  # noqa: BLE001 — сбой вызова не должен валить узел: повтор по сроку
            self._log.warning(f"🗺️ [#5657] {GET_MAP_SERVICE} не ответила: {exc}")
            return
        grid = getattr(response, "map", None)
        if not usable_grid(grid):
            self._log.warning(f"🗺️ [#5657] {GET_MAP_SERVICE} вернула пустую решётку — повтор по сроку")
            return
        if self._received:
            return
        self._log.info(f"🗺️ [#5657] карта получена вызовом: {grid.info.width}×{grid.info.height}")
        self._on_map(grid)
