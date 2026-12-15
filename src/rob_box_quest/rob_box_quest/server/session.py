"""ClientSession — состояние одной WS-сессии rob_box_quest.

Чистая логика, без зависимостей от aiohttp / ROS / Zenoh.
Тестируется прямо в pytest без rclpy.

Источник истины: docs/architecture/meta-quest-api.md §1/§3/§7/§8,
docs/adr/0027-meta-quest-ar-control.md §3.3 (dead-man + watchdog).
"""

from __future__ import annotations

import time
import uuid
from dataclasses import dataclass, field
from enum import Enum
from typing import Dict, Optional


class SessionState(str, Enum):
    """FSM сессии (см. meta-quest-api.md §3 handshake)."""

    AWAITING_HELLO = "awaiting_hello"
    AUTHENTICATED = "authenticated"
    CLOSED = "closed"


# Error-коды из meta-quest-api.md §8.
# [voice-vr 07] / issue #2192: ``ErrorCode`` — read-only façade над
# :data:`rob_box_core.bridge_protocol.ERRORS`. Раньше жил в этом модуле
# обычным классом с дублями ``FLOOR_HELD``/``MODE_CONFLICT`` (см. issue
# #2192, ADR-0080 §2.2 инвариант 3). Теперь — единый источник истины
# в rob_box_core.bridge_protocol; legacy-импортеры
# (``from rob_box_quest.server.session import ErrorCode``) получают
# тот же набор атрибутов + два guard'а:
#
#   * ``ErrorCode.NOT_A_REAL_CODE`` → AttributeError с «не существует в
#     каноне» (а не silent ``AttributeError: 'ErrorCode' has no attribute``).
#   * ``ErrorCode.AUTH_FAIL = "HACKED"`` → AttributeError с «неизменяем»
#     (раньше присваивание проходило без ошибки — баг voice-vr 02).
class _ErrorCodeMeta(type):
    """Мета-класс для :class:`ErrorCode`.

    Канонический набор кодов подгружается лениво из
    :mod:`rob_box_core.bridge_protocol` и кладётся как class-level
    атрибуты на самом метаклассе; при ``ErrorCode.AUTH_FAIL`` Python
    сначала ищет атрибут в ``type(ErrorCode)`` (= ``_ErrorCodeMeta``),
    а не в самом ``ErrorCode``. Это даёт два эффекта:

      * ``__getattr__`` срабатывает как fallback для имён, которых нет
        в каноне (а не просто дефолтный ``AttributeError``).
      * ``__setattr__`` отвергает любое присваивание не-дандер имени.
    """

    def __getattr__(cls, name: str) -> str:  # noqa: D401
        from rob_box_core.bridge_protocol import is_known_error

        if name.startswith("_"):
            raise AttributeError(name)
        if is_known_error(name):
            # На случай гонки: код добавлен в канон, но bind-цикл
            # ещё не отработал — отдаём строку напрямую.
            return name
        raise AttributeError(
            f"ErrorCode.{name!r} не существует в каноне "
            "(см. rob_box_core.bridge_protocol.ERRORS)"
        )

    def __setattr__(cls, name: str, value: object) -> None:
        if name.startswith("_"):
            type.__setattr__(cls, name, value)
            return
        raise AttributeError(
            f"ErrorCode неизменяем: попытка присвоить {name!r}={value!r}; "
            f"для нового кода добавьте его в rob_box_core.bridge_protocol.ERRORS"
        )


class ErrorCode(metaclass=_ErrorCodeMeta):
    """Канонические коды ``ERROR.code`` (meta-quest-api.md §8).

    Используется как ``ErrorCode.BAD_PAYLOAD`` (строковая константа).
    Атрибуты хранятся на метаклассе (см. :class:`_ErrorCodeMeta`).
    Пустое тело класса — это нормально: bind выполняется сразу после
    определения класса (см. ниже).
    """


# Bind канонических кодов как атрибутов метакласса. Прямое присваивание
# в теле класса запрещено нашим ``__setattr__``, поэтому используем
# ``type.__setattr__`` на метаклассе.
from rob_box_core.bridge_protocol import ERRORS as _CANON_ERRORS  # noqa: E402

for _code in _CANON_ERRORS:
    type.__setattr__(_ErrorCodeMeta, _code, _code)
del _code
# AV-19 (issue #1911, ADR-0028 §4.4, meta-quest-api.md §5/§8):
# запрошенный teleop_floor уже держит другой client_id. Сервер
# отдаёт эту ошибку только при ``require_teleop_floor=true`` и
# rate-limited (≤ 1 Гц на сессию), чтобы не заливать сокет.
#
# [voice-vr 10] UNKNOWN_COMMAND (issue #2195): клиент прислал JSON_CMD
# с неизвестным ``cmd``. Терминальный dispatcher-fallback возвращает
# явный отказ вместо молчаливого drop. Канон живёт в
# rob_box_core.bridge_protocol.ERRORS; bind-цикл выше подхватит код
# автоматически (для legacy-импортеров через ``ErrorCode.UNKNOWN_COMMAND``).



# Поддерживаемые wire-subprotocol-версии (AV-16, docs §11.1).
# Порядок объявления важен: aiohttp выбирает первый совпавший, поэтому
# v2 объявлен первым и сервер его предпочитает при наличии.
SUPPORTED_SUBPROTOCOLS_V2: tuple[str, ...] = ("robbox-quest-v2", "robbox-quest-v1")
SUPPORTED_SUBPROTOCOLS_V1: tuple[str, ...] = ("robbox-quest-v1",)


def _subprotocol_to_version(subprotocol: Optional[str]) -> int:
    """Превратить ``ws.ws_protocol`` в наш внутренний subprotocol-version.

    v2 → 2, v1 → 1, None/unknown → 1 (по умолчанию, обратная совместимость
    с прежними клиентами, которые не объявляли subprotocol).
    """
    if subprotocol == "robbox-quest-v2":
        return 2
    return 1


def server_client_id(session_id: str) -> str:
    """Серверный ``client_id`` для ``Bridge.supervisor_*`` вызовов.

    Источник истины для client_id — сервер. По карточке AV-16/§11 требование:
    «клиент не должен уметь представиться Telegram-ом» → клиентский
    payload-``client_id`` игнорируется; сервер квантует по собственному
    ``session_id``. Формат — ``"quest:<uuid>"``: подтип (``quest``) явно
    отличает от telegram-клиентов в логах/метриках супервизора и при
    extensions на других клиентов (admin-panel, curl).
    """
    return f"quest:{session_id}"


# Heartbeat/watchdog тайминги (meta-quest-api.md §7 + ADR-0027 §3.3).
HEARTBEAT_INTERVAL_S = 0.2  # server → client (200 ms)
CLIENT_PING_INTERVAL_S = 5.0  # client → server ожидаемая частота
# Нет ping дольше этого — close (ws_server._watchdog_loop).
# Живой клиент шлёт JSON_CMD{cmd:ping}; JSON_EVENT{type:ping} тоже кормит
# сторож (старые шлемы). Интервал (connection.ts, 200 мс) строго меньше.
#
# 1,5 с — решение владельца 14.12.2026 (issue #5579; до этого 0,6 с). Точка доступа площадки уходит с канала на
# 0,5–0,8 с, и при пороге 0,6 с каждая вторая такая заминка рвала сеанс: вход заново, подписки заново, 2–4 с без
# картинки. Тем же числом заведён сторож моста (quest_node: аварийный стоп, блокировка руля, отмена цели,
# поставленной с мостика) — иначе он закрывал бы сеанс раньше сторожа сеанса.
#
# На остановку робота под рулём порог не влияет: команды руля гаснут через DEADMAN_TIMEOUT_S (core/teleop.py,
# 0,5 с), вход `quest` в twist_mux — через 0,5 с, руль у арбитра слетает по его сторожу heartbeat (0,5 с).
WATCHDOG_TIMEOUT_S = 1.5
# Шаг, с которым сторож сеанса проверяет тишину. Раньше шаг был половиной порога — те же 0,3 с; половина от 1,5 с
# дала бы опоздание до 0,75 с.
WATCHDOG_CHECK_PERIOD_S = 0.3


@dataclass
class ClientSession:
    """Состояние одной WS-сессии. Создаётся на connect, мутируется по ходу.

    Потокобезопасность НЕ требуется — мутации только из event-loop aiohttp.
    """

    session_id: str = field(default_factory=lambda: str(uuid.uuid4()))
    state: SessionState = SessionState.AWAITING_HELLO
    client_version: Optional[str] = None
    capabilities: list[str] = field(default_factory=list)
    # Subprotocol-version: 1 (Phase 1, robbox-quest-v1) или 2 (Phase 2,
    # robbox-quest-v2 + supervisor API). Заполняется через
    # ``apply_subprotocol`` ПОСЛЕ ``ws.prepare`` — aiohttp согласует
    # версию в WS-handshake, до этого момента поле = None. По нему
    # handler-ы 0x30..0x33 решают, можно ли слать STATE_UPDATE этому
    # клиенту и принимать от него supervisor-команды.
    protocol_version: Optional[int] = None
    # subscribed: topic_ui_name -> server-initiated stream_id (0x1000..0xFFFF).
    subscribed: Dict[str, int] = field(default_factory=dict)
    # timestamps для watchdog (monotonic, seconds).
    last_ping_monotonic: Optional[float] = None
    last_heartbeat_monotonic: Optional[float] = None
    created_monotonic: float = field(default_factory=time.monotonic)
    # Серверный client_id для supervisor API («quest:<session_id>»). Заполняется
    # в ``mark_authenticated``; используется в Bridge.supervisor_* вызовах
    # вместо client-supplied client_id из payload (см. AV-16/§11).
    server_client_id: Optional[str] = None
    # Журнал сеанса (issue #5579): чем сеанс кончился и насколько близко к
    # порогу сторожа он жил. Пишется одной строкой при закрытии
    # (``journal_line``) — по ней видно, кто молчал: клиент или сам сервер.
    ping_count: int = 0
    # Самая долгая тишина между ping (первый отсчитывается от HELLO), с.
    max_ping_gap_s: float = 0.0
    # Самое большое опоздание таймера сторожа, с: столько цикл событий
    # сервера был занят и не читал сокет. Ping, пришедший в это время,
    # лежит в буфере, и сторож видит тишину, которой не было.
    max_loop_lag_s: float = 0.0
    # Причина закрытия, названная сервером (``mark_closing``); None — сокет
    # закрыл клиент или оборвалась сеть.
    close_reason: Optional[str] = None
    # Отчёты клиента (``client_report``, issues #5539 и #5579): когда принят последний и самая долгая тишина между
    # ping с того момента. Строка отчёта ставит её рядом с паузой таймера ping, которую измерил сам клиент: совпали —
    # молчал клиент, у сервера больше — ping задержала сеть.
    last_report_monotonic: Optional[float] = None
    report_ping_gap_s: float = 0.0
    # Журнал страницы клиента (``client_journal``, issue #5672): начало минутного окна, сколько строк в нём записано
    # и сколько отброшено сверх нормы (``server/client_journal.py``).
    journal_window_started_monotonic: Optional[float] = None
    journal_lines_in_window: int = 0
    journal_dropped_in_window: int = 0

    def is_open(self) -> bool:
        return self.state != SessionState.CLOSED

    def mark_authenticated(self, client_version: str, capabilities: list[str]) -> None:
        """Перевод AWAITING_HELLO → AUTHENTICATED. Raises если уже не в начальном."""
        if self.state != SessionState.AWAITING_HELLO:
            raise RuntimeError(f"cannot authenticate: state={self.state.value}")
        self.state = SessionState.AUTHENTICATED
        self.client_version = client_version
        self.capabilities = list(capabilities)
        # Первый ping-таймер — момент рукопожатия.
        self.last_ping_monotonic = time.monotonic()
        # Серверный client_id, готов к supervisor_* вызовам (см. AV-16/§11).
        self.server_client_id = server_client_id(self.session_id)

    def apply_subprotocol(self, negotiated: Optional[str]) -> int:
        """Зафиксировать согласованный subprotocol-уровень сессии.

        Вызывается после ``aiohttp.WSResponse.prepare(request)`` —
        ``negotiated`` берётся из ``ws.ws_protocol``. None/unknown →
        subprotocol v1 (обратная совместимость со старыми клиентами,
        которые Sec-WebSocket-Protocol не объявляли).
        """
        self.protocol_version = _subprotocol_to_version(negotiated)
        return self.protocol_version

    def feed_ping(self, now_monotonic: Optional[float] = None) -> None:
        """Клиент прислал ping (JSON_CMD или JSON_EVENT) → сбрасываем watchdog."""
        now = now_monotonic if now_monotonic is not None else time.monotonic()
        if self.last_ping_monotonic is not None:
            gap = now - self.last_ping_monotonic
            self.max_ping_gap_s = max(self.max_ping_gap_s, gap)
            self.report_ping_gap_s = max(self.report_ping_gap_s, gap)
        self.ping_count += 1
        self.last_ping_monotonic = now

    def take_report_ping_gap(self) -> float:
        """Самая долгая тишина между ping с прошлого отчёта клиента, с. Отсчёт начинается заново."""
        gap = self.report_ping_gap_s
        self.report_ping_gap_s = 0.0
        return gap

    def feed_heartbeat(self, now_monotonic: Optional[float] = None) -> None:
        """Сервер отправил heartbeat клиенту → фиксируем момент."""
        self.last_heartbeat_monotonic = now_monotonic if now_monotonic is not None else time.monotonic()

    def watchdog_tripped(self, now_monotonic: Optional[float] = None) -> bool:
        """True если клиент молчит дольше WATCHDOG_TIMEOUT_S.

        До аутентификации watchdog не считается (могут быть сетевые задержки).
        """
        if self.state != SessionState.AUTHENTICATED:
            return False
        if self.last_ping_monotonic is None:
            return False
        now = now_monotonic if now_monotonic is not None else time.monotonic()
        return (now - self.last_ping_monotonic) > WATCHDOG_TIMEOUT_S

    def silent_for(self, now_monotonic: Optional[float] = None) -> float:
        """Сколько секунд от клиента нет ping (до HELLO — 0)."""
        if self.last_ping_monotonic is None:
            return 0.0
        now = now_monotonic if now_monotonic is not None else time.monotonic()
        return max(0.0, now - self.last_ping_monotonic)

    def note_loop_lag(self, lag_s: float) -> None:
        """Таймер сторожа проснулся на ``lag_s`` позже срока: цикл событий был занят."""
        self.max_loop_lag_s = max(self.max_loop_lag_s, lag_s)

    def mark_closing(self, reason: str) -> None:
        """Сервер закрывает сеанс по причине ``reason``. Остаётся первая названная."""
        if self.close_reason is None:
            self.close_reason = reason

    def journal_line(
        self, ws_close_code: Optional[int] = None, now_monotonic: Optional[float] = None
    ) -> str:
        """Итог сеанса одной строкой — пишется в журнал узла при закрытии.

        ``reason``: ``watchdog`` (сторож), ``auth_fail`` (неверный PIN),
        ``goodbye`` (клиент попрощался), ``error`` (сбой обработчика);
        ``connection_closed`` — сокет закрыл клиент или оборвалась сеть.

        ``ws_code`` — код закрытия, каким его видит сервер: из кадра
        закрытия клиента (браузер на наш 4002 отвечает тем же кодом,
        1001 — страница ушла) либо выставленный aiohttp при обрыве.
        Причину несёт ``reason``; ``ws_code`` — подробность к
        ``connection_closed``.
        """
        now = now_monotonic if now_monotonic is not None else time.monotonic()
        return (
            f"session closed session_id={self.session_id}"
            f" reason={self.close_reason or 'connection_closed'}"
            f" ws_code={ws_close_code}"
            f" client={self.client_version}"
            f" lived={now - self.created_monotonic:.1f}s"
            f" pings={self.ping_count}"
            f" max_ping_gap={self.max_ping_gap_s:.2f}s"
            f" silent={self.silent_for(now):.2f}s"
            f" loop_lag_max={self.max_loop_lag_s:.2f}s"
        )

    def allocate_stream_id(self, stream_ids_in_use: set[int]) -> int:
        """Выдать новый server-initiated stream_id из 0x1000..0xFFFF.

        Аргумент stream_ids_in_use — set всех уже занятых ID (включая
        stream_id'ы из других сессий на тот же subscription topic).
        Raises RuntimeError если пул исчерпан.
        """
        for sid in range(0x1000, 0x10000):
            if sid not in stream_ids_in_use:
                return sid
        raise RuntimeError("server-initiated stream_id pool exhausted")

    def close(self) -> None:
        self.state = SessionState.CLOSED


def generate_pin() -> str:
    """6-значный PIN (ADR-0027 §4.5). Без ведущих нулей-исключений,
    любая 6-значная последовательность цифр подходит (000000..999999).
    """
    import secrets

    return f"{secrets.randbelow(1_000_000):06d}"
