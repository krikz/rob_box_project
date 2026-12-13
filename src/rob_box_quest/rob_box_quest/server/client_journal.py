"""Журнал страницы клиента: ``JSON_CMD{cmd: "client_journal"}`` (issue #5672).

13.12.2026 сеанс в шлеме закрыл сторож сервера, лучи у оператора замерли, а шлем не вошёл заново. По журналу сервера
видно только, что HELLO больше не пришёл; что в это время делала страница — открывала ли сокет и сколько это заняло,
падала ли с ошибкой, видел ли шлем сцену — не знает никто: консоль браузера в шлеме без кабеля не прочитать.

Клиент ведёт «чёрный ящик»: смены состояния соединения с временем открытия сокета, ошибки страницы, видимость сеанса
XR. Записи лежат в ``localStorage`` шлема и уходят сюда при входе и раз в десять секунд — поэтому записи о времени
без связи и о прошлой загрузке страницы приходят со следующим сеансом. Сервер пишет каждую запись строкой в журнал
узла, рядом со строками сеанса и сводками ``client_report``:

    quest: client_journal session_id=… | 2026-12-13T11:04:37.912Z b3 связь: reconnecting — socket closed: watchdog

Время и номер загрузки страницы (``b3``) ставит клиент. Роботу записи не уходят, сторожей не кормят, ответа нет.
Поля — в каталоге протокола (``rob_box_core.bridge_protocol``, команда ``client_journal``).
"""

from __future__ import annotations

import logging
import time
from typing import Any, Mapping, Optional

from .session import ClientSession

log = logging.getLogger(__name__)

# Столько записей в одной команде и знаков в одной записи сервер принимает; клиент шлёт меньше (30 и 200).
MAX_ENTRIES: int = 40
MAX_ENTRY_CHARS: int = 240
# Столько строк журнала от одного сеанса за минуту идёт в журнал узла. Клиент сам сворачивает повторы; сбойный не
# должен заливать журнал — лишнее отбрасывается, о числе отброшенного одна строка на окно.
LINES_PER_WINDOW: int = 240
WINDOW_S: float = 60.0


def clean_entry(value: Any) -> Optional[str]:
    """Запись одной строкой без управляющих знаков или ``None``, если это не непустая строка.

    Переводы строк и прочие управляющие знаки заменяются пробелом: запись клиента не может начать в журнале узла
    новую строку и выдать себя за строку сервера.
    """
    if not isinstance(value, str):
        return None
    cleaned = "".join(char if char.isprintable() else " " for char in value).strip()
    if not cleaned:
        return None
    return cleaned[:MAX_ENTRY_CHARS]


def parse_client_journal(payload: Mapping[str, Any]) -> Optional[list[str]]:
    """Записи из ``client_journal``. ``None`` — поле ``entries`` не список или записей больше ``MAX_ENTRIES``."""
    entries = payload.get("entries")
    if not isinstance(entries, list) or len(entries) > MAX_ENTRIES:
        return None
    cleaned = [clean_entry(entry) for entry in entries]
    return [entry for entry in cleaned if entry is not None]


def take_allowance(session: ClientSession, wanted: int, now: float) -> int:
    """Сколько строк из ``wanted`` сеансу можно записать сейчас; остальное считается отброшенным."""
    started = session.journal_window_started_monotonic
    if started is None or now - started >= WINDOW_S:
        if session.journal_dropped_in_window:
            log.warning(
                "quest: client_journal session_id=%s — за минуту отброшено строк: %d (больше %d в минуту не пишу)",
                session.session_id,
                session.journal_dropped_in_window,
                LINES_PER_WINDOW,
            )
        session.journal_window_started_monotonic = now
        session.journal_lines_in_window = 0
        session.journal_dropped_in_window = 0
    allowed = max(0, min(wanted, LINES_PER_WINDOW - session.journal_lines_in_window))
    session.journal_lines_in_window += allowed
    session.journal_dropped_in_window += wanted - allowed
    return allowed


async def json_cmd_client_journal(server: Any, ws: Any, session: ClientSession, payload: Mapping[str, Any]) -> None:
    """Обработчик ``JSON_CMD{cmd: "client_journal"}``: каждая запись — строка в журнал узла."""
    entries = parse_client_journal(payload)
    if entries is None:
        log.warning("quest: client_journal rejected session_id=%s — поля не по каталогу протокола", session.session_id)
        return
    allowed = take_allowance(session, len(entries), time.monotonic())
    for entry in entries[:allowed]:
        log.info("quest: client_journal session_id=%s | %s", session.session_id, entry)
