"""Молчание арбитра у консоли площадки (#5621): что делает узел, когда снимков ``/avatar/state`` нет дольше срока.

Консоль на площадке (ADR-0178) слышит арбитр робота только через линк шлюза, а право руля выдаёт арбитр. Со сроком
свежести снимка (``arbiter_state_max_age_s > 0``, его задаёт стек ``docker/site``) снимок старше срока знанием не
считается: руль неизвестен, узел его не выдаёт, не держит и не рассылает устаревшее состояние. Со сроком 0 (консоль
на роботе: арбитр на той же плате) функции этого модуля ничего не делают.

Робот при потере консоли останавливается сам: сторож арбитра снимает руль через 0,5 с без heartbeat, вход ``quest``
в ``twist_mux`` гаснет через 0,5 с без команд (ADR-0178 §2.3). Здесь — только правда на пульте оператора и отказ
передавать команды, пока о руле никто ничего не знает.

Функции принимают сервер аргументом и живут вне ``WSSServer``: класс и так велик (ADR-0145).
"""

from __future__ import annotations

import logging
import time
from typing import TYPE_CHECKING, Any, Optional

from ..core.floor import ArbiterFloorView, AvatarFloorSnapshot, FloorViewUpdate

from .session import ErrorCode

if TYPE_CHECKING:  # только для подсказок типов: ws_server импортирует этот модуль
    from .session import ClientSession
    from .ws_server import WSSServer

# Строки журнала идут под именем сервера WebSocket: это его события, и читают их вместе с журналом сеансов.
log = logging.getLogger("rob_box_quest.server.ws_server")

# Причина в ``floor_lost`` и в ``ERROR{FLOOR_HELD}``; она же — тип события, которое получают все сеансы.
# Клиент по ней пишет на плитке «робот не отвечает».
ARBITER_SILENT: str = "arbiter_silent"


def accept_arbiter_snapshot(view: ArbiterFloorView, snapshot: AvatarFloorSnapshot) -> FloorViewUpdate:
    """Принять снимок арбитра; если им кончилось молчание — записать это в журнал."""
    was_silent = view.is_silent()
    silent_s = view.seen_ago_s()
    diff = view.update(snapshot)
    if was_silent:
        holder = snapshot.teleop_holder or "никого"
        if silent_s is None:
            log.info("quest: арбитр слышен: первый снимок, руль у %s", holder)
        else:
            log.info("quest: арбитр снова слышен после %.1f с молчания, руль у %s", silent_s, holder)
    return diff


def note_arbiter_silence(server: "WSSServer") -> bool:
    """Проверить срок свежести снимка арбитра. ``True`` — арбитр сейчас молчит.

    Зовётся из цикла каждого сеанса раз в ``HEARTBEAT_INTERVAL_S``, при входе, из шлюза руля и перед рассылкой
    состояния. Когда срок истёк, один раз на молчание:

    - держатель руля по последнему снимку, если это сеанс этой консоли, получает ``floor_lost`` с причиной
      ``arbiter_silent``, а в ``cmd_vel_quest`` уходит нулевой twist: если линк жив и молчит сам арбитр, последняя
      команда стика не должна доехать до ``twist_mux`` ещё раз;
    - все сеансы получают ``JSON_EVENT{type:"arbiter_silent"}``: руль неизвестен, пока не придёт ``STATE_UPDATE``.
    """
    view = server._arbiter_floor
    silence = view.take_silence()
    if silence is None:
        return view.is_silent()
    log.warning(
        "quest: арбитр молчит %.1f с (срок %.1f с): руль неизвестен; по последнему снимку держал %s",
        silence.silent_s,
        view.max_age_s,
        silence.holder or "никто",
    )
    if silence.holder and server._find_session_by_client_id(silence.holder) is not None:
        try:
            server.bridge.publish_quest(0.0, 0.0)
        except Exception as exc:  # noqa: BLE001 — извещение сеансов важнее
            log.warning("quest: нулевой twist при молчании арбитра не опубликован: %s", exc)
        server.notify_floor_lost_external(silence.holder, reason=ARBITER_SILENT)
    server.broadcast_json_event(
        {
            "type": ARBITER_SILENT,
            "silent_ms": int(silence.silent_s * 1000),
            "ts_ms": int(time.time() * 1000),
        }
    )
    return True


def arbiter_grants_floor(server: "WSSServer", session: "ClientSession") -> bool:
    """Шлюз руля консоли площадки: сеанс назван держателем в свежем снимке арбитра.

    Записи руля в узле у консоли площадки нет. Арбитр молчит — шлюз не пропускает никого: команды, отправленные
    в линк, который стоит, приехали бы к роботу пачкой, когда линк оживёт.
    """
    note_arbiter_silence(server)
    return server._arbiter_floor.holds(session.server_client_id)


def floor_refusal_reason(server: "WSSServer", session: "ClientSession") -> Optional[str]:
    """Почему шлюз руля не пропустил команду движения: текст для ``ERROR{FLOOR_HELD}`` или ``None`` — молчать.

    На роботе руль записан в узле за другим сеансом — «teleop_floor held by …», как было.

    Консоль площадки на отброшенную команду движения ошибкой не отвечает. Чей руль, её клиент узнаёт от арбитра:
    ``floor_lost`` и ``STATE_UPDATE`` при каждом изменении, ``arbiter_silent`` при молчании. Отброшенные команды —
    те, что были в пути, когда руль ушёл; ошибка на них приходила бы уже после этих событий и дописывала на плитку
    второе, менее точное пояснение («руль у другого» поверх «руль снят: нет связи»), а при молчании арбитра
    обгоняла бы само событие (замер на стенде 13.12.2026: ``ERROR`` на 28 мс раньше ``floor_lost``).
    """
    if server._arbiter_floor.requires_arbiter:
        return None
    return f"teleop_floor held by {server._avatar_arbiter.floor_holder!r}"


async def refuse_floor_while_arbiter_silent(server: "WSSServer", ws: Any) -> bool:
    """Заявка на руль при молчащем арбитре: отказ сразу, с причиной ``arbiter_silent``. ``True`` — отказано.

    Передавать заявку некому: вызов супервизора ушёл бы в тот же линк и кончился сроком ожидания, а выдай арбитр
    руль — консоль этого не увидит (снимки не доходят), клиент не начнёт heartbeat, и сторож арбитра снимет руль
    через 0,5 с.
    """
    if not note_arbiter_silence(server):
        return False
    await server._send_error(ws, 0, ErrorCode.FLOOR_HELD, ARBITER_SILENT)
    return True


def log_arbiter_gaps(server: "WSSServer") -> None:
    """Записать, насколько ровно шли снимки арбитра: по наибольшему промежутку виден запас срока свежести.

    Зовётся при закрытии сеанса. Шлюз при заторе теряет публикации в сторону площадки, снимок идёт раз в секунду:
    если наибольший промежуток при живом линке подходит к сроку, срок мал.
    """
    view = server._arbiter_floor
    if not view.requires_arbiter:
        return
    gaps, gap_max_s = view.take_gap_stats()
    log.info(
        "quest: снимки арбитра с прошлой такой записи: промежутков %d, наибольший %.2f с (срок %.1f с)",
        gaps,
        gap_max_s,
        view.max_age_s,
    )


__all__ = [
    "ARBITER_SILENT",
    "accept_arbiter_snapshot",
    "arbiter_grants_floor",
    "floor_refusal_reason",
    "log_arbiter_gaps",
    "note_arbiter_silence",
    "refuse_floor_while_arbiter_silent",
]
