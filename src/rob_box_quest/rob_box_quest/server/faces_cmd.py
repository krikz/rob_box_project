"""Команды экрана «ЛИЦА» (ADR-0135, #6033, #6051): ``face_list``, ``face_photo``, ``face_similar`` и ``face_merge`` →
служба владельца лиц через ``FacesRelay``.

Обработчик не ждёт службу: отдаёт запрос ``bridge.faces`` (``rob_box_quest/faces_relay.py``) и сразу возвращается, чтобы
приём кадров сеанса (и его ping) не стоял. Ответ — событие ``face_list`` / ``face_photo`` / ``face_merge`` тому же
сокету; из потока ROS оно уходит через ``server._schedule_ws_send`` (потокобезопасно). Мост без ``faces`` (старый или
тестовый) — честный отказ ``unavailable``.

Вынесено из ``WSSServer`` (ADR-0145: большой класс не растёт).
"""

from __future__ import annotations

from typing import Any, Callable, Mapping

from ..faces_relay import face_list_event, face_merge_event, face_photo_event, face_similar_event
from .session import ClientSession


def _replier(server: Any, ws: Any) -> Callable[[dict], None]:
    """Ответ шлему из любого потока: сервер ставит отправку в свой цикл."""
    return lambda event: server._schedule_ws_send(ws, event)


async def json_cmd_face_list(server: Any, ws: Any, session: ClientSession, payload: Mapping[str, Any]) -> None:
    """``JSON_CMD{cmd: "face_list", filter?: "today" | "all" | "unnamed", offset?: int}`` → ``face_list``."""
    flt = payload.get("filter") or "today"
    flt = flt if isinstance(flt, str) else "bad"
    # Нет смещения — первая страница; не целое — отказ ``bad_offset`` у FacesRelay (-1 вне диапазона).
    offset = payload.get("offset") or 0
    offset = offset if isinstance(offset, int) and not isinstance(offset, bool) else -1
    reply = _replier(server, ws)
    relay = getattr(server.bridge, "faces", None)
    if relay is None:
        reply(face_list_event(False, "unavailable", None, flt, max(offset, 0)))
        return
    relay.request_list(flt, reply, offset)


async def json_cmd_face_photo(server: Any, ws: Any, session: ClientSession, payload: Mapping[str, Any]) -> None:
    """``JSON_CMD{cmd: "face_photo", person_id}`` → ``face_photo``."""
    person_id = payload.get("person_id")
    person_id = person_id if isinstance(person_id, str) else ""
    reply = _replier(server, ws)
    relay = getattr(server.bridge, "faces", None)
    if relay is None:
        reply(face_photo_event(person_id, False, "unavailable", None, b""))
        return
    relay.request_photo(person_id, reply)


async def json_cmd_face_merge(server: Any, ws: Any, session: ClientSession, payload: Mapping[str, Any]) -> None:
    """``JSON_CMD{cmd: "face_merge", target_id, source_ids}`` → ``face_merge`` (оператор подтвердил на экране)."""
    target_id = payload.get("target_id")
    target_id = target_id if isinstance(target_id, str) else ""
    reply = _replier(server, ws)
    relay = getattr(server.bridge, "faces", None)
    if relay is None:
        reply(face_merge_event(target_id, False, "unavailable", None))
        return
    relay.request_merge(target_id, payload.get("source_ids"), reply)


async def json_cmd_face_similar(server: Any, ws: Any, session: ClientSession, payload: Mapping[str, Any]) -> None:
    """``JSON_CMD{cmd: "face_similar", person_id}`` → ``face_similar`` (кнопка «ПОХОЖИЕ»)."""
    person_id = payload.get("person_id")
    person_id = person_id if isinstance(person_id, str) else ""
    reply = _replier(server, ws)
    relay = getattr(server.bridge, "faces", None)
    if relay is None:
        reply(face_similar_event(person_id, False, "unavailable", None))
        return
    relay.request_similar(person_id, reply)
