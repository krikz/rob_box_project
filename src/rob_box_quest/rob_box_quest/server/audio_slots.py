"""Слоты аудио-канала шлема: ``request_id → (ws, время регистрации)`` одного стрима (ADR-0055).

``WSSServer.register_audio_session`` перед проверкой лимита снимает слоты, которые уже не нужны:

* зависшие — старше ``stale_s`` (отправитель упал и не прислал done);
* вытесненные — реплика ТАРС того же шлема, когда пришла новая. Новая реплика вытесняет прежнюю везде:
  трекер стадий (``core/tars_stages.py``) ведёт только новую, узел шлёт чанки под последним ``request_id``,
  шлем обрывает звук прежней (``operator_audio_sink.ts``). Done вытесненной не приходит никогда, и раньше её
  слот жил до ``stale_s`` (60 с): в прогоне владельца 16.12 (15:34:33Z) при наложении ходов три таких слота
  заняли лимит, и следующий ответ ТАРС консоль потеряла.
"""

from __future__ import annotations

from typing import Any

AudioSlots = dict[str, tuple[Any, float]]


def prune_audio_slots(
    slots: AudioSlots,
    *,
    now: float,
    stale_s: float,
    superseded_by: Any = None,
) -> list[str]:
    """Снять зависшие слоты и — если задан ``superseded_by`` (ws новой реплики) — слоты того же ws.

    Возвращает снятые ``request_id`` в порядке реестра.
    """
    removed = [
        request_id
        for request_id, (ws, registered_at) in slots.items()
        if now - registered_at > stale_s or (superseded_by is not None and ws is superseded_by)
    ]
    for request_id in removed:
        slots.pop(request_id, None)
    return removed
