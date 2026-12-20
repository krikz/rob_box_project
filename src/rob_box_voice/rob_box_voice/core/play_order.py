"""Очередь воспроизведения реплик ``tts_node``: слот свободен в любом порядке, играют строго по номерам.

Реплика получает номер слота при приёме (``_pending_seqs``), синтез идёт параллельно, а перед динамиком каждая ждёт
свой номер (``_next_play_seq``). Раньше освобождение слота прибавляло к ``_next_play_seq`` единицу, не глядя, чей это
слот. Этого хватало, пока слот освобождала реплика, дошедшая до своей очереди. Две дороги счёт ломали:

* реплику отвергли до её очереди (пустой текст, отказ синтеза, модель Silero ещё грузится), пока реплика с меньшим
  номером синтезируется: счётчик уходил мимо меньшего номера, та ждала ворота вечно, а за ней и все следующие;
* слот освобождали дважды (``finally`` после воспроизведения и общий обработчик ошибки следом): счётчик перескакивал
  номер следующей реплики.

Оба потока синтеза вставали у ворот, и робот молчал до перезапуска узла (проба хода диалога 19.12.2026; на роботе
14.12.2026 от этого спас только медленный отказ Yandex).

Теперь освобождённый слот запоминается в ``_released_seqs``, а ``_next_play_seq`` идёт вперёд, только пока свободен
слот прямо перед ним. Освобождение раньше очереди не открывает ворота никому, повторное ничего не меняет.

Состояние живёт в узле под прежними именами; здесь только правила. Вызывать под ``node._play_order_cond``, кроме
:func:`release`, которая берёт его сама.
"""

from __future__ import annotations

from typing import Any, Optional, Set


def released_slots(node: Any) -> Set[int]:
    """Слоты, освобождённые раньше своей очереди. Заглушка узла без ``__init__`` получает пустое множество."""
    return node.__dict__.setdefault("_released_seqs", set())


def release(node: Any, play_seq: Optional[int], speech_id: Optional[str] = None) -> None:
    """Реплика закончила со своим слотом (сыграна, отменена, отвергнута). ``play_seq=None`` - слота не было.

    Слот берётся из ``_pending_seqs`` по ``speech_id``: локальный ``play_seq`` вызывающего мог устареть после врезки
    оператора. Записи нет - освобождение повторное (или вызов без учёта реплик, как в старых тестах): слот, который
    уже прошёл или которым теперь владеет другая реплика, не трогается.
    """
    if play_seq is None:
        return
    with node._play_order_cond:
        released = released_slots(node)
        slot: Optional[int] = play_seq
        if speech_id is not None:
            slot = node._pending_seqs.pop(speech_id, None)
            if slot is None and play_seq not in node._pending_seqs.values():
                slot = play_seq
        if slot is not None and slot >= node._next_play_seq:
            released.add(slot)
        while node._next_play_seq in released:
            released.discard(node._next_play_seq)
            node._next_play_seq += 1
        if node._play_active_seq == play_seq:
            node._play_active_seq = None
            # #2553: вместе с активным слотом сбрасывается его batch - сторож повторов видит, что TTS свободен.
            node._active_batch_id = None
        node._play_order_cond.notify_all()


def make_room(node: Any, target: int) -> int:
    """Освободить слот ``target`` под реплику оператора: всё, что стоит на нём и дальше, сдвигается на один слот.

    Сдвигаются и ожидающие реплики, и слоты, освобождённые раньше очереди: иначе ожидающая реплика встала бы на
    номер, который ворота пропустят как свободный, и ждала бы вечно. Счётчик выдачи догоняет самый дальний слот.
    """
    released = released_slots(node)
    while target in released or target in node._pending_seqs.values():
        for speech_id, slot in list(node._pending_seqs.items()):
            if slot >= target:
                node._pending_seqs[speech_id] = slot + 1
        shifted = {slot + 1 if slot >= target else slot for slot in released}
        released.clear()
        released.update(shifted)
    node._play_seq_counter = max([node._play_seq_counter, *node._pending_seqs.values(), *released])
    return target
