"""Конец клипа Химеры - журналу хода (#5748).

``chimera_perform`` отвечает, когда клип зазвучал (``pending``, причина ``started``), и ход закрывается: клип играет
секунды, ход его не ждёт. О конце клипа знает владелец звука (``sound_node``): ``SoundEvent`` ``finished`` или
``skipped`` с тем же ``request_id``, который тул положил в данные исхода. Диалог этого события не читал, и запись
«идёт (started)» стояла в окне хода, пока ход из него не выпадал. Робот, 14.12.2026:

    11:47:05.282 [sound_node] ✅ Завершено: beatbox_groove_16k.wav
    11:47:18.689 окно следующего хода: '… chimera_perform call (creature: битбокс; call: качающий) — идёт (started)]'
    11:47:19.136 LLM: «Битбокс уже запущен, сейчас зазвучит — не от меня, а от Химеры, я только просил.»

Здесь событие конца становится итогом действия и уходит журналам хода (``rob_box_dialog.turn_log.action_ended``):
Личности и чатов Telegram - клип просят и из чата. Слов об итоге нет: звук и его обрыв человек слышит сам.
Модуль без ROS: вид события приходит строкой (``plan_host.on_sound``).
"""

from __future__ import annotations

from typing import Any, Optional, Tuple

from rob_box_dialog.turn_log import action_ended

#: Причины ``SoundEvent skipped``, с которыми звук ОБОРВАЛИ, а не «не вышло» (``sound_node.play_sound_thread``):
#: ``cancelled`` - обрыв клипа Химеры стопом, ``stopped`` - обрыв клипа режима звуковых ответов.
CUT_REASONS: Tuple[str, ...] = ("cancelled", "stopped")
#: Причина отказа, когда владелец звука пропуск не объяснил.
UNEXPLAINED = "error"


def sound_outcome(kind: str, reason: str = "") -> Optional[Tuple[str, Optional[str]]]:
    """Вид ``SoundEvent`` и причина пропуска -> итог действия ``(статус, причина)``: ``finished`` - сделано,
    ``skipped`` - отменено (оборвали, :data:`CUT_REASONS`) или отказ с причиной владельца (устройство занято,
    ошибка). Не конец звука (``started``, неизвестный вид) - ``None``."""
    if kind == "finished":
        return "done", None
    if kind != "skipped":
        return None
    return ("cancelled" if reason in CUT_REASONS else "rejected"), (reason or UNEXPLAINED)


def on_sound(node: Any, kind: str, request_id: str, reason: str = "") -> bool:
    """Событие владельца звука: конец клипа, что шёл по просьбе Личности или чата, закрывает его запись в окне хода.
    Звук без id запроса (сигналы хода: пустой id журнал ничьим концом не считает) и звук, которого журналы не ждут
    (``play_sound``: его исход итоговый сразу), ничего не меняют. ``True`` - запись закрыта."""
    outcome = sound_outcome(kind, reason)
    if outcome is None:
        return False
    status, why = outcome
    engine, chats = getattr(node, "_engine", None), getattr(node, "_chats", None)
    by_voice = engine is not None and action_ended(engine.log, request_id, status, why)
    by_chat = chats is not None and chats.action_ended(request_id, status, why)
    if not (by_voice or by_chat):
        return False
    node.get_logger().info(
        f"🧭 [turn-v2] конец действия по событию звука request={request_id[:8]}: {status} {why or '-'} - "
        f"запись хода закрыта ({'голос' if by_voice else 'чат'})"
    )
    return True


__all__ = ["CUT_REASONS", "UNEXPLAINED", "on_sound", "sound_outcome"]
