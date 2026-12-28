"""Запрос звука -> запуск или честный пропуск, с событием на каждый исход (ADR-0150 §5.5.2, V33, PR-3b #3690).

Раньше ``sound_node`` молча делал ``return``, если канал занят («Звук уже играет (button_click), пропускаю thinking»,
живой лог 20.10): человек не слышал «услышал», а код об этом не знал. Теперь запрос от ``play_sound``
(``/voice/sound/trigger``) и earcon рефлекса (``ExpressionRequest.earcon``) идут одним путём, и у каждого есть
``SoundEvent``: ``started`` -> ``finished``, либо ``skipped{busy|voice_stream|not_found|error|superseded}``.

Очередь (#3698, просьба Шифу 21.10: «там тот звук очень короткий системный, на слух будто прозвучал, а робот
отчитывается, что канал занят»): запрос ``play_sound`` при занятом канале встаёт в очередь из ОДНОГО места, если
текущий звук кончится раньше ``knowledge.SOUND_QUEUE_MAX_WAIT_S``, и играет сразу следом (``started`` с тем же
``request_id``). Новый запрос вытесняет ждущий (``skipped{superseded}``). Earcon'ы рефлексов не ждут: устаревший
«услышал» хуже тишины.

Миксин ``SoundNode``: ждёт у хозяина ``_voice_stream``, ``is_playing``, ``current_sound``, ``_play_lock``, ``sounds``,
``_queued``, ``_busy_until``, ``select_sound()``, ``play_sound_thread()``, издателей ``sound_event_pub`` /
``expression_event_pub`` и логгер.
"""

from __future__ import annotations

import json
import math
import threading
import time
import uuid
from typing import Dict, Optional, Tuple

from rob_box_dialog import expression
from rob_box_dialog import knowledge as kn
from rob_box_dialog_msgs.msg import ExpressionEvent, ExpressionRequest, SoundEvent

#: Earcon рефлексов (``rob_box_dialog.knowledge.EARCONS``) -> файл звукового пакета; знание о звуках живёт здесь.
#: ``muffled`` - звук тишины (#3984, ``knowledge.SILENCED_EARCONS``): короткий низкий приглушённый, тише остальных
#: (``sound_pack/make_muffled.py``); в каталоге ``play_sound`` его нет - это не выбор LLM.
EARCON_SOUNDS: Dict[str, str] = {"heard": "button_click", "done": "ui_confirm", "fail": "error", "muffled": "muffled"}
#: Причина пропуска earcon'а, который в тишине не играет совсем (``SILENCED_EARCONS[...] == ""``).
SKIP_SILENCED = "silenced"
#: Причины пропуска звука (``SoundEvent.reason``).
SKIP_BUSY, SKIP_VOICE_STREAM, SKIP_NOT_FOUND, SKIP_ERROR = "busy", "voice_stream", "not_found", "error"
SKIP_SUPERSEDED = "superseded"
#: Звук оборван стопом: Химера или клип режима «отвечай звуками».
SKIP_CANCELLED = "cancelled"
#: Ждущий запрос: (файл звука, триггер, request_id). Источник («chimera») лежит в ``_queued_source``
#: по ``request_id``: ``_pending_source`` к доигрыванию очереди уже сброшен, и обрыв потерял бы метку.
Queued = Tuple[str, str, str]


def parse_trigger(data: str) -> Tuple[str, str]:
    """``/voice/sound/trigger``: ``{"sound", "request_id"}`` от ``play_sound`` -> ``(звук, id)``.

    Голое имя звука (ручной ``ros2 topic pub``, сценарный раннер E2E) - тоже запрос, id выдаёт владелец.
    """
    return _trigger_body(data)[:2]


def trigger_source(data: str) -> str:
    """Источник запроса (``chimera`` — клип Химеры). Голое имя и чужой JSON — ``""``."""
    return _trigger_body(data)[2]


def _trigger_body(data: str) -> Tuple[str, str, str]:
    text = (data or "").strip()
    if text.startswith("{"):
        try:
            body = json.loads(text)
        except ValueError:
            body = None
        if isinstance(body, dict):
            return (
                str(body.get("sound") or "").strip(),
                str(body.get("request_id") or "") or uuid.uuid4().hex[:8],
                str(body.get("source") or ""),
            )
    return text, uuid.uuid4().hex[:8], ""


class SoundRequestsMixin:
    """Решение «играть или пропустить» и события исхода."""

    #: Робот в тишине (сцена ``Silence`` в ``/dialog/session``, ставит нода): earcon'ы идут по ``SILENCED_EARCONS``.
    _silenced = False

    def start_sound(self, trigger: str, request_id: str, queue: bool = False) -> str:
        """Запустить звук по триггеру; вернуть ``""`` (играет или ждёт в очереди) или причину пропуска - она же уходит
        в ``SoundEvent``. ``queue`` - запрос может подождать короткий текущий звук (``play_sound``, не earcon)."""
        # Рация: голос оператора приоритетнее эффектов — не перебиваем стрим.
        if self._voice_stream is not None:
            return self._skip(request_id, trigger, SKIP_VOICE_STREAM)
        sound_name = self.select_sound(trigger)
        if sound_name is None:
            return self._skip(request_id, trigger, SKIP_NOT_FOUND)
        with self._play_lock:
            if self.is_playing:
                if queue and self._remaining_s() <= kn.SOUND_QUEUE_MAX_WAIT_S:
                    return self._enqueue((sound_name, trigger, request_id))
                return self._skip(request_id, trigger, SKIP_BUSY)
            # Занято с этой секунды, а не с первой строки потока: два earcon'а подряд не пройдут оба.
            self._occupy(sound_name, request_id)
        self._launch((sound_name, trigger, request_id))
        return ""

    def abort_request(self, request_id: str) -> bool:
        """Оборвать звук по ``request_id``: клип Химеры или режима «отвечай звуками». ``True`` — он играл и поток
        прерван.

        Чужой звук (не этот ``request_id``) не трогается. Поток, увидев пометку, публикует ``skipped``, а не
        ``finished``.
        """
        with self._play_lock:
            current = getattr(self, "_request_id", "")
            # «chimera» — обрыв клипа Химеры со стопа диалога; чужой эффект и earcon не трогаются
            mine = (request_id == "chimera" and getattr(self, "_chimera", False)) or current == request_id
            if not request_id or not mine or not self.is_playing:
                return False
            self._aborted = current or request_id
        manager = getattr(self, "playback_manager", None)
        stop = getattr(manager, "stop_playback", None)
        if stop is not None:
            stop("sound_node")
        return True

    def aborted(self, request_id: str) -> bool:
        """Звук оборван стопом, а не доиграл."""
        return bool(request_id) and getattr(self, "_aborted", "") == request_id

    def release_channel(self) -> None:
        """Звук доиграл: следующим - ждущий запрос (канал не освобождается между ними), иначе канал свободен."""
        with self._play_lock:
            nxt, self._queued = self._queued, None
            if nxt is not None and self._voice_stream is None:
                self._pending_source = getattr(self, "_queued_source", {}).pop(nxt[2], "")
                self._occupy(nxt[0], nxt[2])
            else:
                self.is_playing, self.current_sound, self._busy_until = False, None, None
        if nxt is None:
            return
        if self._voice_stream is not None:
            self._skip(nxt[2], nxt[1], SKIP_VOICE_STREAM)
            return
        self.get_logger().info(f"⏭️ Из очереди: {nxt[1]} (request {nxt[2][:8]})")
        self._launch(nxt)

    def _occupy(self, sound_name: str, request_id: str = "") -> None:
        seconds = getattr(self.sounds.get(sound_name), "duration_seconds", None)
        self.is_playing, self.current_sound, self._request_id = True, sound_name, request_id
        self._chimera = getattr(self, "_pending_source", "") == "chimera"
        self._pending_source = ""
        self._busy_until = time.monotonic() + seconds if seconds else math.inf

    def _remaining_s(self) -> float:
        """Сколько ещё играет текущий звук (длина файла из звукового пакета); неизвестно - бесконечно."""
        until: Optional[float] = self._busy_until
        return math.inf if until is None else max(0.0, until - time.monotonic())

    def _enqueue(self, request: Queued) -> str:
        sources = getattr(self, "_queued_source", None)
        if sources is None:
            sources = self._queued_source = {}
        sources[request[2]] = getattr(self, "_pending_source", "")
        old, self._queued = self._queued, request
        self.get_logger().info(f"⏳ В очередь: {request[1]} (request {request[2][:8]}, играет: {self.current_sound}, "
                               f"осталось {self._remaining_s():.1f} с)")
        if old is not None:
            self._skip(old[2], old[1], SKIP_SUPERSEDED)
        return ""

    def _launch(self, request: Queued) -> None:
        self.play_thread = threading.Thread(target=self.play_sound_thread, args=request, daemon=True)
        self.play_thread.start()

    def expression_callback(self, msg: ExpressionRequest) -> None:
        """Earcon рефлекса хода: звук по ``EARCON_SOUNDS``; исход - ``SoundEvent`` и ``ExpressionEvent{sound}``."""
        if not msg.earcon:
            return
        earcon = expression.silent_earcon(msg.earcon) if self._silenced else msg.earcon
        self.get_logger().info(f"🔔 Earcon: {msg.earcon}" + (f" -> {earcon or '-'} (тишина)" if self._silenced else "")
                               + f" (turn {msg.turn_id[:8]})")
        sound = EARCON_SOUNDS.get(earcon)
        if not earcon:
            reason = SKIP_SILENCED
        else:
            reason = self.start_sound(sound, msg.turn_id or uuid.uuid4().hex[:8]) if sound else SKIP_NOT_FOUND
        event = ExpressionEvent()
        event.executor, event.turn_id, event.reason = "sound", msg.turn_id, reason
        event.kind = ExpressionEvent.KIND_SKIPPED if reason else ExpressionEvent.KIND_STARTED
        self.expression_event_pub.publish(event)

    def _skip(self, request_id: str, trigger: str, reason: str) -> str:
        # Канал занят - обычное дело: на ответ кодом «сделал» приходит через 30 мс после «услышал» (28.12.2026, 23 раза
        # за пять часов). Предупреждение - когда звука нет или он сломан
        line = f'Звук "{trigger}" пропущен: {reason} (играет: {self.current_sound})'
        if reason in (SKIP_NOT_FOUND, SKIP_ERROR):
            self.get_logger().warning(f"⚠️ {line}")
        else:
            self.get_logger().info(f"⏭️ {line}")
        self.publish_sound_event(request_id, SoundEvent.KIND_SKIPPED, trigger, reason)
        return reason

    def publish_sound_event(self, request_id: str, kind: int, sound: str, reason: str = "") -> None:
        event = SoundEvent()
        event.request_id, event.kind, event.sound, event.reason = request_id, kind, sound or "", reason
        self.sound_event_pub.publish(event)
