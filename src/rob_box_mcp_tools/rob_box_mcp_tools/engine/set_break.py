"""Отдельный заказ посреди сета: сыграть и вернуться (rob_box_project#6949).

«Сыграй Катюшу» раньше кончало сет. Теперь сет уступает деку и ждёт: та же ``session.SetSession`` — свои номера,
источник треков и способ играть — продолжает со следующего трека, как только заказ доиграл сам
(``PlayerOwner.on_free``). Прерванный трек считается сыгранным.

* Следующий трек сета собирается, пока звучит заказ: после него — старт деки, а не тишина на время сборки. Запись
  для него ещё пишут — сет берёт то, что есть (``RenderSwitch.hurry``).
* Заказ не заиграл — сет возвращается сразу.
* Не возвращается: сказали «стоп», начали новый сет, играл последний трек.
* Свой синт-трек сам не кончается — посреди сета он звучит, сколько трек сета (:meth:`SetBreak.length`).
* «Вернись к сету», не дослушав заказ, — :meth:`SetBreak.called_back`; «следующий трек» — :meth:`SetBreak.back_now`.

Песня, которую пишет генерация, — такой же заказ: мост ожидания, песня, потом сет.

Что сет ждёт, знает и процесс диалога — из снимка плеера (:func:`snapshot_facts`, :func:`set_waits`): «следующий трек»
посреди песни — просьба вернуться к сету, а не заказ ещё одной.
"""

from __future__ import annotations

import logging
import threading
from dataclasses import replace
from functools import partial
from typing import Any, Dict, Optional, Tuple

from rob_box_music.dj_line import now_playing_text

from ..base import MCPToolResult
from . import live_set
from .session import SetSession, Submit
from .theme_grounding import continued

_LOG = logging.getLogger(__name__)
#: Хвост фразы запуска заказа: сет не кончился.
BACK_TEXT = "Потом вернусь к сету."
#: Сет вернулся по просьбе, не дожидаясь конца заказа.
NOW_TEXT = "Возвращаюсь к сету."
#: Сколько ждать сборку следующего трека, если позвали обратно раньше, чем он собран.
BUILD_WAIT_S = 3.0
#: Поле ``dj`` снимка плеера: сет ждёт конца отдельного заказа. Не ждёт — поля нет.
SET_WAITS = "set_waits"


def _start_thread(fn: Any) -> None:
    threading.Thread(target=fn, name="rbx-set-back", daemon=True).start()


def asks_back(heard_text: Optional[str], last: Optional[Tuple[str, Optional[str]]]) -> bool:
    """«Вернись к сету», «продолжай сет» — о том же сете: ``last`` — его ``(тема, персона)``. Новую тему и другой стиль
    играет новый сет."""
    from rob_box_voice.core.media_command_grammar import asks_back_to_set, asks_to_keep_theme

    changed = asks_to_keep_theme(heard_text) or continued(heard_text, last) is None
    return asks_back_to_set(heard_text) and not changed


class SetBreak:
    """Сет тула ``dj`` (``engine_tools.DjSetTool``), который ждёт конца отдельного заказа. ``submit`` — где его вернуть:
    о свободной деке говорит поток клока, а он ждать не должен."""

    def __init__(self, dj: Any, submit: Submit = _start_thread) -> None:
        self._dj, self._submit = dj, submit
        self._lock, self._built = threading.Lock(), threading.Event()  # built — следующий трек собран
        self.drop()

    def drop(self) -> None:
        """Возвращаться не к чему: «стоп» или новый сет."""
        with self._lock:
            #: Сет, который ждёт; ``None`` — никакой.
            self.session: Optional[SetSession] = None
            self._program: Any = None  # его следующий трек, уже собранный
            self._live: Any = None  # его дирижёр вариаций: на время заказа у редактора правок другой
            self._over = False  # заказ доиграл, а трек ещё собирается

    def begin(self, session: SetSession, reason: str) -> None:
        """Сет ``session`` уступает деку заказу ``reason``; играл последний трек — сет кончается. Звать под замком тула
        сета."""
        if session.track_no >= session.tracks:
            session.stop(reason)
            return
        with self._lock:
            self.session, self._program, self._over = session, None, False
            self._live = self._dj.editor.live
            self._built.clear()
        self._dj._owner.on_free = lambda _track_id: self._submit(self.come_back)  # noqa: SLF001 — дека тула сета
        session.step_aside(reason, partial(self._composed, session))
        self._log().info(f"🎧 [set] {session.set_id} ждёт конца заказа ({reason}): сыграно {session.track_no} из "
                         f"{session.tracks}")

    def anew(self) -> None:
        """Способ играть сменили, пока сет ждёт: собранный трек уже не тот, следом соберётся другой."""
        with self._lock:
            self._program = None
            self._built.clear()

    def length(self, once: bool, seconds: Optional[float]) -> Optional[float]:
        """Сколько секунд звучать заказу: свой синт-трек (не ``once``) без срока ``seconds`` посреди сета — сколько трек
        сета, иначе сет его не дождётся."""
        endless = self.session is not None and not once and not seconds
        return live_set.LIVE_THEME_S if endless else seconds

    def told(self, result: MCPToolResult) -> MCPToolResult:
        """Исход заказа посреди сета: заиграл — фраза запуска с хвостом «потом вернусь к сету»; нет — сет возвращается.
        Пока песня пишется, о ней говорит таблица фраз диалога — фраза заказа молчит."""
        from rob_box_dialog_host.media_phrases import launch_text, request_ok_text

        if self.session is None:
            return result
        data = dict(result.data or {})
        if not result.success:
            self.come_back()
        if not result.success or data.get("pending") or not data.get("track_id"):
            return result
        data["source_message"] = f"{launch_text(request_ok_text(''), data)} {BACK_TEXT}"
        return replace(result, data=data)

    # ── Возвращение ───────────────────────────────────────────────────────────────────────────────────────────

    def come_back(self) -> None:
        """Дека свободна — сет играет дальше. Трек ещё собирается — поторопить и вернуться, как соберётся
        (:meth:`_composed`)."""
        with self._dj._lock:  # noqa: SLF001 — один сет за раз, как у ``dj_set``
            if self.session is None or self._dj._owner.is_playing():  # noqa: SLF001
                return
            with self._lock:
                self._over = True
                ready = self._program is not None
            if ready:
                self._resume()
            else:
                self._dj.render.hurry()

    def called_back(self, action: str, heard_text: Optional[str]) -> Optional[Dict[str, Any]]:
        """«Вернись к сету», «продолжай сет», пока он ждёт: заказ — вон, сет — дальше; иначе ``None``."""
        if action != "start" or not asks_back(heard_text, self._dj._last_dj):  # noqa: SLF001
            return None
        return self.back_now()

    def back_now(self) -> Optional[Dict[str, Any]]:
        """Сет, который ждёт, — на деку, не дослушав заказ; не ждёт никакой — ``None``."""
        dj = self._dj
        if self.session is None:
            return None
        dj.render.hurry()
        self._built.wait(BUILD_WAIT_S)
        with dj._lock:  # noqa: SLF001
            return {**self._resume(), "source_note": NOW_TEXT} if self.session is not None else None

    def _composed(self, session: SetSession, program: Any) -> None:
        """Фон: следующий трек ждущего сета собран; ``None`` — не вышло, возвращаться не с чем."""
        with self._lock:
            if self.session is not session:  # пока собирали, сказали «стоп» или начали другой сет
                return
            self._program, over = program or self._program, self._over
            lost = self._program is None
            self._built.set()
        if lost:
            self._log().warning(f"⚠️ [set] {session.set_id} следующий трек не собрался — после заказа не вернётся")
            self.drop()
        elif over:
            self.come_back()

    def _resume(self) -> Dict[str, Any]:
        """Сет — на деку, со следующего трека (под замком тула сета)."""
        dj, session, program = self._dj, self.session, self._program
        dj._session, dj.editor.live = session, self._live  # noqa: SLF001
        self.drop()
        result = session.start(program)
        dj.render.hurry(False)
        if not result.get("ok"):
            dj._session = None  # noqa: SLF001
        self._log().info(f"🎧 [set] {session.set_id} {'возвращается' if result.get('ok') else 'не вернулся'} после "
                         f"заказа: track_id={result.get('track_id')} {result.get('reason') or ''}".rstrip())
        return {**result, "tracks": session.tracks}

    def _log(self) -> Any:
        node = self._dj.node
        return node.get_logger() if node is not None else _LOG


def snapshot_facts(dj: Any) -> Dict[str, Any]:
    """Что ещё сказать в снимке плеера (``PlayerOwner.extra``): вечер вживую (``evening``) и сет, который ждёт конца
    заказа. На деке в это время песня, и по ней одной сета не видно."""
    waits = {SET_WAITS: True} if dj.breaks.session is not None else {}
    return {**dj.render.evening.facts(), **waits}


def set_waits(state: Any) -> bool:
    """Ждёт ли сет конца отдельного заказа — по снимку плеера ``state`` (``MusicPlayerState``; ``None`` — снимка ещё не
    было)."""
    return bool((getattr(state, "dj_info", None) or {}).get(SET_WAITS))


def set_status(dj: Any) -> Dict[str, Any]:
    """Сет для ``get_music_state``: идёт (трек N из M), ждёт конца заказа, окончен сам или его нет; фразу строит код
    (ADR-0148)."""
    from .engine_tools import brief_facts

    session = dj._last  # noqa: SLF001 — последний начатый сет
    if session is None:
        return {"active": False, "message": "Диджей-сета не было."}
    no, tracks = session.track_no, session.tracks
    info = {"set_id": session.set_id, "tracks": tracks, "track_no": no, "active": session.active}
    if session is dj.breaks.session:
        return {**info, "waiting": True, "message": f"Диджей-сет ждёт, сыграно {no} из {tracks}: доиграет эта музыка — "
                                                    f"вернусь к нему."}
    now = dj._facts.now() if dj._facts is not None else {}  # noqa: SLF001
    if session.active and now:  # описание трека - из фактов деки (название, стиль, темп) и сета (мелодия, план)
        text = now_playing_text({**brief_facts(dj._owner), **now})  # noqa: SLF001
        return {**info, **now, "message": f"Идёт диджей-сет. {text}"}
    if session.active:
        return {**info, "message": f"Идёт диджей-сет: трек {no} из {tracks}."}
    if session.ended:
        return {**info, "ended": True, "message": f"Диджей-сет закончился сам: сыграны все {tracks} из {tracks}."}
    return {**info, "ended": False, "message": "Диджей-сет остановлен."}


__all__ = ["BACK_TEXT", "NOW_TEXT", "SET_WAITS", "SetBreak", "asks_back", "set_status", "set_waits", "snapshot_facts"]
