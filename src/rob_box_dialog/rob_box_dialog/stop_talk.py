"""Окно ответа на остановке маршрута (rob_box_project#5756, шаг 2б): данные кадра ``StopTalk`` сессии и правило
«фраза кончилась в окне».

Кадр кладёт и снимает вереница, когда слова робота на остановке отзвучали (``turn.reply_at_stop``); читает его
адресация (``address.decide_in_session``): фраза без вейка в окне - ход-ответ, а не бэклог. Чистый модуль.
"""

from __future__ import annotations

from typing import Any, Callable, Dict, Optional

from rob_box_dialog import knowledge as kn
from rob_box_dialog.session import SceneFrame


def asks(words: str) -> bool:
    """В словах робота ``words`` вопрос («?» в реплике): ответа на них ждут дольше (:func:`window_s`), а готовая
    реплика остановки ждёт его вообще (``turn.asked_at_stop``)."""
    return "?" in (words or "")


def window_s(words: str) -> float:
    """Сколько секунд ждать ответа на слова робота ``words``: после вопроса (:func:`asks`) -
    ``STOP_REPLY_WINDOW_S``; после слов без вопроса и после реплики, на которую робот промолчал (``words`` пуст), -
    ``STOP_REPLY_WINDOW_AFTER_WORDS_S``."""
    return kn.STOP_REPLY_WINDOW_S if asks(words) else kn.STOP_REPLY_WINDOW_AFTER_WORDS_S


def frame(asked_at: float, seconds: float) -> Dict[str, Any]:
    """Данные кадра: когда слова робота отзвучали (часы сессии - те же, по которым хост ставит время фразы) и
    сколько секунд после этого фраза считается ответом."""
    return {"asked_at": float(asked_at), "window_s": float(seconds)}


def answers(talk: Optional[SceneFrame], t: Any) -> bool:
    """Фраза, кончившаяся в ``t``, - ответ на остановке: кадр есть, и фраза кончилась в его окне - не раньше конца
    слов робота (сказанное поверх них - не ответ на них) и не позже ``window_s`` после. По TTL кадра время не
    судится: текст фразы приходит позже её конца, кадр к тому времени может дожить последние секунды."""
    if talk is None or talk.kind != kn.STOP_TALK_SCENE:
        return False
    age = float(t or 0.0) - float(talk.payload.get("asked_at") or 0.0)
    return 0.0 <= age <= float(talk.payload.get("window_s") or 0.0)


def _window_frame(snapshot: Any) -> Optional[SceneFrame]:
    """Окно ответа, о котором знать владельцу микрофона: разговор на остановке маршрута или вопрос робота
    (``knowledge.ASK_REPLY_SCENE``, rob_box_project#6125) - когда вопрос отзвучал (``asked_at``; пока он звучит, окна
    нет)."""
    talk = snapshot.top(kn.STOP_TALK_SCENE)
    if talk is not None:
        return talk
    asked = snapshot.top(kn.ASK_REPLY_SCENE)
    return asked if asked is not None and asked.payload.get("asked_at") is not None else None


def watch(session: Any, announce: Callable[[float], None]) -> None:
    """Хосту: объявлять окно ответа владельцу микрофона - остановки маршрута и вопроса робота (:func:`_window_frame`).
    Кадр окна положен - ``announce(сколько секунд ждём: окно и запас на распознавание)``; снят (человек заговорил, срок
    вышел, стоп, новая сессия) - ``announce(0.0)``. На роботе это событие ``/dialog/reply_window`` для ``stt_node``,
    то же, что у окна после приветствия: без него фраза, прозвучавшая сразу за словами робота, отсеивается как их
    эхо - а короткий ответ человека («Нет, спасибо») именно такой. Другие перемены сессии, пока кадр тот же, события
    не шлют."""
    seen: Dict[str, Optional[SceneFrame]] = {"frame": None}

    def on_change(event: Any) -> None:
        talk = _window_frame(event.snapshot)
        if talk is seen["frame"]:
            return
        seen["frame"] = talk
        announce(0.0 if talk is None else float(talk.payload.get("window_s") or 0.0) + kn.STOP_REPLY_STT_LAG_S)

    session.subscribe(on_change)


__all__ = ["answers", "asks", "frame", "watch", "window_s"]
