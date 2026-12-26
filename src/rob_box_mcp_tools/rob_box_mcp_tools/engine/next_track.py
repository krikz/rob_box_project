"""«Следующий трек» под сетом (rob_box_project#6949): сет уходит с играющего трека сейчас, а не в конце его формы.

Живой прогон 26.12: «Робот, следующий трек» — модель спросила ``get_music_state``, сказала «Следующий по плану —
«Control». Переключаюсь.», и ничего не переключилось: такого действия не было. Просьбу читает ядро
(``rob_box_music.next_track``; реплика вся об этом — путь хода без модели), исполняет тул ``edit_music``, а что сказать,
решает исход (``knowledge.NEXT_PHRASES``).

* Идёт сет — следующий трек входит на ближайшей фразе (``cut_in.NextNow``). Ещё собирается — войдёт, как соберётся;
  запись, которую пишет генерация, не ждём, если её есть чем заменить.
* Сет ждёт конца отдельного заказа — заказ вон, сет дальше (``SetBreak.back_now``). «Вернись к сету» тогда — та же
  просьба.
* Играет один трек или тишина — переключать не на что.
"""

from __future__ import annotations

import logging
from typing import Any, Dict, Optional

from rob_box_music import knowledge as kn
from rob_box_music.next_track import asks_back, asks_next

from .set_break import NOW_TEXT

_LOG = logging.getLogger(__name__)
#: Исходы, при которых просьба исполнена (или исполнится сама).
_DONE = frozenset({"now", "coming", "building"})


def next_asked(request: Any, change: Optional[str], heard_text: Optional[str]) -> bool:
    """Просят следующий трек: словами человека или слотом модели, если слова его прямо не называют. ``request`` —
    заказ музыки (``engine_tools.RequestMusicTool``): у него сет, который может ждать конца заказа."""
    said = heard_text or ""
    if change == kn.NEXT_TRACK or asks_next(said):
        return True
    return asks_back(said) and request._dj.breaks.session is not None  # noqa: SLF001 — тул сета у заказа один


def next_track(dj: Any) -> Dict[str, Any]:
    """Переключить сет тула ``dj`` (``engine_tools.DjSetTool``) на следующий трек: данные результата с фразой исхода."""
    returned = _back_to_set(dj)
    if returned is not None:
        return returned
    with dj._lock:  # noqa: SLF001 — один сет за раз, как у ``dj_set``
        place = _skip(dj) if dj.running else ""
    if not place:
        place = "single" if dj._owner.now_playing().get("playing") else "silence"  # noqa: SLF001
    _log(dj).info(f"⏭️ [next] следующий трек: {place}")
    data = {"ok": place in _DONE, "heard": False, "place": place, "message": kn.NEXT_PHRASES[place]}
    return data if data["ok"] else {**data, "reason": f"next_{place}"}


def _skip(dj: Any) -> str:
    """Идущий сет — на следующий трек: исход ``cut_in.NextNow.ask``. Сборка, которая ждёт для него запись, больше не
    ждёт: и та, что нужна сейчас, и та, что осталась от прежнего способа играть (она держала бы трек за ним)."""
    session = dj._session  # noqa: SLF001
    wanted = session.track_no + 1
    place = session.asked.ask()
    if place in ("now", "building"):
        dj.render.hurry(False, wanted)
    return place


def _back_to_set(dj: Any) -> Optional[Dict[str, Any]]:
    """Сет ждёт конца заказа: следующий его трек — сейчас. ``None`` — не ждёт или не вернулся (следующий трек не
    собрался): тогда о том, что играет."""
    back = dj.breaks.back_now()
    if back is None or not back.get("ok"):
        return None
    _log(dj).info("⏭️ [next] сет ждал конца заказа — возвращается")
    return {"ok": True, "heard": False, "place": "back", "track_id": back.get("track_id"), "message": NOW_TEXT}


def _log(dj: Any) -> Any:
    return dj.node.get_logger() if dj.node is not None else _LOG


__all__ = ["next_asked", "next_track"]
