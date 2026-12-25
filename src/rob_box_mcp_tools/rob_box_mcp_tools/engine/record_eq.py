"""Эквалайзер под готовой записью и пьесой: «добавь баса», «потемнее», «убери бас» (rob_box_project#6949).

Живой трек правка пересобирает (``track_edit``), а запись — звук, который уже есть. Диджей в этом месте крутит ручки
пульта: ``low`` и ``high`` мастер-шины (``custom_synthdefs/masterfilter.scd``) — полки низа и верха. Песня та же, вход
правки — сразу, темп и инструменты записи не меняются: об этом говорим честно и предлагаем то, что можем.

* Ручки — у того, что играет: отдельного трека или всего сета; следующий трек сета начинает с ними же, чужой — с
  ровными (:meth:`RecordEq.of`, ставит ``RenardoAdapter`` на доле старта).
* «Добавил баса» — только когда сервер подтвердил ручку (``RenardoRuntime.turn_master``).
"""

from __future__ import annotations

import threading
from collections import OrderedDict
from dataclasses import replace
from typing import Any, Callable, Dict, List, Mapping, NamedTuple, Sequence, Tuple

from rob_box_music import knowledge as kn
from rob_box_music.track_edit import EditPlan, edit_text

#: Ровные ручки: с них начинает каждый трек, у которого их не крутили.
FLAT: Mapping[str, float] = {"low": 0.0, "high": 0.0}
#: Сколько последних треков и сетов помнят свои ручки.
KEPT = 8
#: Низ до упора вниз, дБ: «убери бас».
KILL_DB = -24.0


class Turn(NamedTuple):
    """Поворот ручек правкой, дБ: ``by`` — на сколько, ``to`` — до какого места."""

    by: Mapping[str, float] = {}
    to: Mapping[str, float] = {}


#: Вид правки (``knowledge.TRACK_EDITS``) → что сделать с ручками. Чего здесь нет — запись не умеет.
TURNS: Mapping[str, Turn] = {
    "more_bass": Turn(by={"low": 4.0}),
    "less_bass": Turn(by={"low": -4.0}),
    "no_bass": Turn(to={"low": KILL_DB}),
    "bass_back": Turn(to={"low": 0.0}),
    "darker": Turn(by={"high": -5.0}),
    "brighter": Turn(by={"high": 4.0}),
    "softer": Turn(by={"low": -1.0, "high": -4.0}),
    "heavier": Turn(by={"low": 4.0, "high": 2.0}),
    "all_back": Turn(to=FLAT),
}
#: Докуда ручка идёт шагами, дБ: дальше запись уже не темнее, а глуше.
RANGE: Mapping[str, Tuple[float, float]] = {"low": (-12.0, 8.0), "high": (-12.0, 8.0)}

#: «Играй дальше в том же духе»: запись и так играет.
GOES_ON = "develop"

BEYOND_TEXT = "Это готовая запись: темп и инструменты в ней не меняю."
UNKNOWN_TEXT = "Не понял, что поменять."
CAN_TEXT = "Могу прибавить или убавить бас, сделать звук темнее или светлее."
#: В сете: живой трек правится целиком.
LIVE_TEXT = "Живой трек — могу: скажи «дальше вживую»."

#: ``ручки -> исход`` (``master_gain.GainOutcome``): поставить и спросить сервер, что он держит.
TurnMaster = Callable[[Mapping[str, float]], Any]


def turned(knobs: Mapping[str, float], turn: Turn) -> Dict[str, float]:
    """Ручки после поворота ``turn``; шагами — в пределах :data:`RANGE` (из-за упора «убери бас» шаг возвращает в
    них же)."""
    out = {**FLAT, **knobs, **turn.to}
    for name, step in turn.by.items():
        low, high = RANGE[name]
        out[name] = min(high, max(low, out[name] + step))
    return out


def plan(kinds: Sequence[str], knobs: Mapping[str, float]) -> Tuple[EditPlan, Dict[str, float]]:
    """``(исход правки ``kinds``, ручки после неё)``; ``missing`` исхода — чего запись не умеет."""
    now: Dict[str, float] = {**FLAT, **knobs}
    applied: List[str] = []
    limited: List[str] = []
    for kind in (kind for kind in kinds if kind in TURNS):
        after = turned(now, TURNS[kind])
        (applied if after != now else limited).append(kind)
        now = after
    kept = tuple(kind for kind in kinds if kind == GOES_ON)
    beyond = tuple(kind for kind in kinds if kind not in TURNS and kind != GOES_ON)
    return EditPlan(tuple(kinds), applied=tuple(applied), limited=tuple(limited), kept=kept, missing=beyond), now


def text(made: EditPlan, in_set: bool) -> str:
    """Фраза исхода: сделанное и предел — словами правок трека; чего запись не умеет — честно и с предложением."""
    said = [edit_text(replace(made, missing=()))]
    if made.missing:
        said += [BEYOND_TEXT, LIVE_TEXT if in_set else ""]
    elif not made.kinds:
        said.append(UNKNOWN_TEXT)
    if not (made.applied or made.limited or made.kept):
        said.append(CAN_TEXT)
    return " ".join(part for part in said if part)


class RecordEq:
    """Ручки того, что играет не по рецепту: записи, пьесы, сета из записей. ``turn_master`` ставит их на мастер-шину
    и возвращает исход."""

    def __init__(self, turn_master: TurnMaster) -> None:
        self._turn_master = turn_master
        self._lock = threading.Lock()
        self._kept: "OrderedDict[str, Dict[str, float]]" = OrderedDict()  # трек или сет → ручки

    def of(self, track_id: str) -> Dict[str, float]:
        """Ручки трека ``track_id``: свои или его сета (``<сет>:<номер>:<дека>``); не крутили — пусто."""
        with self._lock:
            return dict(self._kept.get(track_id) or self._kept.get(track_id.split(":", 1)[0]) or {})

    def edit(self, kinds: Sequence[str], track_id: str, set_id: str = "") -> Dict[str, Any]:
        """Правка играющей записи ``track_id`` (в сете ``set_id`` — и следующих его треков): данные результата тула с
        фразой ``message``, как у правки живого трека."""
        kinds = tuple(kind for kind in dict.fromkeys(kinds) if kind in kn.TRACK_EDITS)
        made, knobs = plan(kinds, self.of(track_id))
        data = {"track_id": track_id, "backing": False, "changes": list(made.applied),
                "limited": list(made.limited), "kept": list(made.kept), "missing": list(made.missing),
                "message": text(made, bool(set_id))}
        if made.applied:
            done = self._turn_master(knobs)
            if not done.applied:
                return {**data, "ok": False, "changes": [], "reason": f"edit_{done.reason or done.status}",
                        "message": edit_text(EditPlan(kinds, refused="failed"))}
            self._keep(set_id or track_id, knobs)
        ok = bool(made.applied or made.limited or made.kept)
        heard = bool(made.applied) and not (made.limited or made.missing)
        return {**data, "ok": ok, "heard": heard, "eq": knobs, **({} if ok else {"reason": "edit_file"})}

    def _keep(self, key: str, knobs: Dict[str, float]) -> None:
        with self._lock:
            self._kept[key] = dict(knobs)
            self._kept.move_to_end(key)
            while len(self._kept) > KEPT:
                self._kept.popitem(last=False)


__all__ = ["BEYOND_TEXT", "CAN_TEXT", "FLAT", "LIVE_TEXT", "RANGE", "RecordEq", "TURNS", "Turn", "UNKNOWN_TEXT",
           "plan", "text", "turned"]
