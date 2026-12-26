"""Две стороны одного сета (rob_box_project#6949): живой код и готовые записи.

Сет — ``session.SetSession``: номера, переходы, темп. Откуда берётся следующий трек, решает его источник, и на ходу он
меняется («дальше вживую», «верни готовые», «чередуй»):

* :class:`LiveSide` — треки кодом: план, компоновка, дирижёр вариаций (``live_set``). Она же — весь синтез-сет;
* :class:`ReadySide` — записи кэша и генерации (``gen.gen_session.GenSet``);
* :class:`SetSides` — источник, у которого сторон две: чья очередь — ``live``, ``ready`` или через одну (``mix``).

Правила стыка сторон:

* трек, который играет или уже ждёт своей доли, доигрывает как есть;
* записи темпа на клоке не имеют: они ложатся на темп сета, а живой трек после записи входит в своём
  (``session.Seams.tempo``);
* нет записи к сроку — место занимает живой трек, а не второй проход играющего; запись встанет на следующее своё место;
* записи нужны не на все места — лишних не заказываем (``GenSet.expect``); взятая и не прозвучавшая возвращается.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Callable, Dict, List, Mapping, Optional, Sequence, Tuple

from rob_box_music import knowledge as kn
from rob_box_music.set_plan import SetPlan
from rob_box_music.source import SYNTH, engine_route

from .gen.gen_session import WAIT_MARGIN_S, GenSet, Patience
from .gen.provider import GEN_TIMEOUT_S
from .live_set import LiveConductor, live_theme_s
from .reasoner import SetPlanBox
from .score_library import seed_plan
from .session import NEARLY_LEAD_BEATS, SetSession, deck_program, plan_source
from .set_intro import opened
from .set_look import SetLook, asked_sound, look_plan

LIVE = kn.RENDER_LIVE
READY = kn.RENDER_READY
MIX = kn.RENDER_MIX
_OTHER = {LIVE: READY, READY: LIVE}
#: Движок живого кода (ключ ``knowledge.MUSIC_ENGINES``): заказу «вживую» его называет код.
LIVE_ENGINE = next(key for key in kn.MUSIC_ENGINES if engine_route(key) == SYNTH)


@dataclass(frozen=True)
class SetOrder:
    """Заказ сета (``dj_set``): по нему сет начат, по нему же собирается его вторая сторона. ``styles`` и ``minutes`` —
    подсказки модели; ``free`` — без платной генерации; ``theme_named`` — тему назвал человек (по ней в кэше ничего —
    заказ темы; иначе сначала кэш стиля, решение Шифу 29.10 «давай В»); ``look`` — образ диджея (``set_look``);
    ``mode`` — чем играть словами человека («» — не сказано)."""

    theme: str
    persona: Optional[str] = None
    style: str = kn.DEFAULT_STYLE
    window: Optional[str] = None
    tracks: Optional[int] = None
    heard_text: Optional[str] = None
    styles: Optional[Sequence[str]] = None
    minutes: Optional[int] = None
    free: bool = False
    theme_named: bool = True
    look: Optional[SetLook] = None
    mode: str = ""

    @property
    def genre(self) -> str:
        """Стиль для записей: окно стиля («гранж»), если такие записи бывают, иначе стиль сета."""
        return self.window if self.window in kn.GEN_STYLES else self.style  # type: ignore[return-value]

    @property
    def engine(self) -> str:
        return LIVE_ENGINE if self.mode == LIVE else ""


def live_plan(dj: Any, profile: Any, order: SetOrder, seed: int, tracks: int, set_id: str, log: Any) -> SetPlan:
    """План живых треков сета: материалы, темп и тональность темы (``score_library.seed_plan``) в образе диджея."""
    references = list(dj._melodies(profile.theme_hooks).values())  # noqa: SLF001 — мелодии темы у тула сета
    plan = seed_plan(dj._scores, profile, seed, tracks, set_id, dj._memory.peek(), log,  # noqa: SLF001
                     genre=order.window, references=references, ask=asked_sound(order.look))
    return look_plan(plan, order.look)


class LiveSide:
    """Живая сторона сета тула ``dj``: треки плана ``plan``, вариации на ходу, факты и реплики (``lines``). ``ahead`` —
    на сколько номер трека сессии больше номера в сете: мост, которым открыт сет из генерации, — не трек сета.
    ``look`` — образ, чья речь открывает сет; ``energy_wave`` — громкость по энергии плана (рядом с записями — нет)."""

    def __init__(self, dj: Any, plan: SetPlan, lines: Any, log: Any, *, look: Optional[SetLook] = None, ahead: int = 0,
                 energy_wave: bool = True) -> None:
        self.plan, self._ahead = plan, ahead
        materials = dj.plan_materials(plan, log)
        self.box = SetPlanBox(plan, dj._melodies, lines=lines, logger=log)  # noqa: SLF001
        self._tracks = plan_source(  # что человек поправил в сете, держится и в следующих треках
            self.box.current, dj._memory, materials, live_s=live_theme_s(dj.adapter),  # noqa: SLF001
            build=opened(dj.editor.recipes.build, look))
        #: Мелодии следующих треков — из той же очереди, что компоновка («дальше будет»).
        self.upcoming: Callable[[int, int], List[Optional[str]]] = self._tracks.upcoming  # type: ignore[attr-defined]
        self.conductor = LiveConductor(
            dj._owner, dj.adapter, dj.editor.recipes.variant,  # noqa: SLF001
            lambda track, deck: deck_program(track, deck, False, energy_wave=energy_wave), logger=log,
            publish=dj.publish_code, set_id=plan.set_id)
        self.source = self.conductor.source(self._track)
        self.started = self.conductor.started(self.box.on_started)

    def _track(self, no: int, deck: str) -> Any:
        return self.box.compose_mark(self._tracks(no - self._ahead, deck), no - self._ahead)


def seam_in_s(owner: Any) -> float:
    """Через сколько секунд играющий трек отдаст деку следующему (``nearly_finished`` ближайшего прохода); не играет
    ничего — срок генерации. У записи, которую заказали отдельно (``set_break``), темпа может не быть: доля —
    секунда."""
    now = owner.now_playing()
    where = owner.position(str(now.get("track_id") or ""))
    if where is None:
        return GEN_TIMEOUT_S
    beat, start, form = where
    passes = math.floor((beat - start + NEARLY_LEAD_BEATS) / form) + 1
    bpm = float(now.get("bpm") or kn.AUDIO_DEFAULT_BPM)
    return (start + passes * form - NEARLY_LEAD_BEATS - beat) * 60.0 / bpm


class TillTheSeam(Patience):
    """Запись, которую пишут, ждём, пока она успевает встать за играющим треком; место отдали живому — не ждём."""

    def __init__(self, seam_s: Callable[[], float], wanted: Callable[[], bool]) -> None:
        super().__init__()
        self._seam_s, self._wanted = seam_s, wanted

    def limit_s(self, bpm: int) -> float:
        return max(1.0, min(GEN_TIMEOUT_S, self._seam_s() - WAIT_MARGIN_S))

    def left(self, seconds: float) -> float:
        return seconds if self._wanted() else 0.0


class ReadySide:
    """Готовая сторона сета ``session``: записи ``gen``, разложенные на темп сета."""

    def __init__(self, gen: GenSet, session: SetSession) -> None:
        self.gen, self._session = gen, session
        self.started = gen.on_started

    @property
    def writing(self) -> bool:
        """Запись ещё пишется: на следующее место она успеет."""
        return bool(self.gen._inflight)  # noqa: SLF001 — состояние того же сета

    def track(self, no: int, deck: str, need: int) -> Any:
        """Запись треком ``no``; всего записей в сете, считая эту, будет ещё ``need``."""
        self.gen.bpm = self._session.bpm
        self.gen.expect(need)
        return self.gen.next_track(no, deck)


class SetSides:
    """Источник треков идущего сета с двух сторон (``session.TrackSource``): ``mode`` — чья очередь.

    ``born`` — сторона, которой сет начат; ``ready`` и ``live`` — стороны, что уже есть; ``build_live`` собирает живую,
    когда до неё дойдёт; ``ahead`` — мост в начале (:class:`LiveSide`); ``tell`` — сказать человеку фразу кода."""

    def __init__(self, session: SetSession, owner: Any, born: str, *, ready: Optional[ReadySide],
                 live: Optional[LiveSide], build_live: Callable[[], LiveSide], ahead: int,
                 tell: Callable[[str], Any], log: Any) -> None:
        self._session, self._owner, self._born, self._ahead = session, owner, born, ahead
        self.ready, self._live, self._build_live = ready, live, build_live
        self._tell, self._log = tell, log
        self.mode = born
        self._anchor: Tuple[int, str] = (0, born)  # (номер, сторона) трека, от которого идёт чередование
        self._made: Dict[str, Tuple[int, str]] = {}  # трек деки → (номер, сторона)
        self._told = False  # «записей нет» уже сказано

    # ── Чья очередь ───────────────────────────────────────────────────────────────────────────────────────────

    def side(self, no: int) -> str:
        """Сторона трека ``no``; чередование — через один от трека, который уже не сменить."""
        if self.mode != MIX:
            return self.mode
        fixed, side = self._anchor
        return side if (no - fixed) % 2 == 0 else _OTHER[side]

    def fixed(self) -> Tuple[int, str]:
        """``(номер, сторона)`` последнего трека, который уже не сменить: играет или ждёт своей доли. Сет уступил деку
        заказу (``set_break``) — тот, на котором его прервали. Сет только что заказан поверх другой музыки — ждёт доли его
        первый трек, а не следующий за ним."""
        now, current = self._owner.now_playing(), self._session._current or {}  # noqa: SLF001 — трек этого сета
        pending = now.get("pending") if self._session.active else None
        no = self._session.track_no + bool(current and now.get("playing") and pending)
        made = self._made.get(str(pending or current.get("track_id")))
        return no, made[1] if made else self._born if no > self._ahead else LIVE

    def turn(self, mode: str) -> None:
        """Сет дальше играет способом ``mode``; следующий трек, если ещё не ждёт своей доли, собирается заново."""
        self._anchor, self._told = self.fixed(), False
        self.mode = mode
        if self.ready is not None:  # собирается сейчас, если собирается, трек за играющим
            self.ready.gen.share(TillTheSeam(lambda: seam_in_s(self._owner),
                                             lambda: self.side(self._session.track_no + 1) == READY))
        self._session.replan()

    # ── Треки ─────────────────────────────────────────────────────────────────────────────────────────────────

    def next_track(self, no: int, deck: str) -> Any:
        """Трек ``no`` своей стороны; записи нет — живой."""
        track = self._record(no, deck) if self.side(no) == READY else None
        side = READY if track is not None else LIVE
        if track is None:
            track = self._live_side().source(no, deck)
            if self.ready is not None:
                self.ready.gen.give_back(no, deck)
        self._made[track.track_id] = (no, side)
        return track

    def _record(self, no: int, deck: str) -> Any:
        """Запись треком ``no``; ``None`` — её нет, или, пока её ждали, место отдали живому."""
        need = sum(self.side(at) == READY for at in range(no, self._session.tracks + 1))
        try:
            track = self.ready.track(no, deck, need) if self.ready is not None else None
        except Exception as exc:  # noqa: BLE001 — записей нет: сет играет дальше сам
            track = None
            self._missed(no, exc)
        return track if self.side(no) == READY else None

    def _missed(self, no: int, exc: Exception) -> None:
        """Записи треком ``no`` нет: в журнал — почему, человеку — один раз и только если их и не будет."""
        if self.side(no) != READY:
            return
        writing = self.ready is not None and self.ready.writing
        self._log.info(f"🎚️ [render] {self._session.set_id} трек {no}: записи нет ({exc}) — играю вживую"
                       f"{', она ещё пишется' if writing else ''}")
        if not writing and not self._told:
            self._told = True
            self._tell(kn.RENDER_PHRASES["no_ready"][self.mode])

    def _live_side(self) -> LiveSide:
        if self._live is None:
            self._live = self._build_live()
        return self._live

    def started(self, track_id: str) -> str:
        """Пометка строки ``started``; факты живого трека — в снимок: сет, начатый записями, назвал бы его записью."""
        no, side = self._made.get(track_id, (0, self._born))  # собран до переключения — стороной, что начала сет
        if side == READY:
            return f"side={side} {self.ready.started(track_id)}"  # type: ignore[union-attr]
        live = self._live_side()
        if no:
            self._owner.update_dj(track_id, self._facts(no - self._ahead, live.plan.style))
        return f"side={side} {live.started(track_id)}"

    def _facts(self, no: int, style: str) -> Mapping[str, Any]:
        """Факты живого трека ``no`` сета для «что играет»: источник, стиль и номер без моста."""
        tracks = self._session.tracks - self._ahead
        label = self._session.dj_fields(no).get("theme") or "диджей-сет"
        return {"source": "synth", "style": style, "track_no": no, "tracks": tracks,
                "title": f"{label} · трек {no} из {tracks}"}

    def upcoming(self, first_no: int, count: int) -> List[Optional[str]]:
        """Мелодии следующих треков — пока все они живые; какая встанет запись, заранее неизвестно."""
        return self._live.upcoming(first_no, count) if self.mode == LIVE and self._live is not None else []


__all__ = ["LIVE", "LIVE_ENGINE", "MIX", "READY", "LiveSide", "ReadySide", "SetOrder", "SetSides", "TillTheSeam",
           "live_plan", "seam_in_s"]
