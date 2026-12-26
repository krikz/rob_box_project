"""Чем робот играет — словами человека (rob_box_project#6949, решение Шифу 24.12): живым кодом, готовыми записями или
вперемешку. Способ в словах читает ядро (``rob_box_music.render_mode``), здесь он исполняется.

* **На вечер** (:class:`evening.Evening`) — «сегодня всё играем вживую»: новые сеты и отдельные заказы играет живой
  код, песни поёт сам робот, пока не скажут «верни готовые». Способ, названный в самом заказе, важнее.
* **У идущего сета** — «дальше вживую», «верни готовые», «чередуй»: со следующего трека другая сторона
  (:class:`set_sides.SetSides`); тема, номер и остаток сета те же.
* **В заказе сета** — «поставь сет про космос, чередуй живые и готовые»: способ отдельно, тема отдельно.

Слово о способе — не заказ: «сыграй вживую» под сетом переключает сет, а не ставит вместо него один трек.
Что сказать человеку, решает исход (``knowledge.RENDER_PHRASES``).
"""

from __future__ import annotations

import logging
from dataclasses import dataclass, replace
from typing import Any, Callable, Dict, NamedTuple, Optional

from rob_box_music import knowledge as kn
from rob_box_music.render_mode import RenderAsk, blank_render, render_ask
from rob_box_music.source import SourceAsk, source_ask, synth_key
from rob_box_music.track_edit import music_edits

from .evening import Evening
from .set_look import set_profile
from .set_sides import LIVE, LIVE_ENGINE, MIX, READY, LiveSide, ReadySide, SetOrder, SetSides, live_plan
from .theme_grounding import continued

_LOG = logging.getLogger(__name__)


class Way(NamedTuple):
    """Чем играть заказанный сет: ``mode`` («» — как обычно: готовое, чего нет — генерация и синтез); ``heard`` и
    ``theme`` — реплика и тема от модели без слов о способе: они не тема."""

    mode: str
    heard: Optional[str]
    theme: Optional[str]


@dataclass
class _Going:
    """Идущий сет: заказ, сторона, которой он начат (``born``), и что человек сказал о нём (``asked``)."""

    order: SetOrder
    session: Any
    born: str
    side: Any  # ``LiveSide`` или ``GenSet``
    asked: str
    sides: Optional[SetSides] = None

    @property
    def mode(self) -> str:
        return self.born if self.sides is None else self.sides.mode

    @property
    def records(self) -> Any:
        """Записи сета (``GenSet``): весь он из них или его готовая сторона; нет — ``None``."""
        if self.born == READY:
            return self.side
        ready = self.sides.ready if self.sides is not None else None
        return ready.gen if ready is not None else None


class RenderSwitch:
    """Способ играть у диджея ``dj`` (``engine_tools.DjSetTool``): на вечер и у идущего сета. ``records`` — чем закрыть
    треки сета готовым: ``(заказ, сколько треков) -> SetRoutes`` или ``None``, если нечем (``engine_tools``)."""

    def __init__(self, dj: Any, records: Callable[[SetOrder, int], Any]) -> None:
        self._dj, self._records = dj, records
        self.evening = Evening(lambda: dj._owner.publish_state())  # noqa: SLF001 — о вечере знает и диалог
        self._last: Optional[_Going] = None

    # ── Отдельный заказ ───────────────────────────────────────────────────────────────────────────────────────

    def for_order(self, ask: SourceAsk, heard_text: Optional[str], text: Optional[str]) -> SourceAsk:
        """Отдельный заказ (реплика ``heard_text``; нет её — слова заказа ``text``) в вечер «всё вживую» играет живой
        код — если человек не назвал другого пути: «сгенерируй», «спой», готовый трек. Называет его человек, а не тул:
        на «поставь трек про море» модель звала ``generate_music``, и шла платная генерация (живой прогон 26.12)."""
        if self.evening.mode != LIVE or ask.engine:
            return ask
        heard = source_ask(heard_text) if heard_text else ask
        if heard.generated or heard.vocal or heard.robot_voice:
            return ask
        said = render_ask(heard_text or text or "")
        if said is not None and said.mode == READY:
            return ask
        return replace(ask, generated=False, vocal=False, robot_voice=False, engine=LIVE_ENGINE)

    # ── Заказ сета ────────────────────────────────────────────────────────────────────────────────────────────

    def of_set(self, heard_text: Optional[str], theme: Optional[str]) -> Way:
        """Чем играть сет, который заказали репликой ``heard_text`` (``theme`` — тема от модели): способ из неё, иначе
        названный на вечер, а у продолжения прошлого сета — его (:meth:`_same`). «Сгенерируй сет» называет путь сам."""
        ask = source_ask(heard_text or "")
        if ask.generated:
            return Way(LIVE if ask.engine else "", heard_text, theme)
        said = render_ask(heard_text or "")
        if said is None:
            return Way(self.evening.mode or self._same(heard_text), heard_text, theme)
        if said.wide:
            self.evening.turn(said.mode)
        return Way(said.mode, blank_render(heard_text or ""), theme and blank_render(theme).strip(" ,"))

    def _same(self, heard_text: Optional[str]) -> str:
        """Чем просили играть прошлый сет, если реплика его продолжает («продолжай сет», «переходим на рок, тема та
        же»): тема, темп и образ у продолжения прежние — и способ тоже. Начат он «на синтезаторе», а после стопа
        «продолжай сет» заказывал генерацию (живой прогон 26.12, #6949). «» — не продолжение."""
        going = self._last
        if going is None or continued(heard_text, self._dj._last_dj) is None:  # noqa: SLF001
            return ""
        return going.asked

    def begin(self, order: SetOrder, session: Any, born: str, side: Any) -> None:
        """Сет по заказу ``order`` заиграл стороной ``born``: ``side`` — ``LiveSide`` или ``GenSet``."""
        self._last = _Going(order, session, born, side, order.mode)

    def opening(self, order: SetOrder, result: Dict[str, Any]) -> Dict[str, Any]:
        """Исход старта сета; заказан вперемешку — второй трек уже другой стороны, и фраза запуска об этом говорит.
        Звать под замком тула сета."""
        going = self._going()
        if order.mode != MIX or not result.get("ok") or going is None:
            return result
        place = self._turn(going, MIX)
        phrase = {"set": "start", "queued": "start", "no_ready": "no_ready"}.get(place)
        if phrase is None or (phrase == "no_ready" and result.get("source_note")):  # почему не вышло, уже сказано
            return result
        note = (result.get("source_note"), kn.RENDER_PHRASES[phrase][MIX])
        return {**result, "source_note": " ".join(part for part in note if part)}

    # ── Идущий сет ────────────────────────────────────────────────────────────────────────────────────────────

    def _going(self) -> Optional[_Going]:
        """Сет, который идёт или ждёт конца отдельного заказа (``set_break``)."""
        going, dj = self._last, self._dj
        session = dj._session if dj.running else dj.breaks.session  # noqa: SLF001
        return going if going is not None and going.session is session else None

    def hurry(self, now: bool = True, track_no: int = 0) -> None:
        """Запись, которую ещё пишут, не ждать (``gen_session.Haste``): сет вернулся после заказа, на деке тишина
        (``now``) или человек просит трек ``track_no`` сейчас (:mod:`next_track`)."""
        records = self._last.records if self._last is not None else None
        if records is not None:
            records.hurry(now, track_no)

    @property
    def asked(self) -> str:
        """Чем играть идущий сет словами человека; «» — не говорил (смена настроения сета его не забывает)."""
        going = self._going()
        return going.asked if going is not None else ""

    def hear(self, heard_text: Optional[str]) -> Optional[Dict[str, Any]]:
        """Реплика о способе играть исполнена: данные результата с фразой; ``None`` — она не о нём (без сета и не
        надолго — «играй вживую» — это заказ)."""
        ask = render_ask(heard_text or "")
        if ask is None:
            return None
        with self._dj._lock:  # noqa: SLF001 — один сет за раз, как у ``dj_set``
            going = self._going()
            if going is None and not ask.lasting:
                return None
            place = self._place(ask, self._turn(going, ask.mode) if going is not None else "")
        message = kn.RENDER_PHRASES[place][ask.mode]
        self._log().info(f"🎚️ [render] {ask.mode}: {place}; вечер={self.evening.mode or '—'}")
        return {"ok": True, "heard": False, "message": message, "render": ask.mode, "place": place}

    def _place(self, ask: RenderAsk, turned: str) -> str:
        """Ключ фразы: что сменилось — сет (``turned``; «» — следующего трека в нём нет), вечер или и то и другое. Слово
        «дальше готовые» отменяет вечер вживую: иначе следующий заказ играл бы не то, что просили."""
        evening = not turned or ask.wide or (ask.lasting and bool(self.evening.mode))
        changed = evening and self.evening.turn(ask.mode)
        if not turned:
            return "all" if changed else "same"
        return "both" if changed and turned != "no_ready" else turned

    def instead_of_order(self, words: Optional[str]) -> Optional[Dict[str, Any]]:
        """«Сыграй вживую», «поставь готовый трек» под сетом — не заказ, а чем играть сет дальше: отдельный трек снял
        бы его. Сета нет или в реплике есть что-то ещё — ``None``."""
        ask = render_ask(words or "")
        if ask is None or not ask.alone or self._going() is None:
            return None
        turned = self.hear(words)
        return None if turned is None else {**turned, "source_message": turned["message"]}

    def _turn(self, going: _Going, mode: str) -> str:
        """Идущий сет дальше играет способом ``mode``: ``set``, ``queued`` (следующий трек уже ждёт своей доли),
        ``same``, ``no_ready``; «» — следующего трека в сете нет."""
        sides = going.sides or split(self._dj, going, self._log())
        if sides.fixed()[0] >= going.session.tracks:
            return ""
        if going.mode == mode:
            going.asked = mode
            return "same"
        if mode != LIVE and sides.ready is None:
            plan = self._records(going.order, going.session.tracks - sides.fixed()[0])
            if plan is None:
                return "no_ready"
            sides.ready = ready_side(self._dj, going, plan)
        pending = bool(self._dj._owner.now_playing().get("pending"))  # noqa: SLF001
        going.asked = mode
        if going.sides is None:
            going.sides = sides
            going.session.change_source(sides.next_track, sides.started)
            self._dj._facts.forecast = sides.upcoming  # noqa: SLF001 — «дальше будет» в снимке
        self._dj.breaks.anew()  # до сборки: сет может ждать конца заказа
        sides.turn(mode)
        return "queued" if pending else "set"

    def _log(self) -> Any:
        node = self._dj.node
        return node.get_logger() if node is not None else _LOG


# ── Стороны сета ──────────────────────────────────────────────────────────────────────────────────────────────


def split(dj: Any, going: _Going, log: Any) -> SetSides:
    """Две стороны сета, который пока играет одна; живую соберут, когда до неё дойдёт."""
    recorded = going.born == READY
    ahead = int(recorded and going.side.bridged)
    return SetSides(
        going.session, dj._owner, going.born,  # noqa: SLF001
        ready=ReadySide(going.side, going.session) if recorded else None, live=None if recorded else going.side,
        build_live=lambda: live_side(dj, going, ahead, log), ahead=ahead,
        tell=dj._speak or (lambda _text: None), log=log)  # noqa: SLF001


def live_side(dj: Any, going: _Going, ahead: int, log: Any) -> LiveSide:
    """Живая сторона сета из записей: тема та же, мелодии — кодом, без вопроса модели (сборка в фоне, но сет ждать не
    станет). Играет мост — темп его: с живым треком они сводятся."""
    order, session = going.order, going.session
    style = synth_key(going.side.genre)
    order = replace(order, window=order.window if style == order.style else None)
    seed = dj._seed()  # noqa: SLF001 — как у сета
    profile = set_profile(dj, order.theme, style, seed, order.look, dj.quick_find)
    plan = live_plan(dj, profile, order, seed, session.tracks - ahead, session.set_id, log)
    plan = plan if session.own_tempo else plan.at_tempo(session.bpm)
    side = LiveSide(dj, plan, dj._facts, log, ahead=ahead, energy_wave=False)  # noqa: SLF001
    dj.editor.live = side.conductor
    return side


def ready_side(dj: Any, going: _Going, plan: Any) -> ReadySide:
    """Готовая сторона живого сета: записи плана ``plan`` (``gen.gen_session.SetRoutes``) в темпе сета."""
    session, order = going.session, going.order
    gen = dj.gen_sets.records(
        plan, session.set_id, session.bpm, theme=order.theme, look=order.look,
        speak=dj._speak, lines=dj._facts, publish=dj._owner.update_dj)  # noqa: SLF001
    gen.talk.slots = session.tracks  # «трек 3 из 5» — о сете, а не о записях в нём
    return ReadySide(gen, session)


def edit_or_switch(req: Any, slot: Any, heard_text: Optional[str]) -> Dict[str, Any]:
    """Тул ``edit_music``: правка играющего, чем играть дальше или и то и другое («добавь баса и дальше вживую»).
    ``req`` — ``RequestMusicTool``: у него редактор и способ играть; ``slot`` — вид правки от модели, если слова её не
    назвали: слова о способе — не правка."""
    turned = req.render.hear(heard_text)
    if turned is None:
        return req.editor.edit(slot, heard_text)
    rest = blank_render(heard_text or "")
    if not music_edits(rest):
        return turned
    edited = req.editor.edit((), rest)
    return {**edited, **turned, "message": f"{edited['message']} {turned['message']}"}


__all__ = ["RenderSwitch", "Way", "edit_or_switch", "live_side", "ready_side", "split"]
