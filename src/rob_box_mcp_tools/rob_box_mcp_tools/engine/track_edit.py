"""Правка ИГРАЮЩЕГО трека на ходу (#4029, ADR-0148): решение — ``rob_box_music.track_edit``, исполнение — здесь.

Свой синт-трек (``request_music`` intent=track и бит выступления — ``RequestMusicTool._stage_club``, трек синтез-сета —
``session.plan_source``) собирается по рецепту (``recipe.LiveRecipe``: план, номер трека плана, мелодии и материалы
темы, лид инструмента, дека). Правка пересобирает тот же трек с другим темпом, семьёй тембров, уровнем баса или без
убранного слоя («убери бас», «оставь одни барабаны», #6949) — форма та же — и адаптер деки (``RenardoAdapter.retune``)
ставит изменённые плееры в те же слоты на ближайшей границе такта: без остановки, без нового ``started`` и без
генерации, выступление поверх бита держит сетку. Живой трек (#6949) правится в той вариации, что звучит («развивай» —
в следующей), и живёт дальше: следующие вариации собираются по поправленному рецепту. В сете правка держится и в
следующих треках (``recipe.HandEdit``; ход со слоем — только в этом), а темп становится темпом сета
(``SetSession.retempo``). Настроение («помягче», #4173) сет меняет стилем (``knowledge.SET_VIBES``,
``engine_tools.restyle_set``). Готовая запись, пьеса и сет из записей по рецепту не пересобираются: их бас и тон
крутит эквалайзер мастер-шины (``record_eq``), темп и инструменты — честный отказ. Тишина — отказ кодом
(``knowledge.EDIT_REFUSALS``). Фраза исхода — из исхода (``track_edit.edit_text``).
"""

from __future__ import annotations

import logging
import threading
from contextlib import nullcontext
from dataclasses import replace
from typing import Any, Callable, ContextManager, Dict, Mapping, Optional, Sequence, Tuple

from rob_box_music import knowledge as kn
from rob_box_music.layers import LayerCut
from rob_box_music.model import Track
from rob_box_music.render.renardo import render
from rob_box_music.track_edit import (
    FILE,
    NONE,
    OTHER,
    PIECE,
    SET,
    SYNTH,
    EditPlan,
    EditTarget,
    edit_text,
    music_edits,
    plan_edit,
    with_entry,
)

from .live_code import bar_at
from .live_set import LiveConductor, Sounding, changed_players
from .record_eq import RecordEq
from .recipe import LiveRecipe, RecipeBook

_LOG = logging.getLogger(__name__)
#: Сколько ждать, пока правка встанет на такт: такт при 60 BPM — 4 с, плюс запас на доставку (как ``started``).
EDIT_WAIT_S = 6.0
#: Источник играющего (факт ``source`` снимка плеера) → вид для отказа правки.
_SOURCE_KIND = {"generated": FILE, "piece": PIECE, "melody": PIECE}
#: Что играет не по рецепту: правит эквалайзер (:class:`RecordEq`).
_RECORDED = (FILE, PIECE, SET, OTHER)
#: ``(событие «встала», срок) -> встала ли``: настоящий поток ждёт ``threading.Event``, тест крутит клок симулятора.
Wait = Callable[[threading.Event, float], bool]
#: ``стиль -> результат dj_set`` (``ok``, ``track_id``…): идущий сет продолжается в этом стиле
#: (``engine_tools.restyle_set``).
Restyle = Callable[[str], Mapping[str, Any]]
#: ``(id сета, темп)``: правка встала — сет играет дальше в этом темпе и собирает следующий трек заново
#: (``engine_tools.follow_edit``). Зовётся из потока клока, не под замком редактора.
Follow = Callable[[str, int], None]


def synth_title(label: str, bpm: float) -> str:
    """Название своего синт-трека в снимке плеера: тема и темп («клубный трек · 138 BPM»)."""
    return f"{label or 'клубный трек'} · {bpm:g} BPM"


def _target(snap: Mapping[str, Any], recipe: Optional[LiveRecipe], asked: Sequence[str]) -> EditTarget:
    """Что играет — по снимку владельца плеера (``PlayerOwner.now_playing``) и рецепту своего трека. Трек сета синтезом
    (#6949) правится, как свой трек; сет целиком — предмет правки настроения (``knowledge.SET_VIBES``, #4173: его
    меняет стиль) и правки без рецепта. Сет из записей — тоже: и синт-вступление в нём, рецепт которого есть."""
    if not snap.get("playing"):
        return EditTarget(NONE)
    recorded = recipe is None or snap.get("source") == "generated"
    if snap.get("enabled") and (recorded or set(asked) & set(kn.SET_VIBES)):
        return EditTarget(SET, style=str(snap.get("style") or ""))
    if recipe is not None:
        return EditTarget(
            SYNTH,
            float(recipe.plan.bpm),
            recipe.plan.style,
            recipe.plan.family,
            recipe.bass_db,
            bool(snap.get("backing")),
            recipe.roles,
            recipe.cut,
        )
    return EditTarget(_SOURCE_KIND.get(str(snap.get("source") or ""), OTHER))


def _where(target: EditTarget, snap: Mapping[str, Any]) -> str:
    """Где играет трек — для журнала."""
    return " (подложка)" if target.backing else " (сет)" if snap.get("enabled") else ""


def _still_cut(now: LayerCut, cut: LayerCut) -> bool:
    """Вырезка ``cut`` ещё держит трек: поверх неё убирали и возвращали слои, но не оставили одни другие."""
    return now.solo is not None and now.kept <= cut.solo <= now.solo | now.muted


def _back_already(plan: EditPlan) -> bool:
    """«Верни бас», а он и так на месте."""
    return any(kn.TRACK_EDITS[kind].move == "back" for kind in plan.limited)


def _outcome(plan: EditPlan, reason: str) -> str:
    """Исход правки для журнала; ``reason`` — почему не встала («» — встала)."""
    return (
        f"сделано={list(plan.applied)} предел={list(plan.limited)} дальше={list(plan.kept)} "
        f"нет в треке={list(plan.missing)} отказ={plan.refused or reason or '—'} слои={plan.cut.describe() or 'все'}"
    )


class TrackEditor:
    """Правка играющего своего синт-трека — заказа, подложки и сета (#6949) — по его рецепту."""

    def __init__(
        self,
        owner: Any,
        adapter: Any = None,
        log: Callable[[], Any] = lambda: _LOG,
        wait: Wait = lambda done, seconds: done.wait(seconds),
        wait_s: float = EDIT_WAIT_S,
        restyle: Optional[Restyle] = None,
        follow: Optional[Follow] = None,
    ) -> None:
        self._owner = owner
        #: Рецепты собранных треков: по ним — вариации живого трека и правки.
        self.recipes = RecipeBook()
        #: Смена настроения идущего сета (``engine_tools.restyle_set``, #4173); нет — правка сета честно не встаёт.
        self.restyle = restyle
        self._follow = follow
        #: Клок и деки Renardo (``RenardoAdapter``): ставит ``mcp_server``; нет — правка звука честно недоступна.
        self.adapter = adapter
        #: Дирижёр вариаций живого трека (#6949): какая звучит; ставит ``LiveOrder`` или сет. Нет — трек без смен.
        self.live: Optional[LiveConductor] = None
        #: Ручки низа и верха под записью (#6949): ставит ``mcp_server``; нет — запись честно не правится.
        self.eq: Optional[RecordEq] = None
        self._log = log
        self._wait = wait
        self._wait_s = wait_s
        self._turn = threading.Lock()  # правки — по одной: вторая правит то, что поставила первая

    def edit(self, kinds: Sequence[str], heard_text: Optional[str] = None) -> Dict[str, Any]:
        """Правка играющего: виды — из слов человека про играющую музыку (``heard_text``, ``track_edit.music_edits``
        — то же чтение, что решило путь хода), а без них — из узкого слота LLM (``kinds``). Итог — данные результата
        тула с фразой исхода ``message``."""
        named = music_edits(heard_text or "")
        asked = named or tuple(kinds)
        with self._turn:
            snap = self._owner.now_playing()
            track_id = str(snap.get("track_id") or "")
            recipe = self.recipes.get(track_id)
            target = _target(snap, recipe, asked)
            plan = plan_edit(asked, target)
            turned = self._turn_eq(asked, plan, track_id, snap)
            if turned is not None:
                return turned
            reason = ""
            if plan.changes_sound and recipe is not None:
                with self._sounding(track_id) as sounding:
                    plan, reason = self._apply(track_id, recipe, plan, sounding)
            elif plan.restyle:
                plan, track_id = self._restyle(plan, track_id)
            elif recipe is not None and _back_already(plan):
                plan = self._entry(track_id, recipe, plan, recipe.model())  # слой на месте, но по форме может молчать
        self._log().info(
            f"🎚️ [edit] {'слова' if named else 'слот'} {list(asked)} играет={target.kind}{_where(target, snap)} "
            f"track_id={track_id or '—'} → {_outcome(plan, reason)}"
        )
        return self._result(plan, target, track_id, reason)

    def _turn_eq(self, asked: Sequence[str], plan: EditPlan, track_id: str,
                 snap: Mapping[str, Any]) -> Optional[Dict[str, Any]]:
        """Правка записи, пьесы и сета из записей, от которой ``plan`` отказался: ручки мастер-шины, у сета — на все его
        следующие треки. ``None`` — играет не запись или ручек нет."""
        if plan.refused not in _RECORDED or self.eq is None:
            return None
        done = self.eq.edit(asked, track_id, str(snap.get("set_id") or ""))
        self._log().info(f"🎚️ [edit] {list(asked)} играет=запись track_id={track_id or '—'} → ручки={done.get('eq')} "
                         f"сделано={done['changes']} предел={done['limited']} не умеет={done['missing']} "
                         f"отказ={done.get('reason') or '—'}")
        return done

    def release(self, track_id: str, cut: LayerCut) -> str:
        """Вырезка вступления ``cut`` снята: играющий трек с ближайшего такта звучит целиком (``set_intro``). «» —
        звучит, иначе причина, почему нет. Что человек за это время убрал — убрано и дальше, «оставь одни барабаны»
        — его ход целиком: снимать уже нечего."""
        with self._turn:
            recipe = self.recipes.get(track_id)
            if recipe is None:
                return "no_recipe"
            if not _still_cut(recipe.cut, cut):
                return ""
            kind = kn.LAYER_ALL_BACK.kind
            plan = EditPlan(
                kinds=(kind,),
                bpm=recipe.plan.bpm,
                timbre=recipe.plan.family,
                bass_db=recipe.bass_db,
                applied=(kind,),
                cut=LayerCut(muted=recipe.cut.muted),
            )
            with self._sounding(track_id) as sounding:
                return self._apply(track_id, replace(recipe, opens=False), plan, sounding)[1]

    def _entry(self, track_id: str, recipe: LiveRecipe, plan: EditPlan, track: Track,
               beat: Optional[float] = None) -> EditPlan:
        """Исход с тактом, на котором вернувшийся слой вступит (``track_edit.with_entry``): по форме он может ещё
        молчать. ``beat`` — доля клока, с которой слышна правка (``None`` — сейчас)."""
        where = self._owner.position(track_id)
        if where is None:
            return plan
        bar = bar_at(track, where[0] if beat is None else beat, where[1])
        return with_entry(plan, recipe.cut, track, bar, loops=not recipe.in_set)

    def _sounding(self, track_id: str) -> ContextManager[Optional[Sounding]]:
        """Что звучит у живого трека, и ни одной смены вариации, пока правка не встанет (``LiveConductor.hold``);
        ``None`` — звучит трек, как заказан."""
        return self.live.hold(track_id) if self.live is not None else nullcontext()

    def _restyle(self, plan: EditPlan, track_id: str) -> Tuple[EditPlan, str]:
        """Сет продолжается в стиле ``plan.restyle`` (#4173: «помягче» под сетом меняет его настроение, а не отказ и не
        новый трек): ``(исход, играющий трек)``. Платной генерации смена не заказывает (``engine_tools.restyle_set``:
        кэш или синтез); фраза исхода — одна, из ``SET_VIBES``, фраза запуска нового сета к ней не добавляется. Не
        заиграл — честный отказ ``set_vibe_failed`` (новый сет мог снять идущий: «играет как было» не говорим)."""
        result: Mapping[str, Any] = {"ok": False, "reason": "unavailable"}
        if self.restyle is not None:
            try:
                result = self.restyle(plan.restyle)
            except Exception as exc:  # noqa: BLE001 — отказ громкий, фраза исхода — из исхода
                self._log().warning(f"⚠️ [edit] смена стиля сета упала: {type(exc).__name__}: {exc}")
                result = {"ok": False, "reason": "error"}
        self._log().info(
            f"🎚️ [edit] сет → стиль {plan.restyle}: {'заиграл' if result.get('ok') else 'не заиграл'} "
            f"track_id={result.get('track_id') or '—'} reason={result.get('reason') or '—'}"
        )
        if result.get("ok"):
            return plan, str(result.get("track_id") or track_id)
        return replace(plan, applied=(), restyle="", refused="set_vibe_failed"), track_id

    def _apply(
        self, track_id: str, recipe: LiveRecipe, plan: EditPlan, sounding: Optional[Sounding]
    ) -> Tuple[EditPlan, str]:
        """Пересобрать трек с правкой и поставить его на такт; ``(исход, причина сбоя или «»)``. ``sounding`` — что
        звучит у живого трека (#6949): правится эта вариация, а не заказанный трек; «развивай» — следующая за ней. Ни
        одна строка программы не изменилась (бас на потолке) — правка не меняет звук: предел, деку не трогаем."""
        variation, lines = sounding or (0, recipe.code.splitlines())
        variation += int(plan.varies)
        edited = recipe.edited(plan)
        try:
            model = edited.model(variation)
            program = render(model, recipe.deck)
        except Exception as exc:  # noqa: BLE001 — отказ громкий, трек играет как было
            self._log().warning(f"⚠️ [edit] пересборка {track_id} упала: {type(exc).__name__}: {exc}")
            return plan, "compose_error"
        tempo = float(plan.bpm) if plan.bpm != recipe.plan.bpm else None
        change = changed_players(lines, program)
        if tempo is None and not change.code:
            return plan.limit_all(), ""
        problem = self.adapter.check(program) if self.adapter is not None else ("unavailable", "нет деки Renardo")
        if problem is not None:
            self._log().warning(f"⚠️ [music] edit track_id={track_id} отказ {problem[0]}: {problem[1]}")
            return plan, str(problem[0])

        def landed(info: Mapping[str, Any]) -> None:
            """Поток клока: рецепт — раньше дирижёра и сета, следующая вариация и следующий трек — уже по нему."""
            carried = self.recipes.landed(track_id, recipe, plan, edited.built(model, program.code))
            if sounding is not None and self.live is not None:
                self.live.edited(track_id, variation, (model, change), info)
            if carried and self._follow is not None:
                self._follow(recipe.plan.set_id, int(plan.bpm))

        done = self._retune(track_id, change, tempo, landed)
        if not done.get("ok"):
            return plan, str(done.get("reason") or "not_applied")
        facts: Dict[str, Any] = {"bpm": int(plan.bpm)}
        if not recipe.in_set:  # трек сета называет сет: «тема · трек 2 из 5» — без темпа
            facts["title"] = synth_title(str(recipe.label), plan.bpm)
        self._owner.update_dj(track_id, facts, set_only=False)
        return self._entry(track_id, recipe, plan, model, float(done["at_beat"])), ""

    def _retune(
        self, track_id: str, change: Any, tempo: Optional[float], landed: Callable[[Mapping[str, Any]], None]
    ) -> Mapping[str, Any]:
        """Изменённые плееры правки ``change`` — в слоты играющей деки на ближайшей границе такта формы
        (``RenardoAdapter.retune``), с ними темп ``tempo`` (``None`` — тот же); ждём, пока встанет, — ``landed`` из
        потока клока. ``track_id``, доля старта и форма — прежние: ``started`` не публикуется, выступление поверх трека
        держит сетку, у подложки и сета — свои концы. Встала — ``ok`` и ``at_beat``; иначе ``reason`` (звук не
        тронут)."""
        where = self._owner.position(track_id)
        if where is None:
            return {"ok": False, "reason": "not_playing"}
        done, late = threading.Event(), threading.Event()
        outcome: Dict[str, Any] = {}

        def on_done(info: Dict[str, Any]) -> None:
            outcome.update(info)
            if info.get("ok"):
                landed(info)
            done.set()

        def wanted() -> bool:  # срок вышел — человеку сказано «не вышло»: позже правка не встаёт
            return not late.is_set() and self._owner.position(track_id) is not None

        at = self.adapter.retune(change, where[1], tempo, wanted, on_done)
        self._log().info(f"🎚️ [music] edit track_id={track_id} at_beat={at:g} bpm→{tempo or 'тот же'} — ждём такта")
        if not self._wait(done, self._wait_s) or not outcome.get("ok"):
            late.set()
            self._log().warning(f"⚠️ [music] edit track_id={track_id} не встала: {outcome or 'нет такта в срок'}")
            return {"ok": False, "reason": outcome.get("reason")}
        self._log().info(
            f"🎚️ [music] edit applied track_id={track_id} at_beat={outcome.get('at_beat'):g} "
            f"bpm={outcome.get('bpm'):g}"
        )
        return outcome

    @staticmethod
    def _result(plan: EditPlan, target: EditTarget, track_id: str, reason: str) -> Dict[str, Any]:
        """Данные результата тула: что сделано, предел, отказ и фраза исхода. Успех — что-то сделано (или «играю
        дальше»); иначе отказ с причиной, звук не тронут."""
        if reason:
            return {
                "ok": False,
                "reason": f"edit_{reason}",
                "track_id": track_id,
                "backing": target.backing,
                "message": edit_text(EditPlan(plan.kinds, refused="failed")),
            }
        data: Dict[str, Any] = {
            "ok": bool(plan.applied or plan.limited or plan.kept),
            "track_id": track_id,
            "changes": list(plan.applied),
            "limited": list(plan.limited),
            "kept": list(plan.kept),
            "missing": list(plan.missing),
            "backing": target.backing,
            "message": edit_text(plan),
            # правка встала на такте целиком (без предела и отказа, слой звучит уже сейчас), и сказать больше нечего:
            # исход слышен сам - бит выступления это или трек, который человек поставил, а рэп читают поверх. Молчит ли
            # фраза, решает диалог по ходу выступления (``knowledge.QUIET_IN_PERFORMANCE_KEYS``); вне выступления она
            # говорится
            "heard": bool(plan.applied) and not (plan.limited or plan.refused or plan.missing) and plan.enters == 0,
        }
        if target.kind == SYNTH:
            data["bpm"] = int(plan.bpm)
        if plan.restyle:  # сет продолжился в этом стиле (#4173)
            data["set_style"] = plan.restyle
        if plan.refused:
            data["refused"] = plan.refused
        if not data["ok"]:
            data["reason"] = f"edit_{plan.refused or 'none'}"
        return data


__all__ = ["EDIT_WAIT_S", "Follow", "Restyle", "TrackEditor", "synth_title"]
