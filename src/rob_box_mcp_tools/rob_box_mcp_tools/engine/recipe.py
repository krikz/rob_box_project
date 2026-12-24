"""Рецепт своего синт-трека (rob_box_project#4029, #6949): из чего он собран и что в нём поправил человек.

:class:`LiveRecipe` — всё, по чему ``arrange.compose`` собирает трек деки: план, номер трека плана, мелодии и материалы
темы, лид инструмента, дека, история сета, длина живой формы; поверх — сдвиг баса и какие слои слышно («убери бас»,
``layers.LayerCut``). Одна сборка на заказ, правку и вариации живого трека.

:class:`HandEdit` — правка человека («ускорь», «помрачнее», «добавь баса») отдельно от плана: сет ведёт её и в
следующие треки, а план сета между ними может смениться (поправка LLM, ``reasoner.SetPlanBox``). Ход со слоем — дело
одного трека: следующий трек сета приходит со всеми слоями.

:class:`RecipeBook` — рецепты собранных треков и правки человека, которые сет ведёт дальше.
"""

from __future__ import annotations

import threading
from collections import OrderedDict
from dataclasses import dataclass, replace
from typing import Any, Mapping, Optional, Tuple

from rob_box_music.arrange.compose import compose
from rob_box_music.layers import LayerCut, with_layers
from rob_box_music.model import Track
from rob_box_music.set_plan import SetPlan
from rob_box_music.track_edit import EditPlan, with_bass

#: Рецептов своих треков в памяти: играющий, подложка и пара последних заказов.
RECIPES_KEPT = 8


@dataclass(frozen=True)
class LiveRecipe:
    """Как собран свой синт-трек деки: пересборка с правкой даёт тот же трек (форма, гармония, рисунки) с другим
    темпом, тембром, басом или набором слоёв. ``code`` — программа, что звучит (у живого трека её ведёт дирижёр:
    ``live_set.Sounding``)."""

    plan: SetPlan
    track_no: int
    melodies: Optional[Mapping[str, str]]
    materials: Optional[Mapping[str, Any]]
    lead_synth: Optional[str]
    deck: str
    #: Тема заказа для названия в снимке; ``None`` — трек сета: его называет сет («тема · трек 2 из 5»).
    label: Optional[str] = None
    bass_db: float = 0.0
    code: str = ""
    #: Строки сыгранных раньше треков (``diversity.track_history``) и живая форма темы, секунд (#6949 Ж2) — у сета.
    history: Tuple[Mapping[str, Any], ...] = ()
    live_s: float = 0.0
    #: Ход человека со слоями («убери бас», «оставь одни барабаны») и роли собранного трека (:meth:`built`).
    cut: LayerCut = LayerCut()
    roles: Tuple[str, ...] = ()
    #: Трек открывает сет: до него музыки не было, сводить не с чем — вырезка слоёв действует с первого такта.
    opens: bool = False

    @property
    def in_set(self) -> bool:
        """Трек сета: форма играет один раз и сводится с соседними; одиночный трек идёт по кругу формы."""
        return self.label is None

    def model(self, variation: int = 0) -> Track:
        """Трек рецепта в вариации ``variation`` (0 — как заказан). Одна сборка на заказ, правку и смены вариаций
        живого трека (#6949): что человек поправил, то и дальше поправлено."""
        track = compose(
            self.plan,
            self.track_no,
            melodies=self.melodies,
            history=self.history,
            deck=self.deck,
            materials=self.materials,
            lead_synth=self.lead_synth,
            variation=variation,
            live_s=self.live_s,
        )
        return with_layers(with_bass(track, self.bass_db), self.cut, blends=self.in_set and not self.opens)

    def built(self, track: Track, code: str = "") -> "LiveRecipe":
        """Рецепт собранного по нему трека ``track``: его роли и программа ``code``."""
        return replace(self, roles=tuple(track.parts), code=code)

    def edited(self, plan: EditPlan) -> "LiveRecipe":
        """Рецепт с правкой ``plan``; темп меняет часы, а не песню (``SetPlan.at_tempo``)."""
        return replace(HandEdit(int(plan.bpm), plan.timbre, plan.bass_db).on(self), cut=plan.cut)


@dataclass(frozen=True)
class HandEdit:
    """Что человек поправил в треках сета: темп (``None`` — не просил), семья тембров («» — не просил), сдвиг баса
    в дБ. Не названное решает план трека: семью тембров сета может поправить и LLM."""

    bpm: Optional[int] = None
    timbre: str = ""
    bass_db: float = 0.0

    def then(self, recipe: LiveRecipe, plan: EditPlan) -> "HandEdit":
        """Поверх прежних правок в треке ``recipe`` встала ещё одна — ``plan``; чего она не меняла, то как было."""
        return HandEdit(
            int(plan.bpm) if plan.bpm != recipe.plan.bpm else self.bpm,
            plan.timbre if plan.timbre != recipe.plan.family else self.timbre,
            plan.bass_db,
        )

    def on(self, recipe: LiveRecipe) -> LiveRecipe:
        """Рецепт с этими правками; повтор ничего не меняет — значения, а не шаги."""
        plan = recipe.plan if self.bpm is None else recipe.plan.at_tempo(self.bpm)
        return replace(recipe, plan=replace(plan, timbre=self.timbre or plan.timbre), bass_db=self.bass_db)


class RecipeBook:
    """Рецепты своих синт-треков — заказа, подложки и сета (#6949): по ним собираются вариации живого трека и правки
    человека. Что он поправил в сете, держится и в следующих треках этого сета."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._recipes: "OrderedDict[str, LiveRecipe]" = OrderedDict()
        #: Правки человека в последнем поправленном сете: ``(id сета, правки)`` — с ними собираются его следующие треки.
        self._hand: Tuple[str, HandEdit] = ("", HandEdit())

    def get(self, track_id: str) -> Optional[LiveRecipe]:
        """Рецепт своего синт-трека ``track_id`` или ``None``."""
        with self._lock:
            return self._recipes.get(track_id)

    def variant(self, track_id: str, variation: int) -> Track:
        """Вариация живого трека (``live_set.Variant``) по его рецепту на эту минуту: правка человека в нём уже есть."""
        recipe = self.get(track_id)
        if recipe is None:
            raise LookupError(f"нет рецепта трека {track_id}")
        return recipe.model(variation)

    def remember(self, track_id: str, recipe: LiveRecipe) -> None:
        """Собран свой синт-трек ``track_id`` — его рецепт (правка, если он заиграет)."""
        with self._lock:
            self._keep(track_id, recipe)

    def build(self, recipe: LiveRecipe) -> Track:
        """Собрать трек сета (``session.plan_source``) — с тем, что человек уже поправил в этом сете, — и запомнить его
        рецепт. Правка могла встать и во время сборки: в рецепте она есть, трек сет соберёт заново
        (``track_edit.Follow``)."""
        with self._lock:
            made = self._handed(recipe)
        track = made.model()
        with self._lock:
            self._keep(track.track_id, self._handed(recipe).built(track))
        return track

    def landed(self, track_id: str, recipe: LiveRecipe, plan: EditPlan, edited: LiveRecipe) -> bool:
        """Правка ``plan`` трека ``recipe`` встала — он теперь ``edited``. Правки человека переходят в следующие треки
        сета, и в уже собранный: его вариации — с ними. ``False`` — переходить нечему: ход со слоем и «развивай» — дело
        этого трека."""
        set_id = recipe.plan.set_id
        with self._lock:
            before = self._hand[1] if self._hand[0] == set_id else HandEdit()
            hand = before.then(recipe, plan)
            self._hand = (set_id, hand)
            for other_id, other in list(self._recipes.items()):
                if other.plan.set_id == set_id and other.track_no > recipe.track_no:
                    self._recipes[other_id] = self._handed(other)
            self._keep(track_id, edited)
        return hand != before

    def _handed(self, recipe: LiveRecipe) -> LiveRecipe:
        """Под замком: рецепт с правками человека, если он из поправленного сета."""
        set_id, hand = self._hand
        return hand.on(recipe) if recipe.plan.set_id == set_id else recipe

    def _keep(self, track_id: str, recipe: LiveRecipe) -> None:
        """Под замком: рецепт — в память, лишние (давно не нужные) — вон."""
        self._recipes[track_id] = recipe
        self._recipes.move_to_end(track_id)
        while len(self._recipes) > RECIPES_KEPT:
            self._recipes.popitem(last=False)


__all__ = ["RECIPES_KEPT", "HandEdit", "LiveRecipe", "RecipeBook"]
