"""Начало сета в образе диджея (#3609, слово Шифу 23.12): тихий мотив без бита, поверх — речь, потом бит.

Сет звучит сразу, образ узнаётся рядом (:mod:`set_research`), и музыка его не ждёт:

* первый трек начинается одними аккордами и мелодией (:data:`INTRO_CUT`) — и у сета синтезом (:func:`opened`), и у
  моста, пока готовится первый файл сета из генерации (:func:`bridge_source`);
* образ готов — робот говорит речь начала (:class:`SetIntro`);
* речь кончилась — с ближайшего такта вступают бас и ударные (``TrackEditor.release``).

Речи нет, она не сказана или затянулась — бит вступает без неё. Сет сняли или сменили — речь обрывается.
"""

from __future__ import annotations

import logging
import threading
import time
from dataclasses import replace
from typing import Any, Callable, Mapping, NamedTuple, Optional, Tuple

from rob_box_music import knowledge as kn
from rob_box_music.layers import LayerCut
from rob_box_music.model import Track
from rob_box_music.render.renardo import render
from rob_box_music.set_plan import seeded_plan

from .recipe import LiveRecipe
from .set_look import IMAGE_WAIT_S, SetLook, asked_sound, look_plan, set_profile

_LOG = logging.getLogger(__name__)

#: Что слышно под речью начала: аккорды и мелодия.
INTRO_CUT = LayerCut().only(frozenset(kn.LAYERS["chords"].roles + kn.LAYERS["melody"].roles))
#: Как часто смотрим, играет ли трек и договорена ли речь.
STEP_S = 0.25
#: Сколько ждём первого такта: дольше — сет не заиграл.
START_S = 60.0
#: Дольше речь начала бит не держит (в ней 45-70 слов, это 20-30 с).
SPEECH_S = 45.0
#: Сколько раз снимаем вырезку, если она не встала на такт.
BEAT_TRIES = 3


class Spoken(NamedTuple):
    """Речь, отданная в колонку: ``talking()`` — ещё не договорена, ``hush()`` — оборвать."""

    talking: Callable[[], bool]
    hush: Callable[[], None]


def _speaks(look: Optional[SetLook]) -> bool:
    return look is not None and look.intro


def quiet(recipe: LiveRecipe) -> LiveRecipe:
    """Рецепт первого трека без баса и ударных: до него музыки не было, вырезка действует с первого такта."""
    return replace(recipe, cut=INTRO_CUT, opens=True)


def opened(build: Callable[[LiveRecipe], Track], look: Optional[SetLook]) -> Callable[[LiveRecipe], Track]:
    """Сборка треков синтез-сета (``session.plan_source``): под речь начала первый трек собран без бита."""
    if not _speaks(look):
        return build
    return lambda recipe: build(quiet(recipe) if recipe.track_no == 1 else recipe)


def bridge_source(dj: Any, theme: str, set_id: str, seed: int,
                  look: Optional[SetLook] = None) -> Callable[[str], Tuple[Callable[[str], Track], int]]:
    """Мост сета из генерации (В4): ``style -> (deck -> Track, bpm)`` — трек 1 синтезом в стиле моста
    (``gen_session``: стиль сета, если синт его играет), в образе ``look``. Под речь начала он без бита, а рецепт — у
    редактора: по нему бит вступит."""
    def bridge(style: str) -> Tuple[Callable[[str], Track], int]:
        profile = set_profile(dj, theme, style, seed, look, dj.quick_find)  # мост — кодом, без вопроса LLM
        plan = look_plan(seeded_plan(profile, seed, set_id=set_id, ask=asked_sound(look)), look)
        melodies, materials = dj._melodies(profile.hook_ids), dj.plan_materials(plan)  # noqa: SLF001

        def track_one(deck: str) -> Track:
            recipe = LiveRecipe(plan, 1, melodies, materials, None, deck)
            if not _speaks(look):
                return recipe.model()
            made = quiet(recipe)
            track = made.model()
            dj.editor.recipes.remember(track.track_id, made.built(track, render(track, deck).code))
            return track

        return track_one, plan.bpm

    return bridge


class SetIntro:
    """Начало сета ``session`` тула ``dj`` (``DjSetTool``) поверх его первого трека ``track_id``."""

    def __init__(self, dj: Any, look: SetLook, track_id: str, session: Any, *,
                 pause: Callable[[float], None] = time.sleep) -> None:
        self._dj, self._look, self._track_id, self._session = dj, look, track_id, session
        self._pause = pause

    def run(self) -> None:
        """Первый такт — речь — бит; у каждого ожидания свой срок."""
        if not self._wait(self._playing, START_S):
            return
        speech, reason = self._speech(), self._beat()
        log = self._dj.node.get_logger() if self._dj.node is not None else _LOG
        beat = f"не вошёл ({reason})" if reason else "вошёл"
        log.info(f"🎙️ [dj-image] начало {self._track_id}: {speech}, бит {beat}")

    def _mine(self) -> bool:
        """Идёт этот же сет."""
        return self._dj._session is self._session and self._session.active  # noqa: SLF001 — состояние тула сета

    def _playing(self) -> bool:
        """Звучит первый трек этого сета."""
        return self._mine() and self._dj._owner.position(self._track_id) is not None  # noqa: SLF001

    def _wait(self, done: Callable[[], bool], seconds: float) -> bool:
        """Ждать ``done`` не дольше ``seconds``; сет сняли — ждать нечего."""
        for _ in range(int(seconds / STEP_S)):
            if not self._mine():
                return False
            if done():
                return True
            self._pause(STEP_S)
        return self._mine() and done()

    def _speech(self) -> str:
        """Речь начала от первого слова до последнего; что с ней вышло — словами журнала."""
        image = self._look.image(IMAGE_WAIT_S)
        if image is None or not image.speech or not self._playing():
            return "речи нет"
        try:
            spoken = self._dj.say(image.speech)
        except Exception as exc:  # noqa: BLE001 — сет начинается и без речи
            return f"речь не сказана ({type(exc).__name__}: {exc})"
        if spoken is None:
            return "речь не сказана"
        ended = self._wait(lambda: not spoken.talking(), SPEECH_S)
        if not self._mine():
            spoken.hush()
            return "речь оборвана"
        return f"речь {len(image.speech.split())} слов" + ("" if ended else ", не договорена")

    def _beat(self) -> str:
        """Вступают бас и ударные; «» — вступили, иначе почему нет."""
        reason = "первый трек уже не играет"
        for _ in range(BEAT_TRIES):
            if not self._playing():
                break
            reason = self._dj.editor.release(self._track_id, INTRO_CUT)
            if not reason:
                break
            self._pause(STEP_S)
        return reason


def begin_intro(dj: Any, look: Optional[SetLook], result: Mapping[str, Any]) -> None:
    """Сет запущен (``result``, под замком ``DjSetTool.execute``): начало с речью — в своём потоке, ответ тула его не
    ждёт."""
    if _speaks(look) and result.get("ok"):
        intro = SetIntro(dj, look, str(result["track_id"]), dj._session)  # noqa: SLF001
        threading.Thread(target=intro.run, name="rbx-set-intro", daemon=True).start()


__all__ = ["INTRO_CUT", "SetIntro", "Spoken", "begin_intro", "bridge_source", "opened", "quiet"]
