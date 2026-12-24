"""Кличка голосового профиля — по тому, что человек говорит (#3781, ADR-0164 §4.1, этап 8).

При заведении профиля кличка словарная: о человеке ещё ничего не известно. Здесь она пересматривается по его речи — один
раз за встречу (``speaker_persona.note_heard``; новая встреча — после :data:`VISIT_GAP_S` молчания) и только когда голос
молчит :data:`QUIET_S`: у модели вся речь встречи, а не первая фраза, и разговор не делит с кличкой процессор и сеть.

1. Текст фразы (реплика ``stt_node``, ``echo_window.UTTERANCE_TOPIC`` — эха робота в ней нет) и узнанный голос
   (результат биометрии) сводятся по ``utterance_id``: кто пришёл первым, ждёт второго. Спорное опознание
   (``tentative_kind``) речью профиля не считается.
2. Материал, запрос, проверка ответа и «отжиг» — ``rob_box_core.persona``, одни на лицо и голос: модель предлагает
   описание и кличку, код проверяет, решает и пишет (ADR-0148).
3. Состояние и БД — только на потоке биометрии (``submit``); вопрос модели — в своём потоке.
4. У голоса, связанного с лицом, пересматривается только описание: кличку пары даёт лицо (``epithet_exchange``).

Облако не ответило или ответ негодный — кличка прежняя, причина в журнале, следующая попытка через :data:`PAUSE_S`.
Пока активна БД e2e-прогона, боевые профили не трогаются.
"""

from __future__ import annotations

import asyncio
import functools
import os
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from types import MappingProxyType
from typing import Any, Callable, Deque, Dict, List, Mapping, NamedTuple, Optional, Tuple

from rob_box_core import epithets, persona
from rob_box_voice.core import echo_window, epithet_exchange
from rob_box_voice.utils import speaker_persona

#: Голос молчал дольше — следующая фраза открывает новую встречу.
VISIT_GAP_S = 1800.0
#: Столько голос молчит, прежде чем его кличка пересматривается.
QUIET_S = 120.0
#: Как часто проверяется, кого пора пересмотреть.
TICK_S = 15.0
#: Пауза пересмотров после отказа облака или негодного ответа.
PAUSE_S = 600.0
#: Столько неудач за встречу — и до следующей встречи голос не пересматривается.
MAX_FAILURES = 2
#: Фраза короче — не материал («да», «ну ладно»).
MIN_WORDS = 3
#: Столько фраз хватает на описание; меньше — только вместе с фактами памяти и только в первый раз.
MIN_PHRASES = 3
#: Сколько фраз без пары (текста или голоса) и сколько голосов помнится; старейшие забываются.
KEPT = 64

#: Срок ответа модели: пересмотр фоновый, но поток не должен висеть на молчащем облаке.
ANSWER_TIMEOUT_S = 40.0
#: Рассуждение модели расходует тот же потолок, что и ответ: на 400 обрывалась треть ответов (``vision_llm``).
ANSWER_MAX_TOKENS = 1200
ANSWER_EXTRA: Mapping[str, Any] = MappingProxyType(
    {"reasoning_effort": "low", "response_format": {"type": "json_object"}}
)


def _session_id(visit: int) -> str:
    """Чем в описании помечена встреча: перезапуск узла посреди встречи второй раз модель не спрашивает."""
    return f"voice-visit-{visit}"


def _daemon(run: Callable[[], None]) -> None:
    threading.Thread(target=run, name="voice-epithet", daemon=True).start()


def _rename(
    db: Any,
    profile: Mapping[str, Any],
    material: persona.PersonaMaterial,
    verdict: persona.ProposalVerdict,
    taken: List[str],
) -> str:
    """Решить о кличке голоса и записать её; возвращает решение строкой журнала.

    Нынешняя кличка, которую носит и другой голос или чужое лицо, прежней не считается: её «отжиг» не держит. Данную
    человеком не оспариваем."""
    speaker_id, current, history = profile["speaker_id"], profile["epithet"], profile["epithet_history"]
    reason = history[-1].get("reason") if history else None
    shared = current and epithets.normalize_epithet(current) in map(epithets.normalize_epithet, taken)
    if shared and reason != epithets.REASON_USER_OVERRIDE:
        current = None
    decision = persona.decide(material, verdict, current=current, taken=taken, anneal=True, current_reason=reason)
    if decision.changed:
        db.set_epithet(speaker_id, decision.epithet, decision.reason)
    return persona.decision_log_line(f"голоса {speaker_id[:8]}", decision)


@dataclass
class _Voice:
    """Голос, который слышали: какая встреча, что сказал и пересмотрена ли в неё кличка."""

    visit: int = 0
    heard_at: float = 0.0
    phrases: Deque[str] = field(default_factory=lambda: deque(maxlen=persona.MAX_UTTERANCES))
    fresh: bool = False  # есть фразы, которых пересмотр ещё не видел
    done: bool = False
    failures: int = 0

    def give_back(self, phrases: Tuple[str, ...]) -> None:
        """Вернуть фразы несостоявшегося пересмотра — перед сказанными после них."""
        self.phrases = deque((*phrases, *self.phrases), maxlen=persona.MAX_UTTERANCES)


class _Review(NamedTuple):
    """Что взято с голоса на один пересмотр."""

    speaker_id: str
    visit: int
    phrases: Tuple[str, ...]
    epithet: Optional[str]
    described: bool


class _Answer(NamedTuple):
    """Ответ модели; ``raw=None`` без ``problem`` — материала мало, модель не спрашивали."""

    material: Optional[persona.PersonaMaterial] = None
    raw: Optional[str] = None
    problem: str = ""


class VoiceEpithets:
    """Пересмотр кличек: :meth:`on_utterance` — из ROS-колбэка, :meth:`on_speaker` — с любого потока,
    :meth:`review_due` — на потоке биометрии."""

    def __init__(
        self,
        db: Callable[[], Any],
        *,
        submit: Callable[[Callable[[], Any]], Any],
        log: Any,
        ask: Callable[[str], str],
        facts: Callable[[str], List[str]],
        budget: persona.CallBudget,
        faces: Optional[epithet_exchange.FaceEpithets] = None,
        e2e: Callable[[], bool] = lambda: False,
        clock: Callable[[], float] = time.monotonic,
        wall: Callable[[], float] = time.time,
        spawn: Callable[[Callable[[], None]], None] = _daemon,
    ) -> None:
        self._db, self._submit, self._log = db, submit, log
        self._ask, self._facts, self._budget = ask, facts, budget
        self._faces = faces or epithet_exchange.FaceEpithets()
        self._e2e, self._spawn = e2e, spawn
        self._clock, self._wall = clock, wall  # сроки внутри процесса и отметки в БД
        self._lock = threading.Lock()
        self._texts: Dict[str, str] = {}
        self._speakers: Dict[str, str] = {}
        self._voices: Dict[str, _Voice] = {}
        self._busy = False
        self._pause_until = 0.0

    def on_utterance(self, utterance_id: str, text: str) -> None:
        """Текст фразы: голос уже узнан — фраза его, иначе ждать результата биометрии."""
        self._pair(utterance_id, text.strip(), self._texts, self._speakers, lambda speaker_id: (speaker_id, text))

    def on_speaker(self, utterance_id: str, speaker_id: str) -> None:
        """Чей голос у фразы: текст уже пришёл — фраза его, иначе ждать реплики."""
        self._pair(utterance_id, speaker_id, self._speakers, self._texts, lambda text: (speaker_id, text))

    def _pair(
        self,
        utterance_id: str,
        value: str,
        mine: Dict[str, str],
        others: Dict[str, str],
        phrase: Callable[[str], Tuple[str, str]],
    ) -> None:
        if not utterance_id or not value:
            return
        with self._lock:
            other = others.pop(utterance_id, None)
            if other is None:
                echo_window.remember(mine, utterance_id, value, KEPT)
                return
        self._submit(functools.partial(self._take, *phrase(other)))

    def _take(self, speaker_id: str, text: str) -> None:
        """Фраза узнанного голоса: счёт встреч и материал пересмотра."""
        if self._e2e():
            return
        visit = speaker_persona.note_heard(self._db(), speaker_id, self._wall(), VISIT_GAP_S)
        if visit is None:
            self._voices.pop(speaker_id, None)
            return
        voice = self._voices.get(speaker_id) or _Voice()
        echo_window.remember(self._voices, speaker_id, voice, KEPT)
        if voice.visit != visit.number:
            voice.visit, voice.done, voice.failures = visit.number, False, 0
        voice.heard_at = self._clock()
        if len(text.split()) >= MIN_WORDS:
            voice.phrases.append(text)
            voice.fresh = True

    def review_due(self) -> None:
        """Пересмотреть одного из замолчавших: пересмотр всегда один, потолок вызовов и пауза общие."""
        now = self._clock()
        if self._busy or self._e2e() or now < self._pause_until or not self._budget.remaining(now):
            return
        for speaker_id, voice in list(self._voices.items()):
            if voice.done or not voice.fresh or now - voice.heard_at < QUIET_S:
                continue
            review = self._prepare(speaker_id, voice)
            if review is not None:
                self._busy = True
                self._spawn(functools.partial(self._consult, review))
                return

    def _prepare(self, speaker_id: str, voice: _Voice) -> Optional[_Review]:
        """Взять материал голоса; ``None`` — профиля нет или встречу пересмотрели до перезапуска узла."""
        profile = self._db().get_speaker_profile(speaker_id)
        if profile is None:
            self._voices.pop(speaker_id, None)
            return None
        described = speaker_persona.load_persona(self._db(), speaker_id)
        if described is not None and described.get("session_id") == _session_id(voice.visit):
            voice.done = True
            return None
        review = _Review(speaker_id, voice.visit, tuple(voice.phrases), profile["epithet"], described is not None)
        voice.phrases.clear()
        voice.fresh = False
        return review

    def _consult(self, review: _Review) -> None:
        """Собрать материал и спросить модель (свой поток: здесь секунды сети, а БД голосов не трогается)."""
        try:
            answer = self._question(review)
        except Exception as exc:  # noqa: BLE001 — отказ облака или чтения фактов: кличка прежняя, причина в журнал
            answer = _Answer(problem=f"{type(exc).__name__}: {exc}")
        try:
            self._submit(functools.partial(self._settle, review, answer))
        except RuntimeError:
            pass  # узел закрывается, пул уже не принимает задач

    def _question(self, review: _Review) -> _Answer:
        material = persona.collect_material(
            review.speaker_id,
            _session_id(review.visit),
            utterances=review.phrases,
            facts=self._facts(review.speaker_id),
            encounter_count=review.visit,
        )
        known = bool(material.facts) and not review.described
        if len(material.utterances) < (1 if known else MIN_PHRASES):
            return _Answer(material)
        now = self._clock()
        if not self._budget.try_acquire(now):
            return _Answer(material)
        if not self._budget.remaining(now):
            self._log.info("🔤 [голос] потолок пересмотров за час выбран (epithet_calls_per_hour), остальные позже")
        return _Answer(material, self._ask(persona.build_proposal_prompt(material, current_epithet=review.epithet)))

    def _settle(self, review: _Review, answer: _Answer) -> None:
        """Итог: решение записано, материала мало (ждать новых фраз) или неудача (попробовать позже)."""
        self._busy = False
        if self._e2e():
            return
        voice = self._voices.get(review.speaker_id) or _Voice()
        if answer.raw is None and not answer.problem:
            voice.give_back(review.phrases)
            return
        problem = answer.problem or self._apply(review, answer)
        if not problem:
            voice.done = voice.visit == review.visit
            return
        voice.give_back(review.phrases)
        voice.fresh = True
        voice.failures += 1
        voice.done = voice.failures >= MAX_FAILURES
        self._pause_until = self._clock() + PAUSE_S
        self._log.warning(f"⚠️ [голос] кличка голоса {review.speaker_id[:8]} прежняя, пересмотр не вышел: {problem}")

    def _apply(self, review: _Review, answer: _Answer) -> str:
        """Проверить ответ, решить и записать; вернуть причину отказа (пусто — записано или профиля уже нет)."""
        db = self._db()
        profile = db.get_speaker_profile(review.speaker_id)
        if profile is None:
            return ""
        taken = epithet_exchange.taken(db, self._faces, review.speaker_id)
        names = [speaker["name"] for speaker in db.list_speakers() if speaker["name"]]
        verdict = persona.check_proposal(answer.raw, answer.material, taken=taken, names=names, now=self._wall())
        if verdict.description is None:
            return f"ответ негодный: {verdict.reject_reason} {verdict.detail}".rstrip()
        if review.speaker_id in self._faces.linked():
            outcome = f"описание голоса {review.speaker_id[:8]} обновлено, кличку пары даёт лицо"
        else:
            outcome = _rename(db, profile, answer.material, verdict, taken)
        speaker_persona.save_persona(db, review.speaker_id, verdict.description.to_meta())
        self._log.info(
            f"🔤 [голос] {outcome}; встреча {review.visit}, фраз {len(answer.material.utterances)}, "
            f"фактов {len(answer.material.facts)}"
        )
        return ""


def ask_minimax(prompt: str) -> str:
    """Один вопрос тяжёлой модели без ретраев: следующий шанс — следующая попытка пересмотра."""
    # Провайдер с его SDK — десятки мегабайт и секунды импорта: они нужны потоку пересмотра, а не старту узла.
    from rob_box_harness.config import LLMConfig
    from rob_box_harness.providers import build_minimax_provider
    from rob_box_harness.providers.retry import RetryPolicy
    from rob_box_llm.provider import LLMMessage, LLMSettings
    from rob_box_llm.providers.minimax import HEAVY_MODEL

    # Провайдер печатает запрос и ответ в журнал контейнера; здесь это речь человека и его описание.
    os.environ.setdefault("ROBOT_LLM_VERBOSE", "0")

    async def ask() -> str:
        provider = build_minimax_provider(
            LLMConfig(provider="minimax", timeout_s=ANSWER_TIMEOUT_S), retry=RetryPolicy(max_attempts=1)
        )
        settings = LLMSettings(model=HEAVY_MODEL, max_tokens=ANSWER_MAX_TOKENS, extra=dict(ANSWER_EXTRA))
        try:
            question = provider.complete([LLMMessage("user", prompt)], settings=settings)
            return (await asyncio.wait_for(question, ANSWER_TIMEOUT_S)).content or ""
        finally:
            await provider.aclose()

    return asyncio.run(ask())


def voice_facts(db_path: str, speaker_id: str) -> List[str]:
    """Последние факты памяти о человеке, старые первыми (материал берёт хвост списка)."""
    from rob_box_dialog_host.speaker_memory import read_voice_facts

    return read_voice_facts(db_path, speaker_id, persona.MAX_FACTS)[::-1]


def install(node: Any, *, submit: Callable[[Callable[[], Any]], Any]) -> Optional[VoiceEpithets]:
    """Клички для ``speaker_id_node``: обмен с лицом и пересмотр по речи (подписка на реплики фраз и таймер).

    Пересмотр выключен параметром ``epithet_review_enabled`` — кличка словарная или общая с лицом, модель не
    спрашивается."""
    from rob_box_core.tools_db import tools_db_path
    from rob_box_dialog_msgs.msg import Utterance

    log = node.get_logger()
    enabled = bool(node.get_parameter("epithet_review_enabled").value)
    faces = epithet_exchange.install(node, submit=submit, with_speech=enabled)
    if not enabled:
        log.info("🔤 [голос] клички по речи не пересматриваются (epithet_review_enabled=false)")
        return None
    per_hour = int(node.get_parameter("epithet_calls_per_hour").value)
    facts_db = str(node.get_parameter("voice_facts_db_path").value or tools_db_path())
    reviews = VoiceEpithets(
        lambda: node._db,
        submit=submit,
        log=log,
        ask=ask_minimax,
        facts=functools.partial(voice_facts, facts_db),
        budget=persona.CallBudget(per_window=per_hour),
        faces=faces,
        e2e=lambda: node._e2e_mode_active,
    )
    node._voice_epithets = reviews
    node.create_subscription(
        Utterance,
        echo_window.UTTERANCE_TOPIC,
        lambda msg: reviews.on_utterance(msg.utterance_id or "", msg.text or ""),
        10,
    )
    node.create_timer(TICK_S, lambda: submit(reviews.review_due))
    log.info(f"🔤 [голос] клички пересматриваются по речи: раз за встречу, не больше {per_hour} вызовов модели в час")
    return reviews


def heard(node: Any, result: Mapping[str, Any]) -> None:
    """Результат биометрии (``/voice/speaker/result``): голос узнан без сомнений — фраза с этим id его."""
    reviews: Optional[VoiceEpithets] = getattr(node, "_voice_epithets", None)
    if reviews is not None and not result.get("tentative_kind"):
        reviews.on_speaker(result.get("utterance_id") or "", result.get("speaker_id") or "")
