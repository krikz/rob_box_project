#!/usr/bin/env python3
"""
speaker_id_node.py — кто говорит: голос фразы → вектор (``core/voice_model.py``) → профиль в базе голосов.

Subscribes:
    /audio/speech_audio  (AudioData)  — full speech utterance from audio_node
    /voice/speaker/register (String)  — JSON {"name":"Иван"} — register current speaker;
                                         с "purpose":"growth" — служебный рост
                                         галереи после «да, это я» (issue #2906)
    /voice/speaker/rename   (String)  — JSON {"speaker_id"|"old_name", "new_name"}
    /voice/speaker/merge    (String)  — JSON {"src_speaker_id","dst_speaker_id"} —
                                         issue W5-4, склейка дублей одного голоса
    /voice/speaker/forget   (String)  — JSON {"request_id","speaker_id"} — «забудь меня»: профиль стереть
                                         (#7152, core/forget_voice.py)
    /voice/stt/utterance, /voice/stt/echo (Utterance) — вердикт stt_node по
                                         фразе рядом с речью робота (#4145,
                                         core/echo_window.listen): опознание
                                         уходит сразу; человек — профили как
                                         раньше, эхо или нет вердикта — не трогать;
                                         текст фразы — ещё и материал клички голоса
                                         (#3781, core/voice_epithet.py)

Publishes:
    /voice/speaker/result (rob_box_dialog_msgs/SpeakerResult) — результат
                                     биометрии (is_known/speaker_id/name/...);
                                     у известного спикера есть поле epithet
                                     (внутренняя кличка, issue #1787). Тем же
                                     топиком уходят ack на register/merge/rename
                                     (поле event). Ключи словаря <-> поля -
                                     rob_box_core.speaker_wire.
    /voice/speaker/forgotten (String) — JSON {"request_id","speaker_id","ok"}: ответ на /voice/speaker/forget

Runtime-параметр (``ros2 param set``, НЕ топик — issue #2750, см. §"Seam
guard" в ADR-0128):
    e2e_mode (bool) — ЕДИНСТВЕННЫЙ переключатель режима e2e на роботе
        (#3904, ``rob_box_core.e2e_mode``): активная БД дикторов db_path ↔
        e2e_db_path здесь, а последователи (``mcp_server`` — память фактов)
        получают режим из latched ``/e2e/mode``, который публикует эта нода.
        Ставит только E2E-харнесс (``ros2 param set /speaker_id_node
        e2e_mode true|false``). См. ``parameters_callback`` / ``_apply_e2e_mode``.
    e2e_release_after_s (float) — снять режим через N с, если следующий акт
        марафона его не подхватит (``rob_box_core.e2e_mode.E2EModeOwner``).

Publishes (#3904):
    /e2e/mode (std_msgs/Bool, latched, переиздание 2 с) — режим e2e владельца.

Parameters:
    db_path                    (str)   — path to SQLite DB       [/data/speakers.db]
    e2e_db_path                (str)   — изолированная БД для E2E-режима (issue
                                        #2750), переключается параметром
                                        e2e_mode выше [/data/speakers.e2e.db]
    identify_threshold         (float) — cosine similarity gate, НЕ зависит от
                                        размера галереи (issue #2747 —
                                        адаптивный порог по gallery_size
                                        опробован и отклонён на реальных
                                        данных, см. speaker_embeddings.
                                        GALLERY_WARMUP_SIZE) [0.72]
    identify_min_voiced_sec    (float) — issue #2863: меньше речи — «не узнал»
                                        публикуется как inconclusive и не
                                        сбрасывает узнанного диктора [1.0]
    name_tie_gap               (float) — #4156: второй профиль отстал меньше чем
                                        на столько — голос между двумя людьми не
                                        выбирает, имени нет [0.05]
    recent_voice_window_sec    (float) — #4156: столько секунд после уверенного
                                        узнавания короткой фразе того же человека
                                        хватает growth_owner_min_score
                                        (core/recent_voice.py); 0 — выключить [120.0]
    voice_model_profile        (str)   — #3999: JSON с моделью голоса и её шкалой;
                                        пусто или не открылся — resemblyzer [""]
    register_match_threshold   (float) — порог слияния при регистрации (issue
                                        W5-4 + #2348; строже identify_threshold —
                                        см. speaker_embeddings.REGISTER_MATCH_THRESHOLD) [0.75]
    gallery_warmup_size        (int)   — issue #2747: потолок числа
                                        эмбеддингов, которые growth-сессия
                                        (см. _apply_growth_session) может
                                        дописать в галерею за один
                                        непрерывный разговор после
                                        register_speaker [5]
    gallery_growth_session_gap_sec (float) — issue #2747: максимальный
                                        разрыв внутри growth-сессии — больше
                                        этого считаем, что человек мог уйти и
                                        сессия прервана. Отсчёт идёт от конца
                                        речи РОБОТА (``SpeechEvent`` конца реплики,
                                        см. _on_speech_end), а не от прошлой
                                        реплики человека: пока робот говорит,
                                        человек молчит по очереди, а не из-за
                                        ухода [30.0]
    memory_db_path              (str)   — harness_voice.db, факты через шов
                                        идентичности (issue #2440) [/data/harness_voice.db]
    voice_facts_db_path         (str)   — БД инструментов, второй писатель
                                        фактов (issue #2751)
                                        [rob_box_core.tools_db.tools_db_path(), #4082]
    epithet_review_enabled     (bool)  — кличка голоса пересматривается по его
                                        речи, вопросом к модели (#3781) [true]
    epithet_calls_per_hour     (int)   — потолок таких вопросов в час [6]
    sample_rate                (int)   — PCM sample rate         [16000]
    enabled                    (bool)  — enable/disable node     [true]
"""

import collections
import functools
import json
import math
import sqlite3
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from typing import Deque, Optional, Sequence, Tuple

import numpy as np
import rclpy
from rob_box_mcp_tools.ros_exit import shutdown_rclpy
from audio_common_msgs.msg import AudioData
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from rob_box_core import epithets, speech_client
from rob_box_core.e2e_mode import E2EModeOwner
from rob_box_core.speaker_wire import (
    SOURCE_ENROLL,
    TENTATIVE_CONTESTED,
    TENTATIVE_SINGLE,
    fill_speaker_result,
)
from rob_box_core.tools_db import tools_db_path
from rob_box_dialog_msgs.msg import SpeakerResult, SpeechEvent

# Issue #1160 — Prometheus metrics (этап 1 observability).
# ``prometheus_client`` — optional dep; если её нет, всё превращается в
# no-op и старт сервера тихо возвращает ``False``.
from rob_box_voice.observability import (
    is_metrics_enabled,
    record_speaker_recognize,
    start_metrics_server,
)

from .core import (addressed_voice, echo_window, epithet_exchange, forget_voice, recent_voice, unnamed_voice,
                   voice_epithet, voice_model)
from .core.utterance_id import compute_utterance_id
from .utils import speaker_embeddings as _se_mod
from .utils.speaker_embeddings import SpeakerDatabase, SpeakerMatch

# Issue #2906 — значение поля ``purpose`` в /voice/speaker/register:
# служебный рост галереи после словесного «да, это я» (dialog_node
# ``_publish_confirmed_identity_growth``). Без поля — обычная регистрация
# по просьбе человека/LLM (``register_speaker``). Отдельное поле, а не
# отдельный топик: старый потребитель просто не видит ключа, а новый
# топик потребовал бы второго подписчика/publisher'а ради одного флага.
REGISTER_PURPOSE_GROWTH = "growth"
# Косинус «эта же фраза уже лежит в галерее» (вектор против самого себя
# ≈ 1.0): защита от двойной записи, если фразу уже дописала growth-сессия.
_ALREADY_IN_GALLERY_SCORE = 0.9999


def _gap_to_other_name(
    best: SpeakerMatch, candidates: Sequence[SpeakerMatch]
) -> Optional[float]:
    """Issue #2809 — разрыв ``best`` до ближайшего кандидата с ДРУГИМ именем.

    Два (и больше) профиля одного человека под одним именем — штатная
    ситуация (issue #2747: живой "Дэнчик" — профили 1ae4b0ac и c9e981cb).
    Разрыв между ними ничего не говорит о риске назвать чужого человека —
    сравнивать нужно с ближайшим РЕАЛЬНЫМ конкурентом, чьё имя отличается.
    ``candidates`` — топ-N от ``identify_candidates()`` (без порога,
    отсортирован по убыванию score), обычно включает ``best`` первым
    элементом.

    Возвращает ``None``, если среди кандидатов нет ни одного с другим
    именем (единственный человек в базе, либо все кандидаты — дубли той
    же личности) — сравнивать не с кем.
    """
    best_name = (best.name or "").strip().casefold()
    for cand in candidates:
        if cand.speaker_id == best.speaker_id or not cand.named:
            continue  # безымянный профиль (#3858) — не человек «с другим именем»: имени у него нет
        cand_name = (cand.name or "").strip().casefold()
        if cand_name != best_name:
            return best.confidence - cand.confidence
    return None


# #4156 — ничья: второй профиль отстал меньше чем на столько, и какой из двух людей говорит, голос не решает.
# Живой случай: «Литвин» 0,845 назван вслух при безымянном профиле того же человека на 0,844. Цена правила — не больше
# 1 % верных имён у CAM++; у resemblyzer чужих имён в 7–13 раз меньше, но теряется и четверть–треть своих
# (docs/dialog/voice_models_2026-12-24.md).
NAME_TIE_GAP: float = 0.05


def _near_tie(best: SpeakerMatch, candidates: Sequence[SpeakerMatch], tie_gap: float) -> bool:
    """Есть ли профиль ДРУГОГО человека вплотную к лучшему. Безымянный считается: кто он, неизвестно; тёзка — нет."""
    return best.confidence - recent_voice.rival_score(best, candidates) < tie_gap


# Issue #2809 (продолжение) — три исхода "зоны сомнения", а не просто
# да/нет. Нужно координатору для переспроса: "single" (в базе один
# похожий кандидат, конкурента с другим именем нет — живой "Дэнчик")
# может дойти до вопроса С ИМЕНЕМ; "contested" (несколько похожих людей
# с РАЗНЫМИ именами, малый разрыв — n210: Борис vs Саша) не может нести
# ни одного имени кандидата дальше — даже в подсказку-гипотезу, не то
# что вслух (must_not_say в n210 запрещает само слово "Борис").
# Строки tentative_kind — из контракта сообщения (rob_box_core.speaker_wire):
# по ним потребители решают, приписан ли голос профилю (#4023).
NAME_CONFIDENT = "confident"
NAME_TENTATIVE_SINGLE = TENTATIVE_SINGLE
NAME_TENTATIVE_CONTESTED = TENTATIVE_CONTESTED


def classify_name_confidence(
    match: Optional[SpeakerMatch],
    candidates: Sequence[SpeakerMatch],
    *,
    band_high: float,
    min_gap: float,
    tie_gap: float = NAME_TIE_GAP,
) -> str:
    """Issue #2809 — «зона сомнения + разрыв до другого человека».

    Заменяет собой откаченный плоский порог confidence (0.85, PR #2818
    первая версия) — тот резал по живым людям так же, как по чужим:
    живой хозяин 23.09 давал 0.708-0.856 за сессию, из них только 1 из 5
    выше 0.72 — с плоским 0.85 имя не звучало бы НИКОГДА.

    ``match`` уже прошёл ``identify_threshold`` (0.72) — сюда попадают
    только is_known=True. Ничья (:func:`_near_tie`, #4156) — всегда
    ``NAME_TENTATIVE_CONTESTED``, каким бы высоким ни был счёт. Без ничьей —
    один из трёх исходов:

    * ``NAME_CONFIDENT`` — ``match.confidence >= band_high`` (по
      умолчанию 0.80), похоже уверенно, имя озвучиваем независимо от
      того, кто ещё есть в галерее (синтетика "своя" 23.09: 0.836-0.961,
      вся выше 0.80). Разрыв до конкурента в полосе НЕ повышает до
      confident (issue #2889, см. ниже).
    * ``NAME_TENTATIVE_SINGLE`` — полоса ``[identify_threshold,
      band_high)``, конкурента с другим именем в кандидатах НЕТ
      (единственный человек в базе, как живой "Дэнчик" 0.771/0.757, или
      все остальные кандидаты — дубли той же личности). Гипотеза даёт
      ОДНО конкретное имя — можно спросить "<Имя>, это ты?".
    * ``NAME_TENTATIVE_CONTESTED`` — та же полоса, и есть конкурент с
      ДРУГИМ именем — при ЛЮБОМ разрыве до него (n210: 'Борис' 0.780 vs
      'Саша' 0.653, gap=0.127; n709 issue #2889: незнакомец Гена —
      'Борис' 0.777 vs 'Саша' 0.611, gap=0.166). Большой разрыв говорит
      «не Саша», но не «Борис»: незнакомца нет в галерее, и он сам по
      себе ближе к одному из людей, чем к другому. Ни одно имя дальше
      не идёт, даже в подсказку. ``min_gap`` в решении не участвует.

    ``NAME_TENTATIVE_*`` — не "не знаю его вообще" (is_known остаётся
    True, epithet/speaker_id доступны), а "не уверен настолько, чтобы
    называть по имени вслух как факт".
    """
    if match is None:
        return NAME_TENTATIVE_CONTESTED  # не должно вызываться без match
    if _near_tie(match, candidates, tie_gap):
        return NAME_TENTATIVE_CONTESTED
    if match.confidence >= band_high:
        return NAME_CONFIDENT
    # Issue #2889 — разрыв до другого имени больше НЕ делает имя
    # уверенным и не даёт вопроса с именем: он различает только людей
    # ИЗ галереи, а на незнакомца (которого в галерее нет) ничего не
    # говорит. Незнакомец Гена (акт 2b n709): Борис 0.777, Саша 0.611,
    # gap 0.166 >= 0.15 — прежнее правило назвало его «Борисом». Любой
    # разноимённый конкурент в полосе → contested (без имён), ``min_gap``
    # здесь не участвует (остался в сигнатуре для вызывающих; сам порог
    # живёт в гейте роста галереи).
    if _gap_to_other_name(match, candidates) is None:
        return NAME_TENTATIVE_SINGLE
    return NAME_TENTATIVE_CONTESTED


def is_name_confident(
    match: Optional[SpeakerMatch],
    candidates: Sequence[SpeakerMatch],
    *,
    band_high: float,
    min_gap: float,
    tie_gap: float = NAME_TIE_GAP,
) -> bool:
    """Обёртка над :func:`classify_name_confidence` — просто да/нет.

    Держим отдельно от классификации: часть вызывающего кода (и уже
    существующие тесты реплея с 23.09) нужен только булев исход, а
    ``_publish_result``/``_handle_tentative_speaker`` в dialog_node —
    полная классификация (single/contested), чтобы решить, можно ли
    вообще упомянуть имя-гипотезу.
    """
    if match is None:
        return False
    return (
        classify_name_confidence(match, candidates, band_high=band_high, min_gap=min_gap, tie_gap=tie_gap)
        == NAME_CONFIDENT
    )


def _candidate_fields(candidate: Optional[SpeakerMatch]) -> dict:
    """Issue #3767 — лучший кандидат неузнанной фразы для ``SpeakerResult``:
    гипотеза со score для метки фразы бэклога, не имя. Нет — ``{}``."""
    if candidate is None or not candidate.name:
        return {}
    return {
        "candidate_name": candidate.name,
        "candidate_score": round(candidate.confidence, 4),
    }


def _name_decision(
    node: "SpeakerIdNode", embedding: np.ndarray, match: Optional[SpeakerMatch]
) -> Optional[str]:
    """Issue #2809 — «зона сомнения + разрыв до другого человека» (см. classify_name_confidence/
    declare_parameter name_confidence_band_high). top_n=5 — с запасом, чтобы найти конкурента с ДРУГИМ именем,
    даже если в топ-2 попали два дубля-профиля одной и той же личности (issue #2747, "Дэнчик" x2). У безымянного
    профиля (#3858) решать нечего: имени нет, ``None``."""
    if match is None or not match.named:
        return None
    return classify_name_confidence(
        match,
        node._db.identify_candidates(embedding, top_n=5),
        band_high=getattr(node, "_name_confidence_band_high", 0.80),
        min_gap=getattr(node, "_name_confidence_min_gap", 0.15),
        tie_gap=getattr(node, "_name_tie_gap", NAME_TIE_GAP),
    )


def _activate_voice_model(node: "SpeakerIdNode") -> str:
    """#3999 — включить модель голоса из параметра ``voice_model_profile``; вернуть имя той, что работает.

    Отказ узел не роняет: голоса узнаёт resemblyzer. В журнал он идёт ошибкой — векторы у моделей разные, и кто
    представился новой модели, прежней незнаком.
    """
    profile = str(node.get_parameter("voice_model_profile").value or "")
    refusal = voice_model.activate(profile)
    if refusal:
        node.get_logger().error(
            f"❌ [issue #3999] модель голоса {profile} не включилась, голоса узнаёт resemblyzer: {refusal}"
        )
    return voice_model.active().name


def _label(match: SpeakerMatch) -> str:
    """Имя профиля для лога; безымянный (#3858) -- ``∅``."""
    return match.name or "∅"


def on_speech_end(callback):
    """Подписчик ``SpeechEvent``, зовущий ``callback()`` только на финал реплики робота (PR-15 15-0c #3711).

    Финал — ``finished``, ``cancelled`` или ``rejected``: ``speech_client.is_speech_end``;
    ``queued``/``synthesized``/``started``/``progress``/``voice_changed`` — реплика ещё ждёт или звучит.
    """

    def on_event(event: SpeechEvent) -> None:
        if speech_client.is_speech_end(event):
            callback()

    return on_event


def _settle_phrase(
    node: "SpeakerIdNode",
    embedding: np.ndarray,
    match: Optional[SpeakerMatch],
    best: Optional[SpeakerMatch],
    duration_sec: float,
    utterance_id: Optional[str],
    elapsed: float,
) -> None:
    """Что фраза меняет в профилях и что о ней публикуется.

    Фраза в тишине — как раньше: рост галереи, профиль без имени, вердикт в лог и результат (профиль из этой фразы —
    ``enroll``, иначе опознание). Фраза рядом с речью робота (#4145): опознание публикуется сразу — профилей оно не
    меняет и доходит до диалога раньше её ``Utterance``, по нему диалог считает автора фразы и собеседника хода (ревью
    #4161, приёмка A31); изменения профилей ждут вердикта ``stt_node`` (``echo_window.settle``) — эхо собственного
    голоса профиль не заводит и галерею не растит."""
    # Issue #1160 — Prometheus metrics: known/unknown.
    record_speaker_recognize(
        known=bool(match), confidence=match.confidence if match else None
    )
    identified = functools.partial(
        _publish_identified,
        node,
        embedding,
        match,
        best,
        duration_sec,
        utterance_id,
        elapsed,
    )
    changes = functools.partial(
        _change_profiles, node, embedding, match, duration_sec, utterance_id, elapsed
    )
    if echo_window.waits(node, utterance_id or ""):
        identified()
        echo_window.settle(node, utterance_id or "", changes)
    elif changes() is None:
        identified()


def _change_profiles(
    node: "SpeakerIdNode",
    embedding: np.ndarray,
    match: Optional[SpeakerMatch],
    duration_sec: float,
    utterance_id: Optional[str],
    elapsed: float,
) -> Optional[SpeakerMatch]:
    """Что фраза меняет в профилях: рост галереи growth-сессии и профиль без имени незнакомому голосу; профиль заведён
    — его результат ``enroll`` (диалог знает, что голос слышен впервые, #3993). Вернуть заведённый профиль или ``None``.
    """
    # Issue #2747 — рост галереи НЕ зависит от исхода identify() (см. большой комментарий у
    # speaker_embeddings.GALLERY_WARMUP_SIZE: акустический гейт для этого решения отклонён — same/cross-voice
    # распределения пересекаются целиком на реальных данных робота). Якорь — непрерывность growth-сессии,
    # открытой в _do_register().
    node._apply_growth_session(embedding, match)
    enroll = functools.partial(_enroll_unnamed, node, embedding, match, duration_sec, utterance_id, elapsed)
    # #6122 — профиль без имени только голосу, который звал робота: решение ждёт текста фразы (core/addressed_voice)
    deferred = unnamed_voice.would_enroll(node, match, duration_sec) and addressed_voice.defer(
        node, utterance_id or "", enroll
    )
    if deferred:
        return None
    return enroll()


def _enroll_unnamed(
    node: "SpeakerIdNode",
    embedding: np.ndarray,
    match: Optional[SpeakerMatch],
    duration_sec: float,
    utterance_id: Optional[str],
    elapsed: float,
) -> Optional[SpeakerMatch]:
    """Профиль без имени незнакомому голосу и его результат ``enroll`` (узнанному и спорному — нет)."""
    enrolled = unnamed_voice.enroll(node, embedding, match, duration_sec)
    if enrolled is not None:
        node.get_logger().info(_verdict_line(match, None, elapsed, enrolled))
        node._publish_result(enrolled, source=SOURCE_ENROLL, utterance_id=utterance_id)
    return enrolled


def _publish_identified(
    node: "SpeakerIdNode",
    embedding: np.ndarray,
    match: Optional[SpeakerMatch],
    best: Optional[SpeakerMatch],
    duration_sec: float,
    utterance_id: Optional[str],
    elapsed: float,
) -> None:
    """Результат опознания фразы (кто говорит; профилей не меняет) и вердикт в лог.

    Имя не набрало уверенного счёта, а фраза короткая и человека узнали только что — имя подтверждает
    ``core/recent_voice.py`` (#4156).
    """
    name_decision = _name_decision(node, embedding, match)
    if name_decision == NAME_CONFIDENT:
        recent_voice.remember(node, match)
    else:
        familiar = recent_voice.confirmed(node, embedding, best, duration_sec)
        if familiar is not None:
            match, name_decision = familiar, NAME_CONFIDENT
    # Issue #3858 -- вердикт в логе строится ПОСЛЕ решения об имени и совпадает с опубликованным: харнесс
    # (must_not_identify_as, ADR-0134) читает эту строку как «кого робот опознал». Раньше строка печатала лучшего
    # кандидата до решения, и незнакомец в полосе сомнения значился «Борисом» в логе при name=None в результате.
    node.get_logger().info(_verdict_line(match, name_decision, elapsed))
    node._publish_result(
        match,
        name_decision=name_decision,
        utterance_id=utterance_id,
        inconclusive=node._inconclusive_reason(match, duration_sec),
        candidate=best,
    )


def _verdict_line(
    match: Optional[SpeakerMatch],
    name_decision: Optional[str],
    elapsed: float,
    enrolled: Optional[SpeakerMatch] = None,
) -> str:
    """Строка-вердикт ``👤 Speaker: ...`` -- ровно то, что опубликовано, а не лучший кандидат биометрии.

    ``👤 Speaker: 'Имя'`` -- имя названо вслух-безопасно (уверенное). Имя в полосе сомнения не публикуется
    (ADR-0123 §6, #2809), поэтому вердикт -- ``unknown`` с именем кандидата ПОСЛЕ слов (регэксп харнесса его не
    берёт). Профиль без имени (#3858) -- без кавычек: это не чьё-то имя.
    """
    if enrolled is not None:
        return f"👤 Speaker: безымянный профиль id={enrolled.speaker_id[:8]} (новый, кличка {enrolled.epithet!r}) ({elapsed:.0f} ms)"
    if match is None:
        return f"👤 Speaker: unknown ({elapsed:.0f} ms)"
    if not match.named:
        return (
            f"👤 Speaker: безымянный профиль id={match.speaker_id[:8]} (кличка {match.epithet!r}) "
            f"confidence={match.confidence:.3f} ({elapsed:.0f} ms)"
        )
    if name_decision not in (None, NAME_CONFIDENT):
        return (
            f"👤 Speaker: unknown ({elapsed:.0f} ms) -- имя не подтверждено ({name_decision}), "
            f"ближайший кандидат {match.name!r} confidence={match.confidence:.3f}"
        )
    return (
        f"👤 Speaker: '{match.name}' confidence={match.confidence:.3f} "
        f"({elapsed:.0f} ms)"
    )


def _published_epithet(
    match: SpeakerMatch, decision: Optional[str] = None
) -> Optional[str]:
    """Кличка, которая уходит в ``SpeakerResult`` (ADR-0164 этап 3, #3781 п.4); ``None`` — клички нет.

    Плейсхолдер «незнакомца» (``epithets.is_stranger_epithet``, старая LLM-кличка «Незнакомец» у ``c9e981cb``) —
    не кличка: тёзок не различает. Спорная фраза (``contested``) не приписана ни одному профилю, кличка ближайшего
    из них — чужая. Решает код здесь, у издателя: потребители получают уже чистое поле.
    """
    if decision == NAME_TENTATIVE_CONTESTED or epithets.is_stranger_epithet(
        match.epithet
    ):
        return None
    return match.epithet


def _unnamed_payload(
    match: SpeakerMatch, utterance_id: Optional[str], source: Optional[str]
) -> Tuple[dict, str]:
    """#3858: результат «голос известен, имени нет» -- ``name=None``, кличка и ``speaker_id`` профиля.

    Гипотез имени (``tentative_*``) нет: безымянному профилю предлагать нечего. Диалог видит собеседника с
    ``speaker_id`` и без имени -- состояние «знаком, не представлялся». Возвращает ``(payload, строка лога)``.
    """
    epithet = _published_epithet(match)
    payload = {
        "is_known": True,
        "speaker_id": match.speaker_id,
        "name": None,
        "confidence": round(match.confidence, 4),
        "epithet": epithet,
    }
    if utterance_id:
        payload["utterance_id"] = utterance_id
    if source:
        payload["source"] = source
    line = (
        f"📢 Publishing: is_known=true name=None (профиль без имени, #3858) "
        f"epithet={epithet!r} conf={match.confidence:.3f} source={source!r}"
    )
    return payload, line


def _unknown_payload(
    utterance_id: Optional[str],
    inconclusive: Optional[str],
    candidate: Optional[SpeakerMatch],
) -> Tuple[dict, str]:
    """Результат «не узнал» (``is_known=false``) + строка лога; ``inconclusive`` -- «не смог оценить» (#2863)."""
    payload = {"is_known": False}
    if utterance_id:
        payload["utterance_id"] = utterance_id
    if inconclusive:
        payload["inconclusive"] = True
        payload["reason"] = inconclusive
    payload.update(_candidate_fields(candidate))
    line = "📢 Publishing: is_known=false" + (
        f" (inconclusive: {inconclusive}, issue #2863)" if inconclusive else ""
    )
    return payload, line


def _named_payload(
    match: SpeakerMatch,
    source: Optional[str],
    name_decision: Optional[str],
    utterance_id: Optional[str],
    *,
    band_high: float,
) -> Tuple[dict, str]:
    """Результат узнанного профиля С именем + строка лога (решение об имени -- см. ``SpeakerIdNode._publish_result``)."""
    if source:
        confident = True
        decision = NAME_CONFIDENT
    else:
        decision = name_decision or (
            NAME_CONFIDENT if match.confidence >= band_high else NAME_TENTATIVE_SINGLE
        )
        confident = decision == NAME_CONFIDENT
    published_name = match.name if confident else None
    epithet = _published_epithet(match, decision)
    payload = {
        "is_known": True,
        "speaker_id": match.speaker_id,
        "name": published_name,
        "confidence": round(match.confidence, 4),
        # Issue #1787 — внутренняя кличка. None до первой реплики
        # (профиль из старой БД) — потребитель обязан это терпеть.
        "epithet": epithet,
    }
    # Issue #2829 (ADR-0131) — id фразы, для которой это результат
    # биометрии. Добавляем только когда он есть — старые/тестовые
    # пути без utterance_id получают payload байт-в-байт как
    # раньше (см. test_issue_2809_low_confidence_speaker_does_not_leak_name.py).
    if utterance_id:
        payload["utterance_id"] = utterance_id
    if source:
        payload["source"] = source
    if not confident:
        payload["tentative_conf"] = round(match.confidence, 4)
        payload["tentative_kind"] = decision
        if decision == NAME_TENTATIVE_SINGLE:
            payload["tentative_name"] = match.name
    line = (
        f"📢 Publishing: is_known=true name={published_name!r} "
        f"epithet={epithet!r} conf={match.confidence:.3f}"
        + ("" if confident else f" (name suppressed: {decision}, issue #2809)")
        + (f" source={source!r}" if source else "")
    )
    return payload, line


def _publish_speaker_result(pub, payload: dict) -> None:
    """Типизированная публикация ``SpeakerResult`` (ADR-0150 PR-2).

    Словарь собирает вызывающий, соответствие ключ <-> поле знает один
    модуль - ``rob_box_core.speaker_wire``. Функция модуля, а не метод:
    класс под бюджетом размера (ADR-0145).
    """
    pub.publish(fill_speaker_result(SpeakerResult(), payload))


# #5019 — машинная причина ``register_error``, когда регистрация умерла не на короткой фразе.
# Поле ``error`` уже есть в ``SpeakerResult`` (``speaker_wire._STR_KEYS``): нового поля нет,
# ``dialogue.register_outcome`` читает его как причину ``rejected``. ``too_short`` остаётся
# у своего обработчика и сюда не попадает.
_REGISTER_ERROR_DB = "db_error"
_REGISTER_ERROR_INTERNAL = "internal"


def _register_failure_reason(exc: BaseException) -> str:
    """``sqlite3.Error`` (нет таблицы, ``database is locked``) — ``db_error``; всё остальное — ``internal``."""
    return (
        _REGISTER_ERROR_DB
        if isinstance(exc, sqlite3.Error)
        else _REGISTER_ERROR_INTERNAL
    )


def _watch_pool_task(future, logger) -> None:
    """Повесить лог необработанной ошибки, если ``submit`` вернул настоящий ``Future`` (#5019).

    Синхронная заглушка пула возвращает ``None`` — колбэка нет, и это не ошибка.
    Функция модуля: ``getattr`` в методе класса поднял бы WMC (ADR-0145).
    """
    add = getattr(future, "add_done_callback", None)
    if add is not None:
        add(lambda done: _log_pool_task_error(logger, done))


def _log_pool_task_error(logger, future) -> None:
    """Необработанное исключение задачи пула — в ROS-лог, не в молчаливый ``Future``.

    ``ThreadPoolExecutor`` сам исключение поданной функции не пишет. Успех (``None`` и любой
    возврат без исключения) сюда не попадает: ``exception()`` тогда ``None``. Отмена — тоже молча.
    """
    if future.cancelled():
        return
    exc = future.exception()
    if exc is None:
        return
    logger.error(
        f"❌ [issue #5019] задача пула speaker_id умерла без обработки: "
        f"{type(exc).__name__}: {exc}"
    )


def _submit_logged(executor, logger, fn, *args):
    """``executor.submit`` плюс ``add_done_callback`` на необработанное исключение (#5019).

    Форма та же, что у ``ThreadPoolExecutor.submit``: ``fn`` или ``fn, *args``. Ноль аргументов
    нужен ``echo_window.listen`` (он передаёт ``submit`` как одноаргументный вызываемый). Успешная
    задача колбэк не логирует — см. :func:`_log_pool_task_error`.

    Синхронная заглушка пула в тестах вызывает ``fn`` сразу и возвращает ``None`` — колбэка у неё
    нет, и вешать его не на что. Настоящий ``Future`` колбэк получает.
    """
    future = executor.submit(fn, *args)
    _watch_pool_task(future, logger)
    return future


def _bound_pool_submit(node):
    """Одноаргументный ``submit`` для ``echo_window.listen`` и прогрева (#5019).

    Не лямбда: flake8 E731. Не метод класса: класс на храповике размера (ADR-0145).
    """

    def submit(fn, *args):
        return _submit_logged(node._executor, node.get_logger(), fn, *args)

    return submit


def _pool_submit(node, fn, *args):
    """Пул ноды с логом необработанного исключения (#5019).

    ``__init__`` кладёт ``_submit``. Тесты собирают ноду через ``object.__new__`` и сами
    подставляют ``_executor`` — тогда обёртка собирается здесь, без нового метода класса
    (класс на храповике размера, ADR-0145).
    """
    submit = getattr(node, "_submit", None)
    if submit is None:
        submit = _bound_pool_submit(node)
        node._submit = submit
    return submit(fn, *args)


def _persist_registration(
    node, name, embedding, speaker_id, duration_sec, utterance_id
) -> bool:
    """Запись регистрации. Исключения не ловит — их публикует :func:`_observe_register` (#5019).

    Функция модуля, не метод: класс на храповике размера (ADR-0145), а новый ``except``
    в методе поднял бы WMC.
    """
    if speaker_id is None and _settled_by_voice(
        node, name, embedding, duration_sec, utterance_id
    ):
        return True
    outcome = node._db.register_or_merge(
        name, embedding, speaker_id=speaker_id, duration_sec=duration_sec
    )
    sid, reused = outcome
    if outcome.claimed_unnamed:
        node.get_logger().info(
            f"🏷️ [issue #3858] '{name}' представился — имя присвоено профилю без имени (id={sid[:8]}), "
            "дубля нет, кличка и накопленное остались"
        )
    elif reused:
        node.get_logger().info(
            f"🔗 Speaker '{name}' merged into existing profile (id={sid[:8]}) "
            "— voice matched an already-known speaker, no duplicate created"
        )
    elif outcome.name_conflict:
        # #5019: строка обязана уйти в ROS-лог. ``logging`` модуля БД в docker logs не попадает
        # (комментарий выше, run 35667281570), а паттерн 2 акта 2c читает именно эту строку.
        node.get_logger().warning(_conflict_log_line(name, outcome))
    else:
        node.get_logger().info(f"✅ Speaker '{name}' registered (id={sid[:8]})")
    # Issue #1787 — новый профиль сразу получает внутреннюю кличку.
    node._ensure_epithet(sid)
    # Publish a registration-ack so dialog_node can confirm verbally
    ack_payload = {
        "event": "registered",
        "name": name,
        "speaker_id": sid,
        "reused_profile": reused,
        "utterance_id": utterance_id,
    }
    if outcome.name_conflict:
        # ADR-0127 — dialog_node получает повод переспросить («я уже
        # знаю голос, похожий на твой — вы разные люди?»), а разбор
        # прогона получает машиночитаемый след конфликта.
        ack_payload["voice_conflict"] = {
            "name": outcome.conflict_name,
            "speaker_id": outcome.conflict_speaker_id,
            "score": round(float(outcome.conflict_score), 4),
        }
    if outcome.name_twin:
        # Issue #2747 — зеркальный повод: имя совпало, голос не
        # дотянул. Профиль заведён отдельный (данные целы, инвариант
        # ADR-0127), но по одному голосу не понять, тот же это человек
        # или тёзка, — пусть спросит вслух.
        node.get_logger().warning(
            f"👥 имя '{name}' уже есть у профиля "
            f"id={outcome.twin_speaker_id[:8]}, но голос не дотянул до "
            f"порога слияния (score="
            f"{'н/д' if outcome.twin_score is None else round(outcome.twin_score, 3)}"
            f") — завёл отдельный id={sid[:8]}. Если это один человек, "
            f"склеить: ros2 topic pub /voice/speaker/merge std_msgs/String "
            f'\'{{"src_speaker_id": "{sid}", '
            f'"dst_speaker_id": "{outcome.twin_speaker_id}"}}\''
        )
        ack_payload["name_twin"] = {
            "name": outcome.twin_name,
            "speaker_id": outcome.twin_speaker_id,
            "score": (
                None
                if outcome.twin_score is None
                else round(float(outcome.twin_score), 4)
            ),
        }
    _publish_speaker_result(node._result_pub, ack_payload)

    # Issue #2748 — до этой правки нода НИЧЕГО не публиковала в момент
    # регистрации, КРОМЕ служебного ack выше (``event: "registered"``),
    # который dialog_node намеренно трактует как «не сигнал присутствия»
    # (см. его код) — то есть vision_face_node._on_speaker_result (гейт на
    # ``payload.get('is_known')``) никогда не видел момент регистрации,
    # и имя не долетало до лицевой записи, даже когда в кадре было
    # ровно одно лицо. Публикуем ВТОРЫМ, отдельным сообщением полноценный
    # SpeakerMatch с ``source="register"`` — по форме неотличимый от
    # обычного identify()-результата (совместим с dialog_node /
    # mcp_server / vision_face_node без правок их парсинга), но с
    # пометкой источника: имя названо самим человеком, доверия к нему
    # больше, чем к косинусу (issue #2747 — тот же самый голос сразу
    # после регистрации сам по себе НЕ всегда набирает калиброванный
    # identify_threshold).
    #
    # threshold=0.0 — принудительно берём self-similarity: embedding
    # только что записан В ГАЛЕРЕЮ sid (внутри register_or_merge →
    # register() чуть выше), поэтому лучший кандидат — ГАРАНТИРОВАННО
    # sid с cosine≈1.0 (сравнение вектора с самим собой).
    self_match = node._db.identify(embedding, threshold=0.0)
    if self_match is not None:
        node._publish_result(self_match, source="register", utterance_id=utterance_id)
        recent_voice.remember(node, self_match)
        # Issue #2747 — открываем growth-сессию: следующие реплики,
        # идущие подряд без большого разрыва (см.
        # _apply_growth_session), будут считаться принадлежащими
        # ЭТОМУ спикеру и дописываться в его галерею — не по похожести
        # голоса, а по факту «только что явно представился». Имя берём
        # из ``self_match.name`` (каноническое написание из БД), а не
        # из аргумента ``name`` — при reuse-слиянии (ADR-0127) они
        # могут отличаться регистром/пробелами, и register() внутри
        # append_reference_embedding() иначе залогировал бы это как
        # неожиданное переименование.
        node._growth_session = {
            "speaker_id": sid,
            "name": self_match.name,
            "last_utterance_at": time.time(),
            "count": 0,
        }
    else:  # pragma: no cover — не должно происходить: sid только что создан
        node.get_logger().warning(
            f"⚠️ [issue #2748] Не удалось получить self-match для только "
            f"что зарегистрированного '{name}' (id={sid[:8]}) — "
            f"is_known=true не опубликован, слияние с лицом пропущено, "
            f"growth-сессия не открыта"
        )
    return True


def _observe_register(
    node, name, embedding, speaker_id, duration_sec, utterance_id, persist
):
    """Старт, затем тело; любое исключение — ROS-лог и один ``register_error`` (#5019).

    ``persist`` — тело регистрации (первый SQL внутри него), зовётся с теми же аргументами.
    Строка «стартовал» пишется до вызова: очередь и смерть на SQL различимы по логу. ``AudioTooShortError``
    остаётся warning + ``too_short`` (один ack). Прочее — error + ``db_error``/``internal``.
    Функция модуля, не метод: класс на храповике размера (ADR-0145).
    """
    node.get_logger().info(
        f"▶️ [issue #5019] _do_register started name={name!r} utterance_id={utterance_id}"
    )
    try:
        return persist(node, name, embedding, speaker_id, duration_sec, utterance_id)
    except _se_mod.AudioTooShortError as exc:
        node.get_logger().warning(
            f"⚠️ [issue #2769] Registration of '{name}' rejected — "
            f"audio too short for a reliable anchor: "
            f"{exc.duration_sec:.2f}s < {exc.min_required_sec:.1f}s "
            "required. Профиль НЕ создан — прошу повторить фразу."
        )
        _publish_speaker_result(
            node._result_pub,
            {
                "event": "register_error",
                "error": "too_short",
                "name": name,
                "duration_s": round(exc.duration_sec, 2),
                "min_required_s": exc.min_required_sec,
                "utterance_id": utterance_id,
            },
        )
        return False
    except ValueError:
        # Мусорное имя («Зовут») — отказ валидатора, не сбой БД: профиль не пишется,
        # исключение всплывает как раньше (test_junk_name_does_not_rename, #4054).
        raise
    except (
        Exception
    ) as exc:  # noqa: BLE001 — любое кроме too_short: ack, не молчание (#5019)
        reason = _register_failure_reason(exc)
        node.get_logger().error(
            f"❌ [issue #5019] Registration of '{name}' failed "
            f"utterance_id={utterance_id} reason={reason}: {type(exc).__name__}: {exc}"
        )
        _publish_speaker_result(
            node._result_pub,
            {
                "event": "register_error",
                "error": reason,
                "name": name,
                "utterance_id": utterance_id,
            },
        )
        return False


def _conflict_log_line(name: str, outcome) -> str:
    """Строка конфликта имён для ``get_logger()`` ноды (ADR-0127, #5019).

    Харнесс марафона читает ``docker logs`` (stdout ROS-логгера), а не ``logging`` модуля БД.
    Поэтому доказательство «завожу отдельный профиль» обязано жить здесь: без него паттерн 2
    акта 2c не видит отказ сесть на чужой безымянный профиль (n721, cos ниже порога слияния).
    Имя конфликта может быть пустым: безымянный профиль именем не называется.
    """
    shown = outcome.conflict_name or "безымянный профиль"
    bound = (
        ">="
        if (outcome.conflict_score or 0.0) >= _se_mod.REGISTER_MATCH_THRESHOLD
        else "<"
    )
    src = outcome.speaker_id
    dst = outcome.conflict_speaker_id
    return (
        f"⚠️ Speaker '{name}' (id={src[:8]}) — голос похож на уже "
        f"известного '{shown}' (id={dst[:8]}, "
        f"score={outcome.conflict_score:.3f} {bound} порога слияния), но "
        f"регистрируют как '{name}' — конфликт имён, слияния НЕ делаю, завожу отдельный профиль "
        "и НЕ переименовываю чужой "
        "(ADR-0127). Если это один человек — склеить вручную через "
        f'/voice/speaker/merge {{"src_speaker_id": "{src}", "dst_speaker_id": "{dst}"}}'
    )


# ── #4054 (решение Шифу 27.10, порт #3801 в v2): один голос — одна личность ──────────────────────────────────────
# Голос фразы регистрации уверенно узнан как профиль P под именем Y, а человек называет себя X («я Тамара, мы не
# знакомы, запомни мой голос», «меня зовут Денчик» при профиле «Эйджик») — это поправка имени, а не второй человек:
# P переименовывается Y → X, второго профиля нет. Биометрия — источник правды; похожие голоса разных людей пока
# терпим (Шифу 27.10). Решает код здесь, у владельца голосов, а не LLM и не диалог: правило одно для v1 и v2.
def _voice_owner(
    node: "SpeakerIdNode", name: str, embedding: np.ndarray
) -> Optional[SpeakerMatch]:
    """Профиль, который биометрия УВЕРЕННО узнаёт в фразе регистрации под ДРУГИМ именем, — его и переименовывать.

    «Уверенно» — тот же исход :func:`classify_name_confidence` (``confident``, порог ``name_confidence_band_high``),
    с которым имя этой фразы публикуется вслух; нового порога нет. ``None`` — голос не узнан или узнан в полосе
    сомнения (single/contested: регистрация как раньше, ADR-0127; решения 26.10 #3993/#3858 — без вопросов), профиль
    безымянный (#3858: имя ему присвоит ``register_or_merge``) или имя то же (#2863 «уже знаю» / дописать в профиль).
    """
    match = node._db.identify(embedding)
    if match is None or _se_mod._same_speaker_name(match.name, name):
        return None
    return match if _name_decision(node, embedding, match) == NAME_CONFIDENT else None


def _rename_by_voice(
    node: "SpeakerIdNode", owner: SpeakerMatch, name: str, utterance_id: Optional[str]
) -> bool:
    """Переименовать уверенно узнанный профиль ``owner`` в ``name`` вместо второго профиля (:func:`_voice_owner`).

    ``speaker_id`` тот же — эмбеддинги, кличка и факты памяти остаются у профиля. Ack — обычный ``registered`` этого
    профиля с ``new_name`` («регистрация переименовала профиль голоса»): по нему фразу «мы знакомы» строит код
    (``register_speaker`` → ``identity.done.renamed``), а не LLM. Дальше — как после регистрации: результат фразы с
    ``source="register"`` (новое имя доезжает до диалога; ``FaceStore`` берёт его, только если в кадре ровно одно лицо
    этого голоса — ``FaceRecognizer.note_voice_identification``, иначе лицо остаётся под старым именем, как и при
    ``/voice/speaker/rename``) и growth-сессия владельца под новым именем. Имя уже носит ДРУГОЙ профиль — переименование
    всё равно идёт (голос фразы — этот профиль), а тёзки видны в логе предупреждением с подсказкой склейки
    (:func:`_namesake`): склеивать молча нельзя — слияние необратимо (ADR-0127). ``False`` — имя мусорное или профиля
    уже нет: решает обычный путь регистрации.
    """
    clean = _se_mod._validate_speaker_name(name)
    twin = _namesake(node, owner.speaker_id, clean) if clean else None
    if not clean or not node._db.rename(owner.speaker_id, clean):
        return False
    node.get_logger().info(
        f"✏️ [#4054] один голос — одна личность: голос фразы уверенно {owner.name!r} (id={owner.speaker_id[:8]}, "
        f"score={owner.confidence:.3f}), назвался {clean!r} — профиль переименован {owner.name!r} → {clean!r}, "
        "второй профиль не заводится"
    )
    if twin is not None:
        node.get_logger().warning(
            f"👥 [#4054] имя {clean!r} уже было у профиля id={twin[:8]} — теперь два профиля {clean!r} (тёзки); голос "
            f"фразы уверенно id={owner.speaker_id[:8]}. Если это один человек — склеить вручную: "
            f"merge_speakers(src={twin}, dst={owner.speaker_id})"
        )
    _publish_speaker_result(
        node._result_pub,
        {
            "event": "registered",
            "name": clean,
            "speaker_id": owner.speaker_id,
            "reused_profile": True,
            "new_name": clean,
            "utterance_id": utterance_id,
        },
    )
    renamed = replace(owner, name=clean)
    node._publish_result(renamed, source="register", utterance_id=utterance_id)
    recent_voice.remember(node, renamed)
    node._open_growth_session(owner.speaker_id, clean)
    node._growth_session["name"] = clean  # сессия могла быть открыта под старым именем
    return True


def _namesake(node: "SpeakerIdNode", speaker_id: str, name: str) -> Optional[str]:
    """``speaker_id`` другого профиля с именем ``name`` (сравнение как у ``register_or_merge``: без регистра и
    пробелов) или ``None``: переименование в это имя сделает тёзок (ревью PR #4087)."""
    return next(
        (
            p["id"]
            for p in node._db.list_speakers()
            if p["id"] != speaker_id and _se_mod._same_speaker_name(p["name"], name)
        ),
        None,
    )


def _settled_by_voice(
    node: "SpeakerIdNode",
    name: str,
    embedding: np.ndarray,
    duration_sec: Optional[float],
    utterance_id: Optional[str],
) -> bool:
    """Регистрацию решил голос самой фразы, нового профиля нет (``True``, ack уже отправлен): фраза уже узнана под
    этим именем (#2863, «уже знаю») или уверенно узнана под другим — переименование (#4054).
    """
    known = node._already_known_as(name, embedding, duration_sec)
    if known is not None:
        node._ack_already_known(known, utterance_id)
        return True
    owner = _voice_owner(node, name, embedding)
    return owner is not None and _rename_by_voice(node, owner, name, utterance_id)


class _E2EStampedPublisher:
    """Издатель ``SpeakerResult``, ставящий метку ``e2e_db`` на КАЖДОЕ сообщение (#3876).

    Профили e2e-БД синтетические («Саша», «Борис»); потребители, пишущие имя в
    постоянное хранилище (галерея лиц), не должны принимать их за живых людей.
    Метку ставит единственная точка выхода, а не семь мест публикации.
    """

    def __init__(self, pub, is_e2e) -> None:
        self._pub = pub
        self._is_e2e = is_e2e

    def publish(self, msg) -> None:
        msg.e2e_db = bool(self._is_e2e())
        self._pub.publish(msg)

    def __getattr__(self, name):
        return getattr(self._pub, name)


class SpeakerIdNode(Node):
    """Voice-based speaker identification node."""

    # #3858: узлы, собранные без __init__ (тесты через object.__new__), безымянных профилей не заводят.
    _unnamed_profiles_enabled: bool = False
    _unnamed_profiles_max: int = _se_mod.UNNAMED_PROFILES_MAX

    def __init__(self) -> None:
        super().__init__("speaker_id_node")

        # ── Parameters ────────────────────────────────────────────────────────
        self.declare_parameter("db_path", "/data/speakers.db")
        self.declare_parameter("identify_threshold", 0.72)
        # Issue #2809 -- называть имя спикера (Spkr-тег в user_input,
        # <user_profile><name> в system_context) можно не при любом
        # match >= identify_threshold=0.72 (та решает более дешёвую
        # задачу "is_known да/нет" -- нужна хоть какая-то
        # персонализация, эпитет, счётчик реплик).
        #
        # Первая версия этого фикса (плоский порог 0.85) была ОТКАЧЕНА
        # после ревью координатора: живой хозяин 23.09 даёт 0.708-0.856
        # за сессию, из них только 1 узнавание из 5 выше 0.72 -- с
        # порогом 0.85 его бы не называли по имени НИКОГДА (а имя не
        # доехало бы и до vision_face, см. ADR-0123 §6 / issue #2771).
        # Плоский порог бьёт по живым людям и по синтетическому
        # импостору ОДИНАКОВО, хотя это разные распределения.
        #
        # Вместо порога -- "зона сомнения + разрыв до другого человека":
        #   score >= identify_threshold И
        #     score >= name_confidence_band_high -> имя (уверенно похоже);
        #       кроме ничьей: второй профиль ближе name_tie_gap (#4156);
        #     (issue #2889: правило "gap >= name_confidence_min_gap ->
        #       имя" снято -- незнакомец Гена 0.777 vs 0.611, gap 0.166,
        #       был назван "Борисом"; ни одна живая точка на него не
        #       опиралась, см. classify_name_confidence);
        #     иначе -> имя не публикуется (is_known=True, name=None) --
        #       "гипотеза", не факт (см. _is_name_confident,
        #       _gap_to_other_name ниже).
        #
        # Почему разрыв меряется до кандидата с ДРУГИМ именем, а не до
        # второго по счёту: у одного человека в галерее бывает НЕСКОЛЬКО
        # профилей под одним именем (issue #2747, живой "Дэнчик" --
        # 1ae4b0ac + c9e981cb) -- gap между дублями той же личности не
        # говорит о риске назвать чужого, только между best и ближайшим
        # РЕАЛЬНЫМ конкурентом.
        #
        # Калибровка на живых и синтетических данных 23.09 (develop
        # 816013f92, .hermes/research или docs/plans -- полная таблица
        # прогнана в test_issue_2809_..._does_not_leak_name.py):
        #   импостор n210 (synth "Гриша"~"Захар" vs галерея):
        #     best='Борис' 0.780, second='Саша' 0.653, gap=0.127 (речь
        #     6.03s) -> band [0.72,0.80), gap < 0.15 -> tentative (верно
        #     -- разные люди).
        #   импостор n204 (synth "Борис" vs галерея из одной "Саши"):
        #     best='Саша' 0.723, конкурента нет -> band, нет
        #     разноимённого конкурента -> tentative (верно).
        #   синтетика "своя" (Борис/Саша против собственных профилей):
        #     0.836-0.961, ВСЕ >= band_high=0.80 -> имя, независимо от
        #     gap (верно).
        #   живой хозяин "Дэнчик" (два профиля под одним именем в базе):
        #     0.771/0.757 -- band, конкурента с ДРУГИМ именем нет (два
        #     кандидата -- оба "Дэнчик") -> tentative; 0.856/0.812 (та
        #     же сессия) -> имя (>= band_high). Компромисс, честно
        #     озвученный координатором: пока в базе только один
        #     реальный человек, 0.723 чужого и 0.757 своего по сырому
        #     косинусу неотличимы -- нормировка по когорте (AS-norm,
        #     VoxWatch https://arxiv.org/abs/2307.00169) решила бы это
        #     лучше, но это отдельная задача (см. _log_identify_candidates
        #     ниже -- туда добавлен только диагностический лог AS-norm,
        #     не влияющий на решение).
        #   0.43-0.72 (утро/шум) -- ниже identify_threshold, is_known
        #     остаётся False, эта логика вообще не запускается.
        #
        # Источники по самим числам 0.80/0.15 (эмпирика, не строгий
        # вывод -- дальнейшая калибровка see AS-norm выше):
        #   resemblyzer/GE2E: свой голос обычно 0.8-0.95 космос, чужой
        #   0.3-0.6, 0.6-0.8 -- зона неопределённости; надёжность падает
        #   на клипах короче ~2.6s (CEUR Vol-4164 paper7,
        #   https://ceur-ws.org/Vol-4164/paper7.pdf); сокращение тестовой
        #   речи 3.6s->2.05s даёт +46% EER
        #   (https://arxiv.org/abs/1810.10884). Сырой косинус resemblyzer
        #   не калиброван (issue #42 в апстриме: разнополые голоса дали
        #   0.88 -- https://github.com/resemble-ai/Resemblyzer/issues/42).
        self.declare_parameter("name_confidence_band_high", 0.80)
        self.declare_parameter("name_confidence_min_gap", 0.15)
        self.declare_parameter("name_tie_gap", NAME_TIE_GAP)
        self.declare_parameter("recent_voice_window_sec", recent_voice.WINDOW_SEC)
        self.declare_parameter("voice_model_profile", "")
        # Issue #2829 (ADR-0131 PR-2, координатор-ревью) -- нижний порог
        # для решения "эта реплика похожа на владельца growth-сессии
        # достаточно, чтобы дописать её в галерею". Калибровка 23.09:
        # живой голос хозяина 0.708-0.856 (утром при плохом канале
        # 0.43-0.63), синтетические чужие голоса против владельца
        # 0.53-0.73 -- распределения пересекаются, идеального порога нет
        # (тот же вывод, что и у IDENTIFY_THRESHOLD/#2747), но 0.65 режет
        # БОЛЬШЕ чужих голосов, чем упускает живых: из живого диапазона
        # хозяина теряем только утренний хвост при плохом канале (честная
        # цена -- лучше не вырасти, чем отравить галерею чужим голосом).
        self.declare_parameter("growth_owner_min_score", 0.65)
        # Issue #2863 — сколько РЕЧИ (voiced_sec после VAD) нужно, чтобы
        # «не узнал» считалось оценкой «это кто-то другой», а не «не смог
        # оценить». Ниже порога unknown публикуется с inconclusive=true, и
        # потребители (mcp_server, dialog_node) не сбрасывают текущего
        # узнанного диктора. Своего порога «достаточно для оценки» у
        # identify() не было: MIN_AUDIO_DURATION_SEC=0.3с — пол для самого
        # эмбеддинга по ОКНУ записи (комментарий там прямо говорит, что
        # надёжности он не обещает), MIN_REGISTER_AUDIO_DURATION_SEC=3.0с —
        # гейт эталона. 1.0с — нижняя граница «less dependable» клипов из
        # того же обзора (CEUR Vol-4164, см. speaker_embeddings); живые
        # сбросы из issue — 0.36с и 0.69с речи.
        self.declare_parameter("identify_min_voiced_sec", 1.0)
        # Issue W5-4 + #2348 — отдельный, более строгий порог для решения
        # «слить с существующим профилем при регистрации vs завести новый»
        # внутри register_or_merge(). Калибровка по
        # .hermes/research/cosine_distributions/REPORT.md (n=280 same / n=666 cross,
        # 0.75 даёт TPR 53 % / FPR 3.9 % — компромисс между «поймать дубль» и
        # «не склеить разных людей»). См. speaker_embeddings.REGISTER_MATCH_THRESHOLD.
        self.declare_parameter("register_match_threshold", 0.75)
        # Issue #2747 — растущая галерея БЕЗ адаптивного порога (порог по
        # cosine пробовали и откатили — см. speaker_embeddings.
        # GALLERY_WARMUP_SIZE: same-voice/cross-voice распределения на
        # реальных данных робота пересекаются целиком, порог не разделяет).
        # Рост галереи теперь держится на непрерывности сессии диалога, а
        # не на похожести голоса — см. _apply_growth_session.
        self.declare_parameter("gallery_warmup_size", 5)
        # Issue #2747 — сколько секунд тишины между репликами ещё считается
        # «тот же непрерывный разговор» для growth-сессии. Значение — то же
        # 30 c, что уже используется этой нодой в другом месте для похожего
        # суждения «эмбеддинг ещё свежий/относится к текущему
        # взаимодействию» (``_MAX_EMBED_AGE_SEC``, ``_on_register_request``)
        # — переиспользуем существующую калибровку, а не придумываем новое
        # число.
        self.declare_parameter("gallery_growth_session_gap_sec", 30.0)
        # Issue #3858 (решение Шифу 22.10, «режим мастерской» для голоса) — незнакомому голосу заводим профиль БЕЗ
        # имени, с кличкой: следующая встреча узнаёт его, а когда человек представится, имя достаётся этому же
        # профилю. Пороги опознания (0.72) и слияния (0.75) не трогаются. Гейт — речь не короче
        # MIN_REGISTER_AUDIO_DURATION_SEC (как у регистрации по имени), лимит — старейший безымянный вытесняется
        # (#2779: не засорять speakers.db). 20 — запас на «день гостей» в мастерской, а не замеренное число.
        self.declare_parameter("unnamed_profiles_enabled", True)
        self.declare_parameter("unnamed_profiles_max", _se_mod.UNNAMED_PROFILES_MAX)
        # #6122 (вариант Б) — профиль без имени только голосу, который звал робота: решение ждёт текста фразы
        # (core/addressed_voice.py). false — любому незнакомому голосу, как раньше.
        self.declare_parameter("unnamed_profiles_addressed_only", True)
        # #3781 (ADR-0164 этап 8) — кличка голоса меняется по тому, что человек говорит: раз за встречу вопрос к
        # модели, не больше epithet_calls_per_hour в час (core/voice_epithet.py). Речь уходит в облако — это режим
        # мастерской; false — клички остаются словарными.
        self.declare_parameter("epithet_review_enabled", True)
        self.declare_parameter("epithet_calls_per_hour", 6)
        self.declare_parameter("sample_rate", 16000)
        self.declare_parameter("enabled", True)
        # Issue #1160 — Prometheus metrics endpoint. 9112 — speaker_id_node.
        self.declare_parameter("metrics_port", 9112)
        # Issue #2440 — путь к harness-БД фактов (harness_voice.db). Нужен
        # шву идентичности для переноса ФАКТОВ профиля при склейке (дефект C:
        # раньше merge переносил только эмбеддинги в speakers.db, а факты
        # оставались висеть под старым id). Тот же файл, что у dialog_node
        # (sqlite_db_path) — WAL допускает второе подключение на запись.
        self.declare_parameter("memory_db_path", "/data/harness_voice.db")
        # Issue #2751 — второй писатель фактов, вне шва идентичности:
        # MCP-инструмент memory_save пишет в voice_facts этого файла (не в
        # harness_voice.db выше). Пока обе БД живы (миграция #2000 не
        # доведена до конца, см. ADR-0128), merge() без этого пути молча
        # терял бы живые факты при склейке профилей. Умолчание — тот же файл,
        # что у mcp_server (rob_box_core.tools_db, #4082); задают только реплей/стенд.
        self.declare_parameter("voice_facts_db_path", tools_db_path())
        # Issue #2750 — изолированная БД дикторов для E2E-актов знакомства.
        # По умолчанию не используется: узел открывает db_path (боевую) при
        # старте и остаётся на ней, пока ``ros2 param set ... e2e_mode true``
        # не переключит его (см. parameters_callback / _apply_e2e_mode).
        # Раньше «чистую» БД для акта получали ssh-бэкапом+обнулением боевой
        # speakers.db (issue #2750) — здесь то же самое достигается без
        # единого прикосновения к боевому файлу.
        self.declare_parameter("e2e_db_path", "/data/speakers.e2e.db")
        # Runtime-переключатель (см. докстринг модуля). Bool, а не топик —
        # семейный шаблон уже есть в репозитории (``e2e_session_reset_token``
        # у dialog_node, ``ros2 param set`` из E2E-харнесса): синхронный
        # ответ вызывающему (успех/провал
        # виден тут же в exit-коде ``ros2 param set``), не требует своего
        # ROS-типа сообщения и не всплывает в seam_without_consumer как
        # «топик без потребителя», потому что consumer — сам параметр, а не
        # что-то, что сканер обязан находить отдельно.
        self.declare_parameter("e2e_mode", False)
        # Issue #2885 — прогрев resemblyzer в фоне сразу после старта
        # (по умолчанию True). Issue #2609 отложил его до первой фразы,
        # считая холодный первый embed «~2-3 с». Замер (#2885) показал
        # 40-60 с: почти всё время — первый вызов librosa (lazy-импорт
        # librosa.core/util + numba-компиляция его ufunc'ов; кэш numba
        # пишется в site-packages, в свежем контейнере его нет). Первая
        # фраза после рестарта уходила в LLM «unknown» (биометрия 41 с при
        # speaker_resolve_timeout 2.5 с). Ленивый режим экономил RSS
        # только до первой фразы — после неё модель в памяти всё равно, —
        # поэтому бюджет памяти он не уменьшал. False — вернуть ленивый
        # режим (ценой ~40 с на первой фразе).
        self.declare_parameter("resemblyzer_warmup_on_start", True)

        self._enabled: bool = self.get_parameter("enabled").value
        self._sample_rate: int = self.get_parameter("sample_rate").value
        db_path: str = self.get_parameter("db_path").value
        threshold: float = self.get_parameter("identify_threshold").value
        register_threshold: float = self.get_parameter("register_match_threshold").value
        # Issue #2809 -- см. declare_parameter выше.
        self._name_confidence_band_high: float = float(
            self.get_parameter("name_confidence_band_high").value
        )
        self._name_confidence_min_gap: float = float(
            self.get_parameter("name_confidence_min_gap").value
        )
        self._name_tie_gap: float = float(self.get_parameter("name_tie_gap").value)
        self._recent_voice_window_sec: float = float(
            self.get_parameter("recent_voice_window_sec").value
        )
        # Issue #2829 -- см. declare_parameter выше.
        self._growth_owner_min_score: float = float(
            self.get_parameter("growth_owner_min_score").value
        )
        # Issue #2863 -- см. declare_parameter выше.
        self._identify_min_voiced_sec: float = float(
            self.get_parameter("identify_min_voiced_sec").value
        )
        # Issue #3858 -- см. declare_parameter выше.
        self._unnamed_profiles_enabled: bool = bool(
            self.get_parameter("unnamed_profiles_enabled").value
        )
        self._unnamed_profiles_max: int = int(
            self.get_parameter("unnamed_profiles_max").value
        )
        gallery_warmup_size: int = int(self.get_parameter("gallery_warmup_size").value)
        self._growth_session_gap_sec: float = float(
            self.get_parameter("gallery_growth_session_gap_sec").value
        )

        if not self._enabled:
            self.get_logger().info("⚠️ speaker_id_node disabled via parameter")
            return

        # ── Speaker DB (thread-safe via lock) ─────────────────────────────────
        # Issue #2750 — db_path боевой (запоминаем отдельно от e2e_db_path,
        # чтобы _apply_e2e_mode мог вернуться на неё). self._db_lock
        # охраняет только САМУ замену self._db на новый объект — не каждое
        # обращение к нему (как и раньше: _process_utterance читает self._db
        # из executor-потока без блокировки, склейка/rename — из ROS-потока;
        # это тот же непокрытый гонками участок, что был до этой правки,
        # честно не расширяем его здесь).
        self._prod_db_path: str = db_path
        self._e2e_db_path: str = str(
            self.get_parameter("e2e_db_path").value or "/data/speakers.e2e.db"
        )
        self._e2e_mode_active: bool = False
        self._db_lock = threading.Lock()
        voice_model_name = _activate_voice_model(self)
        self._db = SpeakerDatabase(db_path)
        # Patch thresholds from parameters (модуль импортирован один раз на
        # уровне файла — как ``_se_mod``, так и ``SpeakerDatabase`` /
        # ``SpeakerMatch`` из того же объекта модуля, см. импорты вверху).
        _se_mod.IDENTIFY_THRESHOLD = threshold
        _se_mod.REGISTER_MATCH_THRESHOLD = register_threshold
        # Issue #2747 — см. declare_parameter выше.
        _se_mod.GALLERY_WARMUP_SIZE = gallery_warmup_size
        self.get_logger().info(
            f"✅ SpeakerDatabase opened: {db_path} voice_model={voice_model_name} "
            f"identify_threshold={threshold} register_match_threshold={register_threshold} "
            f"gallery_warmup_size={gallery_warmup_size} "
            f"gallery_growth_session_gap_sec={self._growth_session_gap_sec}"
        )
        # Issue #2750 — тот же шаблон, что dialog_node (e2e_session_reset_token)
        # и tts_node (volume_db и др.): валидирующий Humble-колбэк, тело
        # которого делает синхронный побочный эффект (там — перечитать
        # громкость/скорость, здесь — переоткрыть БД). Не топик: топик с
        # «стирает БД по одному сообщению без подтверждения» — bad seam
        # (seam_without_consumer справедливо считает Python-паблишера/
        # подписчика без второго конца новым швом; e2e_voice_test.sh — это
        # bash, сканер его не видит). ``ros2 param set`` синхронный,
        # возвращает успех/провал вызывающему в exit-коде — сильнее топика
        # даже без учёта сторожа.
        self.add_on_set_parameters_callback(self.parameters_callback)

        # Issue #2747 — growth-сессия: непрерывность диалога как якорь для
        # роста галереи ВМЕСТО акустического порога (см. большой
        # комментарий у speaker_embeddings.GALLERY_WARMUP_SIZE — порог по
        # cosine пробовали и откатили). Устанавливается в _do_register(),
        # продлевается/закрывается в _apply_growth_session(). None — нет
        # активной сессии (ничего не растим).
        self._growth_session: Optional[dict] = None

        # ── Pending registration ───────────────────────────────────────────────
        # Set when user says "запомни мой голос как [name]" via /voice/speaker/register.
        # The NEXT speech utterance will be registered under this name.
        self._pending_register_name: Optional[str] = None
        self._pending_register_lock = threading.Lock()

        # Recent embeddings ring-buffer: (timestamp, embedding, duration_sec,
        # utterance_id) — keep last 20 utterances. LLM may take 2-5s to call
        # register_speaker, so a single _last_embedding can be overwritten by
        # ambient noise. Keep a window instead. Issue #2769 — duration_sec
        # хранится вместе с эмбеддингом, чтобы register_speaker (приходит
        # позже, отдельным топиком) мог передать ЕЁ в
        # register_or_merge(duration_sec=...) — без этого поля гейт
        # MIN_REGISTER_AUDIO_DURATION_SEC нечем было бы проверить на этом
        # пути (в отличие от pending_name-ветки, где длительность известна
        # сразу в _process_utterance).
        #
        # Issue #2829 (ADR-0131 PR-2) — utterance_id добавлен четвёртым
        # полем: _on_register_request ищет эмбеддинг ИМЕННО той фразы, в
        # которой человек назвал своё имя (переданный dialog_node id
        # текущего хода), а не "самый свежий за MAX_EMBED_AGE_SEC от кого
        # угодно" (см. _on_register_request).
        self._recent_embeddings: Deque[
            Tuple[float, np.ndarray, float, Optional[str]]
        ] = collections.deque(maxlen=20)
        self._MAX_EMBED_AGE_SEC: float = 30.0
        # Issue #2829 — сколько ждём (короткий bounded retry, НЕ безлимитный
        # _pending_register_name) эмбеддинг фразы, если register_speaker
        # приехал чуть раньше, чем speaker_id_node успел досчитать
        # embedding для того же utterance_id (редкая гонка — обычно
        # dialog_node уже дождался ПОЛНОГО /voice/speaker/result этой же
        # фразы через UtteranceSpeakerRegistry.resolve() ДО вызова LLM/tool,
        # так что эмбеддинг почти всегда уже здесь).
        self._REGISTER_UTTERANCE_WAIT_SEC: float = 1.5
        self._REGISTER_UTTERANCE_POLL_SEC: float = 0.05

        # ── Thread pool for inference (non-blocking ROS callbacks) ────────────
        self._executor = ThreadPoolExecutor(
            max_workers=1, thread_name_prefix="speaker_id"
        )
        # #5019 — пул из одного воркера глотает необработанное исключение (Future его хранит,
        # в лог не пишет). Обёртка вешает done-callback: ошибка задачи видна в ROS-логе,
        # успех — нет. ``echo_window.listen`` зовёт submit одним аргументом — форма сохранена.
        # Атрибут, не метод: класс на храповике размера (ADR-0145), новый def поднял бы счётчик.
        self._submit = _bound_pool_submit(self)
        # Issue #2885 — прогрев уходит в ТОТ ЖЕ однопоточный executor, что
        # и _process_utterance: __init__ не ждёт его (подписки создаются
        # ниже сразу), а фраза, пришедшая до конца прогрева, встаёт в
        # очередь за ним и обрабатывается, а не теряется. Отдельный поток
        # не взят сознательно: _load_resemblyzer не под локом, два
        # параллельных первых вызова загрузили бы модель дважды.
        # Опт-аут (#2609, ленивый режим) — resemblyzer_warmup_on_start: false.
        if bool(self.get_parameter("resemblyzer_warmup_on_start").value):
            # Форма ``self._executor.submit(self._warmup)`` обязательна: приёмка #2609 ищет её
            # в AST ``__init__``. Колбэк — тот же лог необработанной ошибки, что у ``_submit`` (#5019).
            _watch_pool_task(self._executor.submit(self._warmup), self.get_logger())
            self.get_logger().info("🔥 voice model warmup started in background (issue #2885)")
        else:
            self.get_logger().info(
                "🪶 voice model warmup deferred to first embed_audio "
                "(resemblyzer_warmup_on_start=false: first phrase after "
                "restart will take ~40 s, issue #2885)"
            )

        # ── QoS ───────────────────────────────────────────────────────────────
        best_effort_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=5,
        )
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # ── Publishers ────────────────────────────────────────────────────────
        self._result_pub = _E2EStampedPublisher(
            self.create_publisher(SpeakerResult, "/voice/speaker/result", reliable_qos),
            lambda: self._e2e_mode_active,
        )
        # #3904 — эта нода владеет режимом e2e всего робота: последователи
        # (mcp_server) читают его из /e2e/mode, своих переключателей у них нет.
        self._e2e_owner = E2EModeOwner(self, lambda: self._e2e_mode_active)
        # Issue #1160 — Prometheus metrics endpoint. 9112 — speaker_id_node.
        # Запускаем сервер ТОЛЬКО если есть резёмблизер (иначе нода не даёт
        # идентификации, и метрики бесполезны). Порт читаем из параметра.
        metrics_port: int = int(self.get_parameter("metrics_port").value or 0)
        if metrics_port > 0 and is_metrics_enabled():
            if start_metrics_server(metrics_port):
                self.get_logger().info(
                    f"📊 Speaker-ID metrics server listening on :{metrics_port}/metrics"
                )
            else:
                self.get_logger().warning(
                    f"📊 Speaker-ID metrics port {metrics_port} not bound "
                    "(busy or prometheus_client missing)"
                )

        # ── Subscribers ────────────────────────────────────────────────────────
        self.create_subscription(
            AudioData,
            "/audio/speech_audio",
            self._on_speech_audio,
            best_effort_qos,
        )
        self.create_subscription(
            String,
            "/voice/speaker/register",
            self._on_register_request,
            reliable_qos,
        )
        self.create_subscription(
            String,
            "/voice/speaker/rename",
            self._on_rename_request,
            reliable_qos,
        )
        # Issue W5-4 — ручная склейка уже расползшихся дублей одного голоса
        # (например, найденных оператором через list_speakers): JSON
        # {"src_speaker_id": "...", "dst_speaker_id": "..."}.
        self.create_subscription(
            String,
            "/voice/speaker/merge",
            self._on_merge_request,
            reliable_qos,
        )
        # Issue #2747 — пока робот ГОВОРИТ, человек молчать обязан: это его
        # очередь слушать, а не признак того, что он ушёл. Без этой подписки
        # growth-сессия отмеряла разрыв от предыдущей реплики ЧЕЛОВЕКА, то
        # есть считала собственный монолог робота простоем, и на живом такте
        # диалога закрывалась по таймауту раньше, чем успевала дописать хоть
        # один эмбеддинг (прогон 35781881888: «закрыта по таймауту 33.7s» и
        # «61.7s», галереи Саши и Бориса остались по 1 вектору при потолке 5).
        # Конец речи — событие владельца речи SpeechEvent (ADR-0150 §10.1; String-топик v1 снят в PR-15 15-0c #3711).
        # Топик общий для всех агентов, speech_id нам не важен: любая
        # закончившаяся реплика робота означает, что очередь снова за человеком.
        self.create_subscription(
            SpeechEvent,
            speech_client.SPEECH_EVENT_TOPIC,
            on_speech_end(self._on_speech_end),
            reliable_qos,
        )
        # #4145 — эхо собственной речи робота не человек: фраза, звучавшая рядом с речью, опознаётся сразу, а профили
        # меняет только после вердикта stt_node «человек» (/voice/stt/utterance; /voice/stt/echo — эхо, нет вердикта
        # за срок — тоже не меняет), решение одно у stt_node.
        self._echo_verdicts = echo_window.listen(self, submit=self._submit)
        forget_voice.attach(self)  # «забудь меня» (#7152)
        addressed_voice.install(
            self, enabled=bool(self.get_parameter("unnamed_profiles_addressed_only").value), submit=self._submit
        )
        voice_epithet.install(self, submit=self._submit)
        self.get_logger().info("🎙️ speaker_id_node ready")

    # ── Callbacks ─────────────────────────────────────────────────────────────

    def _warmup(self) -> None:
        """Прогнать через модель голоса шум, чтобы первая настоящая фраза не ждала холодного старта."""
        import time as _time

        t0 = _time.monotonic()
        # Issue #1101 — was feeding 1 second of silence (``bytes(16000 * 2)``
        # = int16 zeros). ``resemblyzer.audio.preprocess_wav`` divides RMS
        # into int16_max inside ``log10`` → ``RuntimeWarning: divide by
        # zero encountered in log10`` + ``invalid value encountered in
        # multiply`` + empty output array (the embedding call silently
        # returned). Use a noise-shaped warmup so RMS > 0 and the
        # model loads cleanly.
        rng = np.random.default_rng(42)
        warmup = rng.normal(0, 0.05, 16000).clip(-1, 1).astype(np.float32)
        pcm16 = (warmup * 32767).astype(np.int16).tobytes()
        # Issue #2885 — прогрев обязан пройти ВЕСЬ путь реальной фразы
        # (librosa → VAD → модель голоса): главные ~40 с холодного старта —
        # первый вызов librosa/numba, а не загрузка модели. Замер: этот
        # буфер доходит до энкодера (речь=0.99s), следующая 9-с фраза —
        # 315 ms. Если когда-нибудь перестанет (None) — warning в логе,
        # а не молчаливый «прогрет».
        result = self._db.embed_audio_ex(pcm16, sample_rate=16000)
        elapsed_ms = int((_time.monotonic() - t0) * 1000)
        if result is None:
            self.get_logger().warning(
                f"⚠️ voice model warmup did NOT reach the model ({elapsed_ms} ms) — "
                "first phrase may still pay the cold start (issue #2885)"
            )
            return
        self.get_logger().info(
            f"🔥 voice model warmup done: {voice_model.active().name} ({elapsed_ms} ms, "
            f"речь={result.voiced_sec:.2f}s)"
        )

    def _on_speech_audio(self, msg: AudioData) -> None:
        """Received a complete speech utterance — run inference asynchronously."""
        pcm_bytes = bytes(msg.data)
        # Issue #2829 (ADR-0131) — utterance_id считается из ТЕХ ЖЕ байт,
        # что и в stt_node._publish_utterance_id (одинаковый хеш без
        # какой-либо координации между нодами — оба читают
        # /audio/speech_audio).
        utterance_id = compute_utterance_id(pcm_bytes)
        self.get_logger().info(
            f"🎤 Received speech audio: {len(pcm_bytes)} bytes ({len(pcm_bytes)/self._sample_rate/2:.1f}s) "
            f"utterance_id={utterance_id}"
        )
        # #4145 — фраза звучала рядом с речью робота: изменения профилей по ней ждут вердикта stt_node об эхе.
        echo_window.heard(self, utterance_id, len(pcm_bytes) / self._sample_rate / 2)
        _pool_submit(self, self._process_utterance, pcm_bytes, utterance_id)

    def _on_register_request(self, msg: String) -> None:
        """Register the speaker of ONE SPECIFIC utterance under a name.

        Expected JSON: {"name": "Иван", "utterance_id": "<12-hex>"}
        (speaker_id optional -- explicit merge target).

        Issue #2829 (ADR-0131 PR-2) -- before this fix, a request without
        a fresh embedding set _pending_register_name with NO deadline:
        the NEXT utterance from ANYONE got registered under that name,
        whenever it arrived (live case 23.09 10:53: "Will register next
        utterance as 'Дэнчик'" -> registered 43s later, quite possibly a
        different person). That branch is REMOVED. Registration is now
        bound to the utterance_id of the phrase in which the person
        introduced themselves -- supplied by dialog_node (it already
        knows the current turn's utterance_id, see
        ``dialog_node`` (id реплики хода) / RegisterSpeakerTool).
        No matching embedding (never arrived for that id, or it aged out
        of the 20-utterance ring buffer) -- honest register_error
        (#2769's path), never a silent "whoever speaks next" fallback.
        """
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            # Accept plain text name as well
            data = {"name": msg.data.strip()}

        name = data.get("name", "").strip()
        if not name:
            self.get_logger().warning("⚠️ register_request: empty name ignored")
            return

        speaker_id_hint: Optional[str] = data.get("speaker_id")
        utterance_id = str(data.get("utterance_id") or "").strip() or None

        # Issue #2906 — служебный рост после словесного подтверждения
        # («да, это я») — НЕ регистрация: другой путь, без нового якоря и
        # без register_error (см. _on_growth_request).
        if data.get("purpose") == REGISTER_PURPOSE_GROWTH:
            self._on_growth_request(name, speaker_id_hint, utterance_id)
            return

        if not utterance_id:
            self.get_logger().warning(
                f"⚠️ [issue #2829] register_request for '{name}' has no "
                "utterance_id -- honest refusal instead of registering "
                "whoever speaks next"
            )
            self._publish_register_error(
                name, error="no_utterance_context", utterance_id=None
            )
            return

        embedding, duration = self._find_embedding_for_utterance(utterance_id)
        if embedding is not None:
            _pool_submit(
                self,
                self._do_register,
                name,
                embedding,
                speaker_id_hint,
                duration,
                utterance_id,
            )
            self.get_logger().info(
                f"📝 [issue #2829] Registering '{name}' from utterance "
                f"{utterance_id} (embedding already present)"
            )
            return

        # Embedding not there YET -- speaker_id_node may still be running
        # inference for this exact utterance (rare: dialog_node's
        # UtteranceSpeakerRegistry.resolve() for THIS utterance normally
        # already waited for the full /voice/speaker/result before the
        # LLM/tool call happened, so by the time this message arrives the
        # embedding is almost always already in _recent_embeddings -- see
        # ADR-0131 §3). Short BOUNDED retry, not an unbounded pend.
        self.get_logger().info(
            f"📝 [issue #2829] utterance {utterance_id} not in ring buffer "
            f"yet -- waiting up to {self._REGISTER_UTTERANCE_WAIT_SEC}s"
        )
        _pool_submit(
            self, self._register_after_wait, name, speaker_id_hint, utterance_id
        )

    def _on_growth_request(
        self, name: str, speaker_id: Optional[str], utterance_id: Optional[str]
    ) -> None:
        """Issue #2906 — рост галереи ПОДТВЕРЖДЁННОГО владельца.

        Запрос приходит от dialog_node после словесного «да, это я»
        (#2809/#2757). До этой правки он шёл тем же путём, что регистрация
        по просьбе LLM: ``_do_register`` → ``register_or_merge`` →
        гейт ``MIN_REGISTER_AUDIO_DURATION_SEC`` → короткий ответ «да, это
        я» (1.65с) получал ``register_error: too_short``, и робот вслух
        говорил «Не расслышал», хотя всё расслышал. Здесь отказ — штатный
        исход, а не ошибка: на ``/voice/speaker/result`` ничего не
        публикуем, только лог. Профиль уже есть (``speaker_id``
        обязателен) — регистрировать некого, можно только дописать.
        """
        if not speaker_id or not utterance_id:
            self.get_logger().info(
                f"🌱 [issue #2906] рост галереи '{name}' пропущен: нет "
                f"speaker_id/utterance_id (speaker_id={speaker_id!r}, "
                f"utterance_id={utterance_id!r})"
            )
            return
        embedding, duration = self._find_embedding_for_utterance(utterance_id)
        if embedding is None:
            self.get_logger().info(
                f"🌱 [issue #2906] рост галереи '{name}' пропущен: эмбеддинга "
                f"фразы {utterance_id} нет в буфере"
            )
            return
        _pool_submit(
            self,
            self._do_confirmed_growth,
            name,
            speaker_id,
            embedding,
            duration,
            utterance_id,
        )

    def _do_confirmed_growth(
        self,
        name: str,
        speaker_id: str,
        embedding: np.ndarray,
        duration_sec: Optional[float],
        utterance_id: str,
    ) -> bool:
        """Issue #2906 — дописать фразу-подтверждение в галерею владельца.

        Правила — те же, что у growth-сессии (#2747/#2833,
        :meth:`_owner_growth_veto`): фраза ближе всего к владельцу (или его
        тёзке-дублю), не ниже ``growth_owner_min_score``, с отрывом от
        конкурента с другим именем; потолок ``GALLERY_WARMUP_SIZE``. Плюс
        гейт длины ``MIN_REGISTER_AUDIO_DURATION_SEC``: короткая фраза —
        не эталон, её просто не пишем. Новый профиль/якорь не создаётся
        НИКОГДА — только ``append_reference_embedding`` в существующий.

        Подтверждение само по себе — свидетельство «этот человек сейчас у
        микрофона», поэтому (как «уже знаю» в #2863) открывается
        growth-сессия владельца: следующие фразы растят галерею по её
        обычным правилам. Возвращает ``True``, если эмбеддинг дописан.
        """
        self._open_growth_session(speaker_id, name)
        reason = self._confirmed_growth_skip_reason(
            speaker_id, name, embedding, duration_sec
        )
        if reason is None and not self._db.append_reference_embedding(
            speaker_id, name, embedding
        ):
            reason = f"галерея уже достигла {_se_mod.GALLERY_WARMUP_SIZE} эмбеддингов"
        if reason is not None:
            self.get_logger().info(
                f"🌱 [issue #2906] рост галереи '{name}' ({speaker_id[:8]}) по "
                f"подтверждению не выполнен: {reason} (utterance_id="
                f"{utterance_id}) — молча, это не ошибка регистрации"
            )
            return False
        self.get_logger().info(
            f"🌱 [issue #2906] Галерея '{name}' ({speaker_id[:8]}) пополнена "
            f"фразой-подтверждением {utterance_id}: gallery_size="
            f"{self._db.gallery_size(speaker_id)}/{_se_mod.GALLERY_WARMUP_SIZE}"
        )
        return True

    def _confirmed_growth_skip_reason(
        self,
        speaker_id: str,
        name: str,
        embedding: np.ndarray,
        duration_sec: Optional[float],
    ) -> Optional[str]:
        """Issue #2906 — почему фразу-подтверждение НЕ дописываем (или None)."""
        min_sec = _se_mod.MIN_REGISTER_AUDIO_DURATION_SEC
        if duration_sec is None or duration_sec < min_sec:
            shown = "н/д" if duration_sec is None else f"{duration_sec:.2f}s"
            return f"фраза короткая ({shown} < {min_sec:.1f}s)"
        # Фраза могла уже попасть в галерею через открытую growth-сессию
        # (_process_utterance) — второй копией не пишем.
        if self._db.identify(embedding, threshold=_ALREADY_IN_GALLERY_SCORE):
            return "фраза уже в галерее (дописана growth-сессией)"
        return self._owner_growth_veto(embedding, speaker_id, name)

    def _find_embedding_for_utterance(
        self, utterance_id: str
    ) -> Tuple[Optional[np.ndarray], Optional[float]]:
        """Issue #2829 -- exact-id lookup in the recent-embeddings ring
        buffer (see its docstring in __init__ for the 4-tuple shape).
        """
        with self._pending_register_lock:
            for _ts, emb, dur, uid in reversed(self._recent_embeddings):
                if uid == utterance_id:
                    return emb, dur
        return None, None

    def _register_after_wait(
        self, name: str, speaker_id_hint: Optional[str], utterance_id: str
    ) -> None:
        """Issue #2829 -- bounded poll for a not-yet-arrived embedding.

        Runs on the executor (never blocks the ROS callback thread).
        Gives up honestly after _REGISTER_UTTERANCE_WAIT_SEC -- no
        unbounded _pending_register_name fallback.
        """
        deadline = time.monotonic() + self._REGISTER_UTTERANCE_WAIT_SEC
        while time.monotonic() < deadline:
            embedding, duration = self._find_embedding_for_utterance(utterance_id)
            if embedding is not None:
                self._do_register(
                    name, embedding, speaker_id_hint, duration, utterance_id
                )
                return
            time.sleep(self._REGISTER_UTTERANCE_POLL_SEC)
        self.get_logger().warning(
            f"⚠️ [issue #2829] register_request for '{name}': no embedding "
            f"for utterance={utterance_id} within "
            f"{self._REGISTER_UTTERANCE_WAIT_SEC}s -- honest refusal"
        )
        self._publish_register_error(
            name, error="utterance_not_found", utterance_id=utterance_id
        )

    def _publish_register_error(
        self, name: str, error: str, utterance_id: Optional[str]
    ) -> None:
        """Issue #2829 -- same ack shape as the #2769 too_short path
        (event: "register_error" on /voice/speaker/result), new error
        reasons for "no utterance context"/"utterance not found".
        dialog_node's existing handler (_on_speaker_result) already
        asks the person to repeat on ANY register_error reason (see
        PR-2's dialogue_node.py diff) -- no new UX branch needed there.
        """
        _publish_speaker_result(
            self._result_pub,
            {
                "event": "register_error",
                "error": error,
                "name": name,
                "utterance_id": utterance_id,
            },
        )

    # ── Processing ────────────────────────────────────────────────────────────

    def _process_utterance(
        self, pcm_bytes: bytes, utterance_id: Optional[str] = None
    ) -> None:
        """Compute embedding and identify (or register) speaker.  Runs in thread."""
        t0 = time.monotonic()
        # Issue #2769 — длительность нужна ОТДЕЛЬНО от identify()-гейта
        # embed_audio(): register_or_merge() проверяет её против более
        # строгого MIN_REGISTER_AUDIO_DURATION_SEC.
        #
        # Issue #2747 — и меряется она теперь по РЕЧИ, а не по длине окна.
        # Раньше здесь стояло len(pcm_bytes)/sample_rate/2, то есть размер
        # буфера; окно 4.6с, в котором говорили полсекунды, проходило
        # трёхсекундный порог и становилось эталоном профиля. Замер на
        # роботе 22.09.2026: скоры одного человека против его же
        # свежесозданного профиля скакали 0.908 / 0.550 / 0.820 / 0.556 —
        # качели, а не деградация, при том что сохранённые эталоны внутри
        # одной сессии держались 0.65–0.91. Нестабилен был не эмбеддер, а
        # то, что в него попадало.
        embed = self._db.embed_audio_ex(pcm_bytes, self._sample_rate)
        embedding = embed.embedding if embed is not None else None
        # voiced_sec — сколько осталось после VAD-обрезки внутри
        # preprocess_wav. Именно это число уходит в гейт регистрации.
        duration_sec = (
            embed.voiced_sec
            if embed is not None
            else len(pcm_bytes) / self._sample_rate / 2
        )
        if embedding is None:
            # resemblyzer unavailable or audio too short — publish unknown
            self.get_logger().warning(
                f"⚠️ embed_audio returned None for {len(pcm_bytes)} bytes "
                f"({len(pcm_bytes)/self._sample_rate/2:.1f}s) — publishing unknown"
            )
            # Issue #1160 — Prometheus metrics: не удалось извлечь эмбеддинг —
            # считаем это unknown.
            record_speaker_recognize(known=False, confidence=None)
            # Issue #2863 — эмбеддинга нет, значит и оценки не было:
            # «не знаю», а не «другой человек».
            self._publish_result(
                None, utterance_id=utterance_id, inconclusive="no_embedding"
            )
            echo_window.forget(
                self, utterance_id
            )  # #4145: менять в профилях нечего — вердикт не ждём
            return

        elapsed = (time.monotonic() - t0) * 1000

        # Store as latest embedding for possible registration
        with self._pending_register_lock:
            self._recent_embeddings.append(
                (time.time(), embedding, duration_sec, utterance_id)
            )
            pending_name = self._pending_register_name
            self._pending_register_name = None

        if pending_name:
            # Issue #2748 — _do_register() теперь САМ публикует полноценный
            # SpeakerMatch (is_known=true, source="register") на
            # /voice/speaker/result, поэтому второй, отдельный
            # identify()+publish() здесь больше не нужен — раньше он был
            # ЕДИНСТВЕННЫМ источником такого сигнала для этой ветки, но для
            # ветки _on_register_request (без pending, с сразу доступным
            # эмбеддингом — обычный путь LLM-тула register_speaker) его не
            # было вовсе, что и было причиной бага #2748 («имя не доезжает
            # до лица»). Дублировать здесь identify() с адаптивным порогом
            # (issue #2747) избыточно и может дать РАСХОДЯЩИЙСЯ результат
            # (например, is_known=false из-за шумной первой фразы сразу
            # после регистрации), перезаписав только что опубликованный
            # источник истины «человек сам назвал своё имя».
            echo_window.forget(
                self, utterance_id
            )  # #4145: фраза ушла в регистрацию — вердикт не ждём
            registered = self._do_register(
                pending_name,
                embedding,
                speaker_id=None,
                duration_sec=duration_sec,
                utterance_id=utterance_id,
            )
            # Issue #2769 — _do_register() возвращает False, если реплика
            # оказалась короче MIN_REGISTER_AUDIO_DURATION_SEC: профиль НЕ
            # создан, ack event="register_error" уже отправлен изнутри.
            # Метрика и лог "✅ Registered" здесь были бы ложью — заявляли
            # бы известного спикера с confidence=1.0 для эталона, которого
            # не существует.
            if registered:
                self.get_logger().info(
                    f"✅ Registered '{pending_name}' (inference {elapsed:.0f} ms)"
                )
                # Issue #1160 — Prometheus metrics: только что
                # зарегистрированный спикер считается known. confidence=1.0
                # — эмбеддинг только что записан как ЭТАЛОН для profile,
                # self-similarity максимальна (см. _do_register).
                record_speaker_recognize(known=True, confidence=1.0)
            else:
                self.get_logger().warning(
                    f"⚠️ [issue #2769] Registration of '{pending_name}' "
                    f"rejected — audio too short ({duration_sec:.2f}s, "
                    f"inference {elapsed:.0f} ms)"
                )
                record_speaker_recognize(known=False, confidence=None)
            return

        match = self._db.identify(embedding)
        best = self._log_identify_candidates(embedding, voiced_sec=duration_sec)
        # #4145 — опознание фразы публикуется сразу; профили фраза, звучавшая рядом с речью робота, меняет только после
        # вердикта stt_node «человек» (одно решение, core/echo_window.py): эхо профиля не заводит и не растит.
        _settle_phrase(
            self, embedding, match, best, duration_sec, utterance_id, elapsed
        )

    def _inconclusive_reason(
        self, match: Optional[SpeakerMatch], voiced_sec: Optional[float]
    ) -> Optional[str]:
        """Issue #2863 — граница «не смог оценить» / «оценил как другого».

        Узнанный (``match``) результат публикуется как есть при любой
        длительности: калиброванный identify_threshold пройден — это и есть
        оценка «вот кто говорит» (в т.ч. смена диктора). ``None`` при речи
        короче ``identify_min_voiced_sec`` — «не знаю»: помечается
        ``inconclusive``, потребители не сбрасывают узнанного диктора. От
        #2829 это не отступает — сама фраза по-прежнему is_known=false, имя
        она не наследует; не стирается только «кто сейчас рядом».
        """
        if match is not None or voiced_sec is None:
            return None
        min_voiced = getattr(self, "_identify_min_voiced_sec", 1.0)
        if voiced_sec < min_voiced:
            return "too_short_for_biometry"
        return None

    def _on_speech_end(self) -> None:
        """Issue #2747 — робот договорил: отсчёт паузы человека начинается ЗДЕСЬ.

        «Договорил» — финал реплики у владельца речи (``SpeechEvent``, отбор — :func:`on_speech_end`).

        ``_apply_growth_session`` меряет разрыв до предыдущей реплики, и без
        этого сдвига в разрыв попадало время, пока робот сам произносил
        ответ. Человек в это время молчит не потому, что ушёл, а потому что
        слушает — то есть гейт наказывал за очередь в диалоге.

        Сдвигаем только якорную метку и только при открытой сессии: сам факт
        речи робота ничего не подтверждает о том, кто стоит у микрофона, и
        новую сессию не открывает. Вето по ``identify()`` («реплика уверенно
        опознана как другой известный спикер») остаётся нетронутым — оно и
        есть основная защита галереи от чужого голоса.
        """
        session = self._growth_session
        if session is None:
            return
        now = time.time()
        waited = now - session["last_utterance_at"]
        session["last_utterance_at"] = now
        self.get_logger().debug(
            f"🌱 [issue #2747] growth-сессия '{session['name']}': робот "
            f"договорил, отсчёт паузы сброшен (робот занимал {waited:.1f}s)"
        )

    def _apply_growth_session(
        self, embedding: np.ndarray, match: Optional[SpeakerMatch]
    ) -> None:
        """Issue #2747 — дописать эмбеддинг в галерею по якорю сессии.

        НЕ акустический гейт (см. speaker_embeddings.GALLERY_WARMUP_SIZE —
        порог по cosine пробовали и отклонили на реальных данных робота:
        same-voice/cross-voice распределения пересекаются целиком, порог их
        не разделяет). Якорь — непрерывность: ``_do_register()`` открывает
        growth-сессию сразу после явной регистрации («человек только что
        представился»), и, пока реплики идут подряд без большого разрыва,
        они считаются принадлежащими тому же человеку — тот же принцип,
        которым уже пользуется ``mcp_server._on_speaker_result`` для
        события ``event="registered"``.

        Условия закрытия сессии (ADR-0127-стиль: ошибаться дёшево — здесь
        просто НЕ дописываем эмбеддинг, профиль не портится):
          * разрыв с прошлой отметкой сессии > ``_growth_session_gap_sec``
            — человек мог уйти, сессия прервана. Отметку двигает и реплика
            человека, и окончание речи робота (``_on_speech_end``), иначе
            монолог робота засчитывался бы человеку в простой;
          * галерея уже доросла до ``GALLERY_WARMUP_SIZE`` — потолок;
          * ЭТА реплика уверенно (обычный ``identify()``, калиброванный
            порог) опознана как ДРУГОЙ, уже известный спикер — сильное
            прямое свидетельство, что якорь больше не в кадре/у микрофона
            (высокий косинус используется здесь как ДОПОЛНИТЕЛЬНОЕ условие
            ПОВЕРХ якоря — вето, а не самостоятельный порог доверия).
        """
        session = self._growth_session
        if session is None:
            return
        now = time.time()

        if now - session["last_utterance_at"] > self._growth_session_gap_sec:
            self.get_logger().info(
                f"🌙 [issue #2747] growth-сессия '{session['name']}' закрыта "
                f"по таймауту ({now - session['last_utterance_at']:.1f}s > "
                f"{self._growth_session_gap_sec}s без реплик)"
            )
            self._growth_session = None
            return

        # Issue #2829 -- реплика, НЕ опознанная как владелец сессии,
        # закрывает сессию, вместо того чтобы молча дописаться (было:
        # вето срабатывало ТОЛЬКО когда identify() уверенно называл
        # ДРУГОГО известного спикера -- незнакомый голос без совпадений
        # проходил насквозь и дописывался в чужую галерею, живой пример
        # "Дэнчик x2" из issue).
        #
        # Первая версия этой правки (топ-1 БЕЗ порога == owner) была
        # неполной по ревью координатора: если в БД зарегистрирован
        # ТОЛЬКО владелец сессии (типичная мастерская), топ-1 ВСЕГДА
        # владелец вне зависимости от score -- главный сценарий issue
        # (чужой голос в открытой сессии) оставался открытым. Три
        # условия ниже закрывают его:
        #
        # 1) ``best.confidence >= growth_owner_min_score`` -- нижний
        #    порог. Калибровка 23.09: живой хозяин 0.708-0.856 (утром
        #    при плохом канале 0.43-0.63), синтетические чужие голоса
        #    против владельца 0.53-0.73 -- распределения пересекаются
        #    (тот же вывод, что у IDENTIFY_THRESHOLD/#2747), 0.65 --
        #    компромисс: режет больше чужих, чем упускает живых. Цена
        #    честно принята: утренний хвост при плохом канале НЕ растит
        #    галерею -- лучше не вырасти, чем отравиться чужим голосом.
        # 2) Профили-тёзки (issue #2747, живой "Дэнчик" — 1ae4b0ac и
        #    c9e981cb) -- top-1 может оказаться ВТОРЫМ профилем ТОГО ЖЕ
        #    человека (другой speaker_id, то же имя). Это не "другой
        #    голос" -- сравниваем по имени через ``_same_speaker_name``
        #    (issue #2809/#2818, #5019): совпадение ИМЕНИ = не конкурент,
        #    дописываем в галерею ВЛАДЕЛЬЦА СЕССИИ (не в top-1 профиль).
        #    Пустое имя именем не является: два безымянных — не тёзки.
        # 3) Если есть конкурент с ДРУГИМ именем -- требуем отрыв
        #    (``_gap_to_other_name``, тот же порог
        #    ``name_confidence_min_gap``, что и у #2809): маленький
        #    разрыв — реплика могла реально принадлежать тому конкуренту,
        #    дописывать нельзя.
        veto_reason = self._owner_growth_veto(
            embedding, session["speaker_id"], session["name"]
        )
        if veto_reason is not None:
            self.get_logger().info(
                f"🌙 [issue #2829] growth-сессия '{session['name']}' закрыта: "
                f"{veto_reason} — не дописываем (риск отравить чужую галерею)"
            )
            self._growth_session = None
            return

        if not self._db.append_reference_embedding(
            session["speaker_id"], session["name"], embedding
        ):
            # Потолок GALLERY_WARMUP_SIZE достигнут — сессии больше нечего
            # делать, закрываем её (не ошибка, штатное завершение роста).
            self.get_logger().info(
                f"🌱 [issue #2747] growth-сессия '{session['name']}' "
                f"завершена: галерея достигла {_se_mod.GALLERY_WARMUP_SIZE} "
                f"эмбеддингов"
            )
            self._growth_session = None
            return

        session["last_utterance_at"] = now
        session["count"] += 1
        self.get_logger().info(
            f"🌱 [issue #2747] Галерея '{session['name']}' "
            f"({session['speaker_id'][:8]}) пополнена по якорю сессии: "
            f"+1 эмбеддинг (всего добавлено в сессии: {session['count']}, "
            f"gallery_size={self._db.gallery_size(session['speaker_id'])}"
            f"/{_se_mod.GALLERY_WARMUP_SIZE})"
        )

    def _owner_growth_veto(
        self, embedding: np.ndarray, owner_id: str, owner_name: Optional[str]
    ) -> Optional[str]:
        """Гейт роста галереи владельца (#2829/#2833): причина отказа или None.

        Общий для growth-сессии (``_apply_growth_session``) и роста по
        словесному подтверждению (#2906, ``_do_confirmed_growth``) — одни
        правила, одна копия. Обоснование трёх условий — в комментарии
        ``_apply_growth_session``.
        """
        candidates = self._db.identify_candidates(embedding, top_n=5)
        best = candidates[0] if candidates else None
        # #5019: пустое имя — не имя. ``"" == ""`` делало два безымянных
        # профиля тёзками. ``_same_speaker_name`` мусорное имя ни с чем не
        # сводит; именованных тёзок («Дэнчик») считает одним человеком.
        best_is_owner_or_twin = bool(best) and (
            best.speaker_id == owner_id
            or _se_mod._same_speaker_name(best.name, owner_name)
        )
        if not best_is_owner_or_twin:
            return (
                f"реплика ближе к '{_label(best)}' score={best.confidence:.3f}, "
                "чем к владельцу сессии"
                if best
                else "БД пуста"
            )
        if best.confidence < self._growth_owner_min_score:
            return (
                f"похожесть на владельца ({best.confidence:.3f}) ниже "
                f"growth_owner_min_score={self._growth_owner_min_score} — "
                "недостаточно уверенно, чтобы дописать чужим риском"
            )
        # #5019: у безымянного нет имени, которым он подтвердил бы «это я».
        # Пол роста 0.65 ниже порога опознания 0.72: голос, которого
        # identify не узнал, в галерею безымянного не пишем — иначе
        # max-по-галерее потом узнает чужого как первого. Именованному
        # порог не поднимаем: свой на плохом канале галерею растит.
        if (
            not _se_mod._validate_speaker_name(owner_name)
            and best.confidence < _se_mod.IDENTIFY_THRESHOLD
        ):
            return (
                f"безымянный владелец: похожесть {best.confidence:.3f} ниже "
                f"порога опознания {_se_mod.IDENTIFY_THRESHOLD} — чужой "
                "голос свой профиль не подтверждает"
            )
        gap = _gap_to_other_name(best, candidates)
        if gap is not None and gap < self._name_confidence_min_gap:
            return (
                f"разрыв до ближайшего конкурента с другим именем "
                f"(gap={gap:.3f}) меньше name_confidence_min_gap="
                f"{self._name_confidence_min_gap} — реплика могла быть его"
            )
        return None

    def _log_identify_candidates(
        self, embedding: np.ndarray, voiced_sec: Optional[float] = None
    ) -> Optional[SpeakerMatch]:
        """Issue W5-4 п.4 — диагностика: best_score И второй кандидат.

        Без этого лога в проде виден только булев результат identify()
        («известен / неизвестен»), и дрейф голоса между двумя дублирующими
        профилями невозможно отследить постфактум — неясно, насколько
        близко было решение и с кем именно конкурировал победитель. Лог
        уровня INFO — намеренно (не debug): это ровно то, что нужно
        вытащить из логов робота при разборе жалобы «опознал не того».

        Issue #2747 — сюда же приписывается ``речь=<сек>``: сколько в
        реплике оказалось РЕЧИ после VAD. Без этого числа строка отвечает
        «насколько похоже», но не отвечает «а было ли из чего судить», и
        низкий score невозможно отличить от «человек молчал». Именно по
        паре (score, речь) считается порог в
        ``scripts/maintenance/voice_threshold_sweep.py`` — там же замер
        r(duration, score) = 0.88 на этом пайплайне.

        Issue #3767 — возвращает лучшего кандидата (``None`` — галерея пуста):
        у неузнанной фразы он уходит в ``SpeakerResult.candidate_*`` как
        гипотеза для метки фразы бэклога (не имя).
        """
        candidates = self._db.identify_candidates(embedding, top_n=2)
        if not candidates:
            return None
        # Суффикс пустой, когда длительность неизвестна (старые вызовы,
        # тесты): молча не врём числом, которого не измеряли.
        voiced = f" | речь={voiced_sec:.2f}s" if voiced_sec is not None else ""
        best = candidates[0]
        if len(candidates) > 1:
            second = candidates[1]
            gap = best.confidence - second.confidence
            self.get_logger().info(
                f"🔍 identify candidates: best='{_label(best)}'({best.speaker_id[:8]}) "
                f"score={best.confidence:.3f} | second='{_label(second)}'"
                f"({second.speaker_id[:8]}) score={second.confidence:.3f} | "
                f"gap={gap:.3f}{voiced}"
            )
        else:
            self.get_logger().info(
                f"🔍 identify candidates: best='{_label(best)}'({best.speaker_id[:8]}) "
                f"score={best.confidence:.3f} | "
                f"(единственный известный спикер в БД){voiced}"
            )
        return best

    def _on_rename_request(self, msg: String) -> None:
        """Rename an existing speaker entry.

        Expected JSON: {"speaker_id": "<uuid>", "new_name": "<name>"}
        or: {"old_name": "<name>", "new_name": "<name>"}
        (old_name → name-based lookup, for LLM-driven corrections).
        """
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warning("⚠️ rename_request: invalid JSON ignored")
            return

        speaker_id = data.get("speaker_id", "").strip()
        old_name = data.get("old_name", "").strip()
        new_name = data.get("new_name", "").strip()
        if not speaker_id and not old_name:
            self.get_logger().warning(
                "⚠️ rename_request: missing speaker_id or old_name"
            )
            return
        if not new_name:
            self.get_logger().warning("⚠️ rename_request: missing new_name")
            return

        ok = False
        if speaker_id:
            ok = self._db.rename(speaker_id, new_name)
        else:
            # Issue #1101 — name-based rename for LLM corrections.
            # When user says "I'm not X, I'm Y", LLM calls
            # register_speaker(name=Y, old_name=X) → published as
            # /voice/speaker/rename {"old_name": X, "new_name": Y}.
            sid = self._db.rename_by_name(old_name, new_name)
            ok = sid is not None
            speaker_id = sid or ""

        if ok:
            self.get_logger().info(f"✏️ Renamed → '{new_name}' (id={speaker_id[:8]})")
        else:
            self.get_logger().warning(
                f"⚠️ rename failed: "
                f"{'old_name=' + old_name if old_name else 'speaker_id=' + speaker_id[:8]} "
                f"not found in DB"
            )

        _publish_speaker_result(
            self._result_pub,
            {
                "event": "renamed",
                "ok": ok,
                "speaker_id": speaker_id,
                "new_name": new_name,
            },
        )

    def _on_merge_request(self, msg: String) -> None:
        """Issue W5-4 + #2440 — склеить два профиля одного голоса.

        Expected JSON: {"src_speaker_id": "<uuid>", "dst_speaker_id": "<uuid>"}
        Все эмбеддинги ``src`` переносятся под ``dst``, профиль ``src``
        удаляется, и — через шов идентичности — факты памятного слоя
        (``speaker_scope(src)`` → ``speaker_scope(dst)``) переносятся тоже
        (дефект C из issue #2440). Имя ``dst`` остаётся как есть —
        вызывающий код сам решает, какой из двух id — "основной".
        """
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warning("⚠️ merge_request: invalid JSON ignored")
            return

        src_id = str(data.get("src_speaker_id", "")).strip()
        dst_id = str(data.get("dst_speaker_id", "")).strip()
        if not src_id or not dst_id:
            self.get_logger().warning(
                "⚠️ merge_request: missing src_speaker_id or dst_speaker_id"
            )
            return

        try:
            embeddings_moved, facts_moved = self._merge_identity(src_id, dst_id)
        except Exception as exc:  # noqa: BLE001 — merge не должен ронять ноду
            self.get_logger().warning(
                f"⚠️ merge via identity seam failed: {type(exc).__name__}: {exc}"
            )
            embeddings_moved, facts_moved = 0, 0
        ok = embeddings_moved > 0
        if ok:
            self.get_logger().info(
                f"🔗 Merged speaker {src_id[:8]} → {dst_id[:8]} "
                f"({embeddings_moved} embeddings, {facts_moved} facts moved)"
            )
        else:
            self.get_logger().warning(
                f"⚠️ merge failed: src={src_id[:8]} dst={dst_id[:8]} "
                "(src==dst, src not found, or dst not found in DB)"
            )

        _publish_speaker_result(
            self._result_pub,
            {
                "event": "merged",
                "ok": ok,
                "src_speaker_id": src_id,
                "dst_speaker_id": dst_id,
                "embeddings_moved": embeddings_moved,
                "facts_moved": facts_moved,
            },
        )

    def _wipe_e2e_db_file(self) -> None:
        """Issue #2750 — стереть файл ``e2e_db_path`` перед каждым включением.

        НИКОГДА не трогает ``self._prod_db_path`` — вызывается только из
        ветки ``enabled=True`` в ``_apply_e2e_mode``, и путь для удаления
        берётся из ``self._e2e_db_path`` напрямую (константа узла, не
        значение параметра из запроса — через ``ros2 param set`` нельзя
        передать произвольный путь и стереть что-то ещё).
        """
        import os as _os

        # Issue #2890 — боевая speakers.db не стирается НИКОГДА, даже если
        # e2e_db_path в конфиге указал на неё же: исключение прерывает
        # переключение в _apply_e2e_mode, харнесс видит отказ e2e_mode.
        if _os.path.realpath(self._prod_db_path) == _os.path.realpath(
            self._e2e_db_path
        ):
            raise RuntimeError(
                f"e2e_db_path {self._e2e_db_path!r} совпадает с боевой "
                f"{self._prod_db_path!r} — стирать отказываюсь"
            )
        for suffix in ("", "-wal", "-shm", "-journal"):
            path = f"{self._e2e_db_path}{suffix}"
            try:
                if _os.path.exists(path):
                    _os.remove(path)
            except OSError as exc:
                self.get_logger().warning(
                    f"⚠️ не удалось удалить {path!r} перед E2E-прогоном "
                    f"({type(exc).__name__}: {exc}) — база может унаследовать "
                    "профили с прошлого марафона"
                )

    def parameters_callback(self, params):
        """Issue #2750 — ``ros2 param set`` роутер (единственный на узле).

        Humble даёт только ``add_on_set_parameters_callback`` — валидирующий
        колбэк, вызываемый ДО применения значения, обязан вернуть
        ``SetParametersResult``. Побочный эффект (переключение активной БД)
        прямо внутри валидатора — тот же компромисс, что уже живёт в
        ``dialog_node`` parameters callback (``e2e_session_reset_token``
        тут же сбрасывает сессию) и ``tts_node.parameters_callback``
        (``volume_db``/``pitch_shift``/voice-параметры применяются
        синхронно) — один и тот же ROS2-паттерн этого репозитория, не
        отдельное изобретение под эту задачу.

        Почему параметр, а не топик (как было раньше — см. git history):
        ``seam_without_consumer.py`` (ADR-0021, issue #2118) сканирует
        ``create_publisher``/``create_subscription`` под ``src/`` — топик,
        который стирает БД по одному fire-and-forget сообщению без ответа
        и без авторизации, паблишер которого живёт в
        ``scripts/ci/e2e/e2e_voice_test.sh`` (bash, сторож его
        не видит), заслуженно падал как «шов без потребителя». Параметр
        сильнее и по существу: ``ros2 param set`` синхронный и возвращает
        успех/провал вызывающему в exit-коде, а ``e2e_mode`` объявлен
        (``declare_parameter``) — тот же приём, что ``e2e_session_reset_token``
        у dialog_node (``ros2 param set`` из E2E-харнесса).

        Только ``e2e_mode`` и числа из ``_LIVE_FLOAT_PARAMS`` имеют побочный эффект; остальные
        параметры узла (``identify_threshold`` и т. п.) читаются один раз в
        ``__init__`` и здесь не перехватываются — ``ros2 param set`` на
        них молча проходит валидацию (значение в реестре параметров
        меняется), но узел его не подхватит без рестарта, как и раньше.

        Issue #2809 (E2E-харнесс переспроса личности, follow-up PR #2818):
        ``classify_name_confidence`` читал ``self._name_confidence_band_high``
        / ``self._name_confidence_min_gap`` — снапшот, снятый ОДИН раз в
        ``__init__``. Харнесс хочет форсировать зону сомнения на время акта
        (``node_params`` в сценарии: ``ros2 param set /speaker_id_node
        name_confidence_band_high 0.99``) и восстановить исходное значение
        после — без перехвата в этом колбэке ``ros2 param set`` тихо менял
        значение в реестре параметров, но узел продолжал бы решать по
        старому кешу, и переопределение молча не работало бы (ровно тот
        silent-degrade, о котором предупреждает
        voice-stack-degrades-silently). Валидация: только конечные
        числа — NaN/inf ломают сравнение ``score >= band_high`` в
        ``classify_name_confidence`` непредсказуемо.

        Issue #2828: тем же путём живёт ``register_match_threshold`` —
        акт «вы разные люди?» форсирует его, чтобы ``voice_conflict``
        случался гарантированно, а не по везению синтетических голосов.
        Без перехвата здесь ``ros2 param set`` менял бы только реестр, и
        харнесс, прочитав значение обратно, счёл бы подмену сработавшей.
        """
        result_ok = True
        for param in params:
            if param.name == "e2e_mode":
                if not self._apply_e2e_mode(bool(param.value)):
                    result_ok = False
            elif param.name in self._LIVE_FLOAT_PARAMS:
                if not self._apply_live_float(param.name, param.value):
                    result_ok = False
        return SetParametersResult(successful=result_ok)

    #: Параметры-числа, которые узел подхватывает без рестарта:
    #: имя параметра → атрибут узла (``None`` — порог в модуле
    #: ``speaker_embeddings``, его ``register_or_merge`` читает на вызове).
    _LIVE_FLOAT_PARAMS = {
        "name_confidence_band_high": "_name_confidence_band_high",
        "name_confidence_min_gap": "_name_confidence_min_gap",
        "name_tie_gap": "_name_tie_gap",
        "recent_voice_window_sec": "_recent_voice_window_sec",
        "register_match_threshold": None,
        # Issue #2829 -- growth-гейт форсируется на время E2E-акта тем же
        # путём (ros2 param set), что остальные калибровки этой семьи.
        "growth_owner_min_score": "_growth_owner_min_score",
    }

    def _apply_live_float(self, name: str, raw) -> bool:
        """Применить число из ``_LIVE_FLOAT_PARAMS``; ``False`` — отказ.

        Только конечные числа: NaN/inf ломают сравнения порогов
        непредсказуемо.
        """
        try:
            value = float(raw)
        except (TypeError, ValueError):
            return False
        if not math.isfinite(value):
            return False
        attr = self._LIVE_FLOAT_PARAMS[name]
        if attr is None:
            _se_mod.REGISTER_MATCH_THRESHOLD = value
        else:
            setattr(self, attr, value)
        self.get_logger().info(
            f"🔄 [2809/2828] {name} -> {value!r} (no restart needed)"
        )
        return True

    def _apply_e2e_mode(self, enabled: bool) -> bool:
        """Переключить активную БД дикторов боевая ↔ E2E. ``True`` — успех.

        Вызывается ТОЛЬКО из ``parameters_callback``. Зачем это вообще
        нужно (issue #2750): акт 2 ночного марафона («Знакомство») по
        сценарию регистрирует РЕАЛЬНЫЕ профили голосов — значит ему нужна
        ГАРАНТИРОВАННО пустая БД, иначе результат акта нечитаем (шаг
        ``n211_who_do_you_know`` перечисляет «всех, кого запомнил
        сегодня» и не проходит детерминированно на грязной базе). До этой
        правки чистую БД получали ssh-командой снаружи кода перед КАЖДЫМ
        прогоном (подтверждено владельцем в issue #2750): ``docker exec
        voice-assistant sh -c "cp /data/speakers.db
        /data/speakers.db.bak-<UTC>Z"`` + ``DELETE FROM embeddings; DELETE
        FROM speakers`` — ручная операция поверх БОЕВОГО файла, не в
        коде, и один раз стёрла профиль живого человека через 19 минут
        после регистрации.

        Если этот метод давал бы оператору лишь «ещё один ручной шаг
        вместо старого», человек рано или поздно вернулся бы к
        ``DELETE FROM`` по боевой — поэтому чистота E2E-БД гарантируется
        УЗЛОМ САМ: переход False→True удаляет прежний файл
        ``e2e_db_path`` (и его ``-wal``/``-shm``/``-journal``) и
        открывает его заново с нуля. Переход True→True (повторный
        ``ros2 param set ... true`` тем же значением посреди прогона)
        НЕ чистит базу второй раз — иначе повторный set обнулил бы уже
        накопленные за акт регистрации. Боевой ``db_path`` не трогается
        вообще никогда — это единственный код, которому разрешено уводить
        узел с боевой БД.
        """
        if enabled == self._e2e_mode_active:
            self.get_logger().info(
                f"🧪 e2e_mode: уже {'включён' if enabled else 'выключен'} — no-op"
            )
            return True

        target_path = self._e2e_db_path if enabled else self._prod_db_path
        try:
            with self._db_lock:
                old_db = self._db
                if enabled:
                    # Гарантия чистой базы — только на переходе в E2E-режим,
                    # см. docstring выше. Боевой self._prod_db_path в этой
                    # ветке не участвует вообще.
                    self._wipe_e2e_db_file()
                self._db = SpeakerDatabase(target_path)
                self._e2e_mode_active = enabled
                old_db.close()
        except Exception as exc:  # noqa: BLE001 — переключение БД не должно ронять ноду
            self.get_logger().error(
                f"❌ e2e_mode={'ON' if enabled else 'OFF'} переключение провалилось: "
                f"{type(exc).__name__}: {exc} — активная БД дикторов НЕ изменена "
                f"(осталась {'E2E' if self._e2e_mode_active else 'боевая'})"
            )
            return False

        # #3904 — режим владельца сразу в /e2e/mode (последователи переключают
        # свои БД), взведённый таймер снятия больше не действует.
        self._e2e_owner.mode_changed()
        # WARNING, не info: смена активной БД дикторов — событие, которое
        # обязано быть видно в `docker logs voice-assistant` без фильтров —
        # ровно то, чего не хватало в issue #2750, когда обнуление
        # происходило вне логов ноды вообще.
        self.get_logger().warning(
            f"🧪 speaker_id_node: e2e_mode={'ON' if enabled else 'OFF'} — "
            f"активная БД дикторов теперь {target_path!r} "
            f"({'боевая speakers.db НЕ используется, пока режим включён' if enabled else 'вернулись на боевую'})"
        )
        return True

    def _merge_identity(self, src_id: str, dst_id: str) -> Tuple[int, int]:
        """Issue #2440 — склейка через шов идентичности (эмбеддинги + факты).

        Запускает асинхронную операцию шва в отдельном event loop: колбэк
        ROS синхронный, а ``MemoryStore`` — async. Merge — редкая операторская
        команда, поэтому блокировка колбэка на несколько мс допустима.
        Возвращает ``(embeddings_moved, facts_moved)``.
        """
        import asyncio

        return asyncio.run(self._merge_identity_async(src_id, dst_id))

    async def _merge_identity_async(self, src_id: str, dst_id: str) -> Tuple[int, int]:
        """Асинхронное тело склейки: шов переносит и эмбеддинги, и факты."""
        from rob_box_harness.memory import SQLiteVoiceMemory
        from rob_box_voice.utils.identity_seam import VoiceIdentitySeam

        db_path = str(
            self.get_parameter("memory_db_path").value or "/data/harness_voice.db"
        )
        # Issue #2751 — второй писатель фактов (voice_facts в БД
        # инструментов), см. docstring VoiceIdentitySeam.__init__.
        legacy_facts_db_path = str(
            self.get_parameter("voice_facts_db_path").value or tools_db_path()
        )
        store = SQLiteVoiceMemory(db_path=db_path)
        try:
            await store.init()
            seam = VoiceIdentitySeam(
                self._db, store, legacy_facts_db_path=legacy_facts_db_path
            )
            return await seam.merge(src_id, dst_id)
        finally:
            try:
                await store.teardown()
            except Exception:  # noqa: BLE001
                pass

    def _do_register(
        self,
        name: str,
        embedding: np.ndarray,
        speaker_id: Optional[str],
        duration_sec: Optional[float] = None,
        utterance_id: Optional[str] = None,
    ) -> bool:
        """Persist speaker embedding to DB and acknowledge.

        Issue W5-4 — использует ``register_or_merge()`` вместо голого
        ``register()``: если ``speaker_id`` не передан явно (обычный путь
        от LLM-тула register_speaker), сначала проверяется, не похож ли
        голос на уже известный профиль (порог REGISTER_MATCH_THRESHOLD,
        строже обычной идентификации) — и, при совпадении ИМЕНИ, эмбеддинг
        дописывается в существующий профиль вместо создания дубля. Именно
        отсутствие этой проверки было причиной бага «один голос — два
        профиля» (денчик/эйджик): раньше КАЖДЫЙ вызов register_speaker
        создавал новый speaker_id безусловно.

        ADR-0127 — если голос похож, а имя ДРУГОЕ, слияния не будет:
        заводится отдельный профиль, а сюда приезжают поля ``conflict_*``.
        Предупреждение печатает именно нода: ``logging``-строки из
        ``utils.speaker_embeddings`` в ``docker logs voice-assistant`` не
        попадают (run 35667281570 — в логе видно только то, что пишет
        ``self.get_logger()``), а оператору нужно увидеть, что робот
        принял двух людей за одного.

        Issue #2769 — ``duration_sec`` уходит в
        ``register_or_merge(duration_sec=...)``: если реплика короче
        ``MIN_REGISTER_AUDIO_DURATION_SEC``, тот бросает
        :class:`speaker_embeddings.AudioTooShortError` ДО записи в БД.
        Здесь это исключение — единственная точка перехвата на пути от
        LLM-тула register_speaker до диска: профиль НЕ создаётся, вместо
        обычного ack публикуется ``{"event": "register_error", "error":
        "too_short", ...}`` на тот же ``/voice/speaker/result`` (тем же
        каналом, которым уходит ``event="registered"`` — dialog_node
        слушает оба и просит пользователя повторить фразу, см.
        ``_on_speaker_result``). Возвращает ``False`` в этом случае,
        ``True`` — если профиль реально создан/дополнен, чтобы вызывающий
        код (``_process_utterance`` / ``_on_register_request``) не считал
        отказ успешной регистрацией в логах и метриках.

        Issue #2863 — повторный register_speaker того, кого фраза УЖЕ
        узнала под этим же именем, — не регистрация, а «уже знаю»
        (см. :meth:`_already_known_as`).

        #4054 (решение Шифу 27.10) — фраза УВЕРЕННО узнана под ДРУГИМ
        именем: один голос — одна личность, профиль переименовывается,
        второго нет (:func:`_rename_by_voice`). Конфликт ADR-0127 ниже
        остаётся только для полосы сомнения: голос не ниже порога слияния,
        но не уверенный (single/contested).
        """
        # #5019 — старт и любой сбой логирует ``_observe_register`` до/вместо молчания пула.
        return _observe_register(
            self,
            name,
            embedding,
            speaker_id,
            duration_sec,
            utterance_id,
            _persist_registration,
        )

    def _already_known_as(
        self, name: str, embedding: np.ndarray, duration_sec: Optional[float]
    ) -> Optional[SpeakerMatch]:
        """Issue #2863 — фраза уже узнана (identify_threshold) под этим именем
        И обычная регистрация не сольёт её чисто в тот же профиль.

        Живой случай (акт 2, run 35886659057): «Саша» узнан на 0.877 по
        фразе 2.67с, LLM повторно зовёт register_speaker(«Саша») —
        register_or_merge отказывал по too_short (< 3.0с), робот говорил
        «Не расслышал», а mcp_server сбрасывал Сашу в ∅. Второй путь к
        лишнему якорю — score между identify_threshold и
        REGISTER_MATCH_THRESHOLD: register_or_merge завёл бы профиль-тёзку.
        В обоих случаях человек уже узнан — ответ «уже знаю», новый эталон
        не нужен. Если же фраза длинная и score >= порога слияния —
        ``None``: штатный register_or_merge допишет её в тот же профиль.
        """
        match = self._db.identify(embedding)
        if match is None or not _se_mod._same_speaker_name(match.name, name):
            return None
        too_short = (
            duration_sec is not None
            and duration_sec < _se_mod.MIN_REGISTER_AUDIO_DURATION_SEC
        )
        if too_short or match.confidence < _se_mod.REGISTER_MATCH_THRESHOLD:
            return match
        return None

    def _ack_already_known(
        self, known: SpeakerMatch, utterance_id: Optional[str]
    ) -> None:
        """Issue #2863 — честный ack «уже знаю», без нового якоря.

        Форма — обычный ``event="registered"`` (+ ``already_known``): все
        потребители его уже понимают (mcp_server держит этого диктора
        текущим, dialog_node молчит, vision_face_node не реагирует), и
        ни один не сбрасывает диктора. Рост галереи — по правилам #2833:
        открывается growth-сессия владельца, дальнейшие фразы проходят тот
        же гейт ``_apply_growth_session`` (growth_owner_min_score, отрыв от
        конкурента, потолок галереи). Саму эту фразу повторно не пишем:
        в ``_process_utterance`` она уже была предъявлена
        ``_apply_growth_session`` (если сессия была открыта).
        """
        self.get_logger().info(
            f"👌 [issue #2863] register_speaker('{known.name}'): фраза уже "
            f"узнана как '{known.name}' (id={known.speaker_id[:8]}, "
            f"score={known.confidence:.3f}) — новый эталон не нужен, «уже знаю»"
        )
        _publish_speaker_result(
            self._result_pub,
            {
                "event": "registered",
                "name": known.name,
                "speaker_id": known.speaker_id,
                "reused_profile": True,
                "already_known": True,
                "utterance_id": utterance_id,
            },
        )
        recent_voice.remember(self, known)
        self._open_growth_session(known.speaker_id, known.name)

    def _open_growth_session(self, speaker_id: str, name: str) -> None:
        """Открыть growth-сессию владельца, если она ещё не его (#2863/#2906)."""
        session = self._growth_session
        if session is None or session["speaker_id"] != speaker_id:
            self._growth_session = {
                "speaker_id": speaker_id,
                "name": name,
                "last_utterance_at": time.time(),
                "count": 0,
            }

    # ── Эпитеты (issue #1787) ─────────────────────────────────────────────────

    def _assign_epithet(
        self,
        speaker_id: str,
        tags,
        sentiment: float,
        reason: str,
    ) -> Optional[str]:
        """Подобрать свободную кличку из словаря и записать её в профиль.

        ``epithet_exchange.taken`` — то самое место, где закрывается
        коллизия тёзок: кандидат не может совпасть ни с одной уже выданной
        кличкой — ни голоса, ни лица (#3781). Кличку от LLM (слой 2, топики
        ``/voice/speaker/{epithet_request,epithet}``) просил и присылал только
        ``dialog_node`` v1 — цепочка удалена (#4354 A2).
        """
        candidate = epithets.choose_epithet(
            tags,
            speaker_id=speaker_id,
            taken=epithet_exchange.taken(self._db, getattr(self, "_face_epithets", None), speaker_id),
            sentiment=sentiment,
        )
        if not self._db.set_epithet(speaker_id, candidate.label, reason):
            return None
        self.get_logger().info(
            f"🔤 [issue 1787] Эпитет {speaker_id[:8]} → {candidate.label!r} "
            f"(кластер={candidate.source_cluster}, {reason})"
        )
        return candidate.label

    def _ensure_epithet(self, speaker_id: str) -> None:
        """Выдать кличку сразу при регистрации, если её ещё нет.

        Регистрация — момент, когда робот впервые «знакомится» с голосом;
        тем речи у профиля нет, поэтому кличка — из нейтрального пула.
        """
        try:
            if self._db.get_epithet(speaker_id):
                return
            self._assign_epithet(speaker_id, [], 0.0, epithets.REASON_FIRST_SEEN)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(
                f"⚠️ [issue 1787] Не удалось назначить эпитет "
                f"{speaker_id[:8]}: {type(exc).__name__}: {exc}"
            )

    def _publish_result(
        self,
        match: Optional[SpeakerMatch],
        source: Optional[str] = None,
        name_decision: Optional[str] = None,
        utterance_id: Optional[str] = None,
        inconclusive: Optional[str] = None,
        candidate: Optional[SpeakerMatch] = None,
    ) -> None:
        """Serialise and publish the speaker identification result.

        Issue #3767 — ``candidate`` (лучший кандидат без порога): у неузнанной
        фразы (``match=None``) уходит как ``candidate_name``/``candidate_score``
        — гипотеза для метки фразы бэклога, не имя.

        Issue #2863 — ``inconclusive`` (причина, только для ``match=None``):
        биометрия фразу не оценила (нет эмбеддинга / мало речи). Payload
        остаётся is_known=false (фраза имя не получает, #2829), но несёт
        ``"inconclusive": true, "reason": ...`` — сигнал «не знаю», а не
        «это другой человек»; потребители по нему узнанного не сбрасывают.

        Issue #2748 — ``source`` — необязательная метка происхождения
        сигнала. Обычная идентификация по фразе её не ставит (совместимость
        со старым форматом payload, который уже читают dialog_node /
        mcp_server / vision_face_node). ``source="register"`` ставит
        ``_do_register()`` — сигнал «имя названо человеком при регистрации»,
        а не «косинус посчитал похожим»; vision_face_node принимает его
        наравне с обычным узнаванием (см. ``_on_speaker_result`` там —
        гейт только на ``is_known``, поле ``source`` не проверяется).

        Issue #2809 — ``name_decision`` — исход
        :func:`classify_name_confidence` ("confident"/"single"/
        "contested"), посчитанный вызывающим кодом (``_process_utterance``),
        у которого есть полный список кандидатов ``identify_candidates()``.
        ``source="register"`` (имя названо человеком секунду назад, не
        догадка по cosine) обходит это решение безусловно — считается
        confident. ``None`` — вызывающий код не считал (старые/тестовые
        пути) — консервативный дефолт по одному только confidence, без
        учёта конкурентов, без tentative-полей.

        При НЕ-confident исходе ``name`` остаётся ``None`` (ADR-0123 §6,
        issue #2771 — vision_face_node сливает лица только по
        подтверждённому имени, гипотеза до него доехать не должна), а
        payload получает три дополнительных поля-гипотезы для
        dialog_node (issue #2809, продолжение — переспрос):

        * ``tentative_name`` — лучшая догадка биометрии (только при
          ``name_decision == "single"`` — при "contested" её нет НИКОГДА,
          даже как гипотезы: два кандидата с разными именами похожи
          одинаково, поднимать одно из двух имён рискованно, см. n210);
        * ``tentative_conf`` — её confidence (дублирует ``confidence``
          явным именем поля — потребителю не нужно помнить, что это то
          же число);
        * ``tentative_kind`` — "single" | "contested", см.
          ``classify_name_confidence``.
        """
        if match is None:
            payload, line = _unknown_payload(utterance_id, inconclusive, candidate)
        elif not match.named:
            payload, line = _unnamed_payload(match, utterance_id, source)
        else:
            payload, line = _named_payload(
                match,
                source,
                name_decision,
                utterance_id,
                band_high=getattr(self, "_name_confidence_band_high", 0.80),
            )
        self.get_logger().info(line)
        _publish_speaker_result(self._result_pub, payload)
        voice_epithet.heard(self, payload)

    # ── Lifecycle ─────────────────────────────────────────────────────────────

    def destroy_node(self) -> None:
        if hasattr(self, "_executor"):
            self._executor.shutdown(wait=False)
        if hasattr(self, "_db"):
            self._db.close()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SpeakerIdNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        shutdown_rclpy(rclpy)  # обработчик SIGINT мог закрыть контекст сам - без RCLError и «exit code 1» (ros_exit)


if __name__ == "__main__":
    main()
