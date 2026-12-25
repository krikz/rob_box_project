"""Сет из генерации (ADR-0158 §2.7, решения Шифу В2/В4/В5; PR-8): кэш сначала, недостающее — генерацией по ходу.

Звук, стыки и события — ``SetSession`` поверх ``PlayerOwner`` (тот же сет, что у синтеза): здесь только источник
треков ``(track_no, deck) -> AudioTrack | Track`` (шов ``session.TrackSource``) и заказы генерации.

* План: треки кэша жанра (``source.set_cache``: инструментал, свежие первыми) закрывают сколько могут; недостающее
  заказывается по одной задаче за раз (2 варианта на задачу), не больше ``GEN_SET_MAX_TASKS`` и в пределах лимита сета
  (``engine.gen.budget``: ``set_spent`` в ``generate_into_cache``). Заказ — при подготовке трека, то есть на
  ``started`` предыдущего (ADR §2.7 «заказ N+1 на started(N)»).
* Первая задача — ``GEN_SET_FIRST_MODEL`` (V6_MINI), если кэш не закрыл первый трек (В2); остальные — ``GEN_SET_MODEL``.
* Варианты одной задачи соседями не ставятся (§1.4: подряд — «вариация одного трека»); не готово ничего другого к
  сроку — лестница :class:`SetPool` (#4009): второй вариант той же задачи (§2.7), готовый трек другого слота, запас
  библиотеки (:func:`set_reserve`: другие варианты задач плана, каверы тех же произведений, кэш темы и стиля) и
  только последним — повтор сыгранного: причина в строке ``[gen set]`` и фраза кода (:func:`repeat_text`), не молча.
* Мост (В4): кэш пуст — первым треком сета играет синтез, пока пишется первая генерация (сет продлевает мост
  проходами формы): стилем сета, а стиль, который синт не играет, — ближайшим сильным (``source.synth_key``: под
  чиптюн-сет — чиптюн, под гранж — брейкбит). Фразу моста строит код из фактов (:func:`bridge_text`).
* Тема (#3775, решение Шифу 21.10): из N треков сета K берутся из кэша по теме (``source.theme_cache``) и играют
  сразу, N − K заказываются; K = 0 — пока пишется первый трек темы, тихо (``SET_BACKGROUND_GAIN``) играет фон — трек
  кэша стиля сета — и фраза кода «Готовлю сет на тему …» (:func:`background_text`); кэша стиля нет — мост синтезом.
* Провал генерации (В3): заказов больше нет, сет доигрывает то, что есть; фраза причины — от кода. Исключение (В17):
  Suno отклонил кавер произведения (``rejected``) после всех попыток ``COVER_TRIES`` — выходит только это
  произведение, его слоты берут другие произведения темы, заказы идут дальше.
* Стили по трекам (решение Шифу 14.10): «в стилях клуб, джангл и джаз» — стиль каждого трека по кругу
  (``GenSet.genres``); путь каждого трека — чойсер (``SourceRouter.route_slots``: кэш → генерация → синтез), заказ —
  для ближайшего трека, чьему стилю не хватает готового; тема сета — в теги заказа (``source.order_tags``) и,
  если её назвал человек, в тему трека в кэше (``GenJob.theme``).

Стрим до ``success`` (замер 13.10, ``f5aa62a5…``, V6 × 120 с): ``stream_audio_url`` на стадии ``text`` (32 с) отдал весь
файл за 6 с, ``success`` — на 50 с; после ``success`` тот же URL отдаёт те же байты (не пусто). Выигрыш 12–18 с нужен
только первому треку сета, а его закрывает мост — здесь стрим не используется (см. описание PR).
"""

from __future__ import annotations

import logging
import math
import subprocess
import threading
import time
import zlib
from dataclasses import dataclass, replace
from types import MappingProxyType
from typing import Any, Callable, Dict, List, Mapping, Optional, Sequence, Set, Tuple

from rob_box_music import knowledge as kn
from rob_box_music.dj_line import tracks_word
from rob_box_music.render.audio import xfade_beats
from rob_box_music.sound_ask import SoundAsk
from rob_box_music.source import (CACHE, COVER_SLOT, GENERATE, REASON_WORDS, SYNTH, CacheTrack, CoverWork, SourceAsk,
                                  cover_rejected_text, cover_slot, engine_route, gen_kind, order_tags, slot_style,
                                  synth_key, theme_fit, theme_title)
from rob_box_music.works import norm

from ..renardo_adapter import ALIGN_LEAD_BEATS
from ..session import NEARLY_LEAD_BEATS
from .audio import AudioUnavailable, audio_track, play_seconds, repeated
from .budget import Budget
from .cover import RTTTL_SOURCE
from .library_play import content_fact
from .pipeline import generate_into_cache
from .provider import GEN_TIMEOUT_S, GenJob, GenUnavailable

_LOG = logging.getLogger(__name__)

#: Запас до ``nearly_finished`` играющего файла: ждать генерацию дольше — стык не успеет встать.
WAIT_MARGIN_S = 8.0
#: Код отказа пути (``engine_tools.SOURCE_DECLINED``; равенство держит тест).
DECLINED = "music_source"


@dataclass(frozen=True)
class SetItem:
    """Трек сета из кэша: ``group`` — задача (варианты одной задачи — одна группа), ``origin`` — cache/generated.
    ``hook`` — название мелодии трека для реплики диджея (#4006): у кавера — произведение; у инструментала «» —
    его название лишь метка заказа (``theme_title`` темы, иначе «RoBBox <стиль> set»), одна у всех вариантов и
    задач темы: на каждом переходе она звучала бы одной и той же связкой, а мелодии не называет.
    ``piece`` — произведение кавера (каталожное название в виде ``works.norm``): по нему сет не ставит одну мелодию
    дважды, пока есть другие; у инструментала «»."""

    id: str
    group: str
    title: str
    origin: str = "cache"
    genre: str = ""
    hook: str = ""
    piece: str = ""


#: До первого трека сета соседа нет.
NOTHING = SetItem("", "", "")


def cache_item(track: CacheTrack, genre: str) -> SetItem:
    """Трек кэша → трек сета: кавер несёт мелодию своего произведения (``work_id`` — каталожное название)."""
    hook = track.work_id if track.kind == "cover" else ""
    return SetItem(track.id, track.group or track.id, track.title, genre=genre, hook=hook, piece=norm(hook))


def same_work(one: SetItem, other: SetItem) -> bool:
    """Каверы одной мелодии: то же произведение или то же название вслух (в каталоге одну тему пишут по-разному, а
    зритель слышит «Марио» и снова «Марио», сет ``gen21351`` 23.12)."""
    return bool(one.piece and other.piece) and (one.piece == other.piece or norm(one.title) == norm(other.title))


def item_facts(item: SetItem) -> Dict[str, str]:
    """Факты описания трека сета (``rob_box_music.track_brief``, #4060): стиль слота трека (не стиль сета: в сете их
    несколько) и у кавера его оригинал; чего у трека нет - ключа нет."""
    facts = {"style": slot_style(item.genre), "cover": item.hook}
    return {k: v for k, v in facts.items() if v}


def pick_item(ready: Sequence[SetItem], used: Set[str], prev_group: str, prev: SetItem = NOTHING,
              plays: Mapping[str, int] = MappingProxyType({})) -> Tuple[Optional[SetItem], str]:
    """Следующий трек из готовых: не сосед ни по задаче, ни по мелодии (``prev`` — предыдущий трек) — ``ok``: реже
    игранное в сете произведение (``plays``), не тёзка соседа, из задачи, у которой несыгранных больше (её второй
    вариант не останется последним без разделителя); иначе та же мелодия — ``sibling`` (сначала другая задача);
    нет — None."""
    fresh = [item for item in ready if item.id not in used]
    left = {group: sum(item.group == group for item in fresh) for group in {item.group for item in fresh}}
    apart = [item for item in fresh if item.group != prev_group and not same_work(item, prev)]
    if apart:
        return min(apart, key=lambda item: (plays.get(item.piece, 0), bool(item.title) and item.title == prev.title,
                                            -left[item.group])), "ok"
    twins = sorted(fresh, key=lambda item: (item.group == prev_group, -left[item.group]))
    return (twins[0], "sibling") if twins else (None, "")


def supply_of(ready: Sequence[SetItem], used: Set[str], inflight: int) -> int:
    """Сколько треков подряд закрывают готовые и заказанные без соседей-вариантов: у одной задачи из двух
    несыгранных вариантов подряд годится один (между ними нужен трек другой задачи)."""
    fresh = [item for item in ready if item.id not in used]
    groups = len({item.group for item in fresh}) + inflight
    return min(len(fresh) + 2 * inflight, max(0, 2 * groups - 1))


def tasks_needed(slots_left: int, supply: int, ordered: int) -> int:
    """Сколько ещё задач заказать: недостающие треки по 2 варианта на задачу, не больше ``GEN_SET_MAX_TASKS``."""
    missing = max(0, slots_left - supply)
    return min((missing + 1) // 2, max(0, kn.GEN_SET_MAX_TASKS - ordered))


def task_model(ordered: int, bridge: bool) -> str:
    """Первая задача при мосте (кэш не закрыл первый трек) — быстрая модель, остальные — качество (В2)."""
    return kn.GEN_SET_FIRST_MODEL if ordered == 0 and bridge else kn.GEN_SET_MODEL


def genre_name(genre: str) -> str:
    genre = slot_style(genre)
    return kn.GEN_STYLES[genre].name if genre in kn.GEN_STYLES else genre


def bridge_text(genre: str, model: str) -> str:
    """Фраза моста — от кода (ADR-0148): что пишется, что играет сейчас, через сколько секунд. Синт играет сам стиль
    сета — «живой синт», а не то же слово второй раз."""
    style = synth_key(genre)
    playing = "живой синт" if style == genre else genre_name(style)
    eta = int(round(kn.GEN_MODELS[model].typical_s / 10.0) * 10)
    return f"Пока я дописываю {genre_name(genre)} — вот вам {playing}, секунд {eta}."


def set_head(genres: Any) -> str:
    """«Рок-сет» одним стилем; «Сет «клуб, драм-н-бейс, джаз»» — стили по трекам."""
    names = [genre_name(g) for g in ((genres,) if isinstance(genres, str) else dict.fromkeys(genres))]
    if len(names) == 1:
        return f"{names[0][:1].upper()}{names[0][1:]}-сет"
    return f"Сет «{', '.join(names)}»"


def set_notes(unknown: Sequence[str], dropped: Sequence[Tuple[str, str]]) -> str:
    """Что из просьбы не сыграет — от кода: непонятые слова стилей и стили без пути (``(стиль, причина)``)."""
    parts = []
    if unknown:
        listed = ", ".join(f"«{w}»" for w in unknown)
        parts.append(f"{'Стиль' if len(unknown) == 1 else 'Стили'} {listed} не знаю.")
    for genre, reason in dropped:
        parts.append(f"Без «{genre_name(genre)}»: {REASON_WORDS.get(reason, reason) if reason else 'нечем играть'}.")
    return " ".join(parts)


def synth_set_note(reason: str, style: str) -> str:
    """Синтез-сет — запас (В13): почему не кэш и не генерация; генерации нет совсем — «»."""
    from rob_box_music.source import QUIET_REASONS

    if reason in QUIET_REASONS:
        return ""
    return f"Сгенерировать сет сейчас не могу: {REASON_WORDS.get(reason, reason)} — играю своё: {genre_name(style)}."


def background_text(theme: str) -> str:
    """Фраза запуска сета темы, когда по теме в кэше ничего и играет тихий фон — от кода (Шифу 21.10, #3775)."""
    return f"Готовлю сет на тему «{theme}», пока немного фона."


def theme_why(tracks: int, themed: int, ordered: int, gen_reason: str) -> str:
    """Почему столько заказано (строка лога ``[gen set]``): кэша по теме хватило, не было, дозаказ, денег нет."""
    if themed >= tracks:
        return "по теме хватило кэша — без заказа"
    if ordered < tracks - themed:
        return f"заказать все недостающие нельзя: {gen_reason or 'путь трека — кэш стиля/синтез'}"
    return "по теме в кэше ничего — сет заказом" if not themed else "дозаказ недостающих, что есть — сразу"


def themed_count(tags: str, routes: Sequence[Any]) -> int:
    """K — сколько треков сета взято из кэша по теме (``source.theme_fit`` ≥ ``THEME_FIT_MIN``)."""
    return sum(r.kind == CACHE and r.track is not None and theme_fit(tags, r.track) >= kn.THEME_FIT_MIN
               for r in routes)


def theme_note(tags: str, routes: Sequence[Any], themed: int, background: Optional[CacheTrack]) -> str:
    """Часть строки ``[gen set] слоты``: K по теме из кэша, заказано треков (задач), фон, почему (#3775); у темы —
    ещё сколько взято из кэша стиля без темы (тема не названа человеком и по ней ничего, 29.10 «давай В»)."""
    ordered = sum(r.kind == GENERATE for r in routes)
    head = (f"по теме из кэша={themed if tags else '—'} заказ={ordered} (задач ≈{math.ceil(ordered / 2)}) "
            f"фон={f'да {background.id}' if background else 'нет'}")
    if not tags:
        return head
    styled = sum(r.kind == CACHE and r.track is not None for r in routes) - themed
    if styled and not themed:
        rest = "заказ только недостающих" if ordered else "без заказа"
        return f"{head} — по теме в кэше ничего: из кэша стиля={styled}, {rest}"
    reason = next((r.gen_reason for r in routes if r.gen_reason), "")
    tail = f"; из кэша стиля={styled}" if styled else ""
    return f"{head} — {theme_why(len(routes), themed, ordered, reason)}{tail}"


def launch_text(genre: Any, tracks: int, cached: int, gen_reason: str) -> str:
    """Фраза запуска сета без моста — от кода: сколько из сочинённого раньше, допишет ли остальное (G3)."""
    head = set_head(genre)
    if cached >= tracks:
        return f"{head} из сочинённого раньше: {tracks} {tracks_word(tracks)}."
    if not gen_reason:
        return f"{head} на {tracks} {tracks_word(tracks)}: {cached} из сочинённого раньше, остальные допишу по ходу."
    words = REASON_WORDS.get(gen_reason, gen_reason)
    return f"{head} из сочинённого раньше: только {cached} {tracks_word(cached)} — дописать не могу: {words}."


def failed_text(genre: str, reason: str) -> str:
    return f"Дописать {genre_name(genre)} не вышло: {REASON_WORDS.get(reason, reason)} — доиграю из того, что есть."


#: Почему сет повторяет сыгранное (#4009) — слова кода; причина провала генерации — её слова (``REASON_WORDS``).
REPEAT_WORDS = {
    "pending": "новый трек не успел дописаться",
    "tasks_full": "заказов на этот сет больше нет",
    "no_order": "новых треков на этот сет не заказано",
    "theme_cache": "новых треков на этот сет не заказано",
    "style_cache": "новых треков на этот сет не заказано",
}


def repeat_why(gen_reason: str, inflight: bool, ordered: int) -> str:
    """Ключ причины повтора (#4009): генерация не вышла или нельзя — её причина; заказ ещё пишется — ``pending``;
    задачи сета кончились (``GEN_SET_MAX_TASKS``) — ``tasks_full``; иначе ``no_order``."""
    if gen_reason:
        return gen_reason
    if inflight:
        return "pending"
    return "tasks_full" if ordered >= kn.GEN_SET_MAX_TASKS else "no_order"


def repeat_words(why: str) -> str:
    """Слова причины повтора: свои (:data:`REPEAT_WORDS`), иначе слова причины генерации (``REASON_WORDS``)."""
    return REPEAT_WORDS.get(why) or REASON_WORDS.get(why, why)


def repeat_text(item: SetItem, why: str) -> str:
    """Фраза повтора — от кода (#4009, ADR-0148): почему нового нет и что звучит второй раз."""
    words = repeat_words(why)
    return f"{words[:1].upper()}{words[1:]} — повторяю сыгранное: «{item.hook or item.title}»."


def _reserve_rank(track: CacheTrack, groups: Set[str], works: Set[str], tags: str, styles: Set[str]) -> Optional[int]:
    """Близость трека библиотеки к сету (меньше — ближе): вариант задачи плана, кавер произведения темы (любой стиль),
    по теме сета, инструментал стиля сета; чужой — ``None``. ``works`` - произведения темы в нормализованном виде
    (``works.norm``): название кавера в кэше и название пьесы темы пишут по-разному («Stranger Things: Intro Theme»)."""
    if track.group in groups:
        return 0
    if track.kind == "cover" and norm(track.work_id) in works:
        return 1
    if tags and theme_fit(tags, track) >= kn.THEME_FIT_MIN:
        return 2
    return 3 if track.kind == "instrumental" and track.style_key in styles else None


def set_reserve(library: Sequence[CacheTrack], taken: Sequence[CacheTrack], works: Sequence[str], tags: str,
                styles: Sequence[str], limit: int) -> List[CacheTrack]:
    """Запас сета (#4009): треки библиотеки вне плана (``taken``), которыми сет добирает, когда своего трека к сроку
    нет, — раньше повтора сыгранного. Ближе — раньше (:func:`_reserve_rank`), при равной близости — не игранные
    ``GEN_FRESH_HOURS``, затем порядок библиотеки (свежие первыми). Инструментал без «не нравится», не больше
    ``limit``. Живой сет ``gen64903`` (24.10): трек 2 повторил вариант ``d2e8a33b``, а второй вариант той же задачи
    ``337b8ffb`` лежал в библиотеке."""
    ids = {t.id for t in taken}
    groups, styles_set, titles = {t.group for t in taken}, {slot_style(s) for s in styles}, {norm(w) for w in works}
    ranked = []
    for no, track in enumerate(library):
        if track.id in ids or not track.instrumental or track.rating < 0:
            continue
        rank = _reserve_rank(track, groups, titles, tags, styles_set)
        if rank is not None:
            recent = track.played_ago_h is not None and track.played_ago_h < kn.GEN_FRESH_HOURS
            ranked.append(((rank, recent, no), track))
    return [track for _key, track in sorted(ranked, key=lambda pair: pair[0])][:max(0, limit)]


def slot_plan(keys: Sequence[str], genres: Sequence[str], unique: Sequence[str], slots: int) -> List[str]:
    """Ключ слота каждого трека-файла: ключи путей (стиль или кавер стиля, В14), иначе стили, иначе стили по кругу."""
    if keys and len(keys) == slots:
        return list(keys)
    if len(genres) == slots:
        return list(genres)
    return [unique[i % len(unique)] for i in range(max(1, slots))]


def respread(plan: Sequence[str], start: int, dead: Set[str], alive: Callable[[str], List[str]]) -> List[str]:
    """Слоты ``plan[start:]`` с ключом из ``dead`` (произведение вышло из сета, В17) → ключ другого произведения того же
    стиля (``alive(стиль)``, порядок темы): реже всех в плане, не сосед; других нет — инструментал стиля слота."""
    out = list(plan)
    for i in range(start, len(out)):
        if out[i] not in dead:
            continue
        keys = alive(slot_style(out[i]))
        near = {out[j] for j in (i - 1, i + 1) if 0 <= j < len(out)}
        pool = [k for k in keys if k not in near] or keys
        out[i] = min(pool, key=lambda k: (out.count(k), keys.index(k))) if pool else slot_style(out[i])
    return out


def turn_sources(sources: Sequence[Tuple[str, Any]], turn: int) -> Tuple[Tuple[str, Any], ...]:
    """Мелодии задачи ``turn`` (с 0) одного произведения в сете (#4012): задача начинает с партитуры ``turn`` по кругу
    (партитуры по годности — ``piece_cover._piece_cover``), остальные партитуры — запас попыток после отказа Suno (В17).
    RTTTL хуков (``RTTTL_SOURCE``) не вращаются: это запас в хвосте каждой задачи, а не основной источник N-й
    (ревью #4119: на круге из 3 партитур и хука четвёртая задача начинала бы с хука, то есть с запасного источника).
    Партитур нет вовсе — вращаются сами хуки. Живой сет 24.10: десять каверов «Stranger Things» — все из одной
    партитуры (барабанная партия)."""
    scores = tuple(s for s in sources if not s[0].startswith(RTTTL_SOURCE))
    hooks = tuple(s for s in sources if s[0].startswith(RTTTL_SOURCE))
    lead, reserve = (scores, hooks) if scores else (hooks, ())
    if not lead:
        return ()
    k = turn % len(lead)
    return lead[k:] + lead[:k] + reserve


class SetCovers:
    """Каверы произведений темы в треках сета (В14, В16): ``works`` — произведение по ключу слота
    ``cover|<стиль>|<пьеса>`` (план решил, какое произведение у какого трека), ``make(work, ask, set_spent)`` — тот же
    ``CoverMaker.make`` с попытками после отказа Suno (``cover.cover_tries``, В17); ``pieces`` — все произведения темы
    по порядку: ими закрываются слоты произведения, которое Suno не взял (:meth:`drop`)."""

    def __init__(self, works: Optional[Mapping[str, CoverWork]] = None,
                 make: Optional[Callable[[CoverWork, SourceAsk, float], Any]] = None,
                 pieces: Sequence[CoverWork] = ()) -> None:
        self._works, self._make = dict(works or {}), make
        self._pieces = tuple(dict.fromkeys(tuple(pieces) + tuple(self._works.values())))
        self._dead: Set[CoverWork] = set()

    def drop(self, key: str, plan: Sequence[str], start: int) -> Tuple[CoverWork, List[str], bool]:
        """Произведение слота ``key`` выходит из сета: ``(произведение, план, остались ли каверы впереди)`` — его слоты
        с ``start`` во всех стилях берут живые произведения (:func:`respread`)."""
        work = self._works.get(key, CoverWork(key, ""))
        self._dead.add(work)
        dead = {k for k in plan if k == key or self._works.get(k) == work}
        out = respread(plan, start, dead, self.alive)
        return work, out, any(k.startswith(COVER_SLOT) for k in out[start:])

    def alive(self, style: str) -> List[str]:
        """Ключи слотов живых произведений темы в стиле ``style`` (порядок темы)."""
        keys = []
        for work in (w for w in self._pieces if w not in self._dead):
            key = cover_slot(style, work.title)
            self._works.setdefault(key, work)
            keys.append(key)
        return keys

    def task(self, key: str, ask: SourceAsk, spent: float) -> Tuple[List["SetItem"], str, float]:
        """Задача кавера произведения слота в его стиле → ``(варианты, task_id, кредиты)``."""
        work = self._works.get(key)
        if work is None or self._make is None:
            raise GenUnavailable("no_material", f"кавер {key}: материала нет")
        result = self._make(work, replace(ask, genre=slot_style(key)), spent)
        if result.reason:
            raise GenUnavailable(result.reason, f"кавер «{work.title}»")
        name = work.spoken or work.title
        return ([SetItem(t, result.task_id, f"{name} (кавер)", "generated", key, name, norm(work.title))
                 for t in result.track_ids], result.task_id, result.credits)


def _say(speak: Optional[Callable[[str], Any]], text: str) -> None:
    if speak is not None:
        speak(text)


def _thread(fn: Callable[[], None]) -> None:
    threading.Thread(target=fn, name="rbx-gen-set", daemon=True).start()


def set_label(theme: str, genre: str) -> str:
    """Тема сета для снимка и реплик: тема человека, иначе стиль сета («синтвейв»)."""
    return theme or genre_name(genre)


class SetTalk:
    """Номер, снимок и реплика треков сета из генерации (#4006). Номер трека в сете — без моста: мост лишь держит звук,
    пока пишется первый трек (его фразу говорит запуск), «трек 1 из N» — первый файл. Название и номер играющего
    трека — в снимок плеера (``publish`` = ``PlayerOwner.update_dj``); факты трека и реплика на переходе —
    ``lines`` (``engine.dj_lines.TransitionLines``: тот же объект и те же правила, что у сета синтезом, одна фраза на
    ``started``, LLM только красит); ``None`` — ни реплик, ни фактов. ``slots`` — сколько треков во всём сете: записи
    могут быть его частью (``set_sides``)."""

    def __init__(self, lines: Any, publish: Optional[Callable[[str, Dict[str, Any]], Any]], *, label: str, slots: int,
                 bridged: bool, seed: int) -> None:
        self._lines, self._publish, self.label, self.slots = lines, publish, label, slots
        self._bridge, self._seed = int(bridged), seed  # мост — трек 1 сессии, не трек сета
        self._numbers: Dict[str, int] = {}  # track_id деки → номер трека в сете

    def prepared(self, track_id: str, item: SetItem, track_no: int) -> None:
        """Трек ``track_no`` сессии собран: его факты и фраза LLM готовятся в фоне к его ``started``."""
        no = self._numbers[track_id] = track_no - self._bridge
        if self._lines is not None:
            self._lines.prepare_item(track_id, no, tracks=self.slots, theme=self.label, hook=item.hook or None,
                                     seed=self._seed, title=item.title)

    def started(self, track_id: str, item: SetItem) -> str:
        """``started`` трека: название и номер — в снимок; реплика — ``lines`` (в потоке). Пометка для лога."""
        no = self._numbers[track_id]
        if self._publish is not None:
            self._publish(track_id, {"name": item.title, "source": "generated", "library_id": item.id,
                                     "track_no": no, "tracks": self.slots,
                                     "title": f"{self.label} · трек {no} из {self.slots}", **item_facts(item)})
        return self._lines.on_started(track_id) if self._lines is not None else ""


@dataclass(frozen=True)
class Take:
    """Выбор трека слота (#4009): ``how`` — ``ok``/``sibling`` (свой слот), ``other`` (готовый трек другого слота),
    ``reserve`` (запас библиотеки), ``repeat`` (повтор сыгранного); ``why`` — у повтора ключ причины
    (:func:`repeat_why`)."""

    item: Optional[SetItem]
    how: str = ""
    why: str = ""


class SetPool:
    """Треки сета и выбор следующего — кодом, по лестнице (#4009): свой слот (:func:`pick_item`) → готовый трек другого
    слота → запас библиотеки (:func:`set_reserve`, сначала свой ключ слота) → повтор сыгранного — последним. Сосед с
    той же мелодией — после всех чужих (Шифу 23.12: «Марио» и сразу «Марио»). ``ready`` — готовые (кэш плана и
    сгенерированные; взятый запас переходит сюда), ``used`` — сыгранные. ``repeats`` — сыгранное можно поставить ещё
    раз; нет — новые кончились, и место займёт живой трек (``set_sides``)."""

    def __init__(self, ready: Sequence[SetItem] = (), reserve: Sequence[SetItem] = ()) -> None:
        self.ready: List[SetItem] = list(ready)
        self._reserve: List[SetItem] = list(reserve)
        self.used: Set[str] = set()
        self.repeats = True
        self._last = self._before = NOTHING  # предыдущий трек и тот, что был до него
        self._plays: Dict[str, int] = {}  # произведение → сколько раз звучало в этом сете
        self._said = ""  # причина повтора, уже названная в этой серии повторов

    def _pick(self, pool: Sequence[SetItem]) -> Tuple[Optional[SetItem], str]:
        return pick_item(pool, self.used, self._last.group, self._last, self._plays)

    def own(self, genre: str) -> Tuple[Optional[SetItem], str]:
        """Свой трек слота ``genre``: ``ok``, сосед с той же мелодией ``sibling``, нет — ``(None, "")``."""
        return self._pick([i for i in self.ready if i.genre == genre])

    def spare(self, genre: str, own: Tuple[Optional[SetItem], str] = (None, "")) -> Tuple[Optional[SetItem], str]:
        """Своего трека к сроку нет: готовый трек другого слота (``other``), запас библиотеки (``reserve``), повтор
        сыгранного (``repeat``); нечего — ``(None, "")``. Сначала ДРУГИЕ мелодии (готовые, запас своего ключа слота,
        весь запас), и только когда их нет — близнец только что сыгранной (§1.4: подряд — вариация одного трека): свой
        (``own``), затем чужие. Раньше запас своего слота с одним близнецом перебивал запас другого слота с чужой
        задачей (ревью #4119)."""
        mine = [i for i in self._reserve if i.genre == genre]
        for neighbour in ("ok", "sibling"):
            if neighbour == "sibling" and own[0] is not None:
                return own
            for pool, how in ((self.ready, "other"), (mine, "reserve"), (self._reserve, "reserve")):
                item, kind = self._pick(pool)
                if kind == neighbour:
                    if how == "reserve":
                        self._reserve.remove(item)
                        self.ready.append(item)
                    return item, how
        return self._repeat() if self.repeats else (None, "")

    def _repeat(self) -> Tuple[Optional[SetItem], str]:
        """Нового нет и не будет к сроку: давнее сыгранное (не сосед по мелодии и задаче) — в конец очереди."""
        apart = [item for item in self.ready if item.group != self._last.group]
        played = [item for item in apart if not same_work(item, self._last)] or apart or list(self.ready)
        if not played:
            return None, ""
        self.used.discard(played[0].id)
        self.ready.append(self.ready.pop(self.ready.index(played[0])))
        return played[0], "repeat"

    def take(self, item: SetItem, how: str, why: str = "") -> bool:
        """Трек взят: сыгран, сосед следующего. ``True`` — повтор с причиной, не названной в этой серии повторов:
        фраза кода нужна (серия кончается любым не-повтором)."""
        self.used.add(item.id)
        self._before, self._last = self._last, item
        if item.piece:
            self._plays[item.piece] = self._plays.get(item.piece, 0) + 1
        say = how == "repeat" and why != self._said
        self._said = why if how == "repeat" else ""
        return say

    def give_back(self, item: SetItem) -> None:
        """Взятый последним трек так и не прозвучал (сет переключили, #6949): он снова свободен."""
        self.used.discard(item.id)
        self._last = self._before
        if item.piece:
            self._plays[item.piece] -= 1


def short_genre(upcoming: Sequence[str], pool: SetPool, single: bool, ordered: int) -> Optional[str]:
    """Стиль ближайшего трека из ``upcoming``, которому не хватает готового; сет одним стилем (``single``) — с учётом
    вариантов-соседей. Хватает всем или задачи сета кончились — ``None``."""
    for genre in dict.fromkeys(upcoming):
        ready = [item for item in pool.ready if item.genre == genre]
        supply = supply_of(ready, pool.used, 0) if single else sum(item.id not in pool.used for item in ready)
        if tasks_needed(upcoming.count(genre), supply, ordered):
            return genre
    return None


class Patience:
    """Сколько сет ждёт запись, которую ещё пишут: пока играет файл — чтобы следующий успел встать, пока мост (он
    продлевается проходами) — до таймаута генерации. У сета с живой стороной срок свой (``set_sides.TillTheSeam``)."""

    def __init__(self) -> None:
        self.playing_s: Optional[float] = None  # длина играющего файла; None — играет мост

    def limit_s(self, bpm: int) -> float:
        """Срок ожидания в сете темпа ``bpm``."""
        if self.playing_s is None:
            return GEN_TIMEOUT_S
        return max(1.0, self.playing_s - NEARLY_LEAD_BEATS * 60.0 / bpm - WAIT_MARGIN_S)

    def left(self, seconds: float) -> float:
        """Сколько ждать ещё, если до срока ``seconds``."""
        return seconds


class GenSet:
    """Источник треков одного сета из генерации. ``bridge`` — ``deck -> Track`` синтеза-моста (первый трек) или
    None; ``gen_reason`` — почему генерировать нельзя («» — можно); ``speak`` — фразы провала генерации и повтора;
    ``lines`` — реплики диджея на переходах и факты играющего трека (``engine.dj_lines.TransitionLines``, тот же
    объект, что у сета синтезом; ``None`` — ни реплик, ни фактов); ``reserve`` — запас библиотеки (:func:`set_reserve`):
    им сет добирает до повтора сыгранного (#4009); ``look`` — образ диджея (``engine.set_look.SetLook``): звук и тема
    заказов, название сета; ``named`` — тему назвал человек: только такая пишется в кэш темой трека. Записи могут
    быть и частью сета, рядом с живыми треками (``set_sides``): :meth:`share`, :meth:`expect`, :meth:`give_back`."""

    def __init__(self, *, provider: Any, library: Any, ask: SourceAsk, genre: str, theme: str, set_id: str, bpm: int,
                 tracks: int, cache: Sequence[CacheTrack], bridge: Optional[Callable[[str], Any]] = None,
                 gen_reason: str = "", speak: Optional[Callable[[str], Any]] = None, log: Any = _LOG,
                 spawn: Callable[[Callable[[], None]], None] = _thread, run: Callable[..., Any] = subprocess.run,
                 clock: Callable[[], float] = time.monotonic,
                 publish: Optional[Callable[[str, Dict[str, Any]], Any]] = None, genres: Sequence[str] = (),
                 named: bool = True, keys: Sequence[str] = (), covers: Optional["SetCovers"] = None,
                 lines: Any = None, reserve: Sequence[CacheTrack] = (), look: Any = None) -> None:
        self._provider, self._library, self._ask, self._theme = provider, library, ask, theme
        self.set_id, self.bpm, self.slots = set_id, int(bpm), int(tracks)
        self.genres = tuple(dict.fromkeys(genres)) or (genre,)
        self.genre, self._named, self._look = self.genres[0], named, look
        #: ``publish`` — ``PlayerOwner.update_dj``: название и номер играющего трека — в снимок («что играет»)
        self.talk = SetTalk(lines, publish, label=set_label(theme, self.genre), slots=self.slots,
                            bridged=bridge is not None, seed=zlib.crc32(set_id.encode()))
        self._plan = slot_plan(keys, genres, self.genres, self.slots)
        self._covers = covers or SetCovers()  # каверы материала темы (В14)
        self._bridge, self.gen_reason, self._speak, self._log = bridge, gen_reason, speak, log
        self._spawn, self._run, self._clock = spawn, run, clock
        self._pool = SetPool([cache_item(t, self._genre_of(t)) for t in cache],
                             [cache_item(t, self._genre_of(t)) for t in reserve])
        self._taken, self._inflight, self.ordered, self.spent = 0, 0, 0, 0.0
        self._inflight_genre = ""
        self._until: Optional[int] = None  # до какого места плана нужны записи; None — до конца (:meth:`expect`)
        self._patience, self._hurry = Patience(), False
        self._items: Dict[str, Tuple[SetItem, str]] = {}  # track_id деки → (трек, как выбран)
        self.task_ids: List[str] = []
        self._cond = threading.Condition()

    @property
    def bridged(self) -> bool:
        return self._bridge is not None

    def _genre_of(self, track: CacheTrack) -> str:
        """Ключ слота трека кэша: кавер — кавер своего произведения и стиля; стиль свой, иначе стиль той же семьи
        синтеза (гранж — рок), иначе первый."""
        if track.kind == "cover" and cover_slot(track.style_key, track.work_id) in self._plan:
            return cover_slot(track.style_key, track.work_id)
        if track.style_key in self.genres:
            return track.style_key
        family = kn.GEN_STYLES.get(track.style_key)
        return next((g for g in self.genres if family is not None and family.synth is not None
                     and kn.GEN_STYLES[g].synth == family.synth), self.genres[0])

    def _slot_genre(self) -> str:
        return self._plan[min(self._taken, len(self._plan) - 1)]

    def expect(self, count: int) -> None:
        """Записей в сете будет ещё ``count``: остальные места — у живых треков, заказывать для них нечего (#6949)."""
        with self._cond:
            self._until = self._taken + count

    def share(self, patience: Patience) -> None:
        """Рядом есть живая сторона: пишущуюся запись ждать по ``patience`` (кто ждёт — посмотрит на срок сейчас), а
        сыгранное не повторять — лучше живой трек."""
        with self._cond:
            self._patience, self._pool.repeats = patience, False
            self._cond.notify_all()

    def hurry(self, now: bool = True) -> None:
        """Трек нужен сейчас: запись, которую ещё пишут, не ждать (заказ посреди сета кончился, на деке тишина —
        ``set_break``); ``now=False`` — ждать, как обычно."""
        with self._cond:
            self._hurry = now
            self._cond.notify_all()

    def give_back(self, track_no: int, deck: str) -> None:
        """Трек ``track_no`` прозвучит живым: запись, взятая на его место, снова свободна."""
        taken = self._items.pop(f"{self.set_id}:{track_no:02d}:{deck}", None)
        if taken is not None:
            with self._cond:
                self._pool.give_back(taken[0])
                self._taken -= 1

    def next_track(self, track_no: int, deck: str) -> Any:
        """Шов ``TrackSource``: мост (трек 1, кэш пуст) или файл кэша; заказ недостающего — здесь же. Трек того же
        места ещё раз (темп сета сменили, пока он ждал) — та же запись."""
        taken = self._items.get(f"{self.set_id}:{track_no:02d}:{deck}")
        if taken is not None:
            return self._audio(*taken, track_no, deck)
        self.order_more()
        if track_no == 1 and self._bridge is not None:
            return self._bridge(deck)
        for _ in range(3):  # файл не декодировался — следующий трек, а не отказ сета
            take = self._take(self._patience.limit_s(self.bpm))
            if take.item is None:
                raise RuntimeError(f"сет {self.set_id}: нечего ставить треком {track_no}")
            try:
                track = self._audio(take.item, take.how, track_no, deck)
            except AudioUnavailable as exc:
                self._log.warning(f"⚠️ [gen set] {self.set_id} трек {take.item.id} не звучит: {exc}")
                continue
            self._library.increment_play_count(take.item.id)
            self.order_more()
            return track
        raise RuntimeError(f"сет {self.set_id}: файлы треков не декодируются")

    def on_started(self, track_id: str) -> str:
        """Пометка строки ``started``: какой трек кэша и как выбран, есть ли реплика диджея; название и номер трека в
        сете (мост не в счёте) — в снимок плеера; факты и реплика перехода — ``lines`` (одна на трек, I23)."""
        item, how = self._items.get(track_id, (None, "bridge"))
        if item is None:
            return "gen=bridge"
        line = self.talk.started(track_id, item)
        return f"gen={item.id} {item.origin} {how} «{item.title}» {line}".rstrip()

    def _take(self, wait_s: float) -> Take:
        """Трек стиля этого слота; пишется его задача — ждать до срока; иначе (и когда свой — та же мелодия, что
        сейчас звучит) лестница :meth:`SetPool.spare` (другой слот, запас библиотеки, повтор — последним). Повтор — с
        причиной (:func:`repeat_why`) и фразой кода в начале серии повторов или при новой причине (#4009: не молча)."""
        end = self._clock() + wait_s
        with self._cond:
            while True:
                genre = self._slot_genre()  # план меняется, когда произведение выходит из сета (В17)
                item, how = self._pool.own(genre)
                left = 0.0 if self._hurry else self._patience.left(end - self._clock())
                if how == "ok" or not (self._inflight and self._inflight_genre == genre) or left <= 0:
                    break
                self._cond.wait(left)
            if how != "ok":
                item, how = self._pool.spare(genre, (item, how))
            why = repeat_why(self.gen_reason, bool(self._inflight), self.ordered) if how == "repeat" else ""
            say = item is not None and self._pool.take(item, how, why)
            self._taken += item is not None
        if why:
            self._log.warning(f"🔁 [gen set] {self.set_id} повтор {item.id} «{item.title}»: {repeat_words(why)} "
                              f"({why}; своего трека, готовых других и запаса нет)")
        if say:
            _say(self._speak, repeat_text(item, why))
        return Take(item, how, why)

    def _audio(self, item: SetItem, how: str, track_no: int, deck: str) -> Any:
        info = self._library.get_track_info(item.id)
        if not info.get("success"):
            raise AudioUnavailable("no_row", str(info.get("error")))
        track_id = f"{self.set_id}:{track_no:02d}:{deck}"
        track = replace(audio_track(info, track_id, run=self._run), bpm_nominal=self.bpm)
        self._patience.playing_s = track.duration_s
        self._items[track_id] = (item, how)
        self._log.info(f"🎧 [gen set] {self.set_id} трек {track_no}: {item.genre} {item.origin} {item.id} "
                       f"«{item.title}» ({how}, задача {item.group}) {track.duration_s:.0f} с")
        if self._look is not None and self._look.named:  # точные имена образа приходят, когда сет уже играет
            self.talk.label = self._look.title
        self.talk.prepared(track_id, item, track_no)
        return track

    def order_more(self) -> None:
        """Заказать следующую задачу, если недостающих треков больше, чем готовых и заказанных (одна за раз)."""
        with self._cond:
            upcoming = self._plan[self._taken:self._until]
            genre = (None if self.gen_reason or self._inflight else
                     short_genre(upcoming, self._pool, len(set(self._plan)) == 1, self.ordered))
            if genre is None:
                return
            cover = genre.startswith(COVER_SLOT)
            model = kn.COVER_MODEL if cover else task_model(self.ordered, self._bridge is not None)
            self._inflight, self._inflight_genre, self.ordered = 1, genre, self.ordered + 1
        self._spawn(lambda: self._generate(model, genre))

    def _job(self, model: str, genre: str) -> GenJob:
        """Заказ инструментала: теги стиля и темы; у сета в образе — его звук, без имени диджея."""
        title, sound, theme = self._theme, order_tags(self._theme), self._theme
        if self._look is not None:
            title, (sound, theme) = self._look.track_title, self._look.order(genre)
        tags = ", ".join(t for t in (kn.GEN_STYLES[genre].tags, sound) if t)
        return GenJob(kind="instrumental", style_key=genre, title=theme_title(title) or f"RoBBox {genre} set",
                      style_tags=tags, duration_s=kn.GEN_SET_DURATION_S, model=model,
                      theme=theme if self._named else "")

    def _task(self, model: str, genre: str) -> Tuple[List[SetItem], str, float]:
        """Задача инструментала стиля (теги стиля и темы) → ``(варианты, task_id, кредиты)``."""
        result = generate_into_cache(self._provider, self._library, Budget(self._library), self._job(model, genre),
                                     set_spent=self.spent)
        items = [SetItem(str(s["id"]), result.task_id, str(s.get("title") or ""), "generated", genre)
                 for s in result.saved if s.get("success")]
        return items, result.task_id, result.credits

    def _generate(self, model: str, genre: str = "") -> None:
        started, items, reason, genre = self._clock(), [], "", genre or self.genre
        try:
            items, task_id, spent = (self._covers.task(genre, self._ask, self.spent) if genre.startswith(COVER_SLOT)
                                     else self._task(model, genre))
            self.task_ids.append(task_id)
            self._log.info(f"🎛️ [gen set] {self.set_id} задача {task_id} {genre} {model}: {len(items)} вар., "
                           f"{spent:g} кр., {self._clock() - started:.0f} с")
        except GenUnavailable as exc:
            reason, spent = exc.reason, 0.0
        except Exception as exc:  # noqa: BLE001 — сбой заказа не роняет сет: он доигрывает то, что есть
            reason, spent = "provider_down", 0.0
            self._log.error(f"❌ [gen set] {self.set_id}: {type(exc).__name__}: {exc}")
        with self._cond:
            self._pool.ready.extend(items)
            self.spent, self._inflight = self.spent + spent, 0
            failed = self.gen_reason = reason or ("" if items else "provider_down")
            if failed == "rejected" and genre.startswith(COVER_SLOT):  # В17: без этой пьесы, сет заказывает дальше
                failed = self._drop_piece(genre)
            self._cond.notify_all()
        if failed:
            self._failed(model, genre)

    def _drop_piece(self, key: str) -> str:
        """Под замком: Suno не взял ни одну мелодию произведения слота ``key`` (В17) — его слоты впереди берут другие
        произведения темы (``SetCovers.drop``), фраза кода называет пьесу, следующий заказ — сразу (до ``notify``:
        ждущий трек видит новый заказ своего слота). Отказ кредитов не тратит — задача не в счёт ``GEN_SET_MAX_TASKS``."""
        before = self._plan[self._taken:]
        work, self._plan, others = self._covers.drop(key, self._plan, self._taken)
        self.gen_reason, self.ordered = "", self.ordered - 1
        self._log.warning(f"⚠️ [gen set] {self.set_id} «{work.title}»: Suno не взял ни одну мелодию — слоты {before} "
                          f"→ {self._plan[self._taken:]}")
        _say(self._speak, cover_rejected_text(work, others))
        self.order_more()  # Condition — на RLock: заказ из-под того же замка
        return ""

    def _failed(self, model: str, genre: str) -> None:
        self._log.warning(f"⚠️ [gen set] {self.set_id} генерация {genre} {model} не вышла: {self.gen_reason}")
        _say(self._speak, failed_text(genre, self.gen_reason))


#: Сколько мост ждёт результат генерации (кавер, песня: TTS + загрузка + Suno) до финала без него.
HOLD_WAIT_S = GEN_TIMEOUT_S + 120.0
#: Запас до доли входа результата: cue исполняет программу за ``ALIGN_LEAD_BEATS`` до неё, плюс доля на поток клока.
CUT_IN_CUE_BEATS = ALIGN_LEAD_BEATS + 1.0
_BAR = 4.0  # доли такта (``model.BEATS_PER_BAR``)


def cut_in_beat(position: Optional[Tuple[float, float, float]], cue: float = CUT_IN_CUE_BEATS) -> Optional[float]:
    """Доля входа готового результата поверх моста: ближайший такт, до которого успевает cue, — а не граница прохода
    формы моста (13.10: песня после клуба вставала до ~2 мин после готовности; 14.10: после моста-файла — 52 с).
    ``position`` — ``PlayerOwner.position`` моста: ``(доля клока, доля старта, форма)``; ``None`` — мост не играет.
    Штатный ``nearly_finished`` моста, попавший между постановкой и входом, видит поставленный результат и ничего не
    продлевает (``SetSession._on_nearly_finished``)."""
    if position is None:
        return None
    now = position[0]
    return (math.floor((now + cue) / _BAR) + 1) * _BAR


def cut_in_leave(position: Tuple[float, float, float], at: float, file: bool, bpm: int) -> Tuple[float, float]:
    """``(leave_at, fade)`` входа на доле ``at``: мост уходит через кроссфейд. Мост-файл: его нота звучит всю ``sus`` и
    после снятия плеера — её гасит огибающая деки (``fade`` долей, ``render.audio.deck_fade_args``), а плеер снимается
    до начала следующего прохода (новая нота прохода звучала бы полностью поверх результата); вход ровно на границе
    прохода — нота уже гаснет своим хвостом, огибающая деки не нужна."""
    xfade = xfade_beats(bpm)
    if not file:
        return at + xfade, 0.0
    _, start, form = position
    boundary = start + math.ceil((at - start) / form) * form
    return min(at + xfade, boundary), (xfade if boundary > at else 0.0)


class BridgeHold:
    """Мост держит звук, пока генерация не вернёт результат или провал (правило координатора 13.10: живой прогон —
    мост кавера доиграл форму за 22 с, кавер встал через 64 с, между ними 44 с тишины). Одна реализация для кавера
    пьесы (``PieceCover``) и песни голосом робота (``SongOrder``): ``SetSession`` из двух треков — мост (его форма
    повторяется, пока ждём) и результат, который входит кроссфейдом ``GEN_XFADE_S``; провал или таймаут — финал:
    мост ещё одним проходом и конец, без тишины посреди. ``model`` — ``Track`` синтеза или ``AudioTrack`` кэша моста
    (финал собирается из него на другой деке); ``program`` — уже собранная программа моста (дека A)."""

    def __init__(self, owner: Any, model: Any, program: Any, library: Callable[[], Any], *,
                 facts: Optional[Dict[str, Any]] = None, logger: Any = _LOG,
                 on_live: Callable[[], None] = lambda: None, run: Callable[..., Any] = subprocess.run,
                 wait_s: float = HOLD_WAIT_S, submit: Optional[Callable[[Callable[[], None]], None]] = None) -> None:
        from ..session import SetSession

        self._owner, self._model, self._program, self._library = owner, model, program, library
        self._facts, self._log, self.on_live, self._run, self._wait = dict(facts or {}), logger, on_live, run, wait_s
        self._result: Optional[Tuple[str, str]] = None  # (id трека кэша, название)
        self._seconds: Optional[float] = None  # сколько звучать результату; нет — один раз
        self.sounds_s = 0.0  # сколько результат прозвучит на деле: проходы файла, ближайшие к сроку
        self._event = threading.Event()
        self.bridge_id = program.track_id
        self.live_id = ""
        self._content: Dict[str, str] = {}  # что за запись результат (``library_play.content_fact``)
        self._submit = submit or _thread
        self.session = SetSession(owner, self._source, set_id=f"hold:{self.bridge_id}", bpm=program.bpm,
                                  logger=logger, tracks=2, fields=self._fields, on_track_started=self._started,
                                  submit=self._then_cut_in, entry_lead=False)

    def start(self) -> Dict[str, Any]:
        return self.session.start()

    def on_deck(self) -> bool:
        """На деке мост или результат этого ожидания (звучит или ждёт ``started``)."""
        now = self._owner.now_playing()
        ids = {self.bridge_id, self.live_id} - {""}
        return self.session.active and bool(ids & {now.get("track_id"), now.get("pending")})

    def deliver(self, library_id: str, title: str = "", seconds: Optional[float] = None) -> bool:
        """Результат готов: войдёт кроссфейдом на ближайшем такте и прозвучит ``seconds`` (нет — один раз).
        ``False`` — деку занял другой заказ."""
        self._seconds = seconds
        return self._settle((library_id, title))

    def fail(self) -> bool:
        """Генерация не вышла: мост доиграет финалом. ``False`` — моста на деке уже нет."""
        return self._settle(None)

    def _settle(self, result: Optional[Tuple[str, str]]) -> bool:
        ours = self.on_deck()
        if not ours:
            self.session.detach()
        self._result = result if ours else None
        self._event.set()
        return ours

    def _then_cut_in(self, prepare: Callable[[], None]) -> None:
        """Подготовка результата (``SetSession._compose_next`` ждёт ``deliver``/``fail``) — и сразу вход по такту."""
        def run() -> None:
            prepare()
            self._cut_in()

        self._submit(run)

    def _cut_in(self) -> None:
        """Результат в очереди владельца: входит на ближайшем такте кроссфейдом ``GEN_XFADE_S`` (огибающая файла).
        Синтез-мост уходит в конце кроссфейда; мост-файл гаснет огибающей своей деки (:func:`cut_in_leave`)."""
        from rob_box_music.model import AudioTrack

        if self._result is None or not self.live_id:
            return
        position = self._owner.position(self.bridge_id)
        at = cut_in_beat(position)
        if at is None:
            return
        leave, fade = cut_in_leave(position, at, isinstance(self._model, AudioTrack), self._program.bpm)
        if self._owner.advance(at, dj=self._fields(2), leave_at=leave, once=True, fade_beats=fade):
            self._log.info(f"🎚️ [bridge] {self.bridge_id}: результат {self._result[0]} входит на доле {at:g} "
                           f"кроссфейдом {kn.GEN_XFADE_S:g} с, не ждёт конца формы моста"
                           + (f"; мост-файл гаснет за {fade:g} долей" if fade else ""))

    def _fields(self, track_no: int) -> Dict[str, Any]:
        if track_no == 1 or self._result is None:
            return {**self._facts, "enabled": False}
        return {"enabled": False, "title": self._result[1], "source": "generated", "library_id": self._result[0],
                **self._content}

    def _started(self, track_id: str) -> str:
        if track_id == self.live_id and self._result is not None:
            self.on_live()
            return f"hold=live {self._result[0]}"
        return "hold=bridge" if track_id == self.bridge_id else "hold=finale"

    def _source(self, track_no: int, deck: str) -> Any:
        if track_no == 1:
            return self._program
        if not self._event.wait(self._wait):
            self._log.warning(f"⚠️ [bridge] {self.bridge_id}: результата нет за {self._wait:.0f} с — финал моста")
        track_id = f"hold:{self.bridge_id}:02:{deck}"
        if self._result is not None:
            try:
                track = replace(audio_track(self._library().get_track_info(self._result[0]), track_id, run=self._run),
                                bpm_nominal=int(self._program.bpm))
                track = repeated(track, self._seconds)
                self.sounds_s = play_seconds(track)
            except (AudioUnavailable, KeyError) as exc:  # файл не звучит — финал моста, а не вечный мост
                self._log.warning(f"⚠️ [bridge] {self.bridge_id}: результат {self._result[0]} не звучит: {exc}")
                self._result = None
                return self._finale(track_id, deck)
            self._library().increment_play_count(self._result[0])
            self._content = content_fact(self._library().get_track_info(self._result[0]))
            self.live_id = track_id
            return track
        return self._finale(track_id, deck)

    def _finale(self, track_id: str, deck: str) -> Any:
        """Мост ещё одним проходом на другой деке — и конец (провал, таймаут, другой заказ)."""
        from rob_box_music.model import AudioTrack
        from rob_box_music.render.renardo import render

        model = replace(self._model, track_id=track_id)
        return model if isinstance(model, AudioTrack) else render(model, deck)


#: Мост сета: ``style -> (deck -> Track, bpm)`` — трек 1 синтезом (собирает ``DjSetTool``).
Bridge = Callable[[str], Tuple[Callable[[str], Any], int]]


class GenSetMaker:
    """Сет из генерации для ``dj_set`` (ADR-0158 PR-8): путь сета решает чойсер (``SourceRouter.route(for_set=True)``),
    сет — ``SetSession`` с источником :class:`GenSet`. ``library`` — ленивый доступ к кэшу (поднимается позже движка),
    ``balance`` — последний известный баланс KIE (``CoverMaker.balance``, сеть заказ не ждёт); ``cover`` —
    ``CoverMaker`` пьесы: им же исполняются каверы материала темы в треках сета (В14, одна реализация)."""

    def __init__(self, provider: Any, library: Callable[[], Any], chooser: Any, *,
                 balance: Callable[[], Optional[float]] = lambda: None, log: Callable[[], Any] = lambda: _LOG,
                 cover: Any = None) -> None:
        from ..source_route import SourceRouter

        self._provider, self._library, self._balance, self._log, self._cover = provider, library, balance, log, cover
        self.chooser = chooser  # и путь трека, и тема сета (``engine.theme_choice``, решение Шифу 29.10)
        self.router = SourceRouter(chooser, library, log=log, sets=self)

    def ready(self) -> bool:
        return bool(getattr(self._provider, "configured", False)) and self._library() is not None

    def cover_ready(self) -> bool:
        """Каверы в треках сета можно заказывать: исполнитель кавера подключён и готов (ключ, кэш)."""
        return self._cover is not None and self._cover.ready()

    def balance(self) -> Optional[float]:
        return self._balance()

    def cached(self) -> Tuple[CacheTrack, ...]:
        """Треки кэша библиотеки — известные темы сета (``rob_box_music.known_themes``); не читается — пусто."""
        from ..source_route import cache_tracks

        try:
            return cache_tracks(self._library())
        except Exception as exc:  # noqa: BLE001 — известные темы не держат запуск сета: остаются темы знания
            self._log().warning(f"⚠️ [gen set] кэш для известных тем не прочитан: {type(exc).__name__}: {exc}")
            return ()

    def plan(self, theme: str, style: str, heard_text: Optional[str], length: int, *, named: bool = False,
             styles: Sequence[str] = (), minutes: Optional[int] = None,
             covers: Sequence[Tuple[CoverWork, Any]] = (), gen_failed: str = "",
             theme_named: bool = True, engine: str = "", sound: SoundAsk = SoundAsk()) -> "SetRoutes":
        """Стили по трекам, длина и путь каждого трека — кодом (ADR-0148, решение Шифу 14.10): :func:`slot_genres`,
        :func:`slot_count`, путь — ``SourceRouter.route_slots``; ``covers`` — наш узнаваемый материал темы
        ``(произведение, трек с мелодией)`` для каверов (В14, ``DjSetTool.theme_covers``); ``gen_failed`` — причина,
        по которой генерация в этом сете не заказывается (смена настроения сета, #4173): кандидатов ``generate:*``
        нет; ``theme_named`` — тему назвал человек (``theme_grounding.named_by_human``): по ней в кэше ничего — заказ
        треков темы (21.10, #3775), иначе сначала кэш стиля (решение Шифу 29.10 «давай В»); ``engine`` — движок,
        названный в просьбе идущего сета («на синтезаторе»): реплика его не повторяет — он остаётся; ``sound`` — темп и
        тональность словами человека: из кэша — только треки с ними, остальное заказывается (#3845)."""
        from rob_box_music.source import source_ask, theme_tags
        from rob_box_voice.core.set_length_words import heard_set_seconds

        genres, unknown = slot_genres(heard_text, styles, style)
        seconds = heard_set_seconds(heard_text or "") or (float(minutes) * 60 if minutes else None)
        slots = tuple(genres[i % len(genres)] for i in range(slot_count(len(genres), length, named, seconds)))
        ask = source_ask(heard_text or theme)
        asks = [replace(ask, genre=g, vocal=False, robot_voice=False, engine=ask.engine or engine, sound=sound)
                for g in slots]
        tags = theme_tags(theme)
        routes = self.router.route_slots(asks, tags, [w for w, _t in covers], seconds=seconds, minimum=len(genres),
                                         gen_failed=gen_failed, theme_named=theme_named)
        slots, asks = slots[:len(routes)], asks[:len(routes)]
        themed = themed_count(tags, routes)
        background = self._background_track(asks, routes, tags, themed, bool(covers))
        self._log().info(f"🎛️ [gen set] слоты: тема={theme or '—'!r} стили={list(genres)} треков={len(slots)} "
                         f"{theme_note(tags, routes, themed, background)} "
                         f"время={f'{seconds:.0f} с' if seconds else '—'} тема-теги={tags or '—'} "
                         f"звук={sound.tags or '—'} "
                         f"непонято={list(unknown)} каверы={[w.material for w, _t in covers]}")
        return SetRoutes(slots, tuple(routes), unknown, tags, tuple(covers), background, theme_named)

    def start(self, plan: "SetRoutes", owner: Any, *, theme: str, persona: Optional[str], set_id: str,
              bridge: Bridge, speak: Optional[Callable[[str], Any]] = None,
              replace_set: Callable[[], None] = lambda: None, lines: Any = None, look: Any = None,
              records: Optional[int] = None) -> Dict[str, Any]:
        """Запустить сет по путям треков ``plan`` (кэш и генерация): ``{ok, …, source_message, session}`` — фраза от
        кода (:func:`start_words`). Треков с путём нет — отказ с фразой кода, идущий сет не трогается (синтез-запас
        решает ``dj_set``); иначе ``replace_set`` снимает идущий сет до старта нового. ``lines`` — реплики диджея на
        переходах и факты трека (``TransitionLines`` от ``DjSetTool``, те же правила, что у сета синтезом; #4006);
        ``look`` — образ диджея (``engine.set_look``); ``records`` — сколько треков сыграют записями, если не все:
        остальные — живые (``set_sides``). Поля ``session`` и ``records`` исхода — для ``dj_set``, не для голоса."""
        from rob_box_music.source import decline_text

        played = plan.played()
        if not played:
            return {"ok": False, "reason": DECLINED, "route": plan.routes[0].id, "message": decline_text(plan.routes[0])}
        replace_set()
        genres, reason, cache = [plan.genres[i] for i in played], plan.gen_reason(), plan.cache()
        first = plan.routes[played[0]]
        logger = self._log()
        made, wait = self._waiting(plan, first.kind != CACHE and not reason, bridge, genres[0], set_id, logger, look)
        first_track, bpm = made or (None, first.ask.sound.bpm or kn.AUDIO_DEFAULT_BPM)
        gen = self.records(plan, set_id, bpm, theme=theme, bridge=first_track, speak=speak, lines=lines, look=look,
                           publish=getattr(owner, "update_dj", None))
        if records is not None:
            gen.expect(records)
        session = _gen_session(owner, gen, persona, logger)
        result = session.start()
        cached = min(len(cache), gen.slots)
        logger.info(f"🎛️ [gen set] {set_id} {[r.id for r in plan.routes]}: {genres} {gen.slots} "
                    f"{tracks_word(gen.slots)}, кэш {len(cache)}, мост={wait} "
                    f"gen={reason or 'ok'} → {result.get('ok')}")
        return {**result, "theme": theme, "style": genres[0], "styles": list(gen.genres), "source": "generated",
                "tracks": gen.slots, "cached": cached, "route": first.id, "routes": [r.id for r in plan.routes],
                "session": session if result.get("ok") else None, "records": gen,
                **start_words(plan, wait, theme, genres, gen.slots, cached, reason)}

    def records(self, plan: "SetRoutes", set_id: str, bpm: int, *, theme: str,
                bridge: Optional[Callable[[str], Any]] = None, **voice: Any) -> GenSet:
        """Записи плана ``plan`` источником сета ``set_id`` в темпе деки ``bpm``: сету целиком (:meth:`start`) и готовой
        стороне сета, где есть и живые треки (``set_sides``). ``voice`` — реплики, снимок и образ сета
        (:class:`GenSet`)."""
        played, keys, logger = plan.played(), plan.keys(), self._log()
        genres = [plan.genres[i] for i in played]
        return GenSet(provider=self._provider, library=self._library(), ask=plan.routes[played[0]].ask, genre=genres[0],
                      theme=theme, set_id=set_id, bpm=bpm, tracks=len(played), cache=plan.cache(), bridge=bridge,
                      gen_reason=plan.gen_reason(), log=logger, genres=genres, named=plan.named,
                      keys=[keys[i] for i in played], reserve=self._reserve(plan, genres, len(played), logger),
                      covers=SetCovers(plan.covers(), self._set_cover(plan), plan.pieces()), **voice)

    def _reserve(self, plan: "SetRoutes", genres: Sequence[str], slots: int, log: Any) -> List[CacheTrack]:
        """Запас сета из библиотеки (:func:`set_reserve`, #4009); библиотека не читается — без запаса (повтор
        останется последним шагом, как и с запасом)."""
        from ..source_route import cache_tracks

        try:
            tracks = cache_tracks(self._library())
        except Exception as exc:  # noqa: BLE001 — запас не держит запуск сета
            log.warning(f"⚠️ [gen set] запас сета не прочитан: {type(exc).__name__}: {exc}")
            return []
        works = [w.title for w in plan.pieces()] + [w.title for w in plan.covers().values()]
        reserve = set_reserve(tracks, plan.cache(), works, plan.theme_tags, genres, slots)
        log.info(f"🎛️ [gen set] запас сета из библиотеки: {[f'{t.id} «{t.title}»' for t in reserve]}")
        return reserve

    def _background_track(self, asks: Sequence[SourceAsk], routes: Sequence[Any], tags: str, themed: int,
                          covers: bool) -> Optional[CacheTrack]:
        """Фон сета темы: по теме в кэше ничего (K = 0), каверов нет, первый трек — заказ → трек кэша стиля сета
        (``SourceRouter.style_cache``); иначе ``None``."""
        if not tags or themed or covers or not routes or routes[0].kind != GENERATE:
            return None
        return self.router.style_cache(asks[0])

    def _waiting(self, plan: "SetRoutes", waits: bool, bridge: Bridge, genre: str, set_id: str,
                 log: Any, look: Any = None) -> Tuple[Optional[Tuple[Callable[[str], Any], int]], str]:
        """Что играет, пока пишется первый трек (кэш его не закрыл, ``waits``): тихий фон кэша стиля (сет темы,
        K = 0) — «фон», иначе мост синтезом — «да»; ждать нечего — ``(None, "—")``. Сет начинается речью диджея —
        всегда мост: она идёт поверх мотива без бита, готовый трек её дождётся."""
        if look is not None and look.intro:
            return bridge(synth_key(genre)), "вступление"
        if not waits:
            return None, "—"
        quiet = self._background(plan.background, set_id, log) if plan.background is not None else None
        return (quiet, "фон") if quiet else (bridge(synth_key(genre)), "да")

    def _background(self, track: CacheTrack, set_id: str, log: Any) -> Optional[Tuple[Callable[[str], Any], int]]:
        """Фон сета темы (K = 0): файл кэша стиля тише (``SET_BACKGROUND_GAIN``) и не длиннее ``SET_BACKGROUND_S`` за
        проход, темп — ``AUDIO_DEFAULT_BPM``; декодируется сразу — не вышло — ``None`` (мост синтезом)."""
        try:
            info = self._library().get_track_info(track.id)
            if not info.get("success"):
                raise AudioUnavailable("no_row", str(info.get("error")))
            audio = audio_track(info, f"{set_id}:bg")
        except AudioUnavailable as exc:
            log.warning(f"⚠️ [gen set] {set_id} фон {track.id} не звучит: {exc} — мост синтезом")
            return None
        bpm = kn.AUDIO_DEFAULT_BPM
        quiet = replace(audio, bpm_nominal=bpm, gain=kn.SET_BACKGROUND_GAIN,
                        duration_s=min(audio.duration_s, kn.SET_BACKGROUND_S))
        log.info(f"🎧 [gen set] {set_id} фон: {track.id} «{track.title}» {quiet.duration_s:.0f} с за проход, "
                 f"громкость {kn.SET_BACKGROUND_GAIN:g}")
        return (lambda deck: replace(quiet, track_id=f"{set_id}:00:{deck}")), bpm

    def _set_cover(self, plan: "SetRoutes") -> Optional[Callable[[CoverWork, SourceAsk, float], Any]]:
        """Исполнитель кавера трека сета: тот же ``CoverMaker.make`` с мелодиями материала темы, оба варианта; задача
        N произведения начинает с его мелодии N по кругу (:func:`turn_sources`, #4012: разные аранжировки, а не десять
        каверов одной партитуры); отказ Suno — следующая попытка ``COVER_TRIES`` (``cover.cover_tries``, В17)."""
        from .cover import cover_tries

        if self._cover is None:
            return None
        sources = {work: srcs for work, srcs in plan.theme_covers}  # у двух пьес может быть одна партитура
        turns: Dict[CoverWork, int] = {}

        def run(work: CoverWork, ask: SourceAsk, spent: float) -> Any:
            turn = turns[work] = turns.get(work, -1) + 1
            melodies = turn_sources(sources[work], turn)
            self._log().info(f"🎼 [cover] «{work.title}» задача {turn + 1} в сете: мелодия "
                             f"{melodies[0][0] if melodies else '—'} (по кругу из {len(melodies)})")
            return cover_tries(self._cover.make, melodies, work, ask, set_spent=spent, early=False, log=self._log())

        return run


def slot_genres(heard_text: Optional[str], styles: Sequence[str], style: str) -> Tuple[Tuple[str, ...], Tuple[str, ...]]:
    """``(стили по порядку, непонятые слова)``: слово стиля в реплике (``source.set_genres``) важнее ключа; ключ
    ``dj_set.style`` кроме ``auto`` важнее мусора реплики без слова стиля (#4479, ADR-0148) и ``styles`` LLM. ``club``
    сам по себе слово стиля не называет: «клуб» в реплике по-прежнему перечень. Стиль не из ``GEN_STYLES`` —
    ``DEFAULT_STYLE``. Непонятые слова перечня реплики остаются для фразы кода."""
    from rob_box_music.source import set_genres

    heard, unknown = set_genres(heard_text or "")
    llm = tuple(g for g in dict.fromkeys(styles) if g in kn.GEN_STYLES)
    named = () if not style or style == "auto" or style not in kn.GEN_STYLES else (style,)
    return heard or named or llm or ((kn.DEFAULT_STYLE if style not in kn.GEN_STYLES else style),), unknown


def slot_count(styles: int, length: int, named: bool, seconds: Optional[float]) -> int:
    """Треков сета (запас просьб): время («10 минут») — ``MAX_TRACKS``, сколько из них играет, решает набор по
    плановой длине пути (``route_slots(seconds=…)``, ``source.route_seconds``); число, названное человеком, — как
    есть; иначе ``length`` (по умолчанию сета), не меньше числа стилей. Зажато в 1..``MAX_TRACKS``."""
    from rob_box_music.set_plan import MAX_TRACKS

    if seconds:
        n = MAX_TRACKS
    else:
        n = length if named else max(styles, length)
    return min(max(1, n), MAX_TRACKS)


def start_words(plan: "SetRoutes", wait: str, theme: str, genres: Sequence[str], slots: int, cached: int,
                reason: str) -> Dict[str, str]:
    """Фраза запуска сета: голова по тому, что играет первым (``wait``: фон темы, мост, сразу трек), и что из просьбы
    не сыграет (:func:`set_notes`) — ещё и ``source_note``: диалог v2 у сета говорит только её."""
    if wait == "фон":
        head = background_text(theme or plan.theme_tags)
    elif wait == "да":
        head = bridge_text(genres[0], task_model(0, True))
    else:
        head = launch_text(genres, slots, cached, reason)
    note = set_notes(plan.unknown, plan.dropped())
    return {"source_message": f"{head} {note}", "source_note": note} if note else {"source_message": head}


def _gen_session(owner: Any, gen: GenSet, persona: Optional[str], logger: Any) -> Any:
    from ..session import SetSession

    return SetSession(owner, gen.next_track, set_id=gen.set_id, bpm=gen.bpm, logger=logger, energy_wave=False,
                      tracks=gen.slots + gen.bridged, on_track_started=gen.on_started,
                      dj={"theme": gen.talk.label, "persona": persona, "style": gen.genre,
                          "styles": list(gen.genres), "source": "generated"})


@dataclass(frozen=True)
class SetRoutes:
    """План сета из кэша и генерации: стиль и путь (``source.Route``) каждого трека, непонятые слова стилей, теги
    темы для поиска в кэше."""

    genres: Tuple[str, ...]
    routes: Tuple[Any, ...]
    unknown: Tuple[str, ...] = ()
    theme_tags: str = ""
    theme_covers: Tuple[Tuple[CoverWork, Any], ...] = ()  # материал темы (В14, В17): (произведение, мелодии попыток)
    background: Optional[CacheTrack] = None  # фон сета темы, пока пишется первый трек (K = 0, #3775)
    named: bool = True  # тему назвал человек

    @property
    def engine(self) -> str:
        """Движок синтеза, названный в просьбе («на синтезаторе»); не назван — «»."""
        engine = self.routes[0].ask.engine if self.routes else ""
        return engine if engine_route(engine) == SYNTH else ""

    def keys(self) -> List[str]:
        """Ключ слота каждого трека: кавер (новый или из кэша) — ``cover|<стиль>|<пьеса>``, иначе стиль трека."""
        def key(genre: str, route: Any) -> str:
            if gen_kind(route.id) == "cover" and route.work is not None:
                return cover_slot(genre, route.work.title)
            if route.kind == CACHE and getattr(route.track, "kind", "") == "cover":
                return cover_slot(route.track.style_key, route.track.work_id)
            return genre

        return [key(g, r) for g, r in zip(self.genres, self.routes)]

    def covers(self) -> Dict[str, CoverWork]:
        """Произведение кавера по ключу слота (задачи генерации каверов сета)."""
        return {key: route.work for key, route in zip(self.keys(), self.routes)
                if gen_kind(route.id) == "cover" and route.work is not None}

    def pieces(self) -> List[CoverWork]:
        """Произведения темы по порядку (В17: ими закрываются слоты произведения, которое Suno не взял)."""
        return [work for work, _sources in self.theme_covers]

    def cache(self) -> List[CacheTrack]:
        """Треки кэша, выбранные путями треков (в сет — именно они)."""
        return [r.track for r in self.routes if r.kind == CACHE and r.track is not None]

    def played(self) -> List[int]:
        """Треки, которые сыграет сет: путь — кэш или генерация (синтез и отказ — не в этом сете)."""
        return [i for i, r in enumerate(self.routes) if r.kind in (CACHE, GENERATE)]

    def gen_reason(self) -> str:
        """Почему генерации нет («» — хоть один трек генерируется)."""
        if any(r.kind == GENERATE for r in self.routes):
            return ""
        return next((r.gen_reason for r in self.routes if r.gen_reason), "")

    def dropped(self) -> List[Tuple[str, str]]:
        """Стили, которых в сете не будет, с причиной (стиль, у которого есть трек, не выпал)."""
        played = {self.genres[i] for i in self.played()}
        out: Dict[str, str] = {}
        for genre, route in zip(self.genres, self.routes):
            if genre not in played:
                out.setdefault(genre, route.gen_reason)
        return list(out.items())

    def synth_style(self) -> Optional[str]:
        """Стиль синтеза-запаса: путь трека уже выбрал синтез (``Route.style``) — его стиль; иначе первый стиль сета,
        который синтез играет; нет — ``None``.

        Названный синт («на синтезаторе») играет любой жанр ближайшим стилем (``source.synth_key``, вилка Шифу 27.10):
        у «лоуфай сета на синтезаторе» все треки — ``synth:synthwave``. Запас смотрел только годность жанра лоуфай,
        стиля не находил, и сет отказывал ``music_source`` (#3546, живой сеанс 11.12)."""
        from rob_box_music.source import SYNTH, synth_fit, synth_style

        routed = next((r.style for r in self.routes if r.kind == SYNTH and r.style in kn.STYLES), None)
        if routed is not None:
            return routed
        return next((synth_style(g) for g in dict.fromkeys(self.genres) if synth_fit(g) >= kn.SYNTH_FIT_MIN), None)


__all__ = ["Bridge", "GenSet", "GenSetMaker", "SetCovers", "SetItem", "SetPool", "SetRoutes", "SetTalk", "Take",
           "REPEAT_WORDS", "background_text", "bridge_text", "cache_item", "failed_text", "genre_name", "launch_text",
           "pick_item", "repeat_text", "repeat_why", "repeat_words", "respread", "set_head", "set_label", "set_notes",
           "set_reserve", "supply_of", "synth_set_note", "task_model", "tasks_needed", "theme_why", "turn_sources"]
