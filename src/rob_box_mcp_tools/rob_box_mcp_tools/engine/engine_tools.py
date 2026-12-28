"""Узкие MCP-тулы движка v2 (ADR-0149 §5.1): ``dj_set(start|stop)`` (PR-5), ``request_music`` (PR-6).

Регистрируются ``mcp_server._attach_player_owner``; старый путь (``compose_music`` & Co.)
удалён вместе с флагом выбора движка (PR-13/PR-15).
Параметры трека (темп, тоника, синты, сид) тулы не принимают: тема → мелодии по её словам
(``engine.search.theme_search``, #3399, #3427) → ``theme.seeded_profile``
→ ``set_plan.seeded_plan`` → ``arrange.compose`` → ``render``. Зовёт их LLM.

Результат ``ok: true`` — только когда плеер прислал ``started`` этого трека (``confirm``, A14:
ни одного ``ok:true`` без звука); ``rejected`` или тишина за время ожидания — ``ok: false``.
Classic («поставь Калинку», PR-11): ``request_music`` с ``intent=melody``/``genre=classical|folk`` играет
песню движка v2 (``engine.classic``: поиск и ``harmonize`` старой библиотеки → ``arrange.song`` → ``render``),
один проход формы, потом ``finished``. Не нашлась — ``ok: false, found: false`` (I16).

Длина сета (06.10, сет без конца дошёл до 53-го трека): число или время из реплики хода читает код
(:func:`brief_args`, ``set_length_words``), ``dj_set(tracks)`` от LLM — запас, когда в реплике числа нет; ни того ни
другого — ``DEFAULT_TRACKS``, а посреди идущего сета (смена темы) — сколько треков ему оставалось: длина считается от
начала сета (:meth:`DjSetTool.set_length`).

Партитуры (ADR-0154 PR-5): тема ищется ещё и в индексе партитур (``engine.score_library.ScoreIndex``) теми же
строками поиска, что мелодии RTTTL (``ThemeHits.query``, ``search.part_query``, #3512) — найденные материалы идут в план первыми треками (``set_plan.plan_materials``), приоритет:
название в индексе партитур > RTTTL-библиотека > строка ``THEMES``. Библиотеки на устройстве нет — сет как до PR-5
(хуки RTTTL), причина — строкой лога.

PR-10: после ``started`` сета ``dj_set`` в фоне спрашивает ``SetReasoner`` (LLM) профиль сета; ответ ок —
план подменяется со следующего несыгранного трека (``SetSession.replan``), иначе сет целиком seeded.

Ход LLM (06.10 14:50, set98207): в одном ходе ``dj_set`` → ``request_music('1812 Overture')`` — заказ гасил
только что запущенный сет, сам не заигрывал, и наступала тишина. Теперь решает владелец деки (ADR-0148):
``turn_id`` — скрытый аргумент хода (``llm_adapter.TURN_CONTEXT_ARGS``); сет, заигравший в этом же ходе,
``request_music`` не снимает — отказ :data:`SET_PLAYING`. Заказ сначала собирается (поиск, компоновка, рендер),
и только собранный снимает идущий сет: «не нашлось» и ошибка компоновки сет не гасят.
"""

from __future__ import annotations

import logging
import threading
import time
from dataclasses import replace
from functools import partial
from typing import Any, Callable, Dict, Iterable, List, Mapping, NamedTuple, Optional, Tuple

from rob_box_dialog.knowledge import beatbox_asked
from rob_box_music import knowledge as kn
from rob_box_music.instruments import LeadChoice, lead_choice
from rob_box_music.dj_line import persona_title, set_not_found_text, tracks_word
from rob_box_music.track_brief import BRIEF_FACTS
from rob_box_music.render.renardo import render
from rob_box_music.set_plan import DEFAULT_TRACKS, MAX_TRACKS, seeded_plan, set_tracks
from rob_box_music.theme import (ThemeProfile, match_style_text, match_window_text, seeded_profile, style_at,
                                 style_for)

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType
from ..core.rtttl_library import db_path_of
from ..core.ru_song_groups import set_group
from rob_box_music.request_slots import RequestSlots
from rob_box_music.source import (CACHE, COVER_AND_VOCAL, GEN_KINDS, GENERATE, SYNTH, Route, SourceAsk, ask_engine,
                                  blank_engine, cache_text, cover_and_vocal_text, decline_text, engine_route,
                                  gen_kind, route_note, settle_engine, source_ask, synth_key)
from rob_box_music.works import RTTTL, SCORE, key_slot

from .brief import brief_note, split_brief
from .backing_deck import BACKING_INTENT, BackingDeck, backing_order
from .chooser_model import DETERMINISTIC_MODE, chooser_from_env
from .classic import ClassicPick, classic_picker
from .gen.song import SongStudio
from .song_order import SongOrder
from .dj_lines import TransitionLines, Titles, latin_fold, library_titles
from .full_names import whole_order
from .piece import COMPOSER_MISSING, PieceChain, RecordLookup, whole_title
from .piece_cover import PieceCover, cover_work, theme_covers
from .play_time import asked_time, play_length, record_time
from .reasoner import SetReasoner
from .renardo_adapter import ENGINE_BOOTING, ENGINE_BOOTING_TEXT
from .request_slots import Catalog, RequestSlotParser, doubt_text, missing_title
from .score_library import ScoreLibrary, track_materials
from .search import ThemeHits, part_query, ThemeQuery, terms, theme_search
from .live_set import LiveOrder
from .next_track import next_asked, next_track
from .session import SetMemory, SetSession, write_track_file
from .instrumental_order import InstrumentalOrder
from .known_piece import KNOWN_INTENT, known_answer
from .order_level import LevelSetter, with_level
from .source_route import SourceRouter
from .recipe import LiveRecipe
from .render_mode import RenderSwitch, edit_or_switch
from .set_break import SetBreak, set_status
from .set_intro import begin_intro, bridge_source
from .set_look import SetLook, asked_set, asked_sound, order_styles, refinable, same_look, set_profile
from .set_sides import LIVE, MIX, READY, LiveSide, SetOrder, live_plan
from .slot_memory import SlotMemory
from .sung_order import choir_words, song_words
from .track_edit import TrackEditor, synth_title
from .theme_choice import dj_set_slots
from .theme_grounding import heard_theme, title_without_engine
from .theme_links import Ask, ThemeLinks

_LOG = logging.getLogger(__name__)

#: Мелодии по ``id`` для хука темы: ``ids -> {id: rtttl}``.
MelodyLookup = Callable[[Iterable[str]], Dict[str, str]]
#: Мелодии по одному слову заказа прямым поиском (без LLM): ``слово -> ThemeHits`` — ближайшее по словам (композитор).
WordHooks = Callable[[str], "ThemeHits"]
#: Мелодии по словам темы: ``тема -> ThemeHits`` (id лучшие первыми, точное совпадение названия).
ThemeFinder = Callable[[str], ThemeHits]
#: ``track_id -> MusicEvent(started|rejected) | None`` — ждёт событие плеера (``MusicEventLog.wait``).
Confirm = Callable[[Optional[str]], Any]

#: ``request_music`` в classic-песню (PR-11).
CLASSIC_GENRES = ("classical", "folk")
#: ``dj_set(style)``: ключи ``knowledge.STYLES`` (ADR-0153 §4.1) и ``auto`` — стиль по словам темы, иначе клуб.
AUTO_STYLE = "auto"
STYLE_CHOICES = (AUTO_STYLE, *kn.STYLES)
#: Код отказа ``request_music``: сет запущен в этом же ходе и играет — заказ его не снимает. Сторона голоса
#: строит по нему фразу (``rob_box_dialog_host.media_phrases.SET_PLAYING_REASON``, равенство держит тест).
SET_PLAYING = "set_playing"
#: Код отказа ``dj_set``: тема называет конкретные вещи, и ни одна не нашлась (#3493).
NOT_FOUND = "not_found"
#: Код отказа ``request_music``: просили «ещё <автор>», а всё подходящее уже играло (#3599); фразу строит код
#: (``rob_box_dialog_host.media_phrases.NO_MORE_REASON``, равенство держит тест).
NO_MORE = "no_more"
#: Поле отказа ``request_music`` (``reason=not_found``): слова названия, как услышаны, когда код не понял, что названо
#: (#4016, ``RequestSlots.doubt``); фраза — ``request_slots.doubt_text``, ни пьеса, ни песня по обрывку не ставятся.
DOUBT = "doubt"
#: Фраза отказа, когда ноты названной пьесы есть, а в трек не собрались (все на 3/4 или 6/8, ADR-0154 §3.6): общее
#: «не получилось включить музыку» звучит поломкой, хотя повтор заказа не поможет (#3609).
UNBUILT_TEXT = "Ноты «{title}» есть, но сыграть их у меня не выходит. Назови другую пьесу."
#: Код отказа ``dj_set(start)``: в реплике хода нет слова сета/диджея/вечеринки и стиля — человек просил одну пьесу
#: (ADR-0157 §2.1, прогон 09.10: «сыграй баха на трамбоне» → LLM ``dj_set``). Решает код по ``heard_text``. Отказ —
#: только когда заказать одну пьесу некому: иначе её и ставит (:func:`one_track`).
NOT_A_SET_REQUEST = "not_a_set_request"
#: Код отказа ``request_music``/``generate_music``: путь музыки не нашёл, чем играть просьбу (ADR-0158 PR-3); фразу
#: строит ``rob_box_music.source.decline_text`` (``media_phrases.SOURCE_DECLINED_REASON``, равенство держит тест).
SOURCE_DECLINED = "music_source"
#: ``generate_music``: что просили (``kind`` — ``source.GEN_KINDS``, одна таблица видов) и в каком жанре (``style``,
#: ключи ``knowledge.GEN_STYLES``).
GEN_STYLE_CHOICES = ("", *kn.GEN_STYLES)


def set_refusal(heard_text: Optional[str], running: bool) -> Optional[Dict[str, Any]]:
    """Отказ ``dj_set(start)`` по реплике хода (ADR-0157 §2.1) или ``None``. Реплики нет (вызов не из хода) или сет
    уже идёт (смена темы посреди сета, #3400) — не отказываем."""
    from rob_box_voice.core.media_command_grammar import asks_for_set

    if heard_text is None or running or asks_for_set(heard_text):
        return None
    return {"ok": False, "reason": NOT_A_SET_REQUEST,
            "detail": "в реплике нет слова сет/диджей/вечеринка и стиля — это заказ одной пьесы: request_music"}


def one_track(dj: Any, heard_text: str, theme: Optional[str], turn_id: Optional[str]) -> MCPToolResult:
    """«Поставь что-нибудь весёлое», а модель позвала ``dj_set``: просили одну музыку — она и играет, заказом
    ``request_music`` теми же словами. Отказ второй попытки не даёт: робот говорил «Не получилось включить музыку»
    (26.12). Пьеса названа — по разбору реплики или модель назвала тему."""
    from rob_box_voice.core.media_command_grammar import MediaIntent, parse_media_command

    named = bool(theme) or parse_media_command(heard_text).intent is MediaIntent.PLAY_NAMED
    played = dj.single(intent="melody" if named else "track", text=heard_text, turn_id=turn_id, heard_text=heard_text)
    data = dict(played.data or {})
    if data.get("source_message"):  # что ставим; у ``dj_set`` диалог говорит только ``source_note``
        data["source_note"] = data.pop("source_message")
    return replace(played, data=data)


def lead_for(*texts: Optional[str]) -> Optional[LeadChoice]:
    """Лид инструмента из реплики хода, иначе из ``text`` тула (ADR-0157 §2.4): слот «на <инструменте>» выделяет
    грамматика, чем играть — таблица ``INSTRUMENTS``; не просили — ``None``."""
    from rob_box_voice.core.media_command_grammar import instrument_in

    return next((lead_choice(key) for key in map(instrument_in, filter(None, texts)) if key), None)


def club_theme(text: str) -> str:
    """Тема одиночного трека: «сыграй (что-нибудь) на арфе» — заказ без названия, слова заказа и инструмента не тема
    (грамматика разобрала их в ``REQUEST_MUSIC`` с инструментом, ADR-0157 §3.1). Иначе — слова реплики без глаголов
    заказа и служебных слов (:func:`theme_grounding.heard_theme`, одно место, где тема выделяется из свободных слов)
    и без названия движка («на синтезаторе», «на Ренардо» — путь, а не тема, #3960 п.2, #4070). В заказе какой-нибудь
    музыки («что-нибудь бодрое под работу», «новый трек про космос») не тема и его родовые слова (#6997)."""
    from rob_box_voice.core.media_command_grammar import MediaIntent, ORDER_WORDS, parse_media_command

    command = parse_media_command(text)
    if command.intent is not MediaIntent.REQUEST_MUSIC:
        return heard_theme(blank_engine(text))
    return command.name if command.instrument else heard_theme(blank_engine(text), ORDER_WORDS)


def asks_more(heard_text: Optional[str]) -> bool:
    """Реплика хода — «продолжай играть Вагнера» / «ещё Баха» (#3599): следующая пьеса автора, не повтор. Решает
    грамматика заказа по имени (``MediaCommand.more``); «ещё раз Калинку» — не она."""
    from rob_box_voice.core.media_command_grammar import MediaIntent, parse_media_command

    command = parse_media_command(heard_text or "")
    return command.intent is MediaIntent.PLAY_NAMED and command.more


def lead_data(lead: Optional[LeadChoice]) -> Dict[str, Any]:
    """Поля результата об инструменте: по ним голосовая сторона строит фразу (``media_phrases.instrument_text``)."""
    return {"instrument": lead.asked, "instrument_played": lead.played} if lead else {}


def brief_args(heard_text: Optional[str], style: Optional[str], styles: Optional[List[str]],
               ) -> Tuple[Optional[str], Optional[int], Optional[str], Optional[List[str]], str]:
    """``(реплика, длина, стиль, стили, фраза о звуке промта)`` для ``dj_set`` по реплике хода. Длину, названную
    человеком («сет на 3 трека», «на полчаса»), читает код (``set_length_words``), не назвал - ``None``.
    Подробный промт (#3845, :mod:`brief`): тема, длина, стиль и громкость - из просьбы (первый абзац), а не из
    роли/BPM/нот/таблицы; стили спецификации, что движок знает (``source.set_genres``), заменяют ``auto`` и пустые
    ``styles``; темп и тональность держит образ сета (``set_look.asked_set``), а чего движок не умеет - скажет
    ``brief.brief_note``. Реплика, стиль и стили короткой просьбы - без изменений."""
    from rob_box_voice.core.set_length_words import heard_set_length

    brief = split_brief(heard_text)
    length, note = heard_set_length(brief.head), brief_note(brief)
    if not brief.spec:
        return heard_text, length, style, styles, note
    from rob_box_music.source import set_genres

    named = style if style not in (None, AUTO_STYLE) else (match_style_text(brief.spec) or style)
    return brief.head, length, named, styles or list(set_genres(brief.spec)[0]) or None, note


def set_opening(result: Dict[str, Any], lines: Optional[TransitionLines]) -> Dict[str, Any]:
    """Сет заиграл и объявляет треки вслух: в данных исхода - название трека 1 (``opening``) и длина сета словами
    (``tracks_text``). Фразу старта «Ставлю сет на N треков. Первый - «X».» строит диалог по ним
    (``knowledge.DJ_DONE``) вместо общего «Включаю музыку.» (#4217, ADR-0148: названия берёт код, а не LLM). Названия
    нет (трек 1 ещё не встал - мост ожидания генерации, или у него нет названия) - исход прежний."""
    if not result.get("started") or lines is None:
        return result
    title = lines.opening.title()
    tracks = result.get("tracks")
    if not title or not isinstance(tracks, int):
        return result
    return {**result, "opening": title, "tracks_text": f"{tracks} {tracks_word(tracks)}"}


def spec_noted(result: Dict[str, Any], note: str) -> Dict[str, Any]:
    """Фраза о звуке промта (``brief.brief_note``) - после фразы пути (``source_note``), если сет заиграл."""
    if not note or not result.get("ok"):
        return result
    return {**result, "source_note": " ".join(p for p in (result.get("source_note"), note) if p)}


def set_style(style: Optional[str], theme: str, heard_text: Optional[str] = None,
              look: Optional[SetLook] = None) -> str:
    """Стиль сета решает код (ADR-0148): слово стиля в реплике этого хода (``heard_text``: «синтвейв»,
    «8-битный» — ADR-0153 S2) важнее ключа; ключ ``STYLES`` из аргумента вызова важнее мусора реплики без слова
    стиля (#4479: STT «подруг добреет» вместо «под рок», модель вызвала ``style=rock`` — мусор не роняет ключ в
    ``club``); ``auto``/пусто и без слов стиля — слова стиля темы, затем стиль строки таблицы тем
    (``theme.style_for``: киберпанк → synthwave), иначе ``DEFAULT_STYLE``. Ключ не из перечня — ``ValueError``.
    У сета в образе (``look``) вместо стиля по умолчанию — стиль этого диджея, а назван один темп — стиль, который в
    нём играет (``theme.style_at``: 174 BPM — dnb; стиль темы остаётся, если он в этом темпе играет)."""
    heard = match_style_text(heard_text or "")
    if heard:
        return heard
    if look is not None and style in (None, "", AUTO_STYLE, kn.DEFAULT_STYLE):
        if look.sound.styles:
            return synth_key(look.sound.styles[0])
        if look.ask.bpm:
            return style_at(look.ask.bpm, style_for(theme))
    if style and style != AUTO_STYLE:
        if style not in kn.STYLES:
            raise ValueError(f"style={style!r}: есть только {list(STYLE_CHOICES)}")
        return style
    return style_for(theme)


def _exact_records(library: Any, ids: Iterable[str]) -> Dict[str, Dict[str, Any]]:
    """Записи RTTTL по ``id``: только точное совпадение имени — ``RtttlLibrary.get`` иначе вернёт лучшую по словам
    запись, для хука темы это была бы чужая мелодия (честный пропуск лучше подмены)."""
    found = {}
    for melody_id in ids:
        record = library.get(melody_id) or {}
        if str(record.get("name", "")).lower() == melody_id.lower() and record.get("rtttl"):
            found[melody_id] = record
    return found


def library_melodies(library_factory: Callable[[], Any]) -> MelodyLookup:
    """``{id: rtttl}`` из RTTTL-библиотеки (:func:`_exact_records`); библиотека открывается при первом сете."""
    library = _shared(library_factory)
    return lambda ids: {melody_id: r["rtttl"] for melody_id, r in _exact_records(library(), ids).items()}


def library_records(library_factory: Callable[[], Any]) -> RecordLookup:
    """``{id: (запись, название для голоса)}`` из RTTTL-библиотеки — кандидаты одиночной пьесы."""
    from ..core.rtttl_library import human_track_title

    shared = _shared(library_factory)

    def lookup(ids: Iterable[str]) -> Dict[str, Tuple[Dict[str, Any], str]]:
        library = shared()
        return {melody_id: (r, human_track_title(library, r)) for melody_id, r in _exact_records(library, ids).items()}

    return lookup


def word_hooks(library_factory: Callable[[], Any]) -> WordHooks:
    """``слово -> ThemeHits`` прямым поиском темы (``theme_search``, без связей и LLM)."""
    library = _shared(library_factory)
    return lambda word: theme_search(library(), word)


def theme_finder(library_factory: Callable[[], Any], links: Optional[ThemeLinks] = None,
                 ask: bool = True, wait_s: Optional[float] = None, groups: bool = False) -> ThemeFinder:
    """``тема -> ThemeHits`` по её словам (``engine.search.theme_search``); библиотека — при первой теме. Часть без
    находок — через связи реестра и проверенные каталогом строки поиска LLM (``engine.theme_links``, #3493); ``ask=False`` — без вопроса LLM (одиночная пьеса: ответ
    не ждётся на пути звука, #3608), только хранилище связей; ``wait_s`` — сколько ждать LLM (нет — как у сета, ``0`` —
    только фоном, одиночный трек); ``groups`` — и наши песни на тему («новогодний», ``ru_song_groups.set_group``)."""
    box: Dict[str, Any] = {}

    def find(theme: str) -> ThemeHits:
        theme = key_slot(theme)[0]  # «сет Токката ре минор»: тональность — не слова поиска (Minority, 09.10 #19)
        if not theme.strip():
            return ThemeHits()
        if "lib" not in box:
            box["lib"] = library_factory()
        ours = {"ours": partial(set_group, box["lib"])} if groups else {}
        hits = theme_search(box["lib"], theme, **ours)
        if links is None:
            return hits
        try:
            return links.expand(box["lib"], theme, hits, ask=ask, wait_s=wait_s)
        except Exception as exc:  # noqa: BLE001 — прямые находки не теряются из-за хранилища связей
            _LOG.warning(f"⚠️ [dj_set] связи темы «{theme}» упали: {type(exc).__name__}: {exc}")
            return hits

    return find


def theme_finders(library_factory: Callable[[], Any], links: Optional[ThemeLinks],
                  finder: Optional[ThemeFinder] = None) -> Tuple[ThemeFinder, ThemeFinder, ThemeFinder, ThemeFinder]:
    """Поиски темы ``(сет, одиночная пьеса, мост ожидания, одиночный трек)``: сет ждёт LLM (``THEME_ASK_WAIT_S``), пьеса
    и мост её не спрашивают (#3608), пьеса сперва ищет запись, где стоят все слова заказа (:mod:`.full_names`), трек
    спрашивает LLM только фоном (``THEME_ASK_WAIT_TRACK_S``, #3960 п.2). Подставной ``finder`` (тесты) заменяет все."""
    if finder is not None:
        return finder, finder, finder, finder
    of_theme = partial(theme_finder, library_factory, links, groups=True)
    of_piece = whole_order(library_factory, theme_finder(library_factory, links, ask=False))
    return of_theme(), of_piece, of_theme(ask=False), of_theme(wait_s=kn.THEME_ASK_WAIT_TRACK_S)


def known_mood(mood: Optional[str]) -> Optional[str]:
    """Настроение трека из таблицы движка. Другого трек не знает — оно считается не названным."""
    return mood if mood in kn.MOOD_ENERGY else None


def single_track_find(dj: Any, theme: str, mood: Optional[str], find: Optional[ThemeFinder] = None) -> ThemeFinder:
    """Поиск темы одиночного трека — без ожидания LLM на пути звука (#3960 п.2): разбор темы 4–10 с упирался в потолок
    действия музыки 10 с, ход закрывался «музыка пока не заиграла», хотя трек стартовал через 1.4 с. Поиск от вызывающего
    (мост ожидания генерации) главнее. Пустая тема — искать нечего; заказ по настроению (слот ``mood``) называет не
    произведение — каталог и хранилище связей, LLM не спрашивается совсем; иначе LLM только фоном."""
    if find is not None:
        return find
    return dj.quick_find if mood or not theme else dj.track_find


def track_label(profile: ThemeProfile) -> str:
    """Тема трека для названия: тема, по которой нашлись хуки или материал, иначе пусто — слова просьбы без находок
    («ровный ритм») названием трека не служат."""
    return profile.theme if profile.source == "theme" else ""


def playing_engine(owner: Any) -> str:
    """Движок играющего трека из снимка плеера (``PlayerOwner.now_playing``, факт ``engine``); не играет — «». Факт
    живёт в снимке и тогда, когда старт упал (``PlayerOwner.play`` кладёт факты до ``adapter.start``): движок
    принимается, только пока дека занята — трек звучит (``playing``) или поставлен и ждёт ``started`` (``pending``)."""
    now = getattr(owner, "now_playing", None)
    snap = now() if callable(now) else {}
    return str(snap.get("engine") or "") if snap.get("playing") or snap.get("pending") else ""


def brief_facts(owner: Any) -> Dict[str, Any]:
    """Факты описания играющего трека из снимка плеера (``PlayerOwner.now_playing``: название, стиль, темп, источник —
    ``rob_box_music.track_brief.BRIEF_FACTS``, #4060); не играет или владельца нет - пусто."""
    now = getattr(owner, "now_playing", None)
    snap = now() if callable(now) else {}
    return {k: snap[k] for k in BRIEF_FACTS if snap.get(k) not in (None, "")}


def settled_ask(ask: SourceAsk, slot: Optional[str], texts: Tuple[Optional[str], ...], classic: bool,
                owner: Any, log: Any) -> SourceAsk:
    """Просьба с движком, который решил код по словам человека и снимку плеера (:func:`settle_engine`, #4013): слот
    ``engine`` от LLM без опоры в словах отброшен, играющий движок унаследован («ускорь», «добавь баса»); пьеса по
    названию и инструмент реплики — свой предмет заказа, наследования нет. Решение — строкой в лог."""
    settled, note = settle_engine(ask, slot, playing_engine(owner), classic or lead_for(*texts) is not None)
    if note:
        log.info(f"🎚️ [engine] {note}")
    return settled


def engine_facts(ask: SourceAsk) -> Dict[str, str]:
    """Движок заказа для снимка плеера (``TRACK_FACTS``): назван или унаследован — «ускорь» под ним наследует его."""
    return {"engine": ask.engine} if engine_route(ask.engine) == SYNTH else {}


def _shared(factory: Callable[[], Any]) -> Callable[[], Any]:
    """Одна библиотека на хуки и поиск темы: открывается при первом обращении (из прогрева в фоне или из заказа —
    одна, под замком)."""
    box: Dict[str, Any] = {}
    lock = threading.Lock()

    def get() -> Any:
        with lock:
            if "lib" not in box:
                box["lib"] = factory()
            return box["lib"]

    return get


def _with_scores(titles: Titles, scores: ScoreLibrary) -> Titles:
    """Названия для голоса диджея: материал партитуры — по индексу партитур, мелодия RTTTL — по библиотеке."""
    def lookup(ids: Iterable[str]) -> Dict[str, str]:
        ids = list(ids)
        out = scores.titles([i for i in ids if ":" in i])
        rest = [i for i in ids if i not in out]
        return {**(titles(rest) if rest else {}), **out}
    return lookup


def _rtttl_library() -> Any:
    from ..core.rtttl_library import RtttlLibrary

    return RtttlLibrary()


def confirmed(result: Dict[str, Any], confirm: Optional[Confirm]) -> Dict[str, Any]:
    """``ok`` запуска — только по ``started`` этого трека (ADR-0149 §5.1, A14)."""
    if not result.get("ok") or confirm is None:
        return result
    event = confirm(result.get("track_id"))
    if event is None:
        return {**result, "ok": False, "reason": "not_started", "detail": "started не пришло"}
    if event.event == "rejected":
        return {**result, "ok": False, "reason": event.fields.get("reason"), "detail": event.fields.get("detail")}
    return {**result, "started": True}


def theme_links(node: Any, reasoner: SetReasoner) -> ThemeLinks:
    """Связи темы (#3493): LLM — та же, что у ризонера сета (её breaker); ризонер выключен — только хранилище."""
    return ThemeLinks(ask=reasoner.ask if reasoner.enabled else None,
                      logger=node.get_logger() if node is not None else None)


def not_found(hits: ThemeHits, materials: Iterable[str], theme: str = "", log: Any = _LOG) -> Tuple[str, ...]:
    """Названное в теме, из чего не нашлось ничего (ни мелодии, ни партитуры): сет не стартует пулом (#3493).
    Часть темы-перечисления без мелодий — честно в лог, не подмена (I16)."""
    if hits.missing:
        log.info(f"🎛️ [dj_set] тема «{theme}»: не найдено: {', '.join(f'«{p}»' for p in hits.missing)}")
    return hits.missing if hits.named and not hits.names and not tuple(materials) else ()


def score_materials(scores: Any, hits: ThemeHits, theme: str) -> Tuple[Tuple[str, ...], str]:
    """``(материалы партитур темы, хвост строки лога)``: поиск строками, по которым искались мелодии темы
    (``hits.query``, #3512), с замером M7; материалов нет — в лог, какие строки искались. Подставной поиск мелодий
    (тесты) строк не отдаёт — та же ``part_query`` без каталога RTTTL."""
    query = hits.query or ThemeQuery(theme, (part_query(None, theme),))
    started = time.perf_counter()
    materials = scores.search(query)
    how = f"партитуры: {scores.state}; поиск {(time.perf_counter() - started) * 1000:.1f} мс"
    return materials, how if materials else f"{how}; искали: {query.describe()}"


def music_busy(owner: Any, dj: Any) -> bool:
    """Музыка движка идёт: дека играет (``PlayerOwner.is_playing``) или идёт сет (``DjSetTool.running``) — между
    ``started`` треков сета дека может выглядеть пустой (06.10 15:30 UTC: мягкий cleanup погасил идущий сет)."""
    deck = owner is not None and owner.is_playing() is True
    return deck or getattr(dj, "running", False) is True


#: Источник звучащего трека (#3613) — что сказать на «что играет»: трек синтов, собранный кодом (``request_music``
#: intent=track, треки сета), пьеса по нотам партитуры, мелодия из архива RTTTL. Слова — ``media_phrases.SOURCE_WORDS``.
SOURCE_SYNTH, SOURCE_PIECE, SOURCE_MELODY = "synth", "piece", "melody"
_PIECE_SOURCES = {SCORE: SOURCE_PIECE, RTTTL: SOURCE_MELODY}
#: Что не заиграло — во фразе отказа заказа: мелодия (пьеса по названию) или музыка.
_NOT_PLAYING = {True: "мелодия не заиграла", False: "музыка не заиграла"}
#: Факты заказа, которые владелец плеера кладёт в снимок (поле ``dj``) — по ним код отвечает «что играет». ``engine``
#: — названный движок трека (``knowledge.MUSIC_ENGINES``): «ускорь» под ним наследует его (``source.settle_engine``).
TRACK_FACTS = ("title", "name", "source", "style", "bpm", "key", "instrument_played", "engine")


def track_facts(staged: Mapping[str, Any]) -> Dict[str, Any]:
    """Факты собранного заказа для снимка плеера (#3613): название как во фразе запуска (пьеса — название и автор из
    каталога, как ``media_phrases.piece_text``), источник, стиль, bpm, тональность, инструмент, на котором играем."""
    facts: Dict[str, Any] = {"enabled": False}
    facts.update({k: staged[k] for k in TRACK_FACTS if staged.get(k) not in (None, "")})
    played = staged.get("played")
    if isinstance(played, Mapping):
        title, composer = str(played.get("title") or staged.get("title") or ""), str(played.get("composer") or "")
        facts["name"] = title
        if composer and composer.lower() not in title.lower():
            facts["composer"] = composer
        facts["source"] = _PIECE_SOURCES.get(str(played.get("source") or ""), SOURCE_MELODY)
    return facts


def tool_result(data: Dict[str, Any], what: str) -> MCPToolResult:
    if data.get("ok"):
        return MCPToolResult(success=True, data=data)
    if data.get("composer_missing") and data.get("message"):  # назван композитор, пьес нет (#3604): фраза кода
        from rob_box_dialog_host.media_phrases import composer_missing_error
        return MCPToolResult(success=False, data=data, error=composer_missing_error(data["message"]))
    if data.get("reason") == NOT_FOUND and data.get("message"):  # отказ сета: фраза кода, её скажет голос
        return MCPToolResult(success=False, data=data, error=data["message"])
    if data.get("reason") == SOURCE_DECLINED and data.get("message"):  # отказ пути (ADR-0158): фраза кода
        from rob_box_dialog_host.media_phrases import source_error
        return MCPToolResult(success=False, data=data, error=source_error(data["message"]))
    if data.get("reason") == NO_MORE and data.get("message"):  # «больше нет» (#3599): фраза кода, её скажет голос
        from rob_box_dialog_host.media_phrases import no_more_error
        return MCPToolResult(success=False, data=data, error=no_more_error(data["message"]))
    if data.get("reason") == ENGINE_BOOTING:  # движок поднимается после запуска (#5636): фраза кода с подсказкой
        return MCPToolResult(success=False, data={**data, "message": ENGINE_BOOTING_TEXT},
                             error=f"{what}: {ENGINE_BOOTING}: {ENGINE_BOOTING_TEXT}")
    return MCPToolResult(success=False, data=data, error=f"{what}: {data.get('reason')}")


def _cover_and_vocal(ask: SourceAsk, work: Any) -> Optional[MCPToolResult]:
    """Одна реплика просит и кавер названной пьесы, и вокал (#4014, ADR-0176).

    Факт — слот ``ask.cover_and_vocal`` (глаголы пути, не новая регулярка) и собранная названная пьеса.
    Отказ до маршрута: ни кавер, ни песня робота не стартуют. Фраза — :func:`cover_and_vocal_text`.
    «Спой <название>» слота не ставит — остаётся ``named_song`` (#4015).
    """
    if not ask.cover_and_vocal or work is None or not work.named:
        return None
    payload = {"ok": False, "reason": SOURCE_DECLINED, "route": f"decline:{COVER_AND_VOCAL}"}
    payload["message"] = cover_and_vocal_text(work)
    return tool_result(payload, _NOT_PLAYING[True])


class DjSetTool(MCPTool):
    """«Ты диджей» v2: сет без LLM на пути звука; один сет за раз."""

    event_source = "/voice/music/event"

    def __init__(self, node: Any, owner: Any, melodies: Optional[MelodyLookup] = None, *,
                 seed: Callable[[], int] = lambda: int(time.time()), confirm: Optional[Confirm] = None,
                 reasoner: Optional[SetReasoner] = None, speak: Optional[Callable[[str], None]] = None,
                 finder: Optional[ThemeFinder] = None, history: Any = None,
                 tracks_dir: Optional[str] = None, titles: Optional[Titles] = None, lines: bool = True,
                 scores: Optional[ScoreLibrary] = None) -> None:
        super().__init__(node)
        self._owner = owner
        self._reasoner = reasoner or SetReasoner(enabled=False)
        self._speak = speak
        library = self.library = _shared(_rtttl_library)  # одна библиотека RTTTL на сет и одиночную пьесу
        self._melodies = melodies or library_melodies(library)
        links = theme_links(node, self._reasoner)
        #: ``_find_work``: одиночная пьеса — LLM не на пути звука; ``quick_find``: поиск темы без вопроса LLM (связи —
        #: только хранилище), мост ожидания генерации (песня, кавер, сет) берётся кодом мгновенно — 13.10 мост песни 8 с
        #: ждал theme-links, ``request_music`` 10.6 с > таймаута хода 10 с; ``track_find``: одиночный трек
        #: (``request_music`` intent=track) — LLM-разбор темы только фоном (#3960 п.2, ``THEME_ASK_WAIT_TRACK_S``)
        self._find, self._find_work, self.quick_find, self.track_find = theme_finders(library, links, finder)
        self._not_found: Tuple[str, ...] = ()  # названное в теме, из чего не нашлось ничего: сет не стартует (#3493)
        if scores is None:
            scores = ScoreLibrary()
            scores.warm()  # индекс поиска партитур строится в фоне: первая тема его не ждёт (M7)
        self._scores = scores
        self._titles = _with_scores(titles or library_titles(library), self._scores)
        self._missing: Tuple[str, ...] = ()  # части темы-перечисления без мелодий (последний сет): их не называть
        self._lines = lines  # реплика диджея на каждом переходе (§12 В2, решение Шифу 06.10)
        self._facts: Optional[TransitionLines] = None  # факты играющего трека последнего сета (для ``status``)
        self._seed = seed
        self._tracks_dir = tracks_dir or None
        self._confirm = confirm
        self._lock = threading.Lock()
        self._session: Optional[SetSession] = None
        self._session_turn: Optional[str] = None  # ход LLM, в котором сет ``self._session`` заиграл (``started``)
        self._last: Optional[SetSession] = None  # последний начатый сет (и доигравший сам): для ``status``
        self._last_dj: Optional[Tuple[str, Optional[str]]] = None  # (тема, персона) последнего сета: «продолжай сэт»
        # треки прошлых сетов (``history`` — music_history в БД): разнообразие между сетами (A13, I17)
        self._memory = SetMemory(store=history)
        #: Сет из кэша и генерации (ADR-0158 PR-8, ``engine.gen.gen_session.GenSetMaker``): любой сет (тема, стиль,
        #: auto) — путь каждого трека чойсером: кэш → генерация → синтез-запас (В13, 14.10); ``None`` — только синтез.
        self.gen_sets: Any = None
        #: Громкость музыки по словам заказа («сет потише»): шаг мастер-фейдера ставит ``mcp_server`` (``order_level``).
        self.level: Optional[LevelSetter] = None
        #: Клок и деки Renardo (``RenardoAdapter``) для живого сета (#6949): ставит ``mcp_server``; нет — трек сета
        #: звучит, как собран.
        self.adapter: Any = None
        #: Публикатор ``/voice/music/code`` (#6949 Ж4: код живого сета на мостике и в шлеме): ставит ``mcp_server``.
        self.publish_code: Optional[Callable[[str], None]] = None
        #: Образ сета (#3609): кто узнаёт названного диджея (``set_research.build_research``) и кто говорит речь начала
        #: (``текст -> set_intro.Spoken``) — ставит ``mcp_server``; ``_last_look`` — образ последнего сета.
        self.research: Any = None
        self.say: Optional[Callable[[str], Any]] = None
        self._last_look: Optional[SetLook] = None
        #: Чем играть — живым кодом, готовыми записями или вперемешку (#6949): на вечер и у идущего сета.
        self.render = RenderSwitch(self, partial(records_for, self))
        #: Правка играющего (#4029, #6949): рецепты своих синт-треков — сета, заказа и подложки — у одного редактора.
        self.editor = TrackEditor(owner, log=lambda: self.node.get_logger() if self.node is not None else _LOG,
                                  restyle=partial(restyle_set, self), follow=partial(follow_edit, self))
        #: Отдельный заказ посреди сета: сет ждёт его конца и возвращается (#6949).
        self.breaks = SetBreak(self)
        #: Заказ одной музыки (``RequestMusicTool.execute``): сюда уходит ``dj_set``, когда сета не просили.
        self.single: Optional[Callable[..., MCPToolResult]] = None

    @property
    def name(self) -> str:
        return "dj_set"

    @property
    def description(self) -> str:
        return ("Диджей-сет: action=start — начать сет на тему theme (треки, переходы и темп решает код), "
                "tracks — сколько треков, только если человек назвал число (без числа длину решает код); "
                "action=stop — закончить сет и выключить музыку. Об успехе робот скажет сам, когда музыка "
                "реально заиграет; ok=false — музыка не заиграла.")

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(name="action", type="string", description="start — начать сет, stop — закончить",
                             enum=["start", "stop"]),
            MCPToolParameter(name="theme", type="string", description="Тема сета словами человека (например «космос»)",
                             required=False),
            MCPToolParameter(name="persona", type="string", description="Имя диджея для реплик", required=False),
            MCPToolParameter(name="style", type="string", required=False, enum=list(STYLE_CHOICES),
                             description="Стиль сета (один на весь сет); auto — по словам темы, иначе клубный"),
            MCPToolParameter(name="tracks", type="integer", required=False, minimum=1, maximum=MAX_TRACKS,
                             description="Сколько треков в сете — только если человек назвал число"),
            MCPToolParameter(name="styles", type="array", required=False,
                             items=MCPToolParameter(name="style", type="string", description="стиль трека",
                                                    enum=list(kn.GEN_STYLES)),
                             description="Стили по трекам, если человек назвал несколько, — по порядку его слов"),
            MCPToolParameter(name="minutes", type="integer", required=False, minimum=1, maximum=180,
                             description="Сколько минут музыки — только если человек назвал время"),
        ]

    @property
    def slice(self) -> str:
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.FAST

    @property
    def destructive(self) -> bool:
        return False

    def execute(self, action: str = "start", theme: Optional[str] = None,
                persona: Optional[str] = None, style: Optional[str] = None,
                tracks: Optional[int] = None, styles: Optional[List[str]] = None, minutes: Optional[int] = None,
                turn_id: Optional[str] = None, heard_text: Optional[str] = None) -> MCPToolResult:
        """``turn_id`` и ``heard_text`` — скрытые аргументы хода (``llm_adapter.TURN_CONTEXT_ARGS``): ход, запустивший
        сет (:meth:`started_in_turn`), и реплика хода. По ней код решает (ADR-0148) длину: число или время, названные
        человеком, важнее ``tracks`` от LLM (:func:`brief_args`); и тему: тема LLM не из реплики (взята из истории
        диалога, 06.10 18:04) — тема реплики (``theme_grounding``). ``styles``/``minutes`` LLM — подсказка: стили и
        время из слов человека решает код (``GenSetMaker.plan``)."""
        early = early_set_answer(self, action, heard_text, theme, turn_id)
        if early is not None:
            return early
        brief = split_brief(heard_text)
        heard_text, heard_length, style, styles, spec_note = brief_args(heard_text, style, styles)
        tracks = heard_length or tracks
        free, theme_named, look, mode = False, True, None, ""
        if action == "start":  # «диджей X» одним видом
            mode, heard_text, theme = self.render.of_set(heard_text, theme)  # «чередуй…» — способ, а не тема
            slots, look = asked_set(self, theme, persona_title(persona) or None, heard_text, brief)
            theme, persona, free, theme_named = slots
        with self._lock:
            if action == "stop":
                return self._stop()
            if action == "start":
                try:
                    key = set_style(style, theme or "", heard_text, look)
                    named = None if tracks is None else set_tracks(tracks)
                except ValueError as exc:
                    return MCPToolResult(success=False, error=str(exc))
                # окно стиля словами человека («гранж» → rock/grunge, ADR-0153 S5); нет слов — окно выбирает план
                window = match_window_text(key, heard_text, theme)
                order = SetOrder(theme or "", persona, key, window, named, heard_text, styles, minutes, free,
                                 theme_named, look, mode)
                result = self.render.opening(order, self._start(order))
                begin_intro(self, look, result)
            else:
                return MCPToolResult(success=False, error=f"action={action!r}: есть только start и stop")
        result = confirmed(spec_noted(result, spec_note), self._confirm)  # ждём started вне замка
        result = set_opening(result, self._facts)
        self._session_turn = turn_id if result.get("ok") else None
        return with_level(tool_result(result, "сет не начался"), heard_text, self.level,
                          self.node.get_logger() if self.node is not None else _LOG)

    def _set_slots(self, theme: Optional[str], persona: Optional[str],
                   heard_text: Optional[str]) -> Tuple[str, Optional[str], bool, bool]:
        """``(тема, персона, без платной генерации, тему назвал человек)`` сета по реплике хода и последнему сету: тема
        — выбор чойсера из известных тем и слов реплики (``theme_choice.dj_set_slots``, решение Шифу 29.10); слова
        реплики - догадка кода из голого слова (n605 М6: «сайт» вместо «сет») - сет только из кэша или синтезом,
        платный заказ не уходит."""
        return dj_set_slots(self, theme, persona, heard_text)

    @property
    def running(self) -> bool:
        """Сет идёт: начат и не остановлен, не доиграл сам (между ``started`` треков дека может быть пуста)."""
        session = self._session
        return session is not None and session.active

    def started_in_turn(self, turn_id: Optional[str]) -> Optional[str]:
        """``set_id`` сета, который заиграл в ходе ``turn_id`` и идёт сейчас; иначе ``None`` (хода нет — ``None``)."""
        session = self._session
        if not turn_id or session is None or not session.active or self._session_turn != turn_id:
            return None
        return session.set_id

    def _hits(self, theme: str, log: Any, find: Optional[ThemeFinder] = None) -> ThemeHits:
        """Находки по словам темы (поиск, связи ``theme_links``); поиск упал — пусто, причина в лог."""
        try:
            return (find or self._find)(theme)
        except Exception as exc:  # noqa: BLE001 — поиск не держит звук: сет играет пул по хешу темы
            log.warning(f"⚠️ [dj_set] поиск мелодий темы «{theme}» упал: {type(exc).__name__}: {exc}")
            return ThemeHits()

    def work_hits(self, work: str) -> ThemeHits:
        """Находки RTTTL по словам произведения (ADR-0157 §2.3) — тот же поиск и те же связи ``theme_links``, что у
        темы сета, но без строки таблицы тем (она про тему, а не про пьесу) и без состояния сета; партитуры
        произведения — ``ScoreLibrary.work_candidates`` (``engine.piece``)."""
        log = self.node.get_logger() if self.node is not None else _LOG
        hits = self._hits(work, log, self._find_work)
        log.info(f"🎼 [classic] «{work}»: хуки={list(hits.names)}; партитуры: {self._scores.state}")
        return hits

    def theme_profile(self, theme: str, style: str = kn.DEFAULT_STYLE,
                      find: Optional[ThemeFinder] = None, pool_seed: Optional[int] = None) -> ThemeProfile:
        """Seeded-профиль темы с мелодиями по её словам; поиск упал — профиль без находок, причина в лог.
        ``pool_seed`` — сид сета: тема без находок берёт свои 40 мелодий широкого пула ядра (#6884 Б5)."""
        log = self.node.get_logger() if self.node is not None else _LOG
        hits = self._hits(theme, log, find)
        materials, how = score_materials(self._scores, hits, theme)
        profile = seeded_profile(theme, style, found=hits.names, exact=hits.exact, parts=hits.parts,
                                 materials=materials, pool_seed=pool_seed)
        log.info(f"🎛️ [dj_set] тема «{theme}»: style={profile.style} source={profile.source} row={profile.row} "
                 f"хуки={list(profile.hook_ids)} материалы={list(materials)} ({how})")
        self._missing = hits.missing
        self._not_found = not_found(hits, materials, theme, log)
        return profile

    def plan_materials(self, plan: Any, logger: Any = None) -> Mapping[str, Any]:
        """Материалы треков плана (``TrackPlan.material``) для ``compose``: материал трека 1 читается здесь, при старте
        (замер M7 — в строку лога), остальные — при компоновке своего трека в фоне (:class:`PlanMaterials`)."""
        return track_materials(self._scores, plan, logger or _LOG)

    def set_length(self, named: Optional[int]) -> Tuple[int, str]:
        """``(длина, откуда)`` нового сета — решает код: число человека; без числа посреди идущего сета (смена
        темы, #3404/#3412) — сколько ему оставалось, считая играющий трек сыгранным (не меньше 1): «сет на 20»,
        сменивший тему на 8-м треке, доиграет 12; иначе :data:`DEFAULT_TRACKS`."""
        if named is not None:
            return named, "названо"
        session = self._session
        if session is not None and session.active:
            return max(1, session.tracks - session.track_no), f"остаток {session.set_id}"
        return DEFAULT_TRACKS, "по умолчанию"

    def _start(self, order: SetOrder) -> Dict[str, Any]:
        """Сет: путь каждого трека — кэш, генерация (:func:`generated_set`); синтез-сет (ADR-0149) — по слову человека
        («вживую») и запас (В13), тогда фраза кода ``source_note`` говорит почему."""
        theme, persona, look = order.theme, order.persona, order.look
        length, why = self.set_length(order.tracks)
        generated, fallback = generated_set(self, order, (length, why))
        if generated is not None:
            return generated
        played = replace(order, style=fallback.style, window=fallback.window)
        set_seed = self._seed()  # до профиля: сид сета выбирает и мелодии широкого пула (#6884 Б5)
        profile = set_profile(self, theme, played.style, set_seed, look)
        if self._not_found:  # названное не нашлось — не пул по хешу темы вместо него; идущий сет не трогаем
            return {"ok": False, "reason": NOT_FOUND, "theme": theme, "missing": list(self._not_found),
                    "message": set_not_found_text(self._not_found)}
        self._drop_session()
        set_id = f"set{set_seed % 100000:05d}"
        logger = self.node.get_logger() if self.node is not None else None
        plan = live_plan(self, profile, played, set_seed, length, set_id, logger or _LOG)
        (logger or _LOG).info(f"🎛️ [dj_set] {set_id} длина сета: {length} ({why}), "
                              f"энергия={[t.energy for t in plan.tracks]}")
        self._facts = self._transition_lines(persona, logger, self._missing)
        live = LiveSide(self, plan, self._facts, logger, look=look)
        self._facts.forecast = live.upcoming  # «дальше будет» — из той же очереди, что компоновка
        session = SetSession(self._owner, live.source, set_id=set_id, bpm=plan.bpm, logger=logger,
                             on_track_started=live.started,
                             dj={"theme": theme, "persona": persona, "style": plan.style, "source": SOURCE_SYNTH},
                             tracks_dir=self._tracks_dir, tracks=length)
        result = session.start()
        self._session = session if result.get("ok") else None
        self._last = self._session or self._last
        reasoner = None
        if self._session is not None:  # звук уже поставлен seeded-планом; LLM — в фоне (§4.8)
            self._last_dj, self.editor.live, self._last_look = (theme, persona), live.conductor, look
            self.render.begin(order, session, LIVE, live)
            if refinable(look):
                reasoner = self._reasoner.request(set_id, theme, plan,
                                                  lambda ref: (live.box.apply(ref), session.replan()))
        return noted({**result, "theme": theme, "style": plan.style, "genre": plan.genre,
                      "theme_source": profile.source, "seed": set_seed, "tracks": length, "reasoner": reasoner},
                     fallback.note)

    def _drop_session(self) -> None:
        """Новый сет снимает идущий, а ждущий уже не вернётся (под замком ``execute``)."""
        self.breaks.drop()
        self._session_turn = None
        if self._session is not None:
            self._session.stop("new_set")

    def adopt(self, session: SetSession, theme: str, persona: Optional[str],
              lines: Optional[TransitionLines] = None, look: Optional[SetLook] = None) -> None:
        """Сет из генерации заиграл (ADR-0158 PR-8): он — идущий сет (стоп, «что играет», «продолжай»); ``lines`` —
        его факты играющего трека (``status`` отвечает по ним, как у сета синтезом; #4006)."""
        self._session, self._last, self._facts, self._last_dj = session, session, lines, (theme, persona)
        self._last_look = look

    def status(self) -> Dict[str, Any]:
        """Сет для ``get_music_state`` (:func:`set_break.set_status`)."""
        return set_status(self)

    def _transition_lines(self, persona: Optional[str], logger: Any, missing: Tuple[str, ...] = ()) -> TransitionLines:
        """Факты и реплики сета — одни правила для сета синтезом и сета из генерации (#4006): факты (мелодия трека,
        план дальше, ``missing`` — не найденное) — всегда, в снимок и ``status``; реплика — если включена параметром
        (``music_dj_lines``) и есть чем говорить (``speak_text`` робота); раскраска — LLM ризонера (его breaker)."""
        speak = self._speak if self._lines else None
        ask = self._reasoner.ask if self._reasoner.enabled and speak is not None else None
        return TransitionLines(speak, titles=self._titles, ask=ask, persona=persona, missing=missing,
                               publish=getattr(self._owner, "update_dj", None), fold=latin_fold, logger=logger)

    def close_set(self, reason: str) -> None:
        """Закрыть сет — и идущий, и тот, что ждёт конца заказа: музыку выключают (``MCPServer._stop_deck``)."""
        self.breaks.drop()
        with self._lock:
            session, self._session, self._session_turn = self._session, None, None
        if session is not None:
            session.stop(reason)

    def give_way(self, reason: str) -> None:
        """Деку занимает отдельный заказ (``request_music``, хор, трек кэша): идущий сет ждёт его конца и вернётся
        (:mod:`set_break`)."""
        with self._lock:
            session, self._session, self._session_turn = self._session, None, None
            if session is not None and session.active:
                self.breaks.begin(session, reason)

    def _stop(self) -> MCPToolResult:
        """Стоп сета, а без сета — деки v2 (одиночный трек ``request_music``); ждущий сет не вернётся, а заказ,
        который готовится, не зазвучит."""
        self.breaks.drop()
        self._owner.coming.drop()
        session, self._session = self._session, None
        if session is None or not session.active:  # сета нет или он доиграл сам — стоп деки v2
            result = self._owner.stop("user_stop")
            return MCPToolResult(success=True, data={**result, "was_playing": result.get("track_id") is not None})
        return MCPToolResult(success=True, data={**session.stop("user_stop"), "was_playing": True})


def early_set_answer(dj: DjSetTool, action: str, heard_text: Optional[str], theme: Optional[str] = None,
                     turn_id: Optional[str] = None) -> Optional[MCPToolResult]:
    """Просьба о сете, для которой новый не нужен: «вернись к сету», пока он ждёт конца заказа
    (``SetBreak.called_back``, #6949), — и заказ одной музыки, когда в реплике сета нет (:func:`set_refusal`)."""
    back = dj.breaks.called_back(action, heard_text)
    if back is not None:
        return tool_result(confirmed(back, dj._confirm), "сет не вернулся")  # noqa: SLF001
    refusal = set_refusal(heard_text, dj.running) if action == "start" else None
    if refusal is None or heard_text is None:
        return None
    if dj.single is None:
        return tool_result(refusal, "сет не начался")
    return one_track(dj, heard_text, theme, turn_id)


def restyle_set(dj: DjSetTool, style: str) -> Dict[str, Any]:
    """Идущий сет — дальше в стиле ``style`` (#4173: «помягче» под сетом меняет настроение сета): тема и персона
    идущего сета, остаток его длины (``DjSetTool.set_length``) — тот же путь, что смена темы посреди сета (#3400).
    Решает правка (``track_edit.plan_edit``, ``knowledge.SET_VIBES``), а не модель; реплики хода нет — её слова не
    становятся темой. Платной генерации смена настроения не заказывает (решение 29.10: иначе каждый прогон n607 —
    деньги): путь трека — кэш стиля, кэш не закрывает остаток — сет синтезом (``free``, :func:`synth_instead`);
    сет просили «на синтезаторе», «дальше вживую» или вперемешку — так и дальше (``RenderSwitch.asked``). Темп —
    нового стиля, тональность человека остаётся. Сета нет — ``ok: false``."""
    last = dj._last_dj  # noqa: SLF001 — тема и персона идущего сета
    if not dj.running or last is None:
        return {"ok": False, "reason": "no_set"}
    with dj._lock:  # noqa: SLF001 — как ``execute``: один сет за раз
        order = SetOrder(last[0], last[1], style, free=True, look=same_look(dj, tempo=False), mode=dj.render.asked)
        result = dj.render.opening(order, dj._start(order))  # noqa: SLF001
    result = confirmed(result, dj._confirm)  # noqa: SLF001 — ждём started вне замка
    dj._session_turn = None  # noqa: SLF001
    return {**result, "ok": bool(result.get("ok"))}


def follow_edit(dj: DjSetTool, set_id: str, bpm: int) -> None:
    """Правка человека встала в трек сета ``set_id`` (``track_edit.Follow``): сет — дальше в темпе ``bpm``, следующий
    трек — заново, уже с правкой. Одиночный трек или другой сет — ничего."""
    session = dj._session  # noqa: SLF001 — идущий сет
    if session is not None and session.set_id == set_id:
        session.retempo(bpm)


class RequestMusicTool(MCPTool):
    """«Поставь клубный трек» v2: один club-трек из ``compose``/``render``, без LLM на пути звука."""

    event_source = "/voice/music/event"

    def __init__(self, node: Any, owner: Any, dj: DjSetTool, melodies: Optional[MelodyLookup] = None, *,
                 seed: Callable[[], int] = lambda: int(time.time()), confirm: Optional[Confirm] = None,
                 classic: Optional[Callable[..., ClassicPick]] = None, history: Any = None,
                 records: Optional[RecordLookup] = None, words: Optional[WordHooks] = None,
                 tracks_dir: Optional[str] = None, chooser_mode: str = DETERMINISTIC_MODE,
                 slots_ask: Optional[Ask] = None, slots: Optional[RequestSlotParser] = None,
                 gen_library: Callable[[], Any] = lambda: None,
                 play_cached: Optional[Callable[[str], MCPToolResult]] = None, cover: Any = None,
                 speak: Optional[Callable[[str], Any]] = None, songs: Optional[SongStudio] = None,
                 instrumental: Any = None) -> None:
        super().__init__(node)
        self._owner = owner
        self._dj = dj
        dj.single = self.execute
        library = getattr(dj, "library", None) or _shared(_rtttl_library)  # та же, что у сета: открывается один раз
        self._melodies = melodies or library_melodies(library)
        self._seed = seed
        self._confirm = confirm
        chooser = chooser_from_env(chooser_mode, log=self._log)
        # одиночная пьеса: кандидаты произведения, выбор, перебор (ADR-0157 §2.3, PR-2/PR-3)
        self._pieces = PieceChain(dj, records or library_records(library), words or word_hooks(library),
                                  classic or classic_picker(library), history, chooser=chooser, log=self._log)
        # путь музыки (ADR-0158 PR-3): синтез / кэш генераций / генерация / отказ — тот же выбиратель
        self._source = SourceRouter(chooser, gen_library, log=self._log, cover=cover, studio=songs,
                                    instrumental=instrumental)
        self._songs = songs  # песня голосом робота (ADR-0158 PR-7): фоновая генерация, пока играет мост
        self.gen_library = gen_library  # кэш генераций: результат ожидания встаёт с деки моста (BridgeHold, PR-8)
        self.hold: Any = None  # последний мост ожидания генерации (``BridgeHold``): песня входит вместо него
        self._song_order = SongOrder(songs, self._source.route, hold=lambda: self.hold)
        # одиночный инструментал («сгенерируй рок»): мост, вход по такту, фразы кода — ``InstrumentalOrder``
        self._instrumental = (InstrumentalOrder(instrumental, play_cached, speak, hold=lambda: self.hold, log=self._log)
                              if instrumental is not None else None)
        self._play_cached = play_cached  # трек кэша — play_library_track: дека владельца (ADR-0158 PR-2)
        #: Подложка выступления (``intent=backing``, ADR-0150 PR-7c): ставит ``mcp_server`` — ей нужен клок адаптера.
        self.backing: Optional[BackingDeck] = None
        #: «Спой хором …» (#5542): мелодия голосами Химеры — ``choir_order.ChoirOrder``, ставит ``mcp_server``.
        self.choir: Any = None
        #: «Зачитай битбокс» (#5542) — ``beatbox_order.BeatboxOrder``, ставит ``mcp_server``.
        self.beatbox: Any = None
        #: Громкость музыки по словам заказа («только негромко»): шаг мастер-фейдера ставит ``mcp_server`` (``order_level``).
        self.level: Optional[LevelSetter] = None
        #: Правка играющего (#4029) — тул ``edit_music``: редактор один с сетом (#6949), как и способ играть, и
        #: возвращение в сет после отдельного заказа.
        self.editor: TrackEditor = dj.editor
        self.render: RenderSwitch = dj.render
        self.breaks: SetBreak = dj.breaks
        #: Живой свой синт-трек заказа (#6949): вариации по фразам, правка человека держится и в них.
        self.live = LiveOrder(owner, dj, render, logger=self._log())
        # кавер пьесы (ADR-0158 PR-4): ``cover`` — gen.cover.CoverMaker; нет — кавер-кандидатов нет
        self._cover = PieceCover(cover, speak, self._log) if cover is not None else None
        self._tracks_dir = tracks_dir or None  # модели сыгранных пьес, как у треков сета (I24)
        # фраза заказа → слоты, проверенные каталогом (#3609); при подставном поиске (тесты) словаря архива нет —
        # судить слова нечем, разбора нет (название как от грамматики), если разборщик не передан явно
        self._slots = slots or (None if words is not None else RequestSlotParser(
            lambda text: terms(library(), text), Catalog(library, getattr(dj, "_scores", None)), ask=slots_ask,
            named=lambda work: whole_title(self._pieces, work), log=self._log,
            memory=SlotMemory(lambda: db_path_of(library()), log=self._log)))

    def warm(self) -> threading.Thread:
        """Прогреть путь одиночной пьесы в фоне (#3577: первый заказ после рестарта — 4.6 с при бюджете 2.5 с):
        индекс партитур, каталог RTTTL, история, указатель звучаний разбора на слух (#4016) — до первого заказа, старт
        ноды не ждёт."""
        thread = threading.Thread(target=warm_order, args=(self._pieces, self._slots), name="rbx-piece-warm",
                                  daemon=True)
        thread.start()
        return thread

    @property
    def name(self) -> str:
        return "request_music"

    @property
    def description(self) -> str:
        return ("Поставить музыку по просьбе человека: intent=track — клубный трек (темп, тональность и "
                "аранжировку решает код), intent=melody — известная мелодия по названию из text, а также любая "
                "просьба спеть хором или голосом зверя и прочитать рэп хором: «спой хором …», «сочини и спой "
                "хором …», «спой … птичкой», «зачитай рэп хором». text — слова человека дословно. "
                "engine=synth — только если человек сам назвал синтез («на синтезаторе», "
                "«на синте», «вживую», «на Ренардо», искажённо «на индардо»): играет живой синтез, не готовый "
                "трек и не генерация; не называл — engine не заполняй. "
                "Об успехе робот скажет сам, когда музыка реально заиграет; ok=false — музыка не заиграла.")

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            # Схема для LLM — только track/melody. ``backing`` (BACKING_INTENT) заказывает код выступления, ``known``
            # (KNOWN_INTENT) спрашивает код хода; enum не строгий, чтобы тул принял их от кода, а LLM-путь отказывает
            # в ``PlanToolExecutor.execute`` (#3700). Так же и ``mood``: настроение подложки ``beatbox`` — не
            # настроение синта, а петля робота (#5542).
            MCPToolParameter(name="intent", type="string",
                             description="track — трек, melody — мелодия по названию",
                             enum=["track", "melody"], enum_strict=False),
            MCPToolParameter(name="text", type="string", description="Слова человека дословно, без пересказа"),
            MCPToolParameter(name="mood", type="string", description="Настроение трека", required=False,
                             enum=sorted(kn.MOOD_ENERGY), enum_strict=False),
            MCPToolParameter(name="genre", type="string", description="Жанр; auto — решает код", required=False,
                             enum=["auto", "club", "classical", "folk", "rock"]),
            MCPToolParameter(name="engine", type="string", required=False,
                             description="Движок: synth — только если человек назвал синтез (синтезатор, синт, "
                                         "вживую, Ренардо); иначе auto",
                             enum=[kn.ENGINE_AUTO, *kn.MUSIC_ENGINES]),
            MCPToolParameter(name="min_seconds", type="number", required=False,
                             description="Служебный аргумент кода выступления, не заполняй"),
        ]

    @property
    def slice(self) -> str:
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.FAST

    @property
    def destructive(self) -> bool:
        return False

    def execute(self, intent: str = "track", text: str = "", mood: Optional[str] = None,
                genre: Optional[str] = None, turn_id: Optional[str] = None,
                heard_text: Optional[str] = None, min_seconds: Optional[float] = None,
                engine: Optional[str] = None, chat: Optional[str] = None,
                recited: Optional[str] = None) -> MCPToolResult:
        """``turn_id``, ``heard_text``, ``chat`` и ``recited`` — скрытые аргументы хода
        (``llm_adapter.TURN_CONTEXT_ARGS``): сет этого хода не снимается; инструмент («на балалайке») — из реплики хода
        (:func:`lead_for`), LLM его не выбирает; ``chat`` — чат Телеграма, откуда просят (туда уходит запись песни);
        ``recited`` — что робот только что прочёл («спой хором эту песню»). ``backing`` и ``known`` — вызовы кода, не
        модели (:func:`code_call`)."""
        asked = code_call(self, intent, text, mood, min_seconds)
        if asked is not None:
            return asked
        heard_text = song_words(heard_text)  # «…и поздравь всех» говорит ход, в названии его нет (#5542)
        result = self.breaks.told(
            self.order(intent, text, mood, genre, turn_id, heard_text, engine=engine, chat=chat, recited=recited))
        return with_level(result, heard_text or text, self.level, self._log())  # «негромко» в заказе - код, #4136

    def order(self, intent: str = "track", text: str = "", mood: Optional[str] = None, genre: Optional[str] = None,
              turn_id: Optional[str] = None, heard_text: Optional[str] = None,
              ask: Optional[SourceAsk] = None, gen_failed: str = "", engine: Optional[str] = None,
              chat: Optional[str] = None, recited: Optional[str] = None) -> MCPToolResult:
        """Заказ: путь музыки решает код (ADR-0158 PR-3) по просьбе ``ask`` (нет — слова реплики хода), затем
        синтез/пьеса как раньше, трек кэша (:meth:`_play_cache`) или честный отказ с фразой кода."""
        early = early_answer(self, self._dj.started_in_turn(turn_id), intent, text, heard_text, turn_id, chat, recited)
        if early is not None:
            return early
        mood = known_mood(mood)
        said = (intent, text, mood, genre, turn_id, heard_text)  # песне и инструменталу срок нужен словами заказа
        seconds, text, heard_text = asked_time(text, heard_text)  # «на пять минут» — срок, а не название (#3609)
        classic = intent == "melody" or genre in CLASSIC_GENRES
        what = _NOT_PLAYING[classic]
        # пьеса собирается до выбора пути: кавер (ADR-0158 PR-4) — по её произведению, мост и фолбэк — она сама
        ask = settled_ask(ask or source_ask(heard_text or text), engine, (text, heard_text), classic, self._owner,
                          self._log())
        ask = self.render.for_order(ask, heard_text, text)  # «сегодня всё вживую» — и этот заказ (#6949)
        piece = self._stage_piece(text, heard_text) if classic else None
        if _asked_back(piece):  # непонятно, что названо (#4016): переспрос, а не песня или пьеса по обрывку
            return tool_result(piece, what)
        work = cover_work(piece) if self._cover is not None else None  # исполнителя кавера нет — кавер-пути нет
        joint = _cover_and_vocal(ask, work)
        if joint is not None:  # и кавер, и вокал (#4014): отказ до маршрута, ни кавер, ни песня не стартуют
            return joint
        route = self._source.route(ask, piece=classic, work=work, gen_failed=gen_failed, mood=mood or "")
        bridge = is_bridge(route, self._cover)
        if route.kind != SYNTH and not bridge:
            return self._off_synth(route, what, ask, said, gen_failed == "pending", seconds)
        staged = self._stage(route, piece, text, mood, heard_text, bridge_find(self._dj, gen_failed))
        if "program" not in staged:  # не нашлось / не собралось: идущий сет играет дальше
            return tool_result(staged, what)
        staged.update(engine_facts(ask))  # движок трека — в снимок плеера: «ускорь» под ним наследует его (#4013)
        program, once, row, model = unstage(staged)
        held = bridge or gen_failed == "pending"
        live = live_candidate(program, staged, piece, held)  # #6949: свой синт-трек живёт
        # мост ожидания генерации (кавер — PR-4, песня — PR-7) держит звук до результата (BridgeHold, PR-8)
        result, hold = play_bridged(self, program, staged, (model, once), held, seconds)
        if result.get("ok"):
            self._started(row, model, live)
            if bridge:  # мост звучит — кавер в фоне встанет вместо него кроссфейдом
                self._cover.start(route, model, hold, seconds)
        return tool_result(result, what)

    def _started(self, row: Mapping[str, Any], model: Any, live: Optional[Tuple[str, Any]] = None) -> None:
        """Заказ зазвучал: пьеса — в память свежести, модель трека — в каталог моделей (I24); свой синт-трек
        (``live`` — ``track_id`` и модель) — живой: вариации по фразам по кругу формы (#6949)."""
        if live is not None:
            self.live.start(live[0], live[1], self.editor)
        else:
            self.live.stop()
        if row:
            self._pieces.memory.remember(row)
        if model is not None and self._tracks_dir:
            self._write_model(model)

    def _stage_piece(self, text: str, heard_text: Optional[str]) -> Dict[str, Any]:
        """Пьеса по названию с инструментом реплики — собрана, не запущена (мост/фолбэк кавера и сам синтез).
        Просили сочинить песню (:func:`song_asked`), а пьеса собралась по словам темы — она не названа (#4015)."""
        lead = lead_for(heard_text, text)
        staged = self._stage_classic(text, lead, asks_more(heard_text))
        staged.update(lead_data(lead))
        played = staged.get("played") or {}
        if played.get("named") and song_asked(heard_text or text):
            staged["played"] = {**played, "named": False}
        return staged

    def _stage(self, route: Route, piece: Optional[Dict[str, Any]], text: str, mood: Optional[str],
               heard_text: Optional[str], find: Optional[ThemeFinder] = None) -> Dict[str, Any]:
        """Собрать синтез пути (пьеса ``piece`` или трек стиля ``route.style``) с фразой пути кода; ``find`` — поиск
        темы моста ожидания генерации (без LLM, :func:`bridge_find`)."""
        if piece is None:
            lead = lead_for(heard_text, text)
            staged = self._stage_club(text, mood, lead, route.style, find)
            staged.update(lead_data(lead))
        else:
            staged = piece
        note = route_note(route)
        if note:  # играет своё, а просили генерацию: фраза кода говорит об этом (ADR-0158 G3)
            staged["source_note"] = note
        return staged

    def _off_synth(self, route: Route, what: str, ask: SourceAsk, args: Tuple[Any, ...],
                   held: bool = False, seconds: Optional[float] = None) -> MCPToolResult:
        """Путь не синтез: песня голосом робота (PR-7), трек кэша (есть шов проигрывания; ``held`` — мост ожидания
        песни) или честный отказ с фразой кода — без тихой подмены. ``seconds`` — сколько звучать треку кэша; песня и
        инструментал берут срок из слов заказа ``args``."""
        if self._instrumental is not None and self._instrumental.handles(route):
            return self._instrumental.start(route, ask, args, self.order, tool_result)
        if self._song_order.handles(route):
            return self._song_order.start(ask, args, self.order, tool_result)
        if route.kind == CACHE and route.track is not None and self._play_cached is not None:
            return play_cache(self._play_cached, route, what, hold_start(self) if held else None, seconds)
        # путь live:* (#4079: петь вживую назвали словами) — тоже сюда: поёт сам робот (perform диалога v2, форма хода
        # закрывает этот тул), агенту без формы пения (чат, v1) — фраза кода ``decline_text``, не генерация
        return tool_result({"ok": False, "reason": SOURCE_DECLINED, "route": route.id,
                            "message": decline_text(route)}, what)

    def _write_model(self, model: Any) -> None:
        try:
            self._log().info(f"🎼 [classic] модель трека: {write_track_file(self._tracks_dir, model)}")
        except OSError as exc:
            self._log().warning(f"⚠️ [classic] модель трека не записана: {type(exc).__name__}: {exc}")

    def _stage_club(self, text: str, mood: Optional[str], lead: Optional[LeadChoice] = None,
                    style: str = kn.DEFAULT_STYLE, find: Optional[ThemeFinder] = None) -> Dict[str, Any]:
        """Трек плана с энергией настроения: ``compose`` → ``render`` (дека A) — собран, но не запущен; ``lead`` —
        синт инструмента заказа; ``style`` — стиль синтеза, который выбрал путь (ADR-0158)."""
        theme = club_theme(text)
        find = single_track_find(self._dj, theme, mood, find)
        seed = self._seed()  # до профиля: сид выбирает и мелодии широкого пула (#6884 Б5)
        profile = (self._dj.theme_profile(theme, style, find, pool_seed=seed)
                   if style in kn.STYLES and style != kn.DEFAULT_STYLE
                   else self._dj.theme_profile(theme, find=find, pool_seed=seed))
        label = track_label(profile)  # тема без находок — не название трека
        plan = seeded_plan(profile, seed, set_id=f"req{seed % 100000:05d}")
        energy = kn.MOOD_ENERGY.get(mood or "", kn.ENERGY_WAVE[0])
        track_no = kn.ENERGY_WAVE.index(energy) + 1
        try:
            recipe = LiveRecipe(plan, track_no, self._melodies(profile.hook_ids), self._dj.plan_materials(plan),
                                lead and lead.synth, "A", label)
            model = recipe.model()
            program = render(model, "A")
        except Exception as exc:  # noqa: BLE001 — отказ громкий (I25), звука нет
            return self._owner.reject(f"{plan.set_id}:{track_no:02d}:A", "compose_error",
                                      f"{type(exc).__name__}: {exc}")
        self.editor.recipes.remember(program.track_id, recipe.built(model, program.code))  # «потяжелее» — правка (#4029)
        title = synth_title(label, plan.bpm)
        return {"program": program, "once": False, "bridge_model": model, "title": title,
                "source": SOURCE_SYNTH, "style": plan.style, "bpm": plan.bpm, "energy": energy,
                "theme_source": profile.source}

    def _log(self) -> Any:
        return self.node.get_logger() if self.node is not None else _LOG

    def _request_slots(self, text: str, work: str, command: Any,
                       lead: Optional[LeadChoice]) -> Tuple[RequestSlots, Optional[LeadChoice]]:
        """Слоты заказа (#3609): непонятые слова — LLM по схеме, проверка каталогом; ``(слоты, лид инструмента от LLM —
        если реплика хода инструмент не назвала)``. Инструмент реплики хода («на органе») — слот грамматики."""
        if lead is not None:
            command = replace(command, instrument=command.instrument or lead.asked)
        slots = self._slots.parse(text, work, command) if self._slots else RequestSlots(work, work=work)
        return slots, (None if lead or not slots.instrument else lead_choice(slots.instrument))

    def _stage_classic(self, text: str, lead: Optional[LeadChoice] = None, more: bool = False) -> Dict[str, Any]:
        """Мелодия по названию: песня v2 (одна пьеса, один проход формы) — собрана, не запущена.

        Название берёт грамматика заказа по имени («поставь калинку» → «калинку»); не разобрала — слова целиком.
        Тональность («ре минор») — слот, не слова поиска (:func:`works.key_slot`); слова движка («на синтезаторе») —
        путь, не слова названия (:func:`title_without_engine`, #3609). Кандидаты — ``engine.piece``;
        ``not_found`` — только когда кандидатов нет вовсе (ADR-0157 R5). ``more`` («продолжай играть Вагнера», #3599) —
        только то, чего недавно не играло; всё сыграно — ``no_more`` с фразой кода, не повтор и не подмена.
        """
        from rob_box_voice.core.media_command_grammar import MediaIntent, parse_media_command

        command = parse_media_command(text)
        query = command.name if command.intent is MediaIntent.PLAY_NAMED else text
        work, key = key_slot(title_without_engine(query))  # «на синтезаторе» — путь, не слово названия (#3609)
        slots, slot_lead = self._request_slots(text, work, command, lead)
        if slots.doubt:  # непонятых слов больше понятых, на слух не нашлось (#4016): не играть по обрывку «хилл»
            return _doubt_refusal(slots.doubt)
        readings = order_readings(self._slots, slots, (text, work, command), more)
        try:
            slots, chosen = first_played(self._pieces, readings, self._log(), key=key, seed=self._seed(),
                                         lead=lead or slot_lead, fresh=more)
        except Exception as exc:  # noqa: BLE001 — отказ громкий (I25), звука нет
            return self._owner.reject(f"classic:{slots.query}", "compose_error", f"{type(exc).__name__}: {exc}")
        return classic_outcome(self._owner, slots.query, chosen, slot_lead, slots.by_sound,
                               named=work if slots.work_confirmed else "", missing=missing_title(slots))


def order_readings(parser: Optional[RequestSlotParser], slots: RequestSlots, order: Tuple[str, str, Any],
                   more: bool) -> Iterable[RequestSlots]:
    """Прочтения заказа ``order`` (``text, work, command``) по очереди: разбор ``slots`` и, если ноты названного не
    соберутся, следующие (:meth:`RequestSlotParser.readings`). «Ещё» (``more``) названия не меняет."""
    return (slots,) if parser is None or more else parser.readings(slots, *order)


def first_played(pieces: PieceChain, readings: Iterable[RequestSlots], log: Any, *, key: str,
                 **order: Any) -> Tuple[RequestSlots, Tuple[Any, Dict[str, Any], List[str], int]]:
    """Первое прочтение заказа, чья пьеса собралась, и выбор ``PieceChain.play`` (#3609: «щедрик» на 3/4 синту не по
    силам, «Carol of the Bells» — та же песня). Замена вместо подтверждённого названия («леонтович щедрик» → другая
    пьеса Леонтовича) — ещё не ответ: играет, только если следующие прочтения не собрались. Не собралось ничего — исход
    первого."""
    first: Any = None
    for slots in readings:
        chosen = pieces.play(slots.query, key, confirmed=slots.work_confirmed, **order)
        pick, played, reasons, count = chosen
        log.info(f"🎼 [classic] «{slots.query}» тональность={key or '—'}: кандидатов {count}, недавние "
                 f"{pieces.memory.recent()} → {_piece_line(pick, played)}; отказы: {'; '.join(reasons) or '—'}")
        if pick is not None and not (slots.work_confirmed and played.get("replacement_for")):
            return slots, chosen
        if first is None or (pick is not None and first[1][0] is None):
            first = slots, chosen
    return first


def warm_order(pieces: PieceChain, slots: Optional[RequestSlotParser]) -> None:
    """Прогрев заказа пьесы (в фоне, ``RequestMusicTool.warm``): цепочка пьес (#3577), затем указатель звучаний разбора
    на слух (#4016). Упал — заказ построит указатель сам, нода не падает."""
    pieces.warm()
    try:
        if slots is not None:
            slots.warm()
    except Exception as exc:  # noqa: BLE001 — прогрев не держит ноду
        _LOG.warning(f"⚠️ [request-slots] прогрев указателя звучаний упал: {type(exc).__name__}: {exc}")


def code_call(tool: RequestMusicTool, intent: str, text: str, mood: Optional[str],
              min_seconds: Optional[float]) -> Optional[MCPToolResult]:
    """Вызовы кода — ``intent``, которых нет в схеме тула для модели: подложка выступления (:mod:`.backing_deck`,
    ADR-0150 PR-7c) и вопрос «знаешь такую пьесу?» (:mod:`.known_piece`, #3609) — он ничего не играет. ``None`` —
    обычный заказ."""
    if intent == BACKING_INTENT:
        return tool_result(backing_order(tool.backing, mood, min_seconds), "бит не заиграл")
    if intent == KNOWN_INTENT and tool.choir is not None and tool.choir.knows(text):
        return MCPToolResult(success=True, data={"ok": True, "known": True})  # песню уже пели: :mod:`.own_song`
    if intent == KNOWN_INTENT:
        return MCPToolResult(success=True, data=known_answer(tool._slots, tool._pieces, text))  # noqa: SLF001
    return None


def early_answer(tool: RequestMusicTool, set_id: Optional[str], intent: str, text: str, heard_text: Optional[str],
                 turn_id: Optional[str], chat: Optional[str] = None,
                 recited: Optional[str] = None) -> Optional[MCPToolResult]:
    """Заказ, который до выбора пути не доходит: в этом ходе уже запущен сет ``set_id``, просили битбокс (#5542) или
    хор — «спой хором X», «сочини и спой хором» (#5542), «сыграй X и спой» (#4014), песню, которую он уже пел, — «спой
    весну» (:mod:`.own_song`). Хора нет (``tool.choir``) — путь прежний, с честным отказом. «Сыграй вживую» под сетом
    меняет, чем он играет, а не ставит вместо него трек (#6949)."""
    if set_id is not None:
        return tool_result({"ok": False, "reason": SET_PLAYING, "set_id": set_id,
                            "detail": "сет запущен в этом ходе и играет — заказ его не заменяет"},
                           "музыка не заменена")
    if tool.beatbox is not None and beatbox_asked(text):
        return tool.beatbox.start(tool, text, turn_id, chat=chat)
    turned = tool.render.instead_of_order(heard_text or text)
    if turned is not None:
        return MCPToolResult(success=True, data=turned)
    if tool.choir is None:
        return None
    asked = choir_words(intent, text, heard_text)
    if asked is not None:
        return tool.choir.start(tool, *asked, turn_id, chat=chat, recited=recited or "")
    return tool.choir.sing_own(heard_text or text, chat)


def classic_outcome(owner: Any, work: str, chosen: Tuple[Any, Dict[str, Any], List[str], int],
                    slot_lead: Optional[LeadChoice], heard: bool = False, named: str = "",
                    missing: str = "") -> Dict[str, Any]:
    """Исход заказа пьесы по выбору ``PieceChain.play`` (``chosen`` — ``(pick, played, reasons, count)``): собранная
    пьеса или отказ с фразой кода (вынесено из ``RequestMusicTool._stage_classic``: бюджет класса, ADR-0145).
    ``heard`` — название узнано на слух (``RequestSlots.by_sound``): пьесу назвал человек (``played["named"]``), хотя
    каталог её не подтвердил («спой раннинг ап дэд хилл» — чужая песня по названию, #4015). ``named`` — слова человека,
    когда каталог название подтвердил: ни одни ноты не собрались — голос так и скажет (:data:`UNBUILT_TEXT`).
    ``missing`` — названной пьесы в каталоге нет, а автор есть (:func:`.request_slots.missing_title`)."""
    pick, played, reasons, count = chosen
    if pick is None and played.get("repeats"):  # просили «ещё», а всё подходящее уже играло
        from rob_box_dialog_host.media_phrases import no_more_text
        return {"ok": False, "found": True, "reason": NO_MORE, "query": work,
                "message": no_more_text(work, played["repeats"][0])}
    if pick is None and played.get(COMPOSER_MISSING):  # композитор назван, его пьес нет: фраза кода (#3604)
        from rob_box_dialog_host.media_phrases import composer_missing_text
        return {"ok": False, "found": False, "reason": NOT_FOUND, "detail": "; ".join(reasons), "query": work,
                "composer_missing": True,
                "message": composer_missing_text(str(played.get("composer") or ""))}
    if pick is None and not count:
        return {"ok": False, "found": False, "reason": NOT_FOUND, "detail": "; ".join(reasons), "query": work}
    if pick is None:
        refused = owner.reject(f"classic:{work}", "compose_error", "; ".join(reasons))
        return {**refused, "message": UNBUILT_TEXT.format(title=named)} if named else refused
    return {"program": pick.program, "once": True, "found": True, "title": pick.title, "melody_id": pick.melody_id,
            "bpm": pick.bpm, "key": pick.key, "played": {**played, "named": bool(played.get("named")) or heard,
                                                         "replacement_for": instead_of(played, missing)},
            "history": dict(pick.history), "track": pick.track, "work": pick.work, **lead_data(slot_lead)}


def instead_of(played: Mapping[str, Any], missing: str) -> Optional[str]:
    """Вместо чего играет пьеса (``played["replacement_for"]``): названное не нашла цепочка пьес или его нет в
    каталоге (``missing``), и слов названия в этой пьесе тоже нет."""
    return played.get("replacement_for") or ("" if played.get("named") else missing) or None


def _doubt_refusal(heard: str) -> Dict[str, Any]:
    """Отказ заказа пьесы, когда непонятно, что названо (#4016, ``RequestSlots.doubt``): ``not_found`` со словами, как
    услышаны, и фразой кода «не уверен, что это за песня — «…»?» (её скажет голос, :func:`tool_result`)."""
    return {"ok": False, "found": False, "reason": NOT_FOUND, "query": heard, DOUBT: heard,
            "message": doubt_text(heard)}


def song_asked(said: str) -> bool:
    """Человек просил сочинить или спеть песню (про что-то, «что-нибудь», «народную»), а не назвал пьесу (#4015 ревью):
    грамматика узнала в его словах ``GENERATE``. «Спой о море» — песня о море, а не «Baby One More Time» по слову
    «море»; «спой валькирии» — не ``GENERATE`` (название решают слова названия, ``piece.named_pick``)."""
    from rob_box_voice.core.media_command_grammar import MediaIntent, parse_media_command

    return parse_media_command(said or "").intent is MediaIntent.GENERATE


def _asked_back(piece: Optional[Mapping[str, Any]]) -> bool:
    """Заказ пьесы кончился переспросом (:func:`_doubt_refusal`): ни мост, ни песня, ни кавер по обрывку не нужны."""
    return bool(piece and piece.get(DOUBT))


class GenerateMusicTool(MCPTool):
    """«Сгенерируй …» (ADR-0158 §3.3, PR-3): узкий тул-просьба. Становится слотами ``asked_generated`` (+ петь /
    своим голосом по ``kind``, жанр по ``style``) и идёт тем же путём, что ``request_music``: денег, лимита или
    исполнителя генерации нет — кандидатов генерации нет, играет своё или сочинённое раньше, либо честный отказ."""

    event_source = "/voice/music/event"

    def __init__(self, node: Any, request: RequestMusicTool) -> None:
        super().__init__(node)
        self._request = request

    @property
    def name(self) -> str:
        return "generate_music"

    @property
    def description(self) -> str:
        return ("Просьба сгенерировать музыку (Suno): kind=instrumental — без слов, song — песня, robot_song — песня "
                "голосом робота; style — жанр, если назван. Это просьба, а не приказ: что играть (новую генерацию, "
                "сочинённое раньше или своё) и что сказать — решает робот сам по словам человека; ok=false — "
                "честный отказ, его фразу робот скажет сам. Песня про X — kind=robot_song, "
                "theme=слова человека (не music_library); слов песни не сочиняй и не читай через speak_text.")

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(name="kind", type="string", description="instrumental, song или robot_song",
                             enum=list(GEN_KINDS)),
            MCPToolParameter(name="style", type="string", description="Жанр, если человек его назвал",
                             required=False, enum=list(GEN_STYLE_CHOICES)),
            MCPToolParameter(name="theme", type="string", description="Тема словами человека", required=False),
        ]

    @property
    def slice(self) -> str:
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.FAST

    @property
    def destructive(self) -> bool:
        return False

    @property
    def starts_music(self) -> bool:
        return True

    def execute(self, kind: str = "instrumental", style: str = "", theme: str = "", turn_id: Optional[str] = None,
                heard_text: Optional[str] = None) -> MCPToolResult:
        """Слоты просьбы: слова реплики хода + то, что эта просьба — генерация (``kind``, ``style`` — из перечней)."""
        if kind not in GEN_KINDS or (style or "") not in GEN_STYLE_CHOICES:
            allowed = f"есть {list(GEN_KINDS)} и {list(GEN_STYLE_CHOICES)}"
            return MCPToolResult(success=False, error=f"kind={kind!r}/style={style!r}: {allowed}")
        heard = source_ask(heard_text or theme or "")
        # тул «сгенерируй» сам просит иной путь, чем «играй сам»: движок здесь — названный по имени («Ренардо») или
        # словом движка («на синтезаторе» = «на Ренардо», решение Шифу 27.10, #4090 D: синт играет бесплатно, без
        # KIE), а «вживую» (слово по смыслу) в генерации и песне — не просьба к синтезу (#4070)
        ask = replace(heard, generated=True, vocal=heard.vocal or kind != "instrumental",
                      robot_voice=heard.robot_voice or kind == "robot_song", genre=heard.genre or style or "",
                      engine=ask_engine(heard_text or theme or "", by_meaning=False))
        return self._request.breaks.told(self._request.order(
            "track", theme or heard_text or "", turn_id=turn_id, heard_text=heard_text, ask=ask))


class EditMusicTool(MCPTool):
    """«Сделай бит потяжелее», «ускорь», «убери бас», «верни всё» (#4029, #6949): правка ИГРАЮЩЕЙ музыки, а не заказ
    новой. Виды правки решает код по словам реплики хода (``knowledge.TRACK_EDITS``), слот ``change`` — только когда
    слова их не называют; свой синт-трек, трек синтез-сета (#6949) и бит выступления меняются на ближайшем такте
    (``engine.track_edit``); готовой записи, пьесе и сету из записей крутят бас и тон (:mod:`record_eq`), остальное —
    честный отказ кодом с предложением. «Дальше вживую», «верни готовые», «чередуй» — чем играть дальше
    (:mod:`render_mode`), «следующий трек» — уйти на него сейчас (:mod:`next_track`). Фраза исхода — ``message``
    результата."""

    event_source = "inproc:player_owner"

    def __init__(self, node: Any, request: RequestMusicTool) -> None:
        super().__init__(node)
        self._request = request

    @property
    def name(self) -> str:
        return "edit_music"

    @property
    def description(self) -> str:
        return ("Поменять ИГРАЮЩУЮ музыку на ходу, не заказывая новую: быстрее/медленнее, тяжелее (металличнее), "
                "мрачнее, светлее, мягче, больше или меньше баса; убрать, оставить одни или вернуть слой — бас, "
                "барабаны, бочку, хэты, мелодию, аккорды; развить тему, «играй дальше в том же духе». Свой бит и бит "
                "выступления меняются на ближайшем такте, выступление не прерывается; у готовой записи и пьесы "
                "меняются бас и тон, а темп и инструменты — нет: тул честно скажет. Здесь же — чем играть дальше: "
                "«дальше вживую», «верни готовые», «чередуй живые и готовые»; и следующий трек сета, когда просят "
                "переключить: change=next_track. Что сказать, вернёт тул.")

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(name="change", type="string", required=False, enum=[*kn.TRACK_EDITS, kn.NEXT_TRACK],
                             description="Что поменять, если человек сказал это не прямыми словами; "
                                         "next_track — следующий трек сета"),
        ]

    @property
    def slice(self) -> str:
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.FAST

    @property
    def destructive(self) -> bool:
        return False

    def execute(self, change: Optional[str] = None, turn_id: Optional[str] = None,
                heard_text: Optional[str] = None) -> MCPToolResult:
        """``heard_text`` — скрытый аргумент хода (``llm_adapter.TURN_CONTEXT_ARGS``): виды правки — из него."""
        slot = (change,) if change in kn.TRACK_EDITS else ()
        if next_asked(self._request, change, heard_text):
            data = next_track(self._request._dj)  # noqa: SLF001 — тул сета: он у заказа музыки один
        else:
            data = edit_or_switch(self._request, slot, heard_text)
        if data.get("ok"):
            return MCPToolResult(success=True, data=data)
        return MCPToolResult(success=False, data=data, error=str(data.get("message") or "музыка не изменилась"))


class SynthFallback(NamedTuple):
    """Синтез-сет запасом (В13): стиль, окно и фраза кода, почему не кэш и не генерация («» — молчать)."""

    style: str
    window: Optional[str]
    note: str = ""


def noted(result: Dict[str, Any], note: str) -> Dict[str, Any]:
    """Фраза пути перед фразой запуска (``media_phrases.launch_text``), если сет заиграл."""
    return {**result, "source_note": note} if note and result.get("ok") else result


def synth_instead(plan: Any, key: str, window: Optional[str], free: bool) -> Optional[SynthFallback]:
    """Синтез-сет вместо сета из кэша: ни у одного трека нет пути кэша/генерации — запас первым стилем, который синтез
    играет, с фразой почему (В13); такого нет — ``None`` (отказ сета). Смена настроения (``free``, #4173: без платной
    генерации): кэш стиля закрывает весь остаток — сет из кэша (``None``), иначе сет синтезом в самом стиле
    настроения (``key`` — ключ ``STYLES``: синт его играет) на весь остаток, молча (почему не генерация — не
    новость)."""
    from .gen.gen_session import synth_set_note

    if free:
        return None if plan.routes and len(plan.played()) == len(plan.routes) else SynthFallback(key, window)
    fallback = plan.synth_style()
    if fallback is None or plan.played():
        return None
    return SynthFallback(fallback, window if fallback == key else None, synth_set_note(plan.gen_reason(), fallback))


def records_plan(dj: DjSetTool, order: SetOrder, tracks: int, named: bool) -> Any:
    """Чем закрыть ``tracks`` треков заказа готовым — кэш, генерация или ничем (``GenSetMaker.plan``); ``named`` — число
    треков точное. У сета в образе диджея каверы — только по его словам, стили треков — его; ``order.free`` — без
    платной генерации (смена настроения сета, #4173: путь трека — только кэш)."""
    makers, look = dj.gen_sets, order.look
    genre, styles = order_styles(look, order.genre, order.styles or ())
    topic = order.theme if look is None else look.topic
    log = dj.node.get_logger() if dj.node is not None else _LOG
    covers = (theme_covers(dj, topic, dj._seed(), log,  # noqa: SLF001 — В14/В16: каверы произведений темы
                           library_records(dj.library)) if topic and makers.cover_ready() else [])
    return makers.plan(order.theme, genre, order.heard_text, tracks, named=named, styles=styles,
                       minutes=order.minutes, covers=covers, gen_failed=kn.SET_VIBE_NO_GEN if order.free else "",
                       theme_named=order.theme_named, engine=order.engine, sound=asked_sound(look))


def records_for(dj: DjSetTool, order: SetOrder, tracks: int) -> Any:
    """Записи на ``tracks`` следующих треков сета, который играл вживую («верни готовые», #6949): тема и стили — его
    заказа, длина уже решена. Ни кэша, ни генерации — ``None``."""
    from .gen.gen_session import slot_genres

    if dj.gen_sets is None:
        return None
    genre, hints = order_styles(order.look, order.genre, order.styles or ())
    styles, _unknown = slot_genres(order.heard_text, hints, genre)
    rest = replace(order, style=AUTO_STYLE, window=None, heard_text=None, styles=styles, minutes=None, mode="")
    plan = records_plan(dj, rest, tracks, True)
    return plan if plan.played() else None


def generated_set(dj: DjSetTool, order: SetOrder,
                  length: Tuple[int, str]) -> Tuple[Optional[Dict[str, Any]], SynthFallback]:
    """Сет из кэша и генерации (ADR-0158 PR-8, решение Шифу 14.10 — любой сет: тема, стиль, auto) →
    ``(результат, …)``; ни у одного трека нет пути кэша/генерации — ``(None, запас)``: синтез-сет первым стилем,
    который синтез играет, с фразой почему; исполнителя нет — ``(None, запас)`` стилем сета без фразы, как раньше.
    Синтез стили сета не играет (джаз, рок без денег и кэша) — отказ с фразой кода, идущий сет не снят.
    ``length`` — ``(длина, откуда)``. Сет вперемешку заказывает записи только на половину треков."""
    theme, look = order.theme, order.look
    makers = dj.gen_sets
    if makers is None:
        return None, SynthFallback(order.style, order.window)
    plan = records_plan(dj, order, length[0], length[1] == "названо")
    instead = synth_instead(plan, order.style, order.window, order.free)  # окно — у стиля сета, не у стиля запаса
    if instead is not None:
        return None, instead
    seed = dj._seed()  # noqa: SLF001 — тот же сид, что у сета синтезом
    set_id = f"gen{seed % 100000:05d}"
    lines = dj._transition_lines(order.persona,  # noqa: SLF001 — реплика на каждом переходе, как у сета синтезом
                                 dj.node.get_logger() if dj.node is not None else _LOG)
    result = makers.start(plan, dj._owner, theme=theme, persona=order.persona, set_id=set_id,  # noqa: SLF001
                          bridge=bridge_source(dj, theme, set_id, seed, look), speak=dj._speak,  # noqa: SLF001
                          replace_set=dj._drop_session, lines=lines, look=look,  # noqa: SLF001
                          records=(len(plan.played()) + 1) // 2 if order.mode == MIX else None)
    session, records = result.pop("session", None), result.pop("records", None)
    if session is not None:
        dj.adopt(session, theme, order.persona, lines, look)
        dj.render.begin(order, session, READY, records)
    return {**result, "seed": seed}, SynthFallback(order.style, order.window)


def bridge_find(dj: Any, gen_failed: str) -> Optional[ThemeFinder]:
    """Мост ожидания генерации (``gen_failed == "pending"``: песня пишется) — поиск темы без LLM (``quick_find``):
    мост не задерживает ответ тула; иначе — обычный поиск со связями."""
    return getattr(dj, "quick_find", None) if gen_failed == "pending" else None


def play_bridged(req: RequestMusicTool, program: Any, staged: Dict[str, Any], played: Tuple[Any, bool],
                 held: bool, seconds: Optional[float] = None) -> Tuple[Dict[str, Any], Any]:
    """Запуск собранного заказа: ``(результат, мост ожидания | None)``; идущий сет уступает ему деку. Мост ожидания
    генерации (``held``) — сет из двух треков ``BridgeHold``: мост держит звук до результата/провала, результат
    входит кроссфейдом (ADR-0158 PR-8).
    Человек назвал срок (``seconds``, #3609) — трек звучит столько и кончается, и пьеса, и трек стиля; мосту конец —
    то, чего он ждёт."""
    req._dj.give_way("request_music")  # noqa: SLF001 — деку снимаем только под собранный заказ
    facts, bridge_model = track_facts(staged), staged.pop("bridge_model", None) or played[0]
    if not held or bridge_model is None:
        length = play_length(program, played[1], req.breaks.length(played[1], seconds), req._log())  # noqa: SLF001
        return confirmed({**req._owner.play(program, dj=facts, **length), **staged}, req._confirm), None  # noqa: SLF001
    result = confirmed({**hold_start(req)(bridge_model, program, facts), **staged}, req._confirm)  # noqa: SLF001
    if not result.get("ok"):
        req.hold = None
    return result, req.hold


def hold_start(req: RequestMusicTool) -> Callable[[Any, Any, Mapping[str, Any]], Dict[str, Any]]:
    """Запуск моста ожидания генерации (``BridgeHold``, одна реализация для синтеза-моста, кавера и трека кэша под
    песню): ``(модель моста, программа, факты) -> результат play``; мост — ``req.hold`` (песня/кавер входят вместо
    него кроссфейдом)."""
    from .gen.gen_session import BridgeHold

    def start(model: Any, program: Any, facts: Mapping[str, Any]) -> Dict[str, Any]:
        req.hold = BridgeHold(req._owner, model, program, req.gen_library, facts=dict(facts),  # noqa: SLF001
                              logger=req._log())  # noqa: SLF001
        return req.hold.start()

    return start


def play_cache(play: Callable[..., MCPToolResult], route: Route, what: str,
               hold: Optional[Callable[..., Dict[str, Any]]] = None,
               seconds: Optional[float] = None) -> MCPToolResult:
    """Трек кэша — ``play_library_track`` на деке владельца (ADR-0158 PR-2): сет уступает деку и трек ставит он
    сам, ``ok`` — только по ``started`` запуска; ``track_id`` результата — id запуска на деке. ``hold``
    (:func:`hold_start`) — трек кэша мостом ожидания песни: петля с кроссфейдом, пока песня пишется, а не один
    проход и тишина. ``seconds`` — срок человека: у моста его нет, срок отзвучит то, что он ждёт."""
    track = route.track
    result = play(track.id, hold=hold) if hold is not None else play(track.id, **record_time(seconds))
    data = dict(result.data or {})
    if not result.success:
        return tool_result({"ok": False, "reason": "cache_play_failed", "route": route.id,
                            "detail": result.error or data.get("reason")}, what)
    return tool_result({**data, "ok": True, "source": CACHE, "route": route.id,
                        "title": track.title, "source_message": cache_text(route)}, what)


def is_bridge(route: Route, cover: Any) -> bool:
    """Путь — кавер пьесы, и исполнитель кавера есть: синтез пьесы играет мостом (ADR-0158 PR-4)."""
    return route.kind == GENERATE and gen_kind(route.id) == "cover" and route.work is not None and cover is not None


def live_candidate(program: Any, staged: Mapping[str, Any], piece: Any, held: bool) -> Optional[Tuple[str, Any]]:
    """Свой синт-трек заказа для живых смен (#6949): ``track_id`` программы и модель трека (``bridge_model`` сборки
    трека стиля); пьеса (``piece``), мост ожидания генерации (``held``) и кэш — без смен."""
    model = staged.get("bridge_model")
    return (program.track_id, model) if piece is None and not held and model is not None else None


def unstage(staged: Dict[str, Any]) -> Tuple[Any, bool, Dict[str, Any], Any]:
    """Снять с собранного заказа ``(программа, once, строка истории, модель трека)``; у пьесы — фраза кода о ней
    из результата (ADR-0157 R6), её же скажет голос: ход диалога читает ``source_message``
    (``rob_box_dialog.knowledge.OUTCOME_OWNER_TEXT``), без неё — общее «Включаю музыку.»."""
    program, once, row = staged.pop("program"), staged.pop("once"), staged.pop("history", {})
    model = staged.pop("track", None)
    if "played" in staged:
        from rob_box_dialog_host.media_phrases import launch_text
        staged["message"] = staged["source_message"] = launch_text("", staged)
    return program, once, row, model


def _piece_line(pick: Optional[ClassicPick], played: Mapping[str, Any]) -> str:
    """Хвост строки лога ``[classic]``: что играет (источник, запись, название, замена) или «нет»."""
    if pick is None:
        return "нет"
    return f"{played['source']} {pick.melody_id} «{pick.title}» замена={played['replacement_for']}"


__all__ = ["AUTO_STYLE", "CLASSIC_GENRES", "NOT_A_SET_REQUEST", "NOT_FOUND", "NO_MORE", "SET_PLAYING", "STYLE_CHOICES", "Confirm",
           "DjSetTool", "MelodyLookup", "RequestMusicTool", "ThemeFinder", "club_theme", "confirmed", "lead_data",
           "lead_for", "library_melodies", "library_records", "music_busy", "not_found", "set_refusal", "set_style",
           "theme_finder", "theme_links", "tool_result", "word_hooks", "GEN_KINDS", "GEN_STYLE_CHOICES",
           "GenerateMusicTool", "SOURCE_DECLINED", "hold_start", "play_cache"]
