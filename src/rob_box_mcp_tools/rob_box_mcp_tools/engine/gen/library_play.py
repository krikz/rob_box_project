"""Трек кэша на деке движка (ADR-0158 §2.4, PR-2; тулом перестал быть в PR-9).

Одна функция — :func:`play_library_track`: её зовут тул ``music_library(action=play)`` и внутренние исполнители
(кавер PR-4, песня PR-7, сет PR-8, путь PR-3). Внутренний вызов — функция, а не тул по реестру; тул ``music_library`` нужен только просьбе человека.

Звук — через владельца плеера (``PlayerOwner``), как синтез: ``AudioTrack`` (wav частоты сервера,
``engine.gen.audio``) → ``render_audio`` → ``play(once=True)``; ``ok`` — только по ``started`` этого запуска.
Идущий сет уступает деку до запуска (одна дека — одна музыка) и возвращается, когда трек доиграл
(``engine.set_break``). Фразу запуска и отказа строит код (ADR-0148).

Мост ожидания песни (``hold``, хвост ADR-0158 PR-8): трек кэша играет не один проход, а петлёй с кроссфейдом
(``render_audio(xfade_s=GEN_XFADE_S, once=False)``) через ``BridgeHold`` — песня пишется дольше трека, а тишины
нет; готовая песня входит кроссфейдом на конце прохода (та же реализация, что у кавера и синтеза-моста).
"""

from __future__ import annotations

import subprocess
import time
from typing import Any, Callable, Dict, Mapping, Optional

from ...base import MCPToolResult
from .audio import LOOP_KIND, AudioUnavailable, audio_track, pass_seconds, play_seconds, repeated
from .beatbox import KIND as BEATBOX_KIND
from .choir import KIND as CHOIR_KIND
from .choir_levels import choir_levels, repeated_levels
from .choir_lips import kept_vowels

#: Запуск трека кэша мостом ожидания: ``(AudioTrack, Program петли, факты снимка) -> результат play``.
HoldStart = Callable[[Any, Any, Mapping[str, Any]], Dict[str, Any]]


def description_facts(info: Mapping[str, Any]) -> Dict[str, str]:
    """Факты описания трека кэша для снимка плеера (``rob_box_music.track_brief``, #4060): название, стиль и у кавера
    его оригинал (``work_id``); чего в записи нет — ключа нет."""
    facts = {"name": str(info.get("title") or ""), "style": str(info.get("style_key") or ""),
             "cover": str(info.get("work_id") or "") if info.get("kind") == "cover" else ""}
    return {k: v for k, v in facts.items() if v}


def content_fact(info: Mapping[str, Any]) -> Dict[str, str]:
    """Что за запись - для события ``started`` (``player_owner.content_field``): песня, хор и номер битбокса (в записи
    звучит голос) или кавер названной пьесы. Инструментал и петля битбокса - фон, ключа нет; у записей без ``kind`` вид
    - по ``is_instrumental``, как у кандидатов пути (``source_route.cache_track``)."""
    from rob_box_dialog.knowledge import MUSIC_PIECE, MUSIC_SONG

    kind = info.get("kind") or ("instrumental" if info.get("is_instrumental") else "song")
    if kind in ("instrumental", LOOP_KIND):
        return {}
    return {"content": MUSIC_PIECE if kind == "cover" else MUSIC_SONG}


def mouth(info: Mapping[str, Any], track: Any) -> Dict[str, str]:
    """Чем рот робота движется с записью, где поёт или стучит голос: громкость и, если записаны, гласные. Другой
    записи — ничего."""
    levels = choir_levels(track.path) if info.get("kind") in (CHOIR_KIND, BEATBOX_KIND) else ""
    if not levels:
        return {}
    rows = {"choir_levels": levels, "choir_vowels": kept_vowels(str(info["path"]))}
    return {name: repeated_levels(row, track.passes, pass_seconds(track)) for name, row in rows.items()}


def play_library_track(node: Any, library: Any, track_id: str, clock: Callable[[], float] = time.time,
                       run: Callable[..., Any] = subprocess.run, hold: Optional[HoldStart] = None,
                       seconds: Optional[float] = None) -> MCPToolResult:
    """Сыграть трек ``track_id`` кэша на деке владельца. ``node`` даёт ``_player_owner``, ``_dj_set_tool``
    (идущий сет уступает деку) и ``_music_confirm`` (ожидание ``started``). ``hold`` — мост ожидания генерации: трек
    петлёй с кроссфейдом запускает он (``engine_tools.hold_start``), а не ``play(once=True)``. ``seconds`` — сколько
    звучать: файл подряд несколько раз."""
    from rob_box_music import knowledge as kn
    from rob_box_music.render.audio import render_audio
    from rob_box_dialog_host.media_phrases import library_play_text

    from ..engine_tools import confirmed

    info = library.get_track_info(track_id)
    if not info.get("success"):
        return MCPToolResult(success=False, error=info.get("error"))
    owner = getattr(node, "_player_owner", None)
    if owner is None:
        return MCPToolResult(success=False, error="музыкальный движок недоступен — трек не заиграл")
    deck_id = f"gen_{track_id[:8]}_{int(clock())}"
    try:
        track = repeated(audio_track(info, deck_id, run=run), seconds)
        program = render_audio(track, "A", xfade_s=kn.GEN_XFADE_S if hold else 0.0, once=hold is None)
    except AudioUnavailable as exc:
        return MCPToolResult(success=False, data={"reason": exc.reason}, error=f"трек не заиграл: {exc.reason}")
    title = str(info.get("title") or "")
    facts = {"enabled": False, "title": title, "source": "generated", "library_id": track_id,
             "bpm": info.get("bpm_nominal") or None, **description_facts(info), **({} if hold else content_fact(info))}
    dj_set = getattr(node, "_dj_set_tool", None)
    if dj_set is not None:
        dj_set.give_way("music_library")
    if hold:
        started = hold(track, program, facts)
    else:
        started = owner.play(program, dj=facts, once=True, **mouth(info, track))
    result = confirmed(started, getattr(node, "_music_confirm", None))
    data = {**result, "library_id": track_id, "title": title, "duration_s": round(play_seconds(track), 1)}
    if not result.get("ok"):
        if dj_set is not None:
            dj_set.breaks.come_back()
        return MCPToolResult(success=False, data=data, error=f"трек не заиграл: {result.get('reason')}")
    library.increment_play_count(track_id)
    return MCPToolResult(success=True, data=data, message=library_play_text(title, play_seconds(track)))


__all__ = ["HoldStart", "play_library_track"]
