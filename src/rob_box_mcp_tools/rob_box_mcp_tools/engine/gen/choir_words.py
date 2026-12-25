"""Слова новой песни хора (#5542): чья модель их пишет и сколько её ждать.

Что спросить у модели и как выбрать лучшую песню — ядро (``rob_box_music.arrange.song_words``). Мелодию к словам
придумывает код, поэтому размер и ударения в них обязательны, не то что у песни голосом робота (:mod:`.song`).
"""

from __future__ import annotations

import asyncio
import logging
import zlib
from typing import Any, Callable, List, Mapping, Optional, Sequence

from rob_box_dialog.words import name_tokens
from rob_box_music.arrange.new_song import SongText
from rob_box_music.arrange.song_words import Ask, AskAll

from .choir import ChoirPiece

_LOG = logging.getLogger(__name__)

#: Песен просят несколько разом: кто не ответил за этот срок, в выборе не участвует.
ASK_DEADLINE_S = 15.0
UNTITLED = "Песня хора"


def harness_ask_all(env: Optional[Mapping[str, str]] = None, log: Callable[[], Any] = lambda: _LOG
                    ) -> Optional[AskAll]:
    """Вопросы модели ``llm_harness`` разом; на какой она не ответила — ``None`` на его месте. Ключа нет — ``None``.
    Слова пишет старшая модель без рассуждения (``writer_model``): быстрая путает ударения в именах."""
    from ..chooser_model import build_provider, run_sync, writer_model

    provider = build_provider("llm_harness", env, timeout_s=ASK_DEADLINE_S)
    if provider is None:
        log().warning("🎶 [choir] слова новых песен писать некому: нет ключа llm_harness")
        return None
    model = writer_model(env)

    async def one(ask: Ask) -> Optional[Mapping[str, Any]]:
        try:
            return await asyncio.wait_for(
                provider.complete_json(ask.system, ask.user, ask.schema, think=False, temperature=ask.temperature,
                                       model=model), ASK_DEADLINE_S)
        except Exception as exc:  # noqa: BLE001 — одна песня из многих не вышла: выберут из остальных
            log().warning(f"⚠️ [choir] модель не ответила: {type(exc).__name__}: {exc}")
            return None

    async def every(asks: Sequence[Ask]) -> List[Optional[Mapping[str, Any]]]:
        return await asyncio.gather(*(one(ask) for ask in asks))

    return lambda asks: run_sync(every(asks))


def song_piece(song: SongText, topic: str = "", seconds: Optional[float] = None,
               under: Optional[ChoirPiece] = None, asked: Sequence[str] = ()) -> ChoirPiece:
    """Заказ хора на новую песню; зерно мелодии — от слов. ``seconds`` — сколько ей звучать, ``under`` — на чью мелодию
    слова, ``asked`` — вся просьба названием («приглашение на праздник под калинку»): по ней песню найдут снова."""
    seed = zlib.crc32("\n".join(song.lines).encode("utf-8"))
    title = song.title or topic.capitalize() or UNTITLED
    names = tuple(dict.fromkeys(name for name in (topic, " ".join(name_tokens(title)), *asked) if name))
    source_id = f"song:{seed:08x}" + (f":{under.source_id}" if under else "") + (f":{seconds:.0f}s" if seconds else "")
    return ChoirPiece(title, source_id, names, song=song, seed=seed, seconds=seconds, under=under)


__all__ = ["ASK_DEADLINE_S", "harness_ask_all", "song_piece"]
