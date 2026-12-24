"""Слова новой песни хора (#5542): чья модель их пишет и сколько её ждать.

Что спросить у модели и как выбрать лучшую песню — ядро (``rob_box_music.arrange.song_words``). Мелодию к словам
придумывает код, поэтому размер и ударения в них обязательны, не то что у песни голосом робота (:mod:`.song`).
"""

from __future__ import annotations

import asyncio
import logging
import os
import zlib
from typing import Any, Callable, List, Mapping, Optional, Sequence

from rob_box_dialog.words import name_tokens
from rob_box_music.arrange.new_song import SongText
from rob_box_music.arrange.song_words import Ask, AskAll

from .choir import ChoirPiece

_LOG = logging.getLogger(__name__)

#: Песен просят несколько разом: кто не ответил за этот срок, в выборе не участвует.
ASK_DEADLINE_S = 15.0
#: Быстрая модель провайдера путает ударения в именах: слова пишет старшая, без рассуждения.
WORD_MODELS: Mapping[str, str] = {"deepseek": "deepseek-v4-pro"}
UNTITLED = "Песня хора"


def harness_ask_all(env: Optional[Mapping[str, str]] = None, log: Callable[[], Any] = lambda: _LOG
                    ) -> Optional[AskAll]:
    """Вопросы модели ``llm_harness`` разом; на какой она не ответила — ``None`` на его месте. Ключа нет — ``None``."""
    from rob_box_harness.decision.chat_choice import DEFAULT_PROVIDER, PROVIDER_ENV

    from ..chooser_model import build_provider, run_sync

    provider = build_provider("llm_harness", env, timeout_s=ASK_DEADLINE_S)
    if provider is None:
        log().warning("🎶 [choir] слова новых песен писать некому: нет ключа llm_harness")
        return None
    settings = os.environ if env is None else env
    model = WORD_MODELS.get(settings.get(PROVIDER_ENV) or DEFAULT_PROVIDER, "")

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


def song_piece(song: SongText, topic: str = "") -> ChoirPiece:
    """Заказ хора на новую песню; зерно мелодии — от слов."""
    seed = zlib.crc32("\n".join(song.lines).encode("utf-8"))
    title = song.title or topic.capitalize() or UNTITLED
    names = tuple(dict.fromkeys(name for name in (topic, " ".join(name_tokens(title))) if name))
    return ChoirPiece(title, f"song:{seed:08x}", names, song=song, seed=seed)


__all__ = ["ASK_DEADLINE_S", "WORD_MODELS", "harness_ask_all", "song_piece"]
