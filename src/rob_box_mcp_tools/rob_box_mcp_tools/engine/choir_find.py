"""Ноты для хора (#5542): пьеса библиотеки по названию из просьбы.

Ищет тот же поиск, что у «сыграй …», но без подмены похожей: минуту раскладывать на голоса не то, что просили, незачем.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Dict, Optional, Sequence, Tuple

from rob_box_dialog.words import name_tokens
from rob_box_music.request_slots import RequestSlots
from rob_box_music.works import SCORE, key_slot

from .classic import ClassicPick
from .gen.choir import ChoirPiece
from .gen.choir_notes import carries_words
from .theme_grounding import title_without_engine

#: Сколько секунд ждать LLM, когда названия нет в архиве («щедрик», «лакримоза»): хор и так готовится минуту.
NAME_WAIT_S = 5.0

#: Найденная пьеса и её программа для синта.
Found = Tuple[ClassicPick, Dict[str, Any]]


@dataclass(frozen=True)
class Tune:
    """Известная мелодия под новые слова: ``piece`` — ноты хора, ``found`` — они же для синта; ``why`` — почему её нет."""

    piece: Optional[ChoirPiece] = None
    found: Optional[Found] = None
    why: str = ""


def spoken_name(text: str) -> str:
    """Название в одном написании для тегов и поиска: строчные слова без знаков, «ё» — «е»."""
    return " ".join(name_tokens(text or ""))


def asked_piece(tool: Any, name: str) -> Optional[Found]:
    """Пьеса названия — поиск, что у «сыграй …», но без подмены похожей (``PieceChain.asked``). Слова, которых архив не
    знает, разбирает LLM; не разобрала — ``None``. ``tool`` — ``RequestMusicTool``: поиск его."""
    work, key = key_slot(title_without_engine(name))
    parser = tool._slots  # noqa: SLF001 — разбор названия того же тула
    slots = parser.parse(f"сыграй {name}", work, wait_s=NAME_WAIT_S) if parser else RequestSlots(work, work=work)
    if slots.doubt:
        return None
    return tool._pieces.asked(slots.query, key, tool._seed(), slots.work_confirmed)  # noqa: SLF001


def piece_of(tool: Any, pick: ClassicPick, names: Sequence[str]) -> ChoirPiece:
    """Ноты найденной пьесы (рингтон или партитура) и названия, по которым её найдут снова."""
    title, source_id = str(pick.title or ""), str(pick.melody_id)
    known = tuple(dict.fromkeys(name for name in (*names, spoken_name(title)) if name))
    if pick.source == SCORE:
        path, genres = tool._dj._scores.source(source_id)  # noqa: SLF001
        return ChoirPiece(title, source_id, known, score=str(path), genres=genres, work=pick.work)
    return ChoirPiece(title, source_id, known, record=tool._pieces.record(source_id), work=pick.work)  # noqa: SLF001


def known_tune(tool: Any, name: str) -> Tune:
    """Мелодия, на которую просят положить новые слова: «спой хором приглашение на праздник под калинку»."""
    found = asked_piece(tool, name)
    if found is None:
        return Tune(why=f" Нот «{name}» не нашёл — мелодия будет своя.")
    piece = piece_of(tool, found[0], (name,))
    if not carries_words(piece):
        return Tune(why=f" На мелодию «{piece.title or name}» слова не ложатся — будет своя.")
    return Tune(piece, found)


__all__ = ["Found", "NAME_WAIT_S", "Tune", "asked_piece", "known_tune", "piece_of", "spoken_name"]
