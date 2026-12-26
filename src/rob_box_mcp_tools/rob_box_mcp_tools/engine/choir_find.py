"""Ноты для хора (#5542): пьеса библиотеки по названию из просьбы.

Ищет тот же поиск, что у «сыграй …», но без подмены похожей: минуту раскладывать на голоса не то, что просили, незачем.
Находку, которую не подтвердил каталог, проверяет :mod:`.choir_judge`.
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from typing import Any, Dict, Iterable, Optional, Sequence, Tuple

from rob_box_dialog.words import name_tokens
from rob_box_music.request_slots import RequestSlots
from rob_box_music.works import SCORE, key_slot

from ..core.ru_song_groups import group
from .choir_judge import Judge
from .classic import ClassicPick
from .gen.choir import ChoirPiece
from .gen.choir_notes import carries_words
from .gen.folk_words import FolkSong, folk_song
from .theme_grounding import title_without_engine

#: Сколько секунд ждать LLM, когда названия нет в архиве («щедрик», «лакримоза»): хор и так готовится минуту.
NAME_WAIT_S = 5.0
#: Название узнал сам каталог (``RequestSlots.source``), а не модель и не слух.
CODE = "code"

_RUSSIAN = re.compile("[а-яё]", re.IGNORECASE)

#: Найденная пьеса и её программа для синта.
Found = Tuple[ClassicPick, Dict[str, Any]]


@dataclass(frozen=True)
class Tune:
    """Известная мелодия под новые слова: ``piece`` — ноты хора, ``found`` — они же для синта.

    ``why`` — почему мелодии нет."""

    piece: Optional[ChoirPiece] = None
    found: Optional[Found] = None
    why: str = ""


def spoken_name(text: str) -> str:
    """Название в одном написании для тегов и поиска: строчные слова без знаков, «ё» — «е»."""
    return " ".join(name_tokens(text or ""))


def said_title(title: str, names: Iterable[str]) -> str:
    """Как назвать песню вслух: чужими буквами — тем именем, каким её просили: «Katyusha» — «катюша»."""
    return title if _RUSSIAN.search(title) else next((name for name in names if _RUSSIAN.search(name)), title)


def asked_piece(tool: Any, name: str, judge: Optional[Judge] = None) -> Optional[Found]:
    """Ноты под названием. Поиск их не нашёл, а песня народная и слова её известны (:mod:`.gen.folk_words`) — её ноты
    известны тоже, только синт их не сыграет."""
    song = folk_song((name,))
    known = (ClassicPick(name, False, "мелодия — из таблицы слов", song.source), {}) if song else None
    return _searched(tool, name, judge) or known


def _searched(tool: Any, name: str, judge: Optional[Judge]) -> Optional[Found]:
    """Пьеса названия — поиск, что у «сыграй …», но без подмены похожей (``PieceChain.asked``). Слова, которых архив не
    знает, разбирает LLM; не разобрала — ``None``. ``tool`` — ``RequestMusicTool``: поиск его.
    Находку проверяет ``judge``, если каталог не узнал названия сам. Не то — поиск ещё раз, по тому, что просили на
    самом деле: «продиджи брэйс» — «The Prodigy Breathe». Просят любую песню группы («детскую песенку») — верна
    каждая, проверять нечего."""
    work, key = key_slot(title_without_engine(name))
    parser = tool._slots  # noqa: SLF001 — разбор названия того же тула
    slots = parser.parse(f"сыграй {name}", work, wait_s=NAME_WAIT_S) if parser else RequestSlots(work, work=work)
    if slots.doubt:
        return None
    found = tool._pieces.asked(slots.query, key, tool._seed(), slots.work_confirmed)  # noqa: SLF001
    if found is None or judge is None or group(work) or (slots.work_confirmed and slots.source == CODE):
        return found
    said = judge(name, found[0])
    if said.same or not said.wanted:
        return found if said.same else None
    other = tool._pieces.asked(said.wanted, key, tool._seed())  # noqa: SLF001
    another = other is not None and other[0].melody_id != found[0].melody_id
    return other if another and judge(name, other[0]).same else None


def piece_of(tool: Any, pick: ClassicPick, names: Sequence[str]) -> ChoirPiece:
    """Ноты найденной пьесы (рингтон или партитура, лучше — со словами) и названия, по которым её найдут снова.
    «Новогодняя песня» — не название: по нему готовой всегда бралась бы эта же. Народную хор поёт с её словами, по той
    мелодии, под которую они записаны."""
    title, source_id = str(pick.title or ""), pick.sung or str(pick.melody_id)
    known = tuple(dict.fromkeys(name for name in (*names, spoken_name(title)) if name and not group(name)))
    song = folk_song(known, source_id)
    if song is not None:
        try:
            return _folk_piece(tool, song, tuple(dict.fromkeys((*known, *song.names))), pick.work)
        except KeyError:  # партитуры в этой библиотеке нет — хор споёт найденное без слов
            pass
    if pick.sung or pick.source == SCORE:
        path, genres = tool._dj._scores.source(source_id)  # noqa: SLF001
        return ChoirPiece(title, source_id, known, score=str(path), genres=genres, work=pick.work, theme=pick.theme)
    return ChoirPiece(title, source_id, known, record=tool._pieces.record(source_id), work=pick.work)  # noqa: SLF001


def _folk_piece(tool: Any, song: FolkSong, names: Tuple[str, ...], work: str) -> ChoirPiece:
    """Народная песня с её словами. Нет такой мелодии в библиотеке — ``KeyError``."""
    if song.score:
        path, genres = tool._dj._scores.source(song.score)  # noqa: SLF001 — библиотеки того же тула
        return ChoirPiece(song.title, song.score, names, score=str(path), genres=genres, work=work, folk=song)
    record = tool._pieces.record(song.record)  # noqa: SLF001
    return ChoirPiece(str(record["title"]), song.record, names, record=record, work=work, folk=song)


def known_tune(tool: Any, name: str, judge: Optional[Judge] = None) -> Tune:
    """Мелодия, на которую просят положить новые слова: «спой хором приглашение на праздник под калинку»."""
    found = asked_piece(tool, name, judge)
    if found is None:
        return Tune(why=f" Нот «{name}» не нашёл — мелодия будет своя.")
    piece = piece_of(tool, found[0], (name,))
    if not carries_words(piece):
        return Tune(why=f" На мелодию «{piece.title or name}» слова не ложатся — будет своя.")
    return Tune(piece, found)


__all__ = ["Found", "NAME_WAIT_S", "Tune", "asked_piece", "known_tune", "piece_of", "said_title",
           "spoken_name"]
