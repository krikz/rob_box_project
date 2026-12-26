"""Заказ пьесы, которую человек точно назвал («сыграй калинку»): узнать его кодом, без основной модели (#3609).

Живой ход 23.12 20:18:11Z: из 3,4 с до звука 1,9 с думала модель, хотя название стоит в самой реплике и заказ у неё
один — ``request_music(intent=melody)``. Здесь решается только «это заказ пьесы по имени»; какую из партитур и записей
ставить, выбирает тот же путь тула. Сомнение на любом шаге — «нет», ход идёт модели, как раньше:

1. **Грамматика** (:func:`named_order`): реплика целиком — глагол заказа и название. Тема, «ещё», стиль, жанр, «спой»,
   генерация, правка играющего — не сюда.
2. **Каталог** (``RequestSlotParser.plain``): архив знает каждое слово названия, и на слух оно не спорно. Понятие
   («космос», :func:`.search.names_theme`) — тема, а не пьеса. Слово архиву не знакомо («ласт кристмас») — решает
   разбор заказа: подтвердил он произведение за :data:`_ASK_S` или узнал на слух исполнителя — заказ известен, а
   ответ остаётся в его кэше (на частые заказы он готов заранее: «полёт шмеля»). Русская
   песня библиотеки (``own``: «голубой вагон») и любая из группы (``group``: «новогоднюю песню») известны сразу,
   если речь о музыке (:func:`_ours`): «включи облака» и «включи детскую» — ещё не о песнях.
3. **О музыке ли речь**: назван инструмент или слово, которым называют только музыку (:func:`.search.names_music`:
   «тетрис», «Моцарта»). Без них решает глагол: «сыграть» можно только музыку, а «включить» — и свет, и сирену.
   «Сыграть в …» — игра («в города»), если пьесы с таким названием нет («в лесу родилась ёлочка» — есть).
4. **Кандидаты** (``PieceChain.knows``): есть пьеса ровно с таким названием или пьесы названного автора. Название —
   алиас библиотеки (:func:`.search.names_alias`: «имперский марш») — пьеса есть, искать нечего.

Спрашивает ход диалога до модели (:mod:`.sing_route`) — ``request_music(intent=known)``: тул ничего не ставит,
отвечает «да» или «нет». Кандидаты остаются в памяти ``PieceChain``: заказ, который идёт следом, их второй раз не ищет.
"""

from __future__ import annotations

from dataclasses import replace
from typing import TYPE_CHECKING, Any, Dict, Optional, Sequence

from rob_box_dialog.knowledge import KNOWN_INTENT
from rob_box_music.source import SourceAsk, source_ask
from rob_box_music.works import key_slot

from ..core.ru_song_groups import about_music
from ..core.title_kind import bare_title
from .search import names_alias, names_music, names_theme
from .theme_grounding import title_without_engine

if TYPE_CHECKING:
    from rob_box_voice.core.media_command_grammar import MediaCommand

#: Глаголы, которыми просят только музыку: «сыграй», «сыграйте», «сыграть», «играй».
_PLAY_VERBS = ("сыгра", "игра")
#: А «сыграть в …» — игра, а не пьеса: «сыграй в города».
_GAME_LEAD = "в "
#: Сколько разбор ждёт LLM, пока ход ждёт этого ответа (порт голоса — 1,5 с, ``known_piece_port.KNOWN_WAIT_S``).
_ASK_S = 1.0


def named_order(text: str) -> "Optional[MediaCommand]":
    """Заказ пьесы по имени — реплика целиком («сыграй калинку на гитаре»: ``name`` «калинку»); просят другое или ещё
    что-то — ``None``. Каталог не спрашивается: вызов — пара миллисекунд."""
    from rob_box_voice.core.media_command_grammar import MediaIntent, parse_media_command

    command = parse_media_command(text)
    if command.intent is not MediaIntent.PLAY_NAMED or not command.closed:
        return None
    if command.themed or command.more or command.style or replace(source_ask(text), engine="") != SourceAsk():
        return None
    return command


def _plays(text: str) -> bool:
    """Глагол реплики просит только музыку: «сыграй», но не «включи»."""
    from rob_box_voice.core.media_command_grammar import order_verb

    return order_verb(text).startswith(_PLAY_VERBS)


def _asks_to_play(slots: Any, text: str, name: str, work: str) -> bool:
    """Глагол реплики говорит о музыке сам: «сыграй», но не «включи» и не игра («сыграй в города»)."""
    return _plays(text) and (not name.startswith(_GAME_LEAD) or slots.whole(work))


def _ours(slots: Any, text: str, work: str) -> Optional[bool]:
    """Заказ русской песни библиотеки, любой из группы или любой исполнителя: о музыке говорит глагол («сыграй») или
    слово («песню»), а у песни — и название длиннее слова. Никто из них не назван или «включи Prince» — ``None``."""
    music = _plays(text) or about_music(text)
    if slots.own(work):
        return music or len(work.split()) > 1
    if slots.group(work):
        return music
    return True if music and slots.artist(work) else None


def _named(slots: Any, pieces: Any, work: str, words: Sequence[Any], key: str, music: bool) -> bool:
    """В каталоге есть пьеса, что зовётся ровно так; «из сериала альф» — запись с именем сериала, она из него."""
    title = bare_title(work)
    return title != work and slots.called(words) or pieces.knows(title, key, music)


def knows_order(slots: Any, pieces: Any, text: str) -> bool:
    """Реплика ``text`` — заказ точно названной пьесы. ``slots`` — ``RequestSlotParser`` (``None`` — судить слова
    нечем), ``pieces`` — ``PieceChain``."""
    order = named_order(text)
    if order is None or slots is None:
        return False
    work, key = key_slot(title_without_engine(order.name))
    ours = _ours(slots, text, work)
    if ours is not None:
        return ours
    words = slots.words(work)
    if not words or any(names_theme(term) for term in words):
        return False
    plain = slots.plain(text, work)
    if plain and names_alias(plain):
        return True
    music = bool(order.instrument) or any(names_music(term) for term in words)
    if not music and not _asks_to_play(slots, text, order.name, work):
        return False
    if plain and not slots.ready(work):
        return _named(slots, pieces, work, plain, key, music)
    return _settled(slots.parse(text, work, order, wait_s=_ASK_S, think=False))


def _settled(found: Any) -> bool:
    """Разбор заказа подтвердил произведение — или узнал на слух исполнителя («зе битлз»): играет его песня."""
    return found.work_confirmed or found.by_sound and found.query == found.composer


def known_answer(slots: Any, pieces: Any, text: str) -> Dict[str, Any]:
    """Ответ ``request_music`` на :data:`KNOWN_INTENT` (вопрос кода, в схеме тула для модели его нет)."""
    return {"ok": True, "known": knows_order(slots, pieces, text)}


__all__ = ["KNOWN_INTENT", "known_answer", "knows_order", "named_order"]
