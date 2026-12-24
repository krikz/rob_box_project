"""«Сыграй X и спой» (#4014, ADR-0176): как назвать пьесу поиску и когда просьба — о пьесе, а не о своей песне.

Проверка 11.12.2026: на «сыграй Полёт валькирий и спой его» робот пел свой стишок, названную вещь никто не искал.
Слова о пении от названия отделяет :func:`rob_box_dialog.sung_piece.sung_piece`, пьесу по имени узнаёт та же грамматика,
что у «сыграй X» (:func:`.known_piece.named_order`). Здесь — то, что знает только музыка робота: в названии бывают
инструменты («калинку на балалайке»), вместо названия — вид песни («частушки»), а «сыграть в города» — это игра.
Рядом с песней просят и слова («спой хором калинку и поздравь всех», #5542): их говорит ход, а не музыка
(:func:`song_words`).
"""

from __future__ import annotations

from typing import NamedTuple, Optional, Tuple

from rob_box_dialog.choir_ask import choir_asked
from rob_box_dialog.second_ask import song_and_words
from rob_box_dialog.sung_piece import sung_piece
from rob_box_music.instruments import instrument_word

from .known_piece import named_order

#: Вид песни вместо названия: «сыграй частушки и спой» — робот поёт своё, нот у такой просьбы нет.
SONG_KINDS = frozenset(
    (
        "арию",
        "баллады",
        "балладу",
        "гимн",
        "колядки",
        "колядку",
        "кричалку",
        "куплет",
        "куплеты",
        "попурри",
        "потешку",
        "припев",
        "рифму",
        "романс",
        "романсы",
        "серенаду",
        "слова",
        "стих",
        "стихи",
        "стишок",
        "считалку",
        "текст",
        "хит",
        "частушки",
        "частушку",
        "шлягер",
    )
)
#: Прилагательное без вещи — тоже не название: «колыбельную», «русскую народную», «новогоднее».
KIND_ENDS = ("ую", "юю", "ое", "ее", "ый", "ий")
#: Слова перед инструментом в конце названия: «калинку на балалайке и гуслях», «калинку под гитару».
INSTRUMENT_JOINS = frozenset(("на", "и", "под"))


class SungOrder(NamedTuple):
    """Пьеса, которую просят и сыграть, и спеть.

    ``name`` — название без инструментов, ``order`` — та же просьба без пения («сыграй калинку»). ``sure`` — просят
    точно пьесу; иначе («включи свет и спой», «сыграй частушки и спой») её сперва должна узнать библиотека робота.
    ``voice`` — каким голосом просят спеть, если сказано («женским голосом молодой китаянки»)."""

    name: str
    order: str
    sure: bool
    voice: str = ""


def sung_order(text: str) -> Optional[SungOrder]:
    """Пьеса, которую реплика ``text`` просит и сыграть, и спеть; просят другое или она не названа — ``None``."""
    piece = sung_piece(text)
    named = named_order(piece.order) if piece is not None else None
    if named is None or not named.name:
        return None
    name = _without_instruments(named.name)
    return SungOrder(name, piece.order, piece.only_music and _is_title(name), piece.voice)


def song_words(heard: Optional[str]) -> Optional[str]:
    """Слова реплики ``heard`` о песне: «спой хором калинку и поздравь всех с новым годом» — без «поздравь всех …».

    Поздравление говорит ход до песни (``turn.words_then_song``), а тулу приходит вся реплика: с ним поиск искал бы
    «калинку и поздравь всех». Просьба одна («…и поздравь в ней Машу») — реплика как есть."""
    both = song_and_words(heard or "")
    return heard if both is None else both.song


def choir_words(intent: str, text: str, heard: Optional[str]) -> Optional[Tuple[str, Optional[str]]]:
    """Слова просьбы для ``ChoirOrder.start`` — ``(слова модели, слова человека)``; петь не просят — ``None``.

    «Спой хором калинку» — слова как есть. «Сыграй калинку и спой» — тоже хор: одним голосом чужую песню робот не поёт,
    а по нотам хор споёт. Название идёт без слов о музыке: с ними поиск искал бы «сыграй калинку и»."""
    said = heard or text
    choir = choir_asked(said)
    sung = sung_order(said) if choir or intent == "melody" else None
    if sung is None:
        return (text, heard) if choir else None
    own = sung_order(text)
    return (own.name if own is not None else text, sung.name)


def _without_instruments(name: str) -> str:
    """Название без инструментов в конце. Один снимает грамматика заказа, остальные — здесь."""
    words = name.split()
    while len(words) > 2 and words[-2] in INSTRUMENT_JOINS and instrument_word(words[-1]):
        words = words[:-2]
    return " ".join(words)


def _is_title(name: str) -> bool:
    """Слова похожи на название, а не на вид песни или игру («в города»; «в лесу родилась елочка» — название)."""
    words = name.split()
    game = len(words) == 2 and words[0] == "в"
    return not game and not all(word in SONG_KINDS or word.endswith(KIND_ENDS) for word in words)


__all__ = ["SungOrder", "choir_words", "song_words", "sung_order"]
