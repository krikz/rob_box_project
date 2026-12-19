"""Слова песни, которые дал сам человек («спой песню с этими словами: …»), - сегменты живого пения строит код.

rob_box_project#6327, стенд 19.12.2026 12:43Z (`zub`, выкатка №98): на «Робот, спой песню с этими словами: Зима
пришла в наш тихий город, снег ложится на дома, …» путь пения - живой (``live:song``), сегменты писала модель: шесть
строк человека спеты дословно, а за ними три её собственных («Он согреет нас немножко, и уляжется тревога…»). Путь
Suno с теми же словами поёт ровно их (#4973). По ADR-0148 слова человека в песню кладёт код: модель выбирает вид и
подложку, сегменты песни и рэпа - строки человека по куплетам (``knowledge.GIVEN_WORDS_VERSE_LINES``).

Слова - то, что после фразы слов песни (``knowledge.GIVEN_WORDS_PHRASES``); строки - строки текста или, у сказанного
одной строкой (после STT переводов строк нет), клаузы: кусок до запятой, точки, вопроса, восклицания, знак остаётся в
конце своей строки. Слова и их порядок не меняются. Короче песни (``GIVEN_WORDS_MIN_LINES`` строк,
``GIVEN_WORDS_MIN_CHARS`` знаков) - тема, а не слова («спой песню со словами про зиму»): сегменты пишет модель, как
раньше. Чистый модуль.
"""

from __future__ import annotations

from dataclasses import replace
from typing import List, Optional, Sequence, Tuple

from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import Command

_STRIP = " :—–-,\t"
#: Кавычки вокруг слов песни (текст из чата: «спой песню со словами «…», пожалуйста»): открывающая → закрывающая.
_QUOTES = {"«": "»", '"': '"', "„": "“", "“": "”"}


def words_of(text: str) -> str:
    """Слова после первой фразы слов песни (``knowledge.GIVEN_WORDS_PHRASES``) или ``""``: фразы нет. Слова в
    кавычках - без них и без хвоста после закрывающей (:func:`_unquoted`)."""
    low = (text or "").lower().replace("ё", "е")
    found = [(low.find(phrase), phrase) for phrase in kn.GIVEN_WORDS_PHRASES if phrase in low]
    if not found:
        return ""
    at, phrase = min(found, key=lambda item: (item[0], -len(item[1])))
    return _unquoted(text[at + len(phrase):].strip(_STRIP))


def _unquoted(words: str) -> str:
    """Слова в кавычках - то, что внутри них: хвост после закрывающей («…», пожалуйста) - не слова песни."""
    close = _QUOTES.get(words[:1])
    end = words.rfind(close) if close else -1
    return words[1:end].strip() if end > 0 else words


def lines_of(words: str) -> Tuple[str, ...]:
    """Строки слов: строки текста, а у сказанного одной строкой - клаузы (знак - в конце своей строки)."""
    if "\n" in words:
        return tuple(line.strip() for line in words.splitlines() if line.strip())
    lines: List[str] = []
    piece = ""
    for char in words:
        piece += char
        if char in kn.GIVEN_WORDS_CLAUSE_ENDS and piece.strip(" " + kn.GIVEN_WORDS_CLAUSE_ENDS):
            lines.append(piece.strip())
            piece = ""
    if piece.strip(" " + kn.GIVEN_WORDS_CLAUSE_ENDS):
        lines.append(piece.strip())
    return tuple(lines)


def given_lines(text: str) -> Tuple[str, ...]:
    """Строки песни, которые дал человек в реплике ``text``; не дотягивают до песни (тема, а не слова) - ``()``."""
    words = words_of(text)
    lines = lines_of(words)
    if len(words) < kn.GIVEN_WORDS_MIN_CHARS or len(lines) < kn.GIVEN_WORDS_MIN_LINES:
        return ()
    return lines


def verses(lines: Sequence[str]) -> Tuple[str, ...]:
    """Куплеты - сегменты выступления: по ``GIVEN_WORDS_VERSE_LINES`` строк, не длиннее ``SEGMENT_MAX_CHARS``, не
    больше ``SEGMENTS_MAX``."""
    out: List[str] = []
    verse: List[str] = []
    for line in lines:
        if verse and (len(verse) >= kn.GIVEN_WORDS_VERSE_LINES
                      or len("\n".join((*verse, line))) > kn.SEGMENT_MAX_CHARS):
            out.append("\n".join(verse))
            verse = []
        verse.append(line[:kn.SEGMENT_MAX_CHARS])
    if verse:
        out.append("\n".join(verse))
    return tuple(out[:kn.SEGMENTS_MAX])


def sung_as_given(cmd: Command, text: str) -> Tuple[Command, Optional[Tuple[int, int]]]:
    """Команда, чьё выступление поёт слова человека: песня или рэп (``knowledge.SING_PERFORM_KINDS``), не правка
    идущего, и в реплике ``text`` - слова песни (:func:`given_lines`) - сегменты из них; вид, подложку и голос решила
    модель, посегментные поля сняты (их длина была под сегменты модели). Иначе - команда как есть. Второе - ``(строк
    человека, сегментов модели)`` для строки лога, или ``None``: не трогали."""
    perf = cmd.perform
    if perf is None or cmd.edit_pending or perf.kind not in kn.SING_PERFORM_KINDS:
        return cmd, None
    lines = given_lines(text)
    if not lines:
        return cmd, None
    sung = replace(perf, segments=verses(lines), expression_per_segment=None, voice_per_segment=None,
                   role_per_segment=None)
    return replace(cmd, perform=sung), (len(lines), len(perf.segments))


__all__ = ["given_lines", "lines_of", "sung_as_given", "verses", "words_of"]
