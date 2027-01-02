#!/usr/bin/env python3
"""Чего просили, а робот не смог (#4033): темы из слов самого робота и отказы тулов.

Слова человека сюда не попадают. Тема («проверить вай фай», «нет датчика запаха») берётся из ответа робота —
«не умею…», «не могу…», «у меня нет…» — и сводится к глаголу с дополнением: журнал считает, сколько раз просили одно и
то же, а не хранит разговор. Отказ тула — имя тула и код причины из ``📨 [execute] событие``.

Репозиторий публичный, поэтому у темы есть признак ``public``: в ней только обычные слова. Имя, цифра,
незнакомая латиница — тема остаётся в журнале на хосте, а в карточку идёт одним счётом (решение 19.12,
``docs/shifu-decisions.md``).
"""

from __future__ import annotations

import re
from collections import Counter
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
from typing import Dict, FrozenSet, Iterable, List, Optional, Sequence, Tuple

REPO = Path(__file__).resolve().parents[2]

# --- окна харнесса: марафон и стенд просят робота по сценарию, это не люди ---
_HARNESS_DB = re.compile(r"\[(\d{9,11}\.\d+)\].*🧪 \[e2e\] e2e-БД: (\S+)")


def harness_windows(lines: Iterable[str]) -> List[Tuple[float, float]]:
    """Окна харнесса: ``e2e-БД: <файл>`` открывает, ``e2e-БД: off`` закрывает (её печатает и простой старт узла)."""
    out: List[Tuple[float, float]] = []
    opened: Optional[float] = None
    for line in lines:
        found = _HARNESS_DB.search(line)
        if not found:
            continue
        ts, value = float(found.group(1)), found.group(2)
        if value == "off":
            if opened is not None:
                out.append((opened, ts))
            opened = None
        elif opened is None:
            opened = ts
    if opened is not None:
        out.append((opened, float("inf")))
    return out


# --- отказ тула ---
_REFUSED = re.compile(r"📨 \[execute\] событие (\S+) \S+/\d+ (rejected|timeout)(?: (.*))?$")
_REFUSED_TAIL = re.compile(r"\s+(?:ход_ждёт|запрос)=.*$")
_CODE = re.compile(r"[a-z][a-z0-9_]*")
#: Человек сам остановил или сменил дело — это не отказ.
STOPPED_CODES: FrozenSet[str] = frozenset({"canceled", "cancelled", "preempted", "stopped", "interrupted"})
#: Тул спросил, прежде чем стереть или погасить (``knowledge.TOOL_QUESTIONS`` ядра): это вопрос человеку, а не отказ.
_QUESTION = re.compile(r"needs_(?:\w+_)?confirmation")


def refusal(line: str) -> Optional[str]:
    """``<тул>:<код>`` отказа или ``None``. Причина словами кода не даёт: ``timeout`` или ``other``."""
    found = _REFUSED.search(line)
    if not found:
        return None
    tool, status, tail = found.group(1), found.group(2), _REFUSED_TAIL.sub("", found.group(3) or "")
    code = _refusal_code(status, tail.strip())
    if code in STOPPED_CODES or _QUESTION.fullmatch(code):
        return None
    return f"{tool if _CODE.fullmatch(tool) else '?'}:{code}"


def _refusal_code(status: str, tail: str) -> str:
    if _CODE.fullmatch(tail):
        return tail
    waited = status == "timeout" or "timeout" in tail.lower() or "ожидани" in tail.lower()
    return "timeout" if waited else "other"


# --- слова робота ---
_TTS = re.compile(r"🔊 TTS: speech_id=.*? text='(.*)$")
_LLM = "🔎 LLM RESPONSE:"
_LLM_TEXT = re.compile(r'"(?:speech|text)": ?"((?:[^"\\]|\\.)*)("?)')
_LLM_CONTENT = re.compile(r"LLM RESPONSE: content='(.*?)' finish=")
_SENTENCE_TAIL = re.compile(r"^(.*[.!?\n])", re.DOTALL)


def said(line: str) -> List[str]:
    """Реплики робота в строке: озвученная (``TTS: speech_id=``) или ответ модели (в чат идёт только он)."""
    found = _TTS.search(line)
    if found:
        body = found.group(1)
        return _clean([body[:-1]] if body.endswith("'") else [_whole_sentences(body)])
    if _LLM not in line:
        return []
    content = _LLM_CONTENT.search(line)
    texts = [content.group(1)] if content else []
    texts += [body if closed else _whole_sentences(body) for body, closed in _LLM_TEXT.findall(line)]
    return _clean(texts)


def _whole_sentences(cut: str) -> str:
    """Журнал обрезал реплику: берём до последнего конца предложения, хвост без конца — не слова робота."""
    found = _SENTENCE_TAIL.search(cut.replace("\\n", "\n"))
    return found.group(1) if found else ""


def _clean(texts: Iterable[str]) -> List[str]:
    plain = (body.replace("\\n", "\n").replace('\\"', '"').strip() for body in texts)
    return [body for body in plain if body]


# --- тема просьбы ---
@dataclass(frozen=True)
class Topic:
    """Тема: глагол с дополнением или «нет <чего>»; ``public`` — в ней только обычные слова."""

    text: str
    public: bool


_SENTENCE = re.compile(r"[.!?\n]+")
_PART = re.compile(r"([,;:()«»\"]|\s[—–-]+\s)")
_WORD = re.compile(r"[A-Za-zА-Яа-яЁё0-9]+(?:-[A-Za-zА-Яа-яЁё0-9]+)*")
_CANNOT: FrozenSet[str] = frozenset({"умею", "могу", "смогу", "получится"})
#: «Не могу … сейчас» — не нехватка умения, а минута: занят, на зарядке, едет.
_MOMENT: FrozenSet[str] = frozenset({"сейчас", "пока", "уже", "сегодня", "временно", "теперь", "прямо"})
_PREPOSITIONS: FrozenSet[str] = frozenset(
    "в во на с со к ко по из за от до у о об обо под над при про для без через между около после перед".split()
)
#: Слова, на которых дополнение кончается: союзы и частицы.
_BREAKS: FrozenSet[str] = frozenset(
    "и или а но что чтобы как где куда когда если потому поэтому который которые которую которого ведь зато раз либо "
    "ни не да же бы ли нет есть чем".split()
)
#: Слова, которые о просьбе ничего не говорят.
_EMPTY_WORDS: FrozenSet[str] = frozenset(
    "я это этого этот эту эти этим вам вас тебе тебя мне меня его ее их ему ей им нам нас сам сама себе себя собой тут "
    "там здесь туда сюда просто вообще никак ничего никого так такое такого точно честно даже тоже больше еще только "
    "лично самостоятельно напрямую физически к сожалению увы извини извините прости простите пожалуйста вот все всё "
    "толком нормально хорошо быстро сразу правда большего большее лишнего остального другого".split()
)
#: Указания при существительном: «в этом чате» — предлог относится к следующему слову.
_POINTING: FrozenSet[str] = frozenset("этом этой этих этими том той тех своем своей своих моем моей моих".split())
#: Глаголы о знании, а не об умении: «не могу найти / подтвердить» — исход поиска, а не чего робот не умеет.
_KNOWING: FrozenSet[str] = frozenset(
    "сказать ответить понять вспомнить найти искать услышать расслышать разобрать увидеть видеть слышать знать узнать "
    "определить подтвердить зафиксировать согласиться обещать гарантировать оценить объяснить рассказать назвать "
    "разглядеть уточнить проговорить повторить сообщить судить поверить верить представить придумать ошибиться".split()
)
#: Глаголы, которые без дополнения темы не дают.
_VAGUE: FrozenSet[str] = frozenset(
    "сделать делать помочь помогать поехать ехать выполнить выполнять продолжить продолжать начать начинать дать "
    "давать быть пойти идти стать взять использовать показать включить включать запустить проверить провести".split()
)
_NOT_VERBS: FrozenSet[str] = frozenset(
    "опять пять шесть семь восемь девять десять двадцать тридцать почти чуть хоть ночь дочь речь мочь помощь "
    "мать память сеть сети путь пути часть части область области кровать печать гости кости вести есть честь "
    "весть смерть".split()
)
#: «Нет доступа / данных» само по себе ни о чём: тема есть, только когда сказано — к чему.
_NEEDS_TAIL: FrozenSet[str] = frozenset(
    "доступа данных информации сведений возможности функции инструмента связи сигнала ответа канала способа".split()
)
#: «Нет вопросов / слов / времени» — разговор, а не просьба, которую робот не исполнил.
_NOT_LACK: FrozenSet[str] = frozenset(
    "этого этой этих ничего никого никаких никакого вопросов слов времени уверенности сомнений причин желания "
    "настроения планов идей возражений ощущения чувства ног рук тела глаз".split()
)
_OBJECT_UNITS = 2


def topics(reply: str) -> List[Topic]:
    """Темы реплики: чего робот, по его словам, не умеет или чего у него нет. Повтор в реплике — один раз."""
    found: Dict[str, Topic] = {}
    for sentence in _SENTENCE.split(reply):
        first = True
        pieces = _PART.split(sentence)
        for at in range(0, len(pieces), 2):
            words = _WORD.findall(pieces[at])
            closing = pieces[at + 1] if at + 1 < len(pieces) else ""
            topic = _part_topic(words, closing.strip(), first)
            first = first and not words
            if topic is not None:
                found.setdefault(topic.text, topic)
    return list(found.values())


def _norm(word: str) -> str:
    return word.lower().replace("ё", "е")


def _part_topic(words: Sequence[str], closing: str, opens_sentence: bool) -> Optional[Topic]:
    low = [_norm(word) for word in words]
    if _MOMENT.intersection(low):
        return None
    picked = _cannot_words(low, closing)
    lead = ""
    if picked is None:
        picked = _lack_words(low)
        lead = "нет "
    if not picked:
        return None
    text = lead + " ".join(low[at] for at in picked)
    public = all(_public(words[at], opens_sentence and at == 0) for at in picked)
    return Topic(text, public)


def _is_verb(word: str) -> bool:
    if len(word) < 4 or word in _NOT_VERBS or word.endswith(("ость", "ости")):
        return False
    return word.endswith(("ть", "ти", "чь", "ться", "тись", "чься"))


def _cannot_words(low: Sequence[str], closing: str) -> Optional[List[int]]:
    """«не умею/не могу <глагол> <что>» → места слов темы; ``None`` — такого оборота нет, ``[]`` — есть, но без темы."""
    mark = next((at for at in range(len(low) - 1) if low[at] == "не" and low[at + 1] in _CANNOT), None)
    if mark is None:
        return None
    if closing == ":" and low[mark + 1] != "умею":
        return []  # «не могу поехать: дверь закрыта» — причина, а не умение
    verb = next((at for at in range(mark + 2, len(low)) if _is_verb(low[at])), None)
    if verb is None:
        verb = next((at for at in range(mark - 1, -1, -1) if _is_verb(low[at])), None)
    if verb is None or low[verb] in _KNOWING:
        return []
    thing = _units(low, range(verb + 1, mark if verb < mark else len(low)))[:_OBJECT_UNITS]
    if not thing and verb < mark:
        thing = _units_before(low, verb)
    if not thing and low[verb] in _VAGUE:
        return []
    return [verb, *_places(thing)]


Unit = Tuple[int, ...]


def _units(low: Sequence[str], span: Iterable[int], bare: bool = False) -> List[Unit]:
    """Дополнения подряд, до союза или следующего глагола: слово либо предлог со своим словом (``bare`` — без таких)."""
    out: List[Unit] = []
    held: Optional[int] = None
    for at in span:
        word = low[at]
        if word in _BREAKS or _is_verb(word):
            break
        if word in _POINTING:
            continue
        if word in _PREPOSITIONS:
            held = at
            continue
        if word not in _EMPTY_WORDS and not (bare and held is not None):
            out.append((at,) if held is None else (held, at))
        held = None
    return out


def _units_before(low: Sequence[str], end: int, bare: bool = False) -> List[Unit]:
    """Дополнение впереди: «голосовые записи я отправлять не умею» — два ближайших, после последнего союза."""
    start = next((at + 1 for at in range(end - 1, -1, -1) if low[at] in _BREAKS or _is_verb(low[at])), 0)
    return _units(low, range(start, end), bare)[-_OBJECT_UNITS:]


def _places(units: Iterable[Unit]) -> List[int]:
    return [at for unit in units for at in unit]


def _lack_words(low: Sequence[str]) -> List[int]:
    """«у меня нет <чего>» → места слов «чего»; порядок слов бывает любой: «датчика запаха у меня нет»."""
    here = next((at for at in range(len(low) - 1) if low[at] == "у" and low[at + 1] == "меня"), None)
    none_at = next((at for at, word in enumerate(low) if word == "нет"), None)
    if here is None or none_at is None:
        return []
    thing = _units(low, range(none_at + 1, len(low)))[:_OBJECT_UNITS]
    if not thing and none_at > here:
        thing = _units(low, range(here + 2, none_at), bare=True)[:_OBJECT_UNITS]
    if not thing:
        thing = _units_before(low, here, bare=True)
    if not thing:
        return []
    head = low[thing[0][-1]]
    if head in _NOT_LACK or head.startswith("так"):
        return []
    if head in _NEEDS_TAIL and all(len(unit) == 1 for unit in thing):
        return []
    return _places(thing)


# --- что можно показать в публичной карточке ---
def _public(word: str, opens_sentence: bool) -> bool:
    if re.fullmatch(r"[а-яё]+(?:-[а-яё]+)*", word):
        return True
    if any(char.isdigit() for char in word):
        return False
    if re.fullmatch(r"[A-Za-z-]+", word):
        return docs_word(word.lower())[0] > 0
    lower, capital = docs_word(word.lower())
    return opens_sentence and (_is_verb(_norm(word)) or lower > capital)


def docs_word(word: str) -> Tuple[int, int]:
    """Сколько раз слово стоит в ``docs`` строчными и с заглавной. Своё слово проекта — не чужое имя."""
    return _docs_words().get(word, (0, 0))


@lru_cache(maxsize=1)
def _docs_words() -> Dict[str, Tuple[int, int]]:
    seen: Counter = Counter()
    for path in sorted((REPO / "docs").rglob("*.md")):
        seen.update(_WORD.findall(path.read_text(encoding="utf-8", errors="replace")))
    out: Dict[str, Tuple[int, int]] = {}
    for word, number in seen.items():
        lower, capital = out.get(word.lower(), (0, 0))
        plain = word == word.lower() or bool(re.fullmatch(r"[A-Za-z-]+", word))
        out[word.lower()] = (lower + number, capital) if plain else (lower, capital + number)
    return out
