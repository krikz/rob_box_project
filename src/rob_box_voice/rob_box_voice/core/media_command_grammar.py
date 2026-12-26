"""media_command_grammar.py — закрытая грамматика медиакоманд (issue #3134, Ш2): что просит реплика о музыке.

Читают её тулы музыки (``rob_box_mcp_tools.engine``: ``engine_tools``, ``theme_grounding``) по словам человека —
скрытому аргументу хода ``heard_text``: сет это или одна пьеса, на чём играть, что в реплике тема, а что служебное
(ADR-0148: решает код, а не пересказ LLM). Разбирает:

* громкость — НЕ здесь: канал (музыка/голос) решает ``rob_box_dialog.grammar`` по снимку (ADR-0150 PR-6);
* стоп — «выключи музыку», «стоп диджей», «хватит диджеить»; исполняет его ядро до модели
  (``rob_box_dialog.interrupt.stop_music_calls``), тулам разбор нужен, чтобы не принять стоп за заказ;
* DJ — «ты диджей X», «запусти диджей-сет»; длина сета — «сет на 3 трека», «на полчаса» (``tracks``, разбор —
  :mod:`.set_length_words`), тема-перечисление после двоеточия — «сет на 3 трека: Марио, Тетрис, Зельда»;
* заказ по имени — «поставь / сыграй / включи <название>» (issue #3176);
* заказ «какой-нибудь» музыки — «поставь клубный трек» (``REQUEST_MUSIC``, ADR-0149
  PR-6: его исполняет ``request_music`` движка v2).

Писалась для роутера медиакоманд диалога v1, который исполнял эти команды до LLM; с диалогом v2 роутера нет (#7042),
осталась грамматика. Новые регексы сюда не добавляются (мораторий #3132, ``test_issue_3132_music_regex_moratorium.py``).

Модуль чистый: без ROS, без I/O.
"""

from __future__ import annotations

import itertools
import re
from dataclasses import dataclass, replace
from enum import Enum
from typing import FrozenSet, List, Optional, Sequence, Tuple

from rob_box_dialog.knowledge import GRAMMAR_FILLER, MUSIC_SERVICE_WORDS, VOLUME_STEMS
from rob_box_music import knowledge as kn
from rob_box_music.dj_line import persona_title
from rob_box_music.instruments import near, split_instrument
from rob_box_music.source import engine_words
from rob_box_music.theme import style_marks

from .occasion_words import OCCASION_LEADS, is_attribute, occasion_mood, occasion_span
from .set_length_words import LENGTH_WORDS, split_play_time, split_set_length


class MediaIntent(str, Enum):
    """Закрытый набор того, что просит реплика о музыке."""

    NONE = "none"
    STOP = "stop"
    DJ = "dj"
    PLAY_NAMED = "play_named"
    REQUEST_MUSIC = "request_music"
    NOW_PLAYING = "now_playing"
    #: «спой / сочини / сгенерируй песню про X» → ``generate_music(kind, theme)`` (ADR-0150 §9.1 ревизия 5, #3696).
    GENERATE = "generate"
    #: «включи что-нибудь из библиотеки», «что у тебя в библиотеке» → ``music_library`` кодом (#3696).
    LIBRARY = "library"


@dataclass(frozen=True)
class MediaCommand:
    """Разобранная реплика.

    Attributes:
        intent: что просит юзер.
        closed: реплика ЦЕЛИКОМ покрыта грамматикой — LLM не нужна. Для
            ``DJ`` бывает ``False``: персона назначена, но в реплике есть
            ещё что-то (план, конкретные треки) — это решает LLM.
        persona: для ``DJ`` — «диджей X» или ``""``. Тему из свободных слов реплики («у нас сегодня …»,
            «вечеринка любителей X, замути сэт») грамматика НЕ выделяет: её выделяет ``dj_set`` из скрытого
            ``heard_text`` одной функцией для пути команды и пути LLM
            (``rob_box_mcp_tools.engine.theme_grounding.heard_theme``, 07.10).
        name: для ``PLAY_NAMED`` — название мелодии словами юзера
            («к элизе»), без глагола и служебных слов; для ``REQUEST_MUSIC`` —
            родовые слова заказа («клубный трек»).
        set_theme: для ``DJ`` — тема из хвоста «… на тему X» / «… про X»
            (ADR-0149 PR-6), непусто только если до неё реплика — закрытая
            DJ-команда. ``closed``/``persona`` от неё не меняются.
        set_persona: персона из головы реплики до темы.
        mood: для ``REQUEST_MUSIC`` с поводом («музыку для танцев», «что-нибудь под работу» — :mod:`.occasion_words`) —
            ключ ``knowledge.MOOD_ENERGY`` или ``""`` (дефолт решает движок).
        themed: для ``PLAY_NAMED`` — человек сказал слово «тема» («давай тему
            терминатора»): посреди DJ-сета это смена темы сета, не мелодия (#3410).
        style: для ``DJ`` — ключ ``knowledge.STYLES`` из слов стиля («рейв»,
            «эйсид», «в стиле хардкор», ADR-0153 S1) или ``""`` (решает тул).
            Слова стиля в тему не попадают.
        tracks: для ``DJ`` — длина сета, названная человеком («на 3 трека», «три
            десятка», «на полчаса»), ``0`` — не названа (длину решает тул).
        instrument: для ``PLAY_NAMED``/``REQUEST_MUSIC`` — ключ ``knowledge.INSTRUMENTS`` из «на <инструменте>»
            (ADR-0157 §3.1) или ``""``. Слово инструмента в ``name`` не попадает.
        more: для ``PLAY_NAMED`` — «продолжай играть Вагнера», «ещё Баха» (#3599): не эта же пьеса, а следующая того же
            автора; сыгранное недавно не повторяется (``request_music`` читает флаг из реплики хода).
        kind: для ``GENERATE`` — ``robot_song`` (петь: «спой», «песню», «своим голосом»), ``set`` (не петь, много:
            «сочини новые треки / сет под тему X», #3775) или ``instrumental``; для ``LIBRARY`` — ``play`` или
            ``list``. Тема генерации и запрос к библиотеке — в ``name``.
    """

    intent: MediaIntent
    closed: bool = True
    persona: str = ""
    name: str = ""
    set_theme: str = ""
    set_persona: str = ""
    mood: str = ""
    themed: bool = False
    style: str = ""
    tracks: int = 0
    instrument: str = ""
    more: bool = False
    kind: str = ""


NO_COMMAND = MediaCommand(intent=MediaIntent.NONE, closed=False)


# ---------------------------------------------------------------------------
# Токенизация (перенесено из music_volume_request.py, #3125)
# ---------------------------------------------------------------------------

#: Ведущие теги источника/контекста: ``[TG]``,
#: ``[🎧 …]``. Слова внутри тегов — не слова юзера.
_LEADING_TAGS_RE = re.compile(r"^\s*(?:\[[^\]\n]*\]\s*)+")

_WORD_RE = re.compile(r"[a-zа-яё]+", re.IGNORECASE)


def extract_user_utterance(user_input: str) -> str:
    """Слова юзера без ведущих тегов и без хвостовых служебных блоков."""
    if not user_input:
        return ""
    text = _LEADING_TAGS_RE.sub("", user_input)
    return text.split("\n", 1)[0].strip()


def _words(text: str) -> List[str]:
    return [w.lower() for w in _WORD_RE.findall(text or "")]


def _theme_words(text: str) -> List[str]:
    """Слова темы сета: цифры — отдельные слова, на границе букв и цифр слово делится: «Mozart40» -> «mozart 40»,
    «Mambo Nr 5» -> «mambo nr 5» (#3460: ``_words`` вырезал цифры, тема приходила как «mozart»/«mambo nr»).
    Без регексов (мораторий #3132): буквы — как в ``_WORD_RE`` (латиница, кириллица), цифры — ``0-9``."""
    def kind(ch: str) -> str:
        low = ch.lower()
        return "d" if ch in "0123456789" else "a" if "a" <= low <= "z" or "а" <= low <= "я" or low == "ё" else ""

    return ["".join(g).lower() for k, g in itertools.groupby(text or "", kind) if k]


# ---------------------------------------------------------------------------
# Стоп (перенесено из dialogue_guards.py, #2834 / #2971)
# ---------------------------------------------------------------------------

#: Устоявшиеся фиксированные стоп-фразы (подстроки). Голые существительные
#: без стоп-глагола («диджея») сюда НЕ входят — #2971.
MUSIC_STOP_OVERRIDES: tuple = (
    "выключи музыку",
    "выключ музыку",
    "музыку выключ",
    "стоп музык",
    "останови музык",
    "убери музык",
)

#: Issue #3169 — только ПОВЕЛИТЕЛЬНАЯ форма (приказ), не прошедшее время.
#: Живой прогон 29.09: «робот ты остановил музыку» — вопрос в прошедшем
#: времени («останов\w*» стемминг ловил и «остановил») — исполнялся
#: как приказ стоп. «\w*»-стемминг у глаголов убран, у каждого —
#: явный список повелительных окончаний (ед./мн. число, «-сь» у
#: возвратных). Мораторий #3132 — паттерн ПРАВЛЮ существующий, не
#: добавляю новый ``re.compile``.
_MUSIC_STOP_VERBS: str = (
    r"стоп|хватит|"
    r"выключ(?:и|ите|ай|айте)|"
    r"останов(?:и(?:сь)?|ите(?:сь)?)|"
    r"убер(?:и|ите)|"
    r"заглуш(?:и|ите)|"
    r"заверш(?:и|ите)"
)
_MUSIC_STOP_NOUNS: str = r"музык\w*|дидж\w*|трек\w*|сет\b"

#: «стоп-глагол + музыкальное существительное» в любом порядке (#2834).
#: Issue #3169 — правая ветка (сущ. → глагол) раньше добавляла ``\w*``
#: ПОСЛЕ группы глагола, что возвращало стемминг именно там, где первая
#: ветка его уже убрала («музыку остановил» матчился, «на всякий случай
#: всё остановил» — нет, т.к. без «музык…» рядом). Обе ветки теперь
#: заканчиваются строгой границей слова сразу после глагольной группы.
MUSIC_STOP_COMMAND_RE = re.compile(
    rf"\b(?:{_MUSIC_STOP_VERBS})\b.{{0,20}}?\b(?:{_MUSIC_STOP_NOUNS})"
    rf"|\b(?:{_MUSIC_STOP_NOUNS})\b.{{0,20}}?\b(?:{_MUSIC_STOP_VERBS})\b",
    re.IGNORECASE,
)


def is_music_stop_command(user_input: str) -> bool:
    """В реплике есть стоп музыки/DJ («хватит диджеить», «выключи музыку»).

    Широкий детектор (подстрока/поиск); стоп-команда ЦЕЛИКОМ — ``STOP`` у :func:`parse_media_command`.
    """
    if not user_input:
        return False
    low = user_input.lower()
    if any(kw in low for kw in MUSIC_STOP_OVERRIDES):
        return True
    return bool(MUSIC_STOP_COMMAND_RE.search(low))


# ---------------------------------------------------------------------------
# Классы слов: стоп-глаголы и музыкальные существительные.
# ---------------------------------------------------------------------------

_WORD_CLASS_RE = re.compile(
    rf"^(?:(?P<stop>{_MUSIC_STOP_VERBS})"
    r"|(?P<noun>музык\w*|музон\w*|дидж\w*|трек\w*|трей|с[еэ]т|бит|бита|звук\w*|dj))$"
)


#: Слова громкости — основы ``rob_box_dialog.knowledge.VOLUME_STEMS`` (команду громкости разбирает Tier-1
#: ``rob_box_dialog.grammar``): здесь они только не дают слову стать названием или темой («сыграй X погромче»).
_VOLUME_STEMS: Tuple[str, ...] = tuple(stem for stems in VOLUME_STEMS.values() for stem in stems) + ("громк",)


def _word_class(word: str) -> Optional[str]:
    """``stop`` / ``noun`` / ``volume`` или ``None``."""
    m = _WORD_CLASS_RE.match(word)
    if m:
        return m.lastgroup
    return "volume" if word.startswith(_VOLUME_STEMS) else None


#: Служебные слова, не меняющие смысла команды — одна таблица с Tier-1 грамматикой диалога.
_COMMON_FILLER: FrozenSet[str] = frozenset(GRAMMAR_FILLER)

#: Слова о ГОЛОСЕ робота: в тему сета/заказа не попадают.
_VOICE_WORDS: FrozenSet[str] = frozenset({
    "говори", "говорить", "голос", "голоса", "голосом", "разговаривай",
})


def _stop_command(words: Sequence[str]) -> MediaCommand:
    """Закрытый стоп: только стоп-глагол + музыкальное существительное +
    служебные слова. «выключи музыку и включи X» — не закрытый, это LLM."""
    classes = [_word_class(w) for w in words]
    if "stop" not in classes or "noun" not in classes:
        return NO_COMMAND
    for word, cls in zip(words, classes):
        if cls in ("stop", "noun") or word in _COMMON_FILLER:
            continue
        return NO_COMMAND
    return MediaCommand(intent=MediaIntent.STOP)


# ---------------------------------------------------------------------------
# DJ (перенесено из dj_request.py, #2999 / ADR-0140)
# ---------------------------------------------------------------------------

#: «диджей», «диджеем», «ди-джей», «диджэй», латиница «dj». Глагол
#: «диджеить» сюда НЕ входит — «хватит диджеить» это стоп.
_DJ_WORD = r"(?:ди-?дж[еэ](?:й|ем)|dj)"

#: Назначение персоны: «ты / будь / стань … диджей(ем) …». После слова —
#: НЕ запятая/вопрос/восклицание: «ты диджей?», «ты диджей, сделай громче».
#: «Ты и диджей X» — так STT записал «ты диджей X» (живой сет 23.12).
_PERSONA_RE = re.compile(
    r"(?<![\w-])(?:ты|будь|будешь|стань|станешь|побудь)\s+"
    r"(?:(?:и|теперь|сегодня|снова|опять|у\s+нас)\s+)?"
    + _DJ_WORD
    + r"(?![\w-])(?!\s*[,?!])",
    re.IGNORECASE,
)

#: Запуск сета без персоны: «запусти диджей-сет», «включи режим диджея».
_SET_START_RE = re.compile(
    r"(?<![\w-])(?:запусти|запускай|включи|включай|вруби|врубай|начни|"
    r"начинай|давай|устрой|замути)(?![\w-])[^.!?]{0,24}?"
    r"(?:ди-?дж[еэ]й[\s-]*с[еэ]т|dj[\s-]*с[еэ]т|dj[\s-]*set|диджейск\w*\s+с[еэ]т|"
    r"режим\w*\s+(?:ди-?дж[еэ]я|dj)|ди-?дж[еэ]й[\s-]*режим|dj[\s-]*режим|"
    r"dj[\s-]*mode)",
    re.IGNORECASE,
)

#: Имя персоны сразу после назначения: до « и », знака препинания или конца.
_PERSONA_NAME_RE = re.compile(
    r"\s+((?:[^\s,.!?]+\s*){1,4}?)(?=\s+и\s|\s*[,.!?]|\s*$)",
    re.IGNORECASE,
)

#: «у нас (сегодня|тут) …» — слова темы: их отрезок не делает реплику «не закрытой», саму тему выделяет ``dj_set``.
_THEME_RE = re.compile(
    r"у\s+нас\s+(?:сегодня\s+|тут\s+|здесь\s+)?([^.!?\n]{3,80})",
    re.IGNORECASE,
)

#: Слова, которые не выводят DJ-реплику за пределы закрытой грамматики.
_DJ_FILLER: FrozenSet[str] = _COMMON_FILLER | frozenset({
    "сет", "диджей", "dj", "set", "mode", "поехали", "погнали", "запускай",
    "запусти", "включай", "включи", "начинай", "начни", "врубай", "вруби",
    "играй", "зажигай", "качай", "устрой", "замути", "у", "нас", "сегодня",
    "теперь", "снова", "опять", "будь", "стань", "побудь", "диджеем",
    "диджейский", "диджея", "сэт", "сета", "сэта", "сетик", "сэтик",
})


def is_dj_request(user_input: Optional[str]) -> bool:
    """Юзер назначает DJ-персону или просит запустить DJ-сет.

    Узкий по построению: «диджей, сделай громче», «стоп диджей», «хватит
    диджеить», «выключи режим диджея», «кто такой диджей?» — НЕ DJ-запрос.
    """
    if not user_input:
        return False
    low = user_input.lower()
    return bool(_PERSONA_RE.search(low) or _SET_START_RE.search(low))


def _persona_span(text: str) -> Tuple[str, Optional[Tuple[int, int]]]:
    """Имя персоны (без хвостовых служебных слов) и занятый им отрезок."""
    assign = _PERSONA_RE.search(text)
    m = _PERSONA_NAME_RE.match(text, assign.end()) if assign else None
    if not m:
        return "", None
    name_words = m.group(1).split()
    # Без запятых (голос через STT): «ты диджей Снупдог давай сет» —
    # «давай сет» не часть имени.
    while name_words and name_words[-1].lower() in _DJ_FILLER:
        name_words.pop()
    if not name_words or name_words[0].lower() in ("и", "у"):
        return "", (assign.start(), assign.end())
    return " ".join(name_words), (assign.start(), m.end())


def extract_dj_persona(user_input: Optional[str]) -> str:
    """Персона из DJ-запроса с префиксом «диджей» («диджей Снупдог»); ``""`` — не нашлась. Имя — слова сразу после
    «ты диджей» до знака препинания, просьбы, темы, повода или длины сета («… давай сет», «… у нас сегодня …»); одни
    слова стиля («ты диджей рок») — стиль сета, а не имя."""
    text = split_set_length(user_input or "")[1]
    assign = _PERSONA_RE.search(text)
    name: List[str] = []
    for word in text[assign.end():].split() if assign else ():
        bare = word.strip(_PUNCTUATION)
        if not bare or bare.lower() in _PERSONA_STOP or bare.lower().startswith(_SET_MODE_STEMS):
            break
        name.append(bare)
        if not word.endswith(bare) or len(name) == _PERSONA_NAME_WORDS:
            break
    return "" if all(style_marks([w.lower() for w in name])) else persona_title(" ".join(name))


def dj_persona_span(text: str) -> Optional[Tuple[int, int]]:
    """Отрезок «ты диджей X» в реплике (назначение персоны с именем) или ``None``. Имя не заходит на ввод темы
    («ты диджей Робокс на тему космос» — имя «Робокс»). Его вырезает из темы ``theme_grounding.heard_theme``."""
    head, _theme = _theme_split(text)
    spoken = _THEME_RE.search(head)
    head = head[:spoken.start()] if spoken else head  # «ты диджей Снупдог у нас сегодня …» — имя до «у нас»
    name, span = _persona_span(head)
    assign = _PERSONA_RE.search(head)
    if name or not assign:
        return span
    rest = head[assign.end():]  # имя без границы («ты диджей вася вечеринка у меня») — одно слово после «диджей»
    word = next(iter(rest.split()), "")
    if not word or word.lower() in ("и", "у"):
        return span
    return assign.start(), assign.end() + rest.find(word) + len(word)


def _cut(text: str, spans: Sequence[Optional[Tuple[int, int]]]) -> str:
    out = text
    for span in sorted((s for s in spans if s), reverse=True):
        out = out[: span[0]] + " " + out[span[1]:]
    return out


#: Слова, после которых в DJ-реплике идёт тема сета: «… на тему космос»,
#: «… про космос» (ADR-0149 PR-6). Слова, не регексы (мораторий #3132).
_THEME_LEADS: FrozenSet[str] = frozenset({
    "тему", "тема", "темой", "тематику", "тематика", "тематикой", "про",
})
#: Они же - публично: тему после такого слова человек назвал сам (``theme_grounding.names_theme``, n605 М6).
THEME_LEADS: FrozenSet[str] = _THEME_LEADS


def _theme_split(text: str) -> Tuple[str, str]:
    """``(голова, тема)`` по первому вводу темы: «ты диджей X на тему космос» → («ты диджей X», «космос»)."""
    low = text.lower()
    found = [
        (i, i + len(pat))
        for lead in _THEME_LEADS
        for pat in (f" на {lead} ", f" {lead} ")
        for i in (low.find(pat),)
        if i >= 0
    ]
    if not found:
        return text, ""
    start, end = min(found)
    return text[:start], " ".join(_theme_words(text[end:]))


#: Слова перед названием стиля: «в стиле рейв» (ADR-0153 S1). Вместе со
#: словом стиля из темы и из «закрытости» реплики выпадают.
_STYLE_LEAD: FrozenSet[str] = frozenset({"в", "стиле", "стиль", "стилем"})


def _style_words(words: Sequence[str]) -> Tuple[str, List[str]]:
    """``(стиль, слова без «в стиле рейв»)``; стиля нет — ``("", слова)``. Слова стиля — ``theme.style_marks``:
    «синтвейв», «чиптюн» и «8 битный» (цифра отдельным словом, ADR-0153 S2) — стиль, а не тема."""
    marks = style_marks(words)
    style = next((st for st in marks if st), "")
    out: List[str] = []
    for word, mark in zip(words, marks):
        if mark:
            while out and out[-1] in _STYLE_LEAD:
                out.pop()
            continue
        out.append(word)
    return style, out


def _with_style(command: MediaCommand, text: str) -> MediaCommand:
    """DJ-команда со стилем из слов реплики; слова стиля убраны из темы."""
    style, _rest = _style_words(_theme_words(text))  # с цифрами: «8-битный» — стиль chiptune (ADR-0153 S2)
    if not style:
        return command
    theme = command.set_theme
    return replace(command, style=style, set_theme=" ".join(_style_words(_theme_words(theme))[1]) if theme else theme)


def _dj_command(text: str) -> MediaCommand:
    """DJ-команда со стилем (:func:`_with_style`); заказ сета с темой словами человека — закрыт
    (:func:`is_spoken_theme_set`)."""
    command = _dj_theme_command(text)
    if not (command.closed or command.set_theme) and is_spoken_theme_set(text):
        command = replace(command, closed=True)
    return _with_style(command, text)


def _dj_theme_command(text: str) -> MediaCommand:
    """DJ-команда: персона/тема/закрытость + ``set_theme``/``set_persona`` из «… на тему X»."""
    command = _dj_head_command(text)
    if _THEME_RE.search(text):  # «у нас сегодня …» — тема словами реплики, её выделяет dj_set
        return command
    head, theme = _theme_split(text)
    if not theme or not is_dj_request(head):
        return command
    head_command = _dj_head_command(head)
    if not head_command.closed:
        return command
    return replace(command, set_theme=theme, set_persona=head_command.persona)


def _dj_head_command(text: str) -> MediaCommand:
    """Персона и закрытость: реплика без «ты диджей X», «у нас …» и запуска сета — одни служебные слова и стиль."""
    name, persona_span = _persona_span(text)
    theme_m = _THEME_RE.search(text)
    start_m = _SET_START_RE.search(text)
    rest = _cut(text, [
        persona_span,
        theme_m.span() if theme_m else None,
        start_m.span() if start_m else None,
    ])
    words, _occasion = _split_occasion(_style_words(_theme_words(rest))[1])  # «сет для вечеринки» — повод
    closed = all(w in _DJ_FILLER or w in _STYLE_LEAD or w.isdigit() for w in words)  # «8-битный» — стиль, не имя
    return MediaCommand(intent=MediaIntent.DJ, closed=closed, persona=persona_title(name))


# ---------------------------------------------------------------------------
# Заказ по имени (issue #3176)
# ---------------------------------------------------------------------------
# Живой прогон 29.09: «поставь к Элизе» → модель ответила «Ставлю «К Элизе»,
# погнали» с ``tools=[]`` — заказ потерян, обещание соврало. Заставить
# MiniMax вызвать тул нельзя (ADR-0143), поэтому заказ по имени разбирает
# код. Разбор — по словам и наборам слов, без регексов (мораторий #3132):
# слова даёт ``_words`` выше, дальше только ``frozenset``.
#
# Грамматика лишь ПРЕДЛАГАЕТ название. Есть ли такая мелодия, решает база
# мелодий (``lookup_melody`` в ноде): не нашлась или совпала не целиком —
# реплика уходит в LLM, как раньше.

#: Повелительные глаголы заказа — первое значимое слово реплики.
_PLAY_NAMED_VERBS: FrozenSet[str] = frozenset({
    "поставь", "поставьте", "поставишь", "сыграй", "сыграйте", "сыграешь",
    "играй", "включи", "включите", "включишь", "давай", "давайте",
    "врубай", "врубайте", "вруби", "врубите", "заведи", "заведите",
    "заводи",
    # вежливые формы: «можешь поставить …», «не могли бы вы сыграть …»
    "поставить", "сыграть", "включить", "врубить", "завести",
})

#: Слова перед глаголом, не меняющие смысла заказа.
_PLAY_NAMED_LEAD_IN: FrozenSet[str] = frozenset({
    "ну", "а", "эй", "йо", "слушай", "робот", "пожалуйста", "плиз", "можешь",
    "можете", "могли", "мог", "могла", "бы", "ты", "вы", "будь", "добр",
    "добра", "добры", "будьте", "ка", "давай", "давайте",
})

#: Служебные слова между глаголом и названием и после названия.
_PLAY_NAMED_FILLER: FrozenSet[str] = frozenset({
    "ка", "мне", "нам", "пожалуйста", "плиз", "сейчас", "уже", "ну",
    "давай", "давайте", "поставь", "сыграй", "включи", "вруби",
})

#: Родовые слова «что играть»: песня/трек/жанр/настроение. Название из
#: одних таких слов — не название: «поставь музыку», «сыграй что-нибудь
#: весёлое», «включи клубный трек» идут в LLM (или в DJ-превью), как раньше.
#: Ведущие родовые слова перед названием срезаются: «поставь песню к элизе».
#: ``ORDER_WORDS`` — они же без жанров: что играть и какое; в заказе какой-нибудь
#: музыки — не тема (``engine_tools.club_theme``, #6997).
ORDER_WORDS: FrozenSet[str] = frozenset({
    "музыку", "музыка", "музычку", "музон", "музончик", "трек", "трэк",
    "треки", "бит", "биток", "биты", "песню", "песенку", "песни",
    "песня", "мелодию", "мелодийку", "мелодия", "композицию", "мотив",
    "тему", "тема", "темы", "микс", "сет", "плейлист", "радио", "звук", "что", "то",
    "нибудь", "либо", "чего", "какую", "какой", "какое", "какие", "любую",
    "любое", "любой", "свою", "своё", "свое", "мою", "нашу", "новую",
    "новое", "новый", "старую", "старое", "весёлое", "веселое", "весёлую",
    "веселую", "весёлый", "веселый", "грустное", "грустную", "спокойное",
    "спокойную", "бодрое", "бодрую", "энергичное", "энергичную",
    "танцевальное", "танцевальную", "клубное", "клубную", "клубный",
    "клубняк", "быстрое", "медленное", "красивое", "красивую", "эпичное",
    "эпичную", "лирическое", "романтичное", "диджей", "dj", "music", "фоном",
})
#: Жанры среди родовых слов: «включи техно» — не название, но, в отличие от :data:`ORDER_WORDS`, тема трека.
_GENRE_WORDS: FrozenSet[str] = frozenset({
    "рок", "джаз", "блюз", "рэп", "реп", "хип", "хоп", "техно", "хаус", "транс", "дабстеп", "диско",
    "поп", "попсу", "классику", "классическую", "электронику", "шансон",
    "металл", "панк", "фанк", "соул", "регги", "эмбиент", "чилл", "лоуфай",
    "драм", "бейс", "фонк",
})
_GENERIC_WORDS: FrozenSet[str] = ORDER_WORDS | _GENRE_WORDS

#: Слова, с которыми хвост — не название, а просьба с условием или
#: ссылкой на контекст: «сыграй песню ПРО зайчиков», «поставь В СТИЛЕ
#: Dre», «включи ЕГО снова», «давай Я спою», «поставь НА паузу». Такое
#: решает LLM.
_NOT_A_TITLE: FrozenSet[str] = frozenset({
    "про", "стиле", "типа", "похожее", "похожую", "похожий", "как", "вроде",
    "я", "мы", "он", "она", "они", "его", "её", "ее", "их", "это", "этого",
    "эту", "этот", "эта", "то", "так", "лучше", "потом", "дальше", "снова",
    "опять", "ещё", "еще", "заново", "сначала", "обратно", "назад",
    "прошлый", "прошлую", "предыдущий", "предыдущую", "следующий",
    "следующую", "другой", "другую", "другое", "паузу", "пауза",
    "таймер", "будильник", "напоминание", "поговорим", "поиграем",
    "посмотрим", "познакомимся", "не",
})

#: Сколько слов может занимать название («в пещере горного короля» — 4).
_MAX_TITLE_WORDS = 6

#: «Какую-нибудь»: слова заказа, которые не называют ни музыку, ни её характер.
_ANY_WORDS: FrozenSet[str] = frozenset({
    "что", "то", "чего", "нибудь", "либо", "какую", "какой", "какое", "какие", "любую", "любое", "любой", "фоном",
})

#: Слова, без которых родовой заказ — не про музыку («включи звук», «поставь
#: что-то»): ``REQUEST_MUSIC`` только с одним из них (ADR-0149 PR-6).
_MUSIC_NOUNS: FrozenSet[str] = frozenset({
    "музыку", "музыка", "музычку", "музон", "музончик", "трек", "трэк",
    "треки", "бит", "биток", "биты", "микс", "клубняк", "техно", "хаус",
    "транс", "диско", "электронику",
})


def _strip_lead_in(words: Sequence[str]) -> List[str]:
    """Срезать вежливое вступление до глагола заказа.

    «давай» — и вступление («давай сыграй X»), и глагол («давай к элизе»):
    срезается, только если за ним идёт ещё один глагол заказа.
    """
    out = list(words)
    while out and out[0] in _PLAY_NAMED_LEAD_IN:
        if out[0] in _PLAY_NAMED_VERBS and not (
            len(out) > 1 and out[1] in _PLAY_NAMED_VERBS
        ):
            break
        out.pop(0)
    return out


#: Ввод названия: «трек под названием калинка».
_TITLE_LEAD: List[str] = ["под", "названием"]
#: Название, которое начинается с родового слова: «новый год к нам мчится» — не «год к нам мчится» (#3609).
_NEW_YEAR: List[str] = ["новый", "год"]
#: Слова «тема» в заказе: «давай тему X», «включи сет на тему X» (#3410).
_THEME_WORDS: FrozenSet[str] = frozenset({"тему", "тема", "темы"})


def _split_theme_marker(tail: Sequence[str]) -> Tuple[Sequence[str], bool]:
    """``(хвост после слова «тема», было ли оно)``; без слова — хвост как есть."""
    for i, word in enumerate(tail):
        if word in _THEME_WORDS:
            return tail[i + 1:], True
    return tail, False


def _title_words(tail: Sequence[str]) -> List[str]:
    """Хвост после глагола без служебных слов по краям, ведущих родовых и ввода «под названием»."""
    out = list(tail)
    while out and out[:2] != _NEW_YEAR and (out[0] in _PLAY_NAMED_FILLER or out[0] in _GENERIC_WORDS):
        out.pop(0)
    if out[:2] == _TITLE_LEAD:
        out = out[2:]
    while out and out[-1] in _PLAY_NAMED_FILLER:
        out.pop()
    return out


def _is_untitled(title: Sequence[str]) -> bool:
    """Название не годится: длинное, условие/ссылка на контекст, громкость/стоп."""
    return (
        len(title) > _MAX_TITLE_WORDS
        or any(w in _NOT_A_TITLE or _word_class(w) is not None for w in title)
        or all(w in _GENERIC_WORDS for w in title)
    )


def _themed_command(tail: Sequence[str]) -> Optional[MediaCommand]:
    """«давай тему X» → ``PLAY_NAMED(name=X, themed=True)``; без слова «тема» — ``None``."""
    rest, themed = _split_theme_marker(tail)
    title = _title_words(rest)
    if not themed or not title or _is_untitled(title):
        return None
    return MediaCommand(
        intent=MediaIntent.PLAY_NAMED, closed=True, name=" ".join(title), themed=True
    )


def _play_named_command(words: Sequence[str]) -> MediaCommand:
    """«поставь / сыграй / включи <название>» → ``PLAY_NAMED`` с названием.

    Не заказ по имени (``NO_COMMAND``): нет глагола заказа первым словом;
    название пустое или из одних родовых слов («музыку», «что-нибудь
    весёлое», «клубный трек»); в хвосте громкость/стоп («сыграй X
    погромче» — решает LLM, #3125); в хвосте условие или ссылка на
    контекст (:data:`_NOT_A_TITLE`); слишком длинно для названия; какая-нибудь
    музыка «для/под» того, чего нет в занятиях (:mod:`.occasion_words`, их
    :func:`_parse_text` уже снял): «трек под дождём», «что-нибудь для души».
    """
    body = _strip_lead_in(words)
    if not body or body[0] not in _PLAY_NAMED_VERBS:
        return NO_COMMAND
    themed = _themed_command(body[1:])
    if themed is not None:
        return themed
    title = _title_words(body[1:])
    if title and title[0] in OCCASION_LEADS and "названием" not in body and _SOME_MUSIC.intersection(body[1:]):
        return NO_COMMAND
    if all(w in _GENERIC_WORDS for w in title):  # и пустое название
        return _request_music_command(body[1:])
    if len(title) > _MAX_TITLE_WORDS:
        return NO_COMMAND
    if any(w in _NOT_A_TITLE or _word_class(w) is not None for w in title):
        return NO_COMMAND
    return MediaCommand(
        intent=MediaIntent.PLAY_NAMED, closed=True, name=" ".join(title)
    )


def _request_music_command(tail: Sequence[str]) -> MediaCommand:
    """«поставь клубный трек» → ``REQUEST_MUSIC``: только родовые слова и хотя бы одно про музыку."""
    words = [w for w in tail if w not in _PLAY_NAMED_FILLER]
    if not words or len(words) > _MAX_TITLE_WORDS:
        return NO_COMMAND
    if not all(w in _GENERIC_WORDS for w in words) or not any(w in _MUSIC_NOUNS for w in words):
        return NO_COMMAND
    return MediaCommand(
        intent=MediaIntent.REQUEST_MUSIC, closed=True, name=" ".join(words)
    )


def _fixed_verb(words: Sequence[str]) -> List[str]:
    """Опечатка глагола заказа («сфграй», «свграй» → «сыграй», ADR-0157 §3.1): первое слово после вступления —
    одна ЗАМЕНА буквы в глаголе закрытого словаря с тем же окончанием: «сыграл» — не «сыграй», «выключи» (лишняя
    буква) — не «включи»."""
    out = list(words)
    i = next((k for k, w in enumerate(out) if w not in _PLAY_NAMED_LEAD_IN), len(out))
    if i < len(out) and out[i] not in _PLAY_NAMED_VERBS:
        word = out[i]
        verb = near(word, [v for v in _PLAY_NAMED_VERBS if len(v) == len(word) and v[-2:] == word[-2:]])
        out[i] = verb or word
    return out


def instrument_in(text: str) -> str:
    """Ключ ``knowledge.INSTRUMENTS`` из «на <инструменте>» в реплике (с опечатками STT) или ``""``."""
    return split_instrument(_words(extract_user_utterance(text)))[0]


def order_verb(user_input: str) -> str:
    """Глагол заказа реплики, как его прочёл :func:`parse_media_command` («сыграй», «включи»; опечатка исправлена), или
    ``""``: «сыграть» можно только музыку, «включить» — и свет, и сирену (#3609)."""
    words = _fixed_verb(_theme_words(_without_engine(extract_user_utterance(user_input))))
    body = _strip_lead_in(split_instrument(words)[1])
    return body[0] if body and body[0] in _PLAY_NAMED_VERBS else ""


def _instrument_command(words: Sequence[str]) -> Optional[MediaCommand]:
    """«сыграй Баха на балалайке» → ``PLAY_NAMED(name="баха", instrument="balalaika")``; «сыграй (что-нибудь) на
    арфе» → ``REQUEST_MUSIC`` с инструментом (ADR-0157 §3.1): слово инструмента — слот, не название, поэтому поиск
    по названию не промахивается на нём. Нет «на <инструменте>» или это не заказ — ``None``; заказ с инструментом, но
    без названия («на гитаре что-нибудь для Маши») — ``NO_COMMAND``."""
    instrument, rest = split_instrument(words)
    body = _strip_lead_in(rest)
    if not instrument or not body or body[0] not in _PLAY_NAMED_VERBS:
        return None
    if all(w in _GENERIC_WORDS or w in _PLAY_NAMED_FILLER for w in body[1:]):
        return MediaCommand(intent=MediaIntent.REQUEST_MUSIC, closed=True, instrument=instrument)
    command = _play_named_command(rest)
    if command.intent is not MediaIntent.PLAY_NAMED:
        return _more_command(words) or NO_COMMAND
    return replace(command, instrument=instrument)


#: Слова при названии стиля вместо «диджей-сета»: «включи рейв-сет», «поставь
#: эйсид музыку» (ADR-0153 S1).
_STYLE_SET_FILLER: FrozenSet[str] = _PLAY_NAMED_FILLER | frozenset({
    "сет", "сета", "сэт", "сэта", "диджей", "dj", "set", "диджейский", "музыку", "музыка",
    "музычку", "трек", "треки", "микс", "вечеринку", "вечеринка",
})


#: Слова «сет» и «диджей» (без «трек/музыку/микс»): клуб — стиль по умолчанию одиночного трека, поэтому «поставь клубный
#: трек» остаётся ``request_music``, а клубом сет становится со словом сета или темой (#3508).
_SET_NOUNS: FrozenSet[str] = frozenset({"сет", "сета", "сэт", "сэта", "set", "диджей", "dj", "диджейский"})


def _style_set_command(words: Sequence[str]) -> Optional[MediaCommand]:
    """«включи рейв», «давай эйсид на тему космос», «рейв-сет про котов» → DJ-сет стиля (ADR-0153 S1).

    Голова до ввода темы — слово стиля, глагол заказа и служебные слова, и
    ничего больше; иначе ``None`` (решают другие правила или LLM). Стиль —
    один на сет: такая реплика посреди сета начинает новый сет этого стиля.
    """
    body = _strip_lead_in(words)
    if body and body[0] in _PLAY_NAMED_VERBS:
        body = body[1:]
    lead = next((i for i, w in enumerate(body) if w in _THEME_LEADS), len(body))
    head = list(body[:lead])
    if head and head[-1] == "на":
        head.pop()
    style, rest = _style_words(head)
    if not style or any(w not in _STYLE_SET_FILLER and w not in _STYLE_LEAD for w in rest):
        return None
    if style == kn.DEFAULT_STYLE and lead == len(body) and not _SET_NOUNS.intersection(rest):
        return None  # «поставь клубный трек» — одиночный трек (request_music), не сет
    theme = _style_words(body[lead + 1:])[1]
    return MediaCommand(intent=MediaIntent.DJ, closed=True, style=style, set_theme=" ".join(theme))


#: Слово «сет» без «диджей»: «сыграй интерстеллар сэт», «сэтик про космос» (#3455). STT пишет и «сэт», и слитно
#: «лайвсет» (#6949: было «пьесой «лайвсет»»).
_SET_WORDS: FrozenSet[str] = frozenset({
    "сет", "сэт", "сета", "сэта", "сету", "сэту", "сетик", "сэтик", "сетика", "сэтика", "set",
    "лайвсет", "лайвсэт", "лайвсета", "лайфсет", "лайфсэт", "liveset",
})
#: Они же - публично: слово сета названо - слова после него человек назвал темой (``theme_grounding.names_theme``).
SET_WORDS: FrozenSet[str] = _SET_WORDS
#: Какая-нибудь музыка или сет, а не пьеса: «трек под дождём», «сет для души» — после них «под» и «для» не название.
_SOME_MUSIC: FrozenSet[str] = _MUSIC_NOUNS | _GENRE_WORDS | _ANY_WORDS | _SET_WORDS

#: Глаголы в начале заказа сета: глаголы заказа по имени и запуска сета.
_SET_VERBS: FrozenSet[str] = _PLAY_NAMED_VERBS | frozenset({
    "запусти", "запускай", "включай", "начни", "начинай", "устрой", "замути",
})


def _set_theme_words(head: Sequence[str], tail: Sequence[str]) -> Optional[List[str]]:
    """Тема заказа сета: слова до «сет» или после ввода темы («на тему X», «про X»); ``None`` — не заказ."""
    head = [w for w in head if w not in _GENERIC_WORDS and w not in _PLAY_NAMED_FILLER]
    lead = next((i for i, w in enumerate(tail) if w in _THEME_LEADS), None)
    if lead is None:
        theme, rest = head, list(tail)
    else:
        theme, rest = _title_words(tail[lead + 1:]), list(tail[:lead])
        if head:  # «сыграй X сет на тему Y» — две темы, решает LLM
            return None
    if any(w not in _PLAY_NAMED_FILLER and w != "на" for w in rest):
        return None
    if any(w in _NOT_A_TITLE or _word_class(w) is not None for w in head):
        return None
    return theme if len(head) <= _MAX_TITLE_WORDS else None


def _named_set_command(words: Sequence[str]) -> Optional[MediaCommand]:
    """«сыграй интерстеллар сэт», «включи сэт на тему космос», «сэтик про котов» → DJ-сет с темой (#3455).

    Реплика начинается с глагола заказа (или прямо со слова «сет»), дальше — тема и слово
    :data:`_SET_WORDS`, после него — только ввод темы или служебные слова. Тема — без слова «сет»
    и без слов стиля (стиль — в ``style``, как у «рейв на тему X»). Иначе ``None``.
    """
    body = _strip_lead_in(words)
    verb = bool(body) and body[0] in _SET_VERBS
    if verb:
        body = body[1:]
    at = next((i for i, w in enumerate(body) if w in _SET_WORDS), None)
    if at is None or (at > 0 and not verb):
        return None
    theme = _set_theme_words(body[:at], body[at + 1:])
    if theme is None:
        return None
    style, theme = _style_words(theme)
    return MediaCommand(intent=MediaIntent.DJ, closed=True, style=style, set_theme=" ".join(theme))


# ---------------------------------------------------------------------------
# Заказ сета, тема которого — слова человека (живой замер 06.10 19:08 UTC)
# ---------------------------------------------------------------------------
# «Ты диджей 8битный и нас сегодня вечеринка любителей денди и классической музыки замути сэт на 30 минут»:
# STT записал «и нас» вместо «у нас», тема не выделилась, реплика ушла в LLM — подгрузка скилла + dj_set, 14 с тишины
# до первого трека. Просьба одна — «замути сэт», остальное — тема. Тему из слов реплики выделяет dj_set
# (``engine.theme_grounding.heard_theme`` по скрытому ``heard_text``) — той же функцией, что на пути LLM.

#: Глаголы просьбы: второй такой глагол — вторая просьба («… замути сэт и поставь X»), решает LLM.
#: «давай» — вступление («давай замути сэт»), не просьба.
_ORDER_VERBS: FrozenSet[str] = (_SET_VERBS | _PLAY_NAMED_VERBS) - {"давай", "давайте"}
#: С ними слова реплики — не тема: отрицание, ссылка на контекст, условие (как у названия; «про» — ввод темы),
#: голос робота.
_NOT_THEME: FrozenSet[str] = (_NOT_A_TITLE - _THEME_LEADS) | _VOICE_WORDS
#: Классы слов громкости и стопа: «замути сэт погромче» — не только заказ сета.
_NOT_THEME_CLASSES: FrozenSet[str] = frozenset({"volume", "stop"})


#: Просьба продолжить сет (#3581, живой сет 12.10: «продолжай сэт» стал темой «продолжай» → хуки «Carry On»,
#: «Keep It Up»). Слово — не тема; без новой темы в реплике тема — тема последнего сета (``engine_tools.DjSetTool``).
SET_CONTINUE_WORDS: FrozenSet[str] = frozenset({
    "продолжай", "продолжайте", "продолжи", "продолжим", "продолжаем", "продолжить", "продолжение", "дальше",
    "ещё", "еще", "снова", "опять", "повтори",
})
#: «Вернись к сету», «верни сет» (#6949): тот же сет, а не новый на тему «верни». Отдельно от слов продолжения:
#: «верни Баха» — не «ещё Баха» (:data:`MORE_WORDS`).
SET_BACK_WORDS: FrozenSet[str] = frozenset({
    "верни", "верните", "вернуть", "вернись", "вернитесь", "вернемся", "вернёмся", "вернуться", "возвращай",
    "возвращайся", "возвращаемся", "обратно", "назад",
})

#: Смена стиля сета (#3593, живой сет 13.10: «переходим на Рок сэт тема таже» → тема «переходим таже» → Chicken Dance):
#: глагол смены — просьба, не тема; без новой темы тема — тема последнего сета.
SET_SWITCH_WORDS: FrozenSet[str] = frozenset({
    "переходим", "переходи", "переходите", "перейдем", "перейдём", "перейди", "перейти", "переходить",
    "переключи", "переключись", "переключимся", "переключай", "переключаемся", "переключить", "переключайся",
    "смени", "смените", "сменим", "сменить", "поменяй", "поменяем", "поменять", "измени", "изменим",
    "стиль", "стили", "стиля", "стилю", "тема", "тему", "темы", "темой", "только", "но",
})
#: «Тема та же» (#3593): слитное «таже» (так пишет STT), пара «та/тот/то/ту/те + же», «то же самое», «прежняя тема».
SET_SAME_WORDS: FrozenSet[str] = frozenset({
    "таже", "тотже", "же", "та", "тот", "то", "ту", "те", "самое", "такая", "такой", "такую", "прежняя",
    "прежний", "прежнюю", "прежней", "прежнее", "прежние", "старая", "старую", "старый", "старое", "старой",
})
_SAME_GLUED: FrozenSet[str] = frozenset({"таже", "тотже", "прежняя", "прежний", "прежнюю", "прежней", "прежнее",
                                        "прежние"})
_SAME_DEMONSTRATIVE: FrozenSet[str] = frozenset({"та", "тот", "то", "ту", "те", "такая", "такой", "такую"})
_OLD_WORDS: FrozenSet[str] = frozenset({"старая", "старую", "старый", "старое", "старой"})
_THEME_NOUNS: FrozenSet[str] = frozenset({"тема", "тему", "темы", "темой", "тематика", "тематику"})
#: Слова таблицы смены стиля, не глаголы: сами по себе «стиль»/«тема»/«но»/«только» смену не просят.
_THEME_AND_STYLE_NOUNS: FrozenSet[str] = frozenset({
    "стиль", "стили", "стиля", "стилю", "тема", "тему", "темы", "темой", "только", "но",
})

#: Просьба объявлять/комментировать треки сета («поставь сет из трёх треков, объявляй каждый», марафон-4 n605): это
#: способ подачи, а не тема - иначе «объявляй каждый» подменяла тему LLM «ночная дискотека» (#3845). Часть
#: :data:`SET_REQUEST_WORDS`.
SET_ANNOUNCE_WORDS: FrozenSet[str] = frozenset({
    "объявляй", "объявляйте", "объяви", "объявите", "объявлять", "анонсируй", "анонсируйте", "анонсировать",
    "комментируй", "комментируйте", "комментировать", "каждый", "каждого", "каждому", "каждым", "каждом", "каждая",
    "каждую", "каждое", "каждые", "каждых",
})

#: Слова просьбы о сете — не тема: глаголы заказа и запуска, «сет», обращение и назначение персоны, длина сета,
#: служебные. Одна таблица для грамматики и для темы из слов реплики (``theme_grounding.heard_theme``, 07.10). Стоп,
#: смена, «вместо него», вейк, связки - таблица ``rob_box_dialog.knowledge.MUSIC_SERVICE_WORDS`` (#4393: «останови
#: этот сет и поставь вместо него ночной рок» - не тема «останови и вместо него ночной»).
SET_REQUEST_WORDS: FrozenSet[str] = (
    _ORDER_VERBS | _SET_WORDS | _DJ_FILLER | LENGTH_WORDS | SET_CONTINUE_WORDS | SET_BACK_WORDS | SET_SWITCH_WORDS
    | SET_ANNOUNCE_WORDS | MUSIC_SERVICE_WORDS
) | {
    "давай", "давайте", "робот", "робби", "будешь", "станешь", "побудь", "диджеем", "диджея", "сэту", "сету",
    "сеты", "замутим", "замутить", "замутишь", "сделаешь", "организуй", "забабахай", "дай", "пусть",
    "можешь", "мы", "я", "наш", "наша", "наше", "нашу", "нашего",
    "таже", "тотже", "же", "самое", "прежняя", "прежний", "прежнюю", "прежней", "прежнее", "прежние",
}


#: Режим «сет» (ADR-0157 §2.1): слово сета, диджея или вечеринки. Основы — без регексов (мораторий #3132).
_SET_MODE_STEMS: Tuple[str, ...] = ("дидж", "вечеринк")
#: Где кончается имя диджея (:func:`extract_dj_persona`): слова просьбы о сете, ввод темы и стиля, предлоги.
_PERSONA_STOP: FrozenSet[str] = (SET_REQUEST_WORDS | _STYLE_LEAD | _THEME_LEADS
                                 | {"для", "под", "с", "со", "от", "из", "к"})
_PERSONA_NAME_WORDS = 3
_PUNCTUATION = " ,.!?;:…«»\"()"
#: Отказ от сета в той же реплике: «какой нахуй сэт», «без сета», «не сет».
_SET_NEGATION: FrozenSet[str] = frozenset({
    "не", "без", "никакой", "никакого", "никаких", "нахуй", "нафиг", "нахрен", "нах",
})


def asks_for_set(text: str) -> bool:
    """Человек просит сет: слово сета/диджея/вечеринки без отрицания перед ним или явный стиль («включи рейв»).
    Иначе заказ — одна пьеса (``mode=piece``, ADR-0157 §2.1): ``dj_set(start)`` по такой реплике отказывает
    (``engine_tools.NOT_A_SET_REQUEST``)."""
    words = _theme_words(extract_user_utterance(text))
    for i, word in enumerate(words):
        named = word in _SET_WORDS or word in _SET_NOUNS or word.startswith(_SET_MODE_STEMS)
        if named and not _SET_NEGATION.intersection(words[max(0, i - 2):i]):
            return True
    return bool(_style_words(words)[0])


def asks_same_theme(text: Optional[str]) -> bool:
    """«Тема та же» (#3593): «тема таже», «та же тема», «тот же», «то же самое», «прежняя», «старая тема»."""
    words = _theme_words(extract_user_utterance(text or ""))
    for i, word in enumerate(words):
        if word in _SAME_GLUED:
            return True
        if word == "же" and i > 0 and words[i - 1] in _SAME_DEMONSTRATIVE:
            return True
        if word in _OLD_WORDS and i + 1 < len(words) and words[i + 1] in _THEME_NOUNS:
            return True
    return False


def asks_to_keep_theme(text: Optional[str]) -> bool:
    """Человек меняет стиль, а не тему (#3593): «тема та же» или глагол смены стиля (:data:`SET_SWITCH_WORDS`
    «переходим», «переключись», «смени»). Названный в реплике жанр («на рок», «только техно») — новый стиль."""
    words = _theme_words(extract_user_utterance(text or ""))
    return asks_same_theme(text) or any(w in SET_SWITCH_WORDS and w not in _THEME_AND_STYLE_NOUNS for w in words)


def asks_to_continue_set(text: Optional[str]) -> bool:
    """В реплике просьба продолжить сет (:func:`asks_back_to_set`) или оставить тему прежней при смене стиля
    (:func:`asks_to_keep_theme`). Новая тема в той же реплике важнее — это решает ``dj_set`` по теме из слов
    реплики (``theme_grounding.heard_theme``)."""
    return asks_back_to_set(text) or asks_to_keep_theme(text)


def asks_back_to_set(text: Optional[str]) -> bool:
    """Просьба о том же сете: продолжить (:data:`SET_CONTINUE_WORDS`) или вернуться (:data:`SET_BACK_WORDS`)."""
    words = _theme_words(extract_user_utterance(text or ""))
    return any(w in SET_CONTINUE_WORDS or w in SET_BACK_WORDS for w in words)


def is_spoken_theme_set(text: str) -> bool:
    """Реплика — заказ сета и ничего больше: ровно одна просьба, и это «<глагол> сет» («замути сэт», «включи мне
    сет»); остальные слова — тема (и персона «ты диджей X»). Вопрос, отрицание, ссылка на контекст, громкость/стоп,
    вторая просьба — ``False``, решает LLM."""
    if "?" in text:
        return False
    words = _words(text)
    verbs = [i for i, w in enumerate(words) if w in _ORDER_VERBS]
    if len(verbs) != 1 or any(w in _NOT_THEME or _word_class(w) in _NOT_THEME_CLASSES for w in words):
        return False
    after = [w for w in words[verbs[0] + 1:] if w not in _PLAY_NAMED_FILLER]
    return bool(after) and after[0] in _SET_WORDS


def _spoken_set_command(text: str) -> Optional[MediaCommand]:
    """«ретро Mario Tetris замути сэт» → DJ-сет без темы в команде: тему из слов реплики решает dj_set."""
    if not is_spoken_theme_set(text):
        return None
    return _with_style(MediaCommand(intent=MediaIntent.DJ, closed=True), text)


# ---------------------------------------------------------------------------
# Точка входа
# ---------------------------------------------------------------------------


#: Предлог перед словом движка уходит вместе с ним: «на синтезаторе», «на Ренардо», «под синт».
_ENGINE_LEADS: FrozenSet[str] = frozenset({"на", "под"})


def _without_engine(text: str) -> str:
    """Реплика без слов движка (``rob_box_music.source.engine_words``) и их предлога: «сыграй калинку на
    синтезаторе» → «сыграй калинку», «включи клубняк вживую» → «включи клубняк»."""
    out = text or ""
    for _key, start, end in reversed(engine_words(out)):
        before = out[:start].rstrip()
        last = before.rsplit(" ", 1)[-1] if before else ""
        if last.lower() in _ENGINE_LEADS:
            before = before[:len(before) - len(last)]
        out = before + " " + out[end:]
    return " ".join(out.split())


#: Заказы музыки, где «на пять минут» — сколько звучать, а не слова названия (#3609). Срок у остального («выключи
#: музыку на пять минут», «сыграй что-нибудь на пять минут») читает LLM.
_TIMED_ORDERS: FrozenSet[MediaIntent] = frozenset({
    MediaIntent.PLAY_NAMED, MediaIntent.REQUEST_MUSIC, MediaIntent.GENERATE,
})


def parse_media_command(user_input: str) -> MediaCommand:
    """Разобрать реплику юзера (после wake-word) в медиакоманду. Слова движка («вживую», «на синтезаторе», «на
    Ренардо» — ``rob_box_music.source.blank_engine``) — путь, а не название и не тема: «включи клубняк вживую» —
    заказ клубного трека, а не мелодии «вживую» (rob_box_project#6949); путь по ним решает тул по ``heard_text``."""
    text = _without_engine(extract_user_utterance(user_input))
    if not text:
        return NO_COMMAND
    tracks, rest = split_set_length(text)  # «сет на 3 трека»: длину решает код, грамматика видит реплику без неё
    command = (_listed_set(rest) or _parse_text(rest)) if tracks else NO_COMMAND
    if command.intent is MediaIntent.DJ:
        return replace(command, tracks=tracks)
    seconds, order = split_play_time(text)  # «сыграй чардаш на пять минут»: срок слушает тул, название — без него
    timed = _parse_text(order) if seconds else NO_COMMAND
    if timed.intent in _TIMED_ORDERS:
        return timed
    command = _listed_set(text) or _parse_text(text)
    return NO_COMMAND if seconds and command.intent in _TIMED_ORDERS else command


def _listed_set(text: str) -> Optional[MediaCommand]:
    """«включи сет: Марио, Тетрис, Зельда» → DJ-сет, тема — перечисление как сказано (запятые нужны поиску по
    частям, ``engine.search.theme_parts``). Голова до двоеточия — закрытая DJ-команда без темы, иначе ``None``."""
    head, sep, listed = text.partition(":")
    listed = listed.strip(" .!?…")
    if not sep or not listed or all(w in _DJ_FILLER or w in _PLAY_NAMED_FILLER for w in _words(listed)):
        return None
    command = _parse_text(head)
    if command.intent is not MediaIntent.DJ or not command.closed or command.set_theme or _THEME_RE.search(head):
        return None
    return replace(command, set_theme=listed, set_persona=command.persona)


#: «Ещё <автор>» — слова :data:`SET_CONTINUE_WORDS` (одна таблица) без «повтори» (то же самое, а не другое).
MORE_WORDS: FrozenSet[str] = SET_CONTINUE_WORDS - {"повтори"}
#: Просят то же или сначала: «ещё раз Калинку» — повтор, а не следующая пьеса.
_MORE_REPEAT: FrozenSet[str] = frozenset({"раз", "раза", "разок", "заново", "сначала", "обратно", "назад", "повтори"})
#: Слова вокруг «ещё»: глаголы заказа и «играть/слушать», служебные.
_MORE_HEAD: FrozenSet[str] = _PLAY_NAMED_VERBS | _PLAY_NAMED_LEAD_IN | _PLAY_NAMED_FILLER | frozenset({
    "играть", "играем", "играйте", "слушать", "слушаем", "послушаем", "послушать", "поиграем", "ещё", "еще",
})
_MORE_MAX_TITLE = 3


def _more_title(words: Sequence[str]) -> Optional[List[str]]:
    """Название после слова продолжения: 1–3 слова, не родовые, без условия/ссылки на контекст и громкости/стопа."""
    title = [w for w in words if w not in _MORE_HEAD and w not in MORE_WORDS]
    if not title or len(title) > _MORE_MAX_TITLE or all(w in _GENERIC_WORDS for w in title):
        return None
    if any(w in (_NOT_A_TITLE - MORE_WORDS) or _word_class(w) is not None for w in title):
        return None
    return title


def _more_command(words: Sequence[str]) -> Optional[MediaCommand]:
    """«продолжай играть вагнера» / «ещё Баха» / «давай ещё Моцарта» → ``PLAY_NAMED(name="вагнера", more=True)``
    (#3599). Слово продолжения (:data:`MORE_WORDS`) в начале реплики, перед ним и после него — только глаголы заказа
    и служебные; остальное — автор/название (:func:`_more_title`). Без названия («продолжай», «ещё») и с «ещё раз»
    (повтор) — ``None``."""
    body = _strip_lead_in(words)
    at = next((i for i, w in enumerate(body) if w in MORE_WORDS), None)
    if at is None or any(w not in _MORE_HEAD for w in body[:at]) or any(w in _MORE_REPEAT for w in body):
        return None
    title = _more_title(body[at + 1:])
    if title is None:
        return None
    return MediaCommand(intent=MediaIntent.PLAY_NAMED, closed=True, name=" ".join(title), more=True)


#: «Что играет?»: вопросительное слово + слово про звучащее (классы слов, без регексов — мораторий #3132).
_NOW_QUESTION: FrozenSet[str] = frozenset({"что", "какой", "какая", "какое", "чего"})
_NOW_SUBJECT: FrozenSet[str] = frozenset({
    "играет", "звучит", "играешь", "играем", "крутишь", "крутится", "трек", "мелодия", "песня", "песенка",
    "музыка", "поставил", "включил"})
#: «Когда будет / где X?»: X — слова после вопроса без служебных.
_WHEN_QUESTION: FrozenSet[str] = frozenset({"когда", "где"})
_WHEN_FILLER: FrozenSet[str] = _COMMON_FILLER | frozenset({
    "робот", "робби", "будет", "будут", "заиграет", "заиграют", "сыграешь", "поставишь", "включишь", "их",
    "трек", "треки", "треков", "мелодия", "мелодии", "песня", "песни", "наконец", "мой", "моя", "мои", "то",
    "же", "уже", "опять", "снова"})
_NOW_MAX_WORDS = 7
#: Глагол-зачин перед вопросом «что играет»: «расскажи / скажи, что ты включил».
_NOW_LEAD: FrozenSet[str] = frozenset({"расскажи", "раскажи", "скажи", "подскажи", "напомни"}) | _COMMON_FILLER


def _now_question_words(words: Sequence[str]) -> List[str]:
    """Слова вопроса без обращения и зачина: «а что играет?», «а раскажи что ты сейчас включил» (#3613, живой TG
    13.10 — опечатка STT тоже)."""
    words = [w for w in words if w not in ("робот", "робби")]
    while words and words[0] in _NOW_LEAD and words[0] not in _NOW_QUESTION:
        words = words[1:]
    return words


def _now_playing_command(words: Sequence[str]) -> Optional[MediaCommand]:
    """Вопрос о сете: «что (сейчас) играет?» — ``NOW_PLAYING`` без имени; «когда будет Марио?», «где марио все его
    треки?» — ``NOW_PLAYING`` с ``name``."""
    words = _now_question_words(words)
    if not words or len(words) > _NOW_MAX_WORDS:
        return None
    if words[0] in _NOW_QUESTION and any(w in _NOW_SUBJECT for w in words[1:]):
        return MediaCommand(intent=MediaIntent.NOW_PLAYING)
    if words[0] in _WHEN_QUESTION:
        name = [w for w in words[1:] if w not in _WHEN_FILLER]
        if 0 < len(name) <= 3:
            return MediaCommand(intent=MediaIntent.NOW_PLAYING, name=" ".join(name))
    return None


#: Слова музыки в просьбе сочинить: без них «сочини сказку», «придумай имя» — не музыка (решает LLM).
_GEN_MUSIC_STEMS: Tuple[str, ...] = kn.SONG_STEMS + ("музык", "музон", "мелод", "трек", "бит", "инструментал",
                                                     "композиц", "вокал")
#: Ввод темы генерации: «про X», «о X», «на тему X».
_GEN_THEME_LEADS: FrozenSet[str] = _THEME_LEADS | frozenset({"о", "об", "обо"})
#: «своим / твоим голосом» — петь голосом робота; в тему не идут.
_ROBOT_VOICE_WORDS: FrozenSet[str] = frozenset({"своим", "твоим", "голосом"})
#: Голова «спой …» без слова музыки: родовые, служебные, «своим голосом», вторая просьба петь/сыграть.
_SING_HEAD: FrozenSet[str] = _GENERIC_WORDS | _PLAY_NAMED_FILLER | _COMMON_FILLER | _ROBOT_VOICE_WORDS | frozenset({
    "сыграй", "сыграть", "что", "нибудь", "мне", "нам"})
#: Много треков в голове просьбы сочинить («сочини новые треки / сет под тему X») — сет генерации, не один трек (#3775).
_GEN_SET_WORDS: FrozenSet[str] = frozenset({
    "треки", "треков", "сет", "сэт", "сета", "сэта", "мелодии", "мелодий", "композиции", "композиций", "инструменталы",
    "инструменталов"})
#: Тема со ссылкой на контекст («спой об этом») — не тема, решает LLM.
_GEN_CONTEXT_REFS: FrozenSet[str] = frozenset({"это", "этом", "этого", "том", "нем", "нём", "ней", "них", "него"})
_GEN_MAX_HEAD = 6
_GEN_MAX_THEME = 12


def _sing_command(words: Sequence[str]) -> Optional[MediaCommand]:
    """«спой / сочини / сгенерируй (песню) (про X)» → ``GENERATE`` (ADR-0150 §9.1 ревизия 5, #3696): класс действия по
    словам человека решает код — эпизод Б 20.10 «спой песенку про стрижей и ежей» LLM отдала ``music_library`` ×8.

    Глагол — основы ``knowledge.SOURCE_ASK_STEMS`` (``vocal``, ``own``, ``generated``) первым словом после вступления.
    «Сочини/придумай» — только со словом музыки; «спой» без слова музыки — голова из :data:`_SING_HEAD` («спой
    калинку», «спой со мной» — ``None``, решает LLM). «Сгенерируй …» — как раньше (ADR-0158 PR-3), любая голова.
    ``kind``: петь (глагол «спой», слово «песня», «своим голосом») — ``robot_song``, много треков
    (:data:`_GEN_SET_WORDS`) — ``set``, иначе ``instrumental``;
    тема — слова после :data:`_GEN_THEME_LEADS`. Путь (кэш, генерация, синтез, отказ) решает ``generate_music``."""
    body = list(itertools.dropwhile(lambda w: w in _PLAY_NAMED_LEAD_IN, words))  # «давай спой»
    verb = _gen_verb(body[0]) if body else ""
    if not verb:
        return None
    head, theme = _gen_split(body[1:])
    if theme is None or not _gen_head_ok(verb, head):
        return None
    vocal = verb == "vocal" or _ROBOT_VOICE_WORDS.intersection(head) or any(w.startswith(kn.SONG_STEMS) for w in head)
    kind = "robot_song" if vocal else "set" if _GEN_SET_WORDS.intersection(head) else "instrumental"
    return MediaCommand(intent=MediaIntent.GENERATE, closed=True, kind=kind, name=" ".join(theme))


def _gen_verb(word: str) -> str:
    """Вид глагола генерации — ключ ``knowledge.SOURCE_ASK_STEMS`` (``vocal``/``generated``/``own``) или «». Записи
    таблицы без «ё» («споешь»): слово сверяется так же. Глаголы пения (``vocal`` = ``SING_VERBS``) — точные слова, не
    начало слова: «спойлер», «пойдём» — не пение (ревью #4071 круг 2 NIT-4); остальные — основы."""
    word = word.replace("ё", "е")
    if word in kn.SOURCE_ASK_STEMS["vocal"]:
        return "vocal"
    return next((key for key in ("generated", "own") if word.startswith(kn.SOURCE_ASK_STEMS[key])), "")


def _gen_split(tail: Sequence[str]) -> Tuple[List[str], Optional[List[str]]]:
    """``(голова, тема)`` после глагола: тема — после ввода темы, без «своим голосом» и служебных в конце; ``None``
    — тема пустая при вводе («спой про»), длинная или ссылается на контекст («спой об этом»)."""
    lead = next((i for i, w in enumerate(tail) if w in _GEN_THEME_LEADS), len(tail))
    theme = [w for w in tail[lead + 1:] if w not in _ROBOT_VOICE_WORDS]
    while theme and theme[-1] in _PLAY_NAMED_FILLER:
        theme.pop()
    if (lead < len(tail) and not theme) or len(theme) > _GEN_MAX_THEME or _GEN_CONTEXT_REFS.intersection(theme):
        return list(tail[:lead]), None
    return list(tail[:lead]), theme


def _gen_head_ok(verb: str, head: Sequence[str]) -> bool:
    """Голова просьбы: «сгенерируй» — любая; со словом музыки — любая; «спой» — из :data:`_SING_HEAD`."""
    if len(head) > _GEN_MAX_HEAD:
        return False
    if verb == "generated" or any(w.startswith(_GEN_MUSIC_STEMS) or w in _GEN_SET_WORDS for w in head):
        return True
    return verb == "vocal" and set(head) <= _SING_HEAD


_LIBRARY_STEM = "библиотек"
#: Глаголы «включи из библиотеки»: заказа по имени и поиска.
_LIBRARY_PLAY_VERBS: FrozenSet[str] = _PLAY_NAMED_VERBS | frozenset({"найди", "найдите", "поищи", "отыщи"})
#: «что у тебя в библиотеке», «покажи библиотеку» — список.
_LIBRARY_LIST_WORDS: FrozenSet[str] = _COMMON_FILLER | frozenset({
    "что", "какие", "какая", "какой", "какое", "есть", "лежит", "лежат", "хранится", "хранятся", "покажи",
    "перечисли", "расскажи", "скажи", "у", "тебя", "твоей", "твоя", "моей", "нашей", "из", "в", "во", "там", "трек", "треки", "треков",
    "песни", "песен", "музыка", "музыки"})
#: Служебные слова заказа из библиотеки: в запрос поиска не идут.
_LIBRARY_FILLER: FrozenSet[str] = _PLAY_NAMED_FILLER | _COMMON_FILLER | _GENERIC_WORDS | frozenset({
    "из", "в", "во", "у", "тебя", "твоей", "моей", "нашей", "своей", "про", "о", "об", "под", "названием"})


def _library_command(words: Sequence[str]) -> Optional[MediaCommand]:
    """Реплика со словом «библиотека» (#3696): «включи (X) из библиотеки» → ``LIBRARY(kind=play, name=X)``; «что у
    тебя в библиотеке» → ``LIBRARY(kind=list)``. Трек выбирает код, не LLM."""
    if not any(w.startswith(_LIBRARY_STEM) for w in words):
        return None
    body = list(itertools.dropwhile(lambda w: w in _PLAY_NAMED_LEAD_IN, words))
    if body and body[0] in _LIBRARY_PLAY_VERBS:
        return _library_play([w for w in body[1:] if not w.startswith(_LIBRARY_STEM)])
    if body and all(w in _LIBRARY_LIST_WORDS or w.startswith(_LIBRARY_STEM) for w in body):
        return MediaCommand(intent=MediaIntent.LIBRARY, closed=True, kind="list")
    return None


def _library_play(rest: Sequence[str]) -> Optional[MediaCommand]:
    """Запрос поиска — слова вне служебных; условие/ссылка на контекст, громкость/стоп, длинный — ``None`` (LLM)."""
    query = [w for w in rest if w not in _LIBRARY_FILLER]
    if len(query) > _MAX_TITLE_WORDS or any(w in _NOT_A_TITLE or _word_class(w) is not None for w in query):
        return None
    return MediaCommand(intent=MediaIntent.LIBRARY, closed=True, kind="play", name=" ".join(query))


#: Слова о занятии после него: «под чтение новой книги»; длиннее — решает LLM.
_MAX_OCCASION_TAIL = 2
#: До повода только обращение и глагол: «под работу включи техно», «включи под работу что-нибудь» — дальше сам заказ.
_ORDER_HEAD: FrozenSet[str] = _SET_VERBS | _PLAY_NAMED_LEAD_IN | _PLAY_NAMED_FILLER
_ORDER_RESUMES: FrozenSet[str] = _GENERIC_WORDS | _PLAY_NAMED_FILLER | _THEME_LEADS


def _lead_at(words: Sequence[str], leads: FrozenSet[str]) -> int:
    """Место первого слова из ``leads``; «на» перед ним — его часть: «на тему»."""
    lead = next((i for i, w in enumerate(words) if w in leads), len(words))
    return lead - 1 if 0 < lead < len(words) and words[lead - 1] == "на" else lead


def _order_resumes(after: Sequence[str]) -> int:
    """Где после занятия снова идёт заказ: «для танцев про космос» — с «про», «под работу на балалайке» — с «на».
    Слова до этого места — про занятие: «под чтение книги»."""
    starts = [_lead_at(after, _ORDER_RESUMES)]
    for rest in (split_instrument(after)[1], _style_words(after)[1]):  # слот инструмента, слова стиля
        starts.append(next((i for i, (a, b) in enumerate(itertools.zip_longest(after, rest)) if a != b), len(after)))
    return min(starts)


def _split_occasion(words: Sequence[str]) -> Tuple[List[str], List[str]]:
    """``(заказ без повода, повод с предлогом)``: «сыграй калинку под работу на балалайке» → «сыграй калинку на
    балалайке» и «под работу» (#6997). Повода нет, он длинный или после него вторая просьба — слова как есть."""
    words = list(words)
    first, last = occasion_span(words)
    before, after = words[:first], words[last:]
    if all(w in _ORDER_HEAD for w in before):
        return before + after, words[first:last]
    resumes = _order_resumes(after)
    if resumes > _MAX_OCCASION_TAIL or any(w in _ORDER_VERBS for w in after):
        return words, []
    if resumes and not any(w in _SET_VERBS for w in before):
        return words, []
    return before + after[resumes:], words[first:last] + after[:resumes]


def _theme_tail(words: Sequence[str]) -> Tuple[List[str], List[str], List[str]]:
    """``(заказ, ввод темы, тема)``: «музыку на тему космоса» → «музыку», «на тему», «космоса»."""
    start = _lead_at(words, _THEME_LEADS)
    end = start + (2 if words[start:start + 1] == ["на"] else 1)
    return list(words[:start]), list(words[start:end]), _title_words(words[end:])


def _music_name(head: Sequence[str]) -> List[str]:
    """Слова заказа какой-нибудь музыки: «клубный бит», «что-нибудь бодрое» → «музыку». Не музыка («звук», «таймер») —
    пусто."""
    nouns = [w for w in head if w not in _ANY_WORDS and not is_attribute(w)]
    if any(w not in _GENERIC_WORDS for w in head) or (nouns and not _MUSIC_NOUNS.intersection(nouns)):
        return []
    return [w for w in head if w not in _ANY_WORDS] if nouns else ["музыку"]


def _occasion_request(order: Sequence[str], occasion: Sequence[str]) -> MediaCommand:
    """Какая-нибудь музыка под занятие → ``REQUEST_MUSIC`` с настроением: «включи музыку под работу», «поставь
    что-нибудь бодрое для тренировки», «включи под сон», «музыку для танцев про космос». Не музыка («звук», «таймер»)
    или тема, которая не название, — ``NO_COMMAND``."""
    body = _strip_lead_in(order)
    if not body or body[0] not in _PLAY_NAMED_VERBS or any(_word_class(w) == "stop" for w in occasion):
        return NO_COMMAND
    asked, lead, theme = _theme_tail(body[1:])
    head = [w for w in asked if w not in _PLAY_NAMED_FILLER]
    name = _music_name(head)
    if not name or (lead and _is_untitled(theme)) or (not head and body[0] in ("давай", "давайте")):
        return NO_COMMAND
    return MediaCommand(intent=MediaIntent.REQUEST_MUSIC, closed=True, name=" ".join([*name, *occasion, *lead, *theme]),
                        mood=occasion_mood(head, occasion))


def _with_occasion(command: MediaCommand, order: Sequence[str], occasion: Sequence[str]) -> MediaCommand:
    """Команда заказа с поводом: сету и названной пьесе он ничего не меняет (они уже разобраны без него),
    какой-нибудь музыке даёт настроение. Громкость или стоп в той же реплике («калинку под работу погромче») — LLM."""
    if not occasion or command.intent is MediaIntent.GENERATE:
        return command
    if command.instrument and command.intent is MediaIntent.REQUEST_MUSIC:
        return replace(command, mood=occasion_mood(order, occasion))
    if command.intent in (MediaIntent.DJ, MediaIntent.PLAY_NAMED):
        return NO_COMMAND if any(_word_class(w) in _NOT_THEME_CLASSES for w in occasion) else command
    return _occasion_request(order, occasion)


def _parse_text(text: str) -> MediaCommand:
    """Разбор реплики без длины сета и перечисления (:func:`parse_media_command`)."""
    if is_dj_request(text):
        return _dj_command(text)
    words = _words(text)
    stop = _stop_command(words)
    if stop.intent is not MediaIntent.NONE:
        return stop
    now = _library_command(words) or _now_playing_command(words)
    if now is not None:
        return now
    theme_words = _fixed_verb(_theme_words(text))  # заказ сета: цифры темы остаются словами (mambo nr 5, #3460)
    # заказ по имени — тоже с цифрами: «сыграй 1812 Overture» искал «overture» (06.10)
    order, occasion = _split_occasion(theme_words)
    command = (_sing_command(theme_words) or _style_set_command(order) or _named_set_command(order)
               or _spoken_set_command(text)
               or _instrument_command(order) or _more_command(order)
               or _play_named_command(order))
    return _with_occasion(command, order, occasion)


__all__ = [
    "MORE_WORDS",
    "MUSIC_STOP_COMMAND_RE",
    "MUSIC_STOP_OVERRIDES",
    "MediaCommand",
    "MediaIntent",
    "NO_COMMAND",
    "ORDER_WORDS",
    "SET_BACK_WORDS",
    "SET_CONTINUE_WORDS",
    "SET_REQUEST_WORDS",
    "SET_SAME_WORDS",
    "SET_SWITCH_WORDS",
    "asks_back_to_set",
    "asks_same_theme",
    "asks_to_keep_theme",
    "asks_to_continue_set",
    "asks_for_set",
    "dj_persona_span",
    "extract_dj_persona",
    "extract_user_utterance",
    "instrument_in",
    "is_dj_request",
    "is_music_stop_command",
    "is_spoken_theme_set",
    "order_verb",
    "parse_media_command",
]
