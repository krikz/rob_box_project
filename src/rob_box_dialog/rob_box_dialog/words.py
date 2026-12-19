"""Сверка текста со словами :mod:`.knowledge` по границам слов (ADR-0150 §4.2, §6.3).

Граница слова здесь — не буква, не цифра и не дефис: «работает» не содержит вейка «бот», а «робота-диджея»
(речь о роботе, не к нему) не содержит вейка «робота». Подстрочного матча нет: «захватит» — не «хватит».
"""

from __future__ import annotations

import functools
import itertools
import re
from dataclasses import dataclass, replace
from typing import Any, Dict, FrozenSet, Mapping, Optional, Sequence, Set, Tuple

from rob_box_dialog import knowledge as _kn
from rob_box_dialog.knowledge import (
    APPROACH_PROMISE_AFTER,
    APPROACH_PROMISE_HEADS,
    ASK_LEAD_SKIP,
    CHAT_REFERENCE_LEADS,
    CHAT_ROBOT_ACT_VERBS,
    CHAT_ROBOT_ASK_FORMS,
    CHAT_TOPIC_MARKERS,
    CLAIM_HEAD_LEADS,
    DONE_CLAIMS,
    GOING_CLAIMS,
    GOING_PROMISE_AFTER,
    GOING_PROMISE_HEADS,
    GOING_PROMISE_UNLESS,
    INTRO_ADJECTIVE_ENDINGS,
    INTRO_GREETING_WORDS,
    INTRO_NOT_A_NAME,
    KNOWN_FIRST_NAMES,
    LISTEN_ONLY_FORMS,
    MUSIC_OFF_FILLER,
    MUSIC_OFF_NEAR,
    MUSIC_OFF_NEGATION,
    MUSIC_OFF_OBJECT_FORMS,
    MUSIC_OFF_OBJECT_STEMS,
    MUSIC_MUTE_WORDS,
    MUSIC_OFF_WORDS,
    MUSIC_PROMISE_WINDOW,
    MUSIC_PROMISES,
    MUSIC_SILENCE_CLAIM_HEADS,
    MUSIC_SILENCE_CLAIM_LEADS,
    MUSIC_SILENCE_RETELL_LEADS,
    MUSIC_STOP_CLAIM,
    MUSIC_STOP_CLAIM_UNLESS,
    MUSIC_STOP_UNWOKEN_FORMS,
    NAME_CASE_MIN_STEM,
    NAME_CASE_STEMS,
    NAME_CASE_SURE_TAILS,
    NAME_CASE_TAILS,
    QUESTION_LEADS,
    REACH_END_OR_NEXT,
    REACH_NEXT,
    RECORDING_CLAIMS,
    REPLY_INTRO_PHRASES,
    REPLY_NOT_A_NAME,
    REPLY_VERB_ENDINGS,
    REQUEST_LEADS,
    SEARCH_PROMISES,
    SELF_MEMORY_ASK,
    SILENCE_NOUN_FILLER,
    SILENCE_NOUN_FORMS,
    SILENCE_WORDS,
    STOP_LEAD_WORDS,
    STOP_QUESTION_PARTICLES,
    STOP_REST_VERBS,
    STOP_SCOPE,
    STOP_WORDS,
    THEME_SWITCH_ASK,
    THEME_SWITCH_VAGUE,
    TIER1_POLICY,
    VOICE_PROMISES,
    VOICE_STEP,
    VOLUME_DEGREE_WORDS,
    VOLUME_LEVEL_WORDS,
    VOLUME_STEMS,
    WAKE_SLIP_AMBIGUOUS,
    WAKE_SLIP_GATES,
    WAKE_SLIP_NEVER,
    WAKE_SLIP_PLURAL,
    WAKE_SLIP_POLITE,
    WAKE_SLIP_TARGETS,
    WAKE_SLIP_VARIANTS,
    WHERE_AT_ENDINGS,
    WHERE_AT_FORMS,
    WHERE_TO_ADVERBS,
    WHERE_TO_ENDINGS,
    WHERE_TO_LAST_LETTERS,
    WHERE_TO_NOT_A_PLACE,
    WHERE_TO_OR_AT,
    WHERE_TO_TOWARDS,
    MusicPromise,
    SlipGate,
)

_LEFT = r"(?<![\w-])"
_RIGHT = r"(?![\w-])"
_TOKEN = re.compile(r"[\w-]+")
#: Знак между словами, который делит хвост стопа на части (``STOP_SCOPE``): «хватит читать, музыку не выключай».
_CLAUSE_BREAK = re.compile(r"[,.;:!?—–]")

#: Вердикты :func:`stop_verdict` (В19): ясная стоп-команда, спорная (стоп-слово внутри другой команды), нет стопа.
STOP_CLEAR = "clear"
STOP_DISPUTED = "disputed"
STOP_NONE = "none"


def _wake_table(wake_words: Optional[Sequence[str]]) -> Tuple[str, ...]:
    """Таблица вейков правила: переданная хостом (профиль продукта), иначе умолчание ядра - нейтральное, без вейков
    (``knowledge.WAKE_WORDS_WITHOUT_PROFILE``, ADR-0167 §2.4). Читается в момент вызова."""
    return _kn.WAKE_WORDS_WITHOUT_PROFILE if wake_words is None else tuple(wake_words)


@functools.lru_cache(maxsize=64)
def _pattern(words: Tuple[str, ...], tail: str) -> "re.Pattern[str]":
    alternation = "|".join(re.escape(w) for w in words)
    return re.compile(f"{_LEFT}({alternation}){tail}", re.IGNORECASE)


def has_wake_word(text: str, wake_words: Optional[Sequence[str]] = None) -> bool:
    """Есть ли в ``text`` вейк-слово отдельным словом. Пустой список — режим «без вейка»: всё адресовано."""
    words = _wake_table(wake_words)
    if not words:
        return True
    return bool(_pattern(words, _RIGHT).search(text or ""))


def strip_wake_word(text: str, wake_words: Optional[Sequence[str]] = None) -> str:
    """Убрать ПЕРВОЕ вейк-слово (в любом месте фразы) вместе с пунктуацией и пробелами после него."""
    words = _wake_table(wake_words)
    if not words:
        return (text or "").strip()
    return _pattern(words, _RIGHT + r"[.,!?\s]*").sub("", text or "", count=1).strip()


def wake_addresses(text: str, wake_words: Optional[Sequence[str]] = None) -> bool:
    """Зовёт ли вейк робота (rob_box_project#6124): во фразе короче ``knowledge.WAKE_EDGE_PHRASE_WORDS`` слов - вейк
    где угодно (:func:`has_wake_word`); в длинной - только вейк, задевающий первые или последние
    ``knowledge.WAKE_EDGE_WORDS`` слов: «…и робот впервые испытал одиночество…» посреди рассказа - не обращение.
    Пустая таблица вейков - режим «без вейка»: всё адресовано."""
    tokens = _TOKEN.findall(text or "")
    words = _wake_table(wake_words)
    if not words or len(tokens) < _kn.WAKE_EDGE_PHRASE_WORDS:
        return has_wake_word(text, wake_words)
    joined = " ".join(tokens)
    tail = len(tokens) - _kn.WAKE_EDGE_WORDS
    for match in _pattern(words, _RIGHT).finditer(joined):
        first, last = joined.count(" ", 0, match.start()), joined.count(" ", 0, match.end())
        if first < _kn.WAKE_EDGE_WORDS or last >= tail:
            return True
    return False


def forward_meter_asked(text: str, wake_words: Sequence[str]) -> bool:
    """Точная команда с настоящим вейком в начале исходной фразы. Кавычки и вопрос сохраняются."""
    text = text.lstrip()
    wake = _pattern(tuple(wake_words), _RIGHT).match(text) if wake_words else None
    if wake is None:
        return False
    body = text[wake.end():].lstrip().removeprefix(",").strip()
    if body.endswith((".", "!")):
        body = body[:-1]
    return name_tokens(body) == _kn.FORWARD_METER_WORDS and all(char.isalpha() or char.isspace() for char in body)


def _distance(a: str, b: str) -> int:
    """Расстояние Левенштейна (вставка, удаление, замена по 1)."""
    row = list(range(len(b) + 1))
    for i, ca in enumerate(a, 1):
        prev, row[0] = row[0], i
        for j, cb in enumerate(b, 1):
            prev, row[j] = row[j], min(row[j] + 1, row[j - 1] + 1, prev + (ca != cb))
    return row[-1]


def _slip_kind(token: str) -> str:
    """Что за первое слово фразы: ``wake`` (искажённый вейк), ``gated`` (настоящее слово — будит, только если
    открыты ворота) или ``""``. Граница: «роботу» и неизвестные слова на расстоянии ≤ 1 (до 5 букв) /
    ≤ 2 от «робот/робокс/роббокс» — вейк; «работа/рада/роботы» — за воротами; остальные формы «робот» — никогда."""
    word = token.lower().replace("ё", "е")
    if word in WAKE_SLIP_NEVER:
        return ""
    if word in WAKE_SLIP_VARIANTS:
        return "wake"
    if word in WAKE_SLIP_AMBIGUOUS or word in WAKE_SLIP_PLURAL:
        return "gated"
    limit = 1 if len(word) <= 5 else 2
    near = len(word) >= 5 and word[0] == "р" and any(_distance(word, t) <= limit for t in WAKE_SLIP_TARGETS)
    return "wake" if near else ""


def _is_cue(token: str, gate: SlipGate) -> bool:
    return token in gate.forms or token.startswith(gate.stems)


def _gate_cue(tail: Sequence[str], gate: SlipGate) -> bool:
    """Есть ли в ``tail`` (всё, что идёт за ведущим словом) знак ворот: слово целиком из ``forms`` или начинающееся с
    основы из ``stems``. Ворота без знака пропускают всегда. ``gate.reach`` - где искать: в ближайших ``gate.window``
    словах (по умолчанию ``WAKE_SLIP_CUE_WINDOW``) либо только сразу за ведущим, не считая вежливых слов
    (``REACH_NEXT``); ``REACH_END_OR_NEXT`` пропускает и фразу, которая кончилась на ведущем."""
    if not (gate.forms or gate.stems):
        return True
    if gate.reach not in (REACH_NEXT, REACH_END_OR_NEXT):
        return any(_is_cue(t, gate) for t in tail[:gate.window])
    rest = tuple(itertools.dropwhile(lambda t: t in WAKE_SLIP_POLITE, tail))
    if not rest:
        return gate.reach == REACH_END_OR_NEXT
    return _is_cue(rest[0], gate)


def _gate_lead(token: str, gate: SlipGate) -> bool:
    """Ведущее слово ворот: слово целиком из ``leads`` либо основа из ``lead_stems`` с окончанием из ``lead_endings``
    («ускор» + «ь», «быстр» + «ее»; «ускоряются» и «быстро» - не просьба)."""
    return gate.open_lead or token in gate.leads or any(
        token.startswith(stem) and token[len(stem):] in gate.lead_endings for stem in gate.lead_stems)


def _gates_at(tokens: Sequence[str], music_playing: bool, music_only: bool = False) -> bool:
    """Открыта ли хоть одна из ворот ``WAKE_SLIP_GATES`` на фразе ``tokens``. Ворота правки музыки (``under_music``) в
    счёт идут, только пока музыка играет; ``music_only`` - смотрим одни они (за наречием-приставкой, :func:`_gate_prefix`).
    """
    if not tokens:
        return False
    for gate in WAKE_SLIP_GATES:
        if (gate.under_music and not music_playing) or (music_only and not gate.under_music):
            continue
        if not _gate_lead(tokens[0], gate):
            continue
        if _gate_prefix(tokens[1:], gate, music_playing) if gate.prefix else _gate_cue(tokens[1:], gate):
            return True
    return False


def _gate_prefix(tail: Sequence[str], gate: SlipGate, music_playing: bool) -> bool:
    """Ворота наречия-приставки (``gate.prefix``: «ещё», «снова»): дальше ворота правки музыки проверяются заново с
    того, что идёт после приставки и вежливых слов («ещё чуть быстрее» = «быстрее»). Приставка ничего не решает сама:
    «ещё быстрее нас считают» и «ещё громче всех» закрыты, как «быстрее нас считают» и «громче всех»."""
    rest = tuple(itertools.dropwhile(lambda t: t in WAKE_SLIP_POLITE, tail))
    return _gates_at(rest, music_playing, music_only=True)


def _gates_open(rest: str, music_playing: bool = False) -> bool:
    """Открыты ли ворота за искажённым словом: первое слово остатка (ё → е, как в таблицах) - ведущее ворот и знак ворот
    есть там, где велит ворота (``SlipGate.reach``: в ближайших ``window`` словах, сразу за ведущим, либо фраза
    кончилась на нём); ведущим может быть любое слово (``open_lead``) или наречие-приставка (``prefix``), за которой
    ворота правки проверяются заново. Ворота правки музыки и стопа (``under_music``) - только пока музыка играет.
    Единственное правило для «работа/рада/роботы»: таблицы в :data:`rob_box_dialog.knowledge.WAKE_SLIP_GATES`."""
    return _gates_at(name_tokens(rest), music_playing)


def slipped_wake_rest(text: str, wake_words: Optional[Sequence[str]] = None, *,
                      music_playing: bool = False) -> Optional[str]:
    """Первое слово фразы — искажённый STT вейк («роботу дали», «работа тишина», «рада слушай дальше», «роботы еще
    куплет добавь», «работа как меня зовут», под музыкой — «роботы ускорь темп»): остаток фразы после него, иначе
    ``None``. Только первый токен; тишину это не снимает (остаток идёт обычным путём). Вызывать, когда
    :func:`has_wake_word` не нашёл настоящего вейка. Вейков нет в таблице — допуска нет. ``music_playing`` - играет ли
    музыка (``SessionSnapshot.music_playing``): открывает ворота правки музыки."""
    words = _wake_table(wake_words)
    if not any(t in words for t in WAKE_SLIP_TARGETS):
        return None
    match = _TOKEN.search(text or "")
    if match is None or (text or "")[:match.start()].strip(" ,.!?;:-–—«»\"'"):
        return None
    kind = _slip_kind(match.group(0))
    rest = (text or "")[match.end():].strip(" ,.!?;:-–—")
    if kind == "wake" or (kind == "gated" and _gates_open(rest, music_playing)):
        return rest
    return None


def has_word(text: str, stems: Sequence[str]) -> bool:
    """Есть ли слово, НАЧИНАЮЩЕЕСЯ с одной из основ (``SILENCE_WORDS``: «помолч» → «помолчи», «помолчите»)."""
    if not stems:
        return False
    return bool(_pattern(tuple(stems), r"[\w-]*").search(text or ""))


def has_form(text: str, forms: Sequence[str]) -> bool:
    """Есть ли слово РОВНО одной из форм (не основа: «бас» - не «басня»)."""
    return bool(forms) and bool(_pattern(tuple(forms), _RIGHT).search(text or ""))


def without_forms(text: str, forms: Sequence[str]) -> Tuple[str, bool]:
    """Текст без слов ровно этих форм (границы - как у :func:`has_form`) и были ли они в нём: «запомни мой голос» без
    формы «мой голос» - («запомни  », ``True``)."""
    if not forms:
        return text or "", False
    stripped, count = _pattern(tuple(forms), _RIGHT).subn(" ", text or "")
    return stripped, count > 0


def name_tokens(text: str) -> Tuple[str, ...]:
    """Слова фразы в нижнем регистре, ё → е (как в таблицах имён)."""
    return tuple(t for t in (w.lower().replace("ё", "е").strip("-") for w in _TOKEN.findall(text or "")) if t)


def names_where_to(tokens: Sequence[str]) -> bool:
    """Отвечают ли первые слова (:func:`name_tokens`) на вопрос «куда?»: наречие направления (``WHERE_TO_ADVERBS``:
    «домой», «сюда»), предлог цели пути со словом за ним (``WHERE_TO_TOWARDS``: «к лестнице», «до кафедры»; не
    местоимение и не время - ``WHERE_TO_NOT_A_PLACE``) или «в / на» со словом в винительном падеже («на кафедру», «в
    зал»). «В столовой», «на кафедре», «к тебе», голый предлог и пустой хвост - нет. Читает ``tools_view.motion_led``:
    так «есть», которым распознаватель подменяет «едь», отличается от «есть» бытия и еды (rob_box_project#5691)."""
    lead, target = (*tokens[:2], "", "")[:2]
    if lead in WHERE_TO_ADVERBS:
        return True
    if lead in WHERE_TO_TOWARDS:
        return bool(target) and target not in WHERE_TO_NOT_A_PLACE
    return lead in WHERE_TO_OR_AT and _accusative(target)


def _accusative(word: str) -> bool:
    """Стоит ли слово после «в / на» в винительном падеже («куда?»), а не в предложном («где?») - по окончанию:
    ``WHERE_TO_ENDINGS`` («кафедру», «аудиторию», «здание») или нулевое окончание (``WHERE_TO_LAST_LETTERS``: «зал»,
    «сарай»), если это не окончание предложного (``WHERE_AT_ENDINGS``: «столовой», «большом», «залах») и не форма
    из ``WHERE_AT_FORMS`` («углу», «борту», «двух»). Пустое слово и число цифрами - нет."""
    if not word or word in WHERE_AT_FORMS or word.endswith(WHERE_AT_ENDINGS):
        return False
    return word.endswith(WHERE_TO_ENDINGS) or word[-1] in WHERE_TO_LAST_LETTERS


#: Обратное направление: слово с «не» перед ним значит противоположное («не громко» — тише).
_OPPOSITE_LEVEL = {"louder": "quieter", "quieter": "louder"}


def level_word(token: str) -> str:
    """Направление громкости, которое называет слово заказа музыки: ``louder``/``quieter`` или ``""``. Основа из
    ``VOLUME_STEMS`` («потише», «погромче», «убавь») либо слово целиком из ``VOLUME_LEVEL_WORDS`` («негромко», «тихо»);
    ё → е, регистр не важен. Единственное место, где слово называется словом громкости: тема заказа
    (``theme_grounding.heard_theme``) и уровень заказа (:func:`asked_level`) читают его."""
    word = (token or "").lower().replace("ё", "е")
    for intent in _OPPOSITE_LEVEL:
        if word in VOLUME_LEVEL_WORDS[intent] or word.startswith(VOLUME_STEMS[intent]):
            return intent
    return ""


def level_phrases(words: Sequence[str]) -> Tuple[Tuple[int, int, str], ...]:
    """Фразы громкости в словах реплики: ``(первое слово, слово громкости, направление)`` на каждое слово громкости
    (:func:`level_word`). В фразу входят слова степени перед ним (``VOLUME_DEGREE_WORDS``: «слишком», «очень», «так уж») и
    «не» перед ними: «не» переворачивает направление так же вплотную («не громко»), как со степенью между ними («не
    слишком громко», «не так уж громко» - ``quieter``; «не очень тихо» - ``louder``). Единственное место, где решается,
    какие слова реплики - громкость: направление читает :func:`asked_level`, а тему заказа не берут слова фразы
    (``theme_grounding.heard_theme``) - ни слово громкости, ни «не», ни степень."""
    said = [(word or "").lower().replace("ё", "е") for word in words]
    phrases = []
    for i, word in enumerate(said):
        kind = level_word(word)
        if not kind:
            continue
        first = i
        while first and said[first - 1] in VOLUME_DEGREE_WORDS:
            first -= 1
        negated = first > 0 and said[first - 1] == "не"
        phrases.append((first - negated, i, _OPPOSITE_LEVEL[kind] if negated else kind))
    return tuple(phrases)


def asked_level(text: str) -> str:
    """Уровень музыки, который просит заказ: ``quieter``/``louder`` или ``""`` (не просил, либо просил то и другое —
    выбирать нечем). «Поставь ровный ритм, только негромко» и «…только не громко» — ``quieter`` (слово с «не» перед ним
    значит обратное, и со степенью между ними: «не слишком громко», «не так уж громко»); «поставь потише» —
    ``quieter``; «потише, не очень громко» — ``quieter`` (оба говорят одно). Слова — :func:`level_phrases`."""
    asked = {direction for _first, _last, direction in level_phrases(name_tokens(text))}
    return asked.pop() if len(asked) == 1 else ""


def _fact_excluded(text: str, tokens: Sequence[str], at: int, claim: MusicPromise) -> bool:
    """Глагол записи факта здесь — не факт: вопрос, объект чужого вида, знакомство или счёт.

    ``unless_after`` и ``_promises`` смотрят объект только у ``with_near`` и только после глагола. «Запомнил?»
    кончается глаголом (вопрос — по «?» исходной фразы, как у остальных утверждений), «точку запомнил» несёт
    объект до него, «запомнил двоих» — счёт после. Свои виды (``waypoint_save``, ``remember_person``) такие
    фразы ловят сами.
    """
    if at + 1 == len(tokens) and text.rstrip().endswith("?"):
        return True
    # голый глагол без объекта факта — не утверждение записи: «Записала» в чат рядом со звуком (#3698).
    # «Запомнил!» объект несёт само: восклицание 1-го лица о факте. Вопрос снят строкой выше.
    if at + 1 == len(tokens) and not text.rstrip().endswith("!"):
        return True
    window = (*tokens[max(0, at - MUSIC_PROMISE_WINDOW):at], *tokens[at + 1:at + 1 + MUSIC_PROMISE_WINDOW])
    if any(word.startswith(("точк", "голос", "лиц", "человек")) for word in window):
        return True
    if "зовут" in window or "звать" in window:
        return True
    # имя ДО глагола — обращение, не объект факта: «Хорошо, Тамара, запомнил» (#4054). После глагола
    # имя не снимает: «Запомнил, Борис: …» — как раз утверждение записи (n206).
    before = tokens[max(0, at - MUSIC_PROMISE_WINDOW):at]
    if set(before) & set(_kn.KNOWN_FIRST_NAMES):
        return True
    return bool(set(tokens[at + 1:at + 1 + MUSIC_PROMISE_WINDOW]) & set(claim.unless_after))


def _promises(tokens: Sequence[str], promise: MusicPromise) -> bool:
    """Обещает ли фраза ``tokens`` (:func:`name_tokens`) это действие: глагол из ``alone``, либо глагол из ``with_near`` и
    в ``MUSIC_PROMISE_WINDOW`` словах с любой стороны слово с основой из ``near``."""
    for i, token in enumerate(tokens):
        if token in promise.alone:
            return True
        if token in promise.with_near and not set(tokens[max(0, i - 2):i]) & set(promise.unless_before):
            # слово из unless_after в том же окне ПОСЛЕ глагола снимает обещание: объект - не то, что правило стережёт
            # («запомнил двоих», «запомнил по голосу двоих» - счёт уже записанного, не новая запись)
            if set(tokens[i + 1:i + 1 + MUSIC_PROMISE_WINDOW]) & set(promise.unless_after):
                continue
            around = (*tokens[max(0, i - MUSIC_PROMISE_WINDOW):i], *tokens[i + 1:i + 1 + MUSIC_PROMISE_WINDOW])
            if any(word.startswith(promise.near) for word in around):
                return True
    return False


def music_promises(text: str) -> Tuple[str, ...]:
    """Виды обещаний действия с музыкой в речи робота (ключи ``knowledge.MUSIC_PROMISES``: ``volume``, ``whisper``,
    ``stop``, ``start``, ``switch``) - по словам, не по подстроке: «сделаю потише», «включу музыку», «выключу трек». Прошедшее («музыку
    выключил»), инфинитив и вопрос («включить музыку?») не обещание. Решает код по словам фразы (ADR-0148): есть ли
    тул, что обещание исполняет, судит валидатор команды (``command._check_music_promise``)."""
    tokens = name_tokens(text)
    return tuple(kind for kind, promise in MUSIC_PROMISES.items() if _promises(tokens, promise))


def voice_promises(text: str) -> Tuple[str, ...]:
    """Виды обещаний сменить собственную речь в речи робота (ключи ``knowledge.VOICE_PROMISES``: ``speed``, ``pitch``,
    ``voice``) - по словам, как :func:`music_promises`: «заговорю помедленнее», «переключусь на голос Алёны». Настоящее
    время («говорю медленнее») и «скажу голосом Алёны» не обещание. Тул, что обещание исполняет, судит валидатор команды
    (``command._check_voice_promise``)."""
    tokens = name_tokens(text)
    return tuple(kind for kind, promise in VOICE_PROMISES.items() if _promises(tokens, promise))


def search_promises(text: str) -> Tuple[str, ...]:
    """Виды обещаний поискать в речи робота (ключи ``knowledge.SEARCH_PROMISES``: ``search``, ``again``) - по словам,
    как :func:`music_promises`: «поищу ещё раз», «посмотрю в интернете», «найду ещё раз». Прошедшее («поискал»,
    «нашёл») не обещание. Тул поиска судит валидатор команды (``command._check_search_promise``)."""
    tokens = name_tokens(text)
    return tuple(kind for kind, promise in SEARCH_PROMISES.items() if _promises(tokens, promise))


def _claim_kinds(text: str, table: Mapping) -> Tuple[str, ...]:
    """Виды таблицы, чьи слова нашлись в ``text``: та же сверка, что у :func:`done_claims`.

    Слово с ``unless_before`` за одно-два слова до глагола убирается до сверки. ``remember_fact``
    дополнительно снимает вопрос, голый глагол, объект чужого вида и счёт (:func:`_fact_excluded`).
    """
    tokens = name_tokens(text)
    found = []
    for kind, claim in table.items():
        kept = tuple("" if set(tokens[max(0, i - 2):i]) & set(claim.unless_before) else t for i, t in enumerate(tokens))
        if kind == "remember_fact":
            verbs = set(claim.alone) | set(claim.with_near)
            kept = tuple(
                "" if t in verbs and _fact_excluded(text, tokens, i, claim) else t for i, t in enumerate(kept))
        if _promises(kept, replace(claim, unless_before=())) or _heads_a_part(text, claim.heads):
            found.append(kind)
    return tuple(found)


def _heads_a_part(text: str, heads: Sequence[str]) -> bool:
    """Начинает ли какую-то часть предложения слово из ``heads`` (``MusicPromise.heads``): «Еду в зал.», «Хорошо,
    иду к тебе.», «Ну я еду». Перед головой - только служебные ``CLAIM_HEAD_LEADS``; «вкусную еду» и «уже еду» с
    головы не начинаются. Предложение-вопрос («Еду?») ничего не утверждает."""
    if not heads:
        return False
    for sentence in _CLAIM_SENTENCE.findall(text or ""):
        if sentence.rstrip().endswith("?"):
            continue
        for part in _CLAIM_PART.split(sentence):
            head = next((t for t in name_tokens(part) if t not in CLAIM_HEAD_LEADS), "")
            if head in heads:
                return True
    return False


def done_claims(text: str) -> Tuple[str, ...]:
    """Виды утверждений о действии в речи робота (ключи ``knowledge.DONE_CLAIMS``: ``delete``, ``waypoint_save``,
    ``remember_fact``, ``motion``, ``photo_send``, ``volume``, ``speed``) - по словам, как :func:`music_promises`: о сделанном
    («Готово, хил-окно удалена.», «сохранил точку», «поехал», «говорю медленнее») и обещании отправки снимков
    (#4505). Слово с ``unless_before`` за одно-два слова до
    него («уже удалил», «не удалил») - не утверждение: такие слова из фразы убираются до сверки. Слово из
    ``unless_after`` в окне после глагола («запомнил двоих», «запомнил по голосу двоих») - тоже не утверждение. Тул,
    что утверждение делает правдой, судит валидатор команды (``command._check_done_claim``). Настоящее время записи
    («Запоминаю: …») сюда не входит: фраза плана кода звучит до шагов и ничего не утверждает (#4403)."""
    return _claim_kinds(text, DONE_CLAIMS)


def going_claims(text: str) -> Tuple[str, ...]:
    """Настоящее время езды в речи модели (ключи ``knowledge.GOING_CLAIMS``, rob_box_project#5691): «Еду в зал.»,
    «Хорошо, иду к тебе.», «Направляюсь на кухню.».

    Та же сверка, что у :func:`done_claims`, но отдельная таблица: планом до шагов вереницы эти слова законны
    («Еду: зал, кухня.», #4403), ложь они - только в команде без тула движения. Судит ``command.unkept_going_claims``.
    «Вкусную еду», «уже еду», «не еду» и вопрос - не утверждение. Будущее время («Поеду в зал.», :func:`going_promised`)
    - тот же вид ``motion``: обещание поездки без тула движения - те же слова без действия.
    """
    kinds = _claim_kinds(text, GOING_CLAIMS)
    return kinds if kinds or not going_promised(text) else ("motion",)


def going_promised(text: str) -> bool:
    """Обещает ли речь поездку будущим временем (``knowledge.GOING_PROMISE_HEADS``): глагол - голова части
    предложения (после служебных ``CLAIM_HEAD_LEADS``), за ним конец части либо слово из ``GOING_PROMISE_AFTER``:
    «Поеду в аудиторию двести семь и поздравлю всех.», «Хорошо, съезжу.». Вопрос и предложение со словами
    ``GOING_PROMISE_UNLESS`` («скажи - и поеду», «если хочешь, поеду») не обещают; «поеду кататься», «никуда не
    поеду» - тоже."""
    return _head_promised(text, GOING_PROMISE_HEADS, GOING_PROMISE_AFTER)


def approach_promised(text: str) -> bool:
    """Обещает ли речь подъехать к человеку (``knowledge.APPROACH_PROMISE_HEADS``, стенд HIL 17.12.2026 21:20Z):
    «Подойду к человеку и спрошу лично.», «Подъеду поближе.». Вопрос и условие («если хочешь, подойду») не обещают -
    как у :func:`going_promised`."""
    return _head_promised(text, APPROACH_PROMISE_HEADS, APPROACH_PROMISE_AFTER)


def _head_promised(text: str, heads: Sequence[str], after: Sequence[str]) -> bool:
    """Глагол из ``heads`` - голова части утвердительного предложения (после ``CLAIM_HEAD_LEADS``), за ним конец части
    либо слово из ``after``."""
    for sentence in _CLAIM_SENTENCE.findall(text or ""):
        if sentence.rstrip().endswith("?") or set(name_tokens(sentence)) & set(GOING_PROMISE_UNLESS):
            continue
        for part in _CLAIM_PART.split(sentence):
            tokens = name_tokens(part)
            head = next((index for index, token in enumerate(tokens) if token not in CLAIM_HEAD_LEADS), len(tokens))
            if tokens[head:head + 1] and tokens[head] in heads and (
                    len(tokens) == head + 1 or tokens[head + 1] in after):
                return True
    return False


def recording_claims(text: str) -> Tuple[str, ...]:
    """Настоящее время записи в речи модели (ключи ``knowledge.RECORDING_CLAIMS``, #5215, #5221).

    Та же сверка, что у :func:`done_claims`, но отдельная таблица: «Записываю: …» и «Голос твой запоминаю»
    звучат ПОСЛЕ тула и при отказе выдают несделанное за сделанное. Фраза плана кода «Запоминаю: {items}»
    теми же словами законна — она звучит до шагов, голоса не несёт, и :func:`done_claims` её не ловит
    (#4403). Читает только :mod:`.fact_dictation`, не валидатор команды.
    """
    return _claim_kinds(text, RECORDING_CLAIMS)


def theme_switch_ask(text: str) -> Optional[str]:
    """Просьба человека сменить тему играющего сета (``knowledge.THEME_SWITCH_ASK``, #4347) и её стиль словом
    человека: «уводи в сторону рока» - ``"рока"``; глагол смены есть, а стиля нет («смени музыку»,
    ``THEME_SWITCH_VAGUE``) - ``""``; просьбы нет - ``None``. По словам, как :func:`music_promises`."""
    tokens = name_tokens(text)
    for i, token in enumerate(tokens):
        if token in THEME_SWITCH_ASK.with_near:
            around = (*tokens[i + 1:i + 1 + MUSIC_PROMISE_WINDOW], *tokens[max(0, i - MUSIC_PROMISE_WINDOW):i])
            style = next((word for word in around if word.startswith(THEME_SWITCH_ASK.near)), None)
            if style is not None:
                return style
    return "" if _promises(tokens, THEME_SWITCH_VAGUE) else None


def words_in_order(heard: str, said: str) -> int:
    """Сколько слов ``heard`` встречаются в ``said`` в том же порядке — длина наибольшей общей подпоследовательности
    слов :func:`name_tokens` (нижний регистр, ё → е; знаки препинания не слова). «дорогие друзья слушайте и не
    говорите что не слышали» в «Дорогие друзья! Слушайте и не говорите, что не слышали! Наше ПТУ…» — 9: фраза STT
    повторяет речь робота слово в слово (эхо). Слово — целиком: «говоришь» не «говорите»."""
    words, spoken = name_tokens(heard), name_tokens(said)
    row = [0] * (len(spoken) + 1)
    for word in words:
        diagonal = 0
        for j, other in enumerate(spoken, 1):
            diagonal, row[j] = row[j], diagonal + 1 if word == other else max(row[j], row[j - 1])
    return row[-1]


def nominative_name(word: str) -> str:
    """Слово-имя (нижний регистр, ё → е, как в :func:`name_tokens`) в именительном падеже: «тамарой» → «тамара», «сашей»
    → «саша», «борисом» → «борис», «сергеем» → «сергей», «запиши как тамару» → «тамара», «запиши как бориса» → «борис»,
    «переименуй в сергея» → «сергей», «львом» → «лев» (таблицы ``NAME_CASE_TAILS`` / ``NAME_CASE_STEMS`` /
    ``NAME_CASE_SURE_TAILS``).

    Порядок: имя из словаря ``KNOWN_FIRST_NAMES`` уже именительное — как есть («валерия» — женское имя, не «валерий»);
    иначе форма, из которой слово получается по ``NAME_CASE_TAILS`` и которая есть в словаре (:func:`_dictionary_form`);
    иначе незнакомое имя — только по однозначному творительному «-ой/-ом» (:func:`_sure_form`); иначе слово как есть.
    Единственное место, где падеж имени приводится к именительному: фраза «зови меня Тамарой» и профиль «Тамара» — одно
    имя."""
    if word in KNOWN_FIRST_NAMES:
        return word
    return _dictionary_form(word) or _sure_form(word) or word


def _dictionary_form(word: str) -> Optional[str]:
    """Форма из словаря имён, из которой слово получается по ``NAME_CASE_TAILS``, или ``None``. Основа с беглой гласной
    («львом» → «льв») приводится через ``NAME_CASE_STEMS`` («лев») до сверки со словарём."""
    for tail, replacements in NAME_CASE_TAILS:
        stem = word[:-len(tail)]
        if not (word.endswith(tail) and stem):
            continue
        forms = (NAME_CASE_STEMS.get(stem + r, stem + r) for r in replacements)
        found = next((form for form in forms if form in KNOWN_FIRST_NAMES), None)
        if found is not None:
            return found
    return None


def _sure_form(word: str) -> Optional[str]:
    """Незнакомое имя (его нет в словаре и по ``NAME_CASE_TAILS`` оно не получилось) в однозначном творительном
    («аскаром» → «аскар», «никитой» → «никита»), иначе ``None``: слово остаётся как есть. Подходит ЛЮБОЕ слово на
    «-ой»/«-ом» с основой от ``NAME_CASE_MIN_STEM`` букв (``NAME_CASE_SURE_TAILS``) - беглую гласную здесь не
    восстановить: имена с ней (``NAME_CASE_STEMS``) разобраны в :func:`_dictionary_form` раньше."""
    for tail, replacement in NAME_CASE_SURE_TAILS.items():
        if word.endswith(tail) and len(word) - len(tail) >= NAME_CASE_MIN_STEM:
            return word[:-len(tail)] + replacement
    return None


def profile_name(name: Any) -> str:
    """Имя для профиля голоса (``register_speaker(name=…)``): без пробелов по краям. Одно слово - с заглавной и в
    именительном падеже (:func:`nominative_name`): имя, которое модель написала так, как услышала («Тамарой»,
    «Бориса»), не попадает в профиль падежом - профиль «Тамара», а не «Тамарой». ё остаётся: и в именительном
    («Алёна»), и при приведении падежа («Алёну» → «Алёна», а не «Алена»: в профиле одно написание имени). Несколько слов
    («Иван Петров») - как написаны: падеж не трогается и регистр не меняется, только первая буква заглавная. Пусто -
    пусто."""
    cleaned = str(name or "").strip()
    if len(cleaned.split()) != 1:
        return cleaned[:1].upper() + cleaned[1:]
    written = cleaned.lower()
    nominative = nominative_name(written.replace("ё", "е"))
    return _with_written_yo(written, nominative).capitalize()


def _with_written_yo(written: str, nominative: str) -> str:
    """Именительный с ё слова, как оно написано: «алёну» → «алена» → «алёна». ё сохраняется в общей основе слов (буквы
    сравниваются как ё → е); заменённое окончание и основа из ``NAME_CASE_STEMS`` («львом» → «лев») - от именительного."""
    common = 0
    while common < min(len(written), len(nominative)) and written[common].replace("ё", "е") == nominative[common]:
        common += 1
    return written[:common] + nominative[common:]


def name_key(name: Any) -> str:
    """Ключ сравнения имён: пробелы по краям, нижний регистр, ё → е и именительный падеж (:func:`nominative_name`) для
    одного слова. «Тамарой» и «Тамара» — один ключ; пустое имя — пустой ключ."""
    folded = str(name or "").strip().lower().replace("ё", "е")
    return folded if not folded or len(folded.split()) > 1 else nominative_name(folded)


def same_name(left: Any, right: Any) -> bool:
    """Одно ли имя (по ключу :func:`name_key`); пустое имя не равно ничему, даже пустому."""
    a, b = name_key(left), name_key(right)
    return bool(a) and a == b


def introduced_name(tokens: Sequence[str]) -> Optional[str]:
    """Имя, которым человек назвал себя: «меня зовут X» (X - любое слово от двух букв), «я X» (X - из словаря
    ``KNOWN_FIRST_NAMES``, перед «я» не «не») в любом месте фразы; X - в именительном падеже (:func:`nominative_name`:
    «зови меня Тамарой» → «тамара»). ``tokens`` - из :func:`name_tokens`.
    Единственная реализация: ею же пользуется ``reply_grammar`` (ответ на «как тебя зовут?»)."""
    for phrase in REPLY_INTRO_PHRASES:
        head = phrase.split()
        for i in range(len(tokens) - len(head)):
            if tuple(tokens[i:i + len(head)]) == tuple(head) and len(tokens[i + len(head)]) >= 2:
                return nominative_name(tokens[i + len(head)])
    for i in range(len(tokens) - 1):
        if tokens[i] == "я" and tokens[i + 1] in KNOWN_FIRST_NAMES and (i == 0 or tokens[i - 1] != "не"):
            return tokens[i + 1]
    return None


def _plausible_name(word: str) -> bool:
    """Незнакомое слово после «привет, я» похоже на имя: не служебное, не глагол, не прилагательное, не состояние."""
    return (len(word) >= 3 and word.replace("-", "").isalpha() and word not in REPLY_NOT_A_NAME
            and word not in INTRO_NOT_A_NAME and not word.endswith(REPLY_VERB_ENDINGS + INTRO_ADJECTIVE_ENDINGS))


def _greeted_name(tokens: Sequence[str]) -> Optional[str]:
    """«Привет, я Аскар»: «я» сразу после приветствия и за ним правдоподобное незнакомое имя - оно и возвращается."""
    return next((tokens[i + 1] for i in range(1, len(tokens) - 1)
                 if tokens[i] == "я" and tokens[i - 1] in INTRO_GREETING_WORDS and _plausible_name(tokens[i + 1])), None)


def introduces_self(text: str) -> bool:
    """Назвал ли человек себя в реплике («здравствуй, я Саша», «привет, я Борис», «меня зовут …», «это я, Валера»).

    Граница (ADR-0148, решает код, не LLM): в STT имена пишутся строчно, заглавной нет, поэтому опираться можно на
    позицию после «я». (1) «меня зовут / зови меня / моё имя» - явный оборот. (2) «я X», где X в словаре имён
    ``KNOWN_FIRST_NAMES``: «я Саша» - да; «я думаю», «я пью чай», «я устал», «я дома» - нет (глагол и состояние в словарь
    не входят). (3) «привет/здравствуй, я X» с незнакомым X, если X не служебное слово, не глагол (окончания
    ``REPLY_VERB_ENDINGS``), не прилагательное и не состояние (``INTRO_NOT_A_NAME``). Редкое имя без приветствия не
    узнаётся - это остаётся на LLM и на ``tools_view.widen_for`` (``register_speaker`` вне среза), честная граница:
    словарь даёт точность, а не полноту."""
    return self_intro_name(text) is not None


def self_intro_name(text: str) -> Optional[str]:
    """Имя, которым человек назвал себя в реплике, или ``None``: то самое, что находит :func:`introduces_self` («меня
    зовут X», «я X» из словаря имён, «привет, я X»), - строчное, ё → е, как в :func:`name_tokens`. Единственная
    реализация: гейт ``register_speaker`` сверяет с ним имя, которое модель пишет в профиль голоса."""
    tokens = name_tokens(text)
    return introduced_name(tokens) or _greeted_name(tokens)


def asks_to_listen(text: str) -> bool:
    """Просит ли фраза робота слушать и не встревать: формы ``knowledge.LISTEN_ONLY_FORMS`` целиком («ты просто
    слушай и не влезай») или слово тишины ``knowledge.SILENCE_WORDS`` («помолчи»). «Не молчи», «слушай, а как…» -
    нет."""
    return has_form(text, LISTEN_ONLY_FORMS) or has_word(text, SILENCE_WORDS)


def silence_noun_asked(text: str, wake_words: Optional[Sequence[str]] = None) -> bool:
    """Попросил ли человек тишины существительным (#5105, #5115): после снятия вейка и пунктуации
    (``strip_wake_word``, ``name_tokens``) во фразе есть форма из ``knowledge.SILENCE_NOUN_FORMS`` («тишина»,
    «тишину», «полная тишина»), а остальные слова — только служебные ``SILENCE_NOUN_FILLER`` («пожалуйста», «ну»,
    «давай», «режим»). Упоминание («расскажи стих про тишину», «что такое тишина») и «не молчи» — не тишина: там
    есть другие слова. «Помолчи»/«замолчи» решает Tier-1 по ``SILENCE_WORDS``, сюда они не входят. Таблица одна —
    ``knowledge``; грамматике и ``tools_view`` один предикат, чтобы не плодить второй разбор."""
    rest = name_tokens(strip_wake_word(text or "", wake_words))
    forms, filler = SILENCE_NOUN_FORMS, SILENCE_NOUN_FILLER
    return any(word in forms for word in rest) and all(word in forms or word in filler for word in rest)


def asks_own_memory_condition(text: str) -> bool:
    """Память о человеке — условие другой просьбы («учти то, что ты про меня знаешь»), а не её предмет."""
    said = " ".join(name_tokens(text))
    return has_word(said, SELF_MEMORY_ASK["condition"]) and has_form(said, SELF_MEMORY_ASK["self"])


def asks_own_memory(text: str) -> bool:
    """Спрашивает ли человек о памяти о самом себе (таблица ``knowledge.SELF_MEMORY_ASK``): глагол
    памяти к роботу и слово о себе в одной реплике («что ты обо мне помнишь?», «помнишь, что я …») или вопрос целиком
    («как меня зовут?»). Память как условие другой просьбы («учти то, что ты про меня знаешь») - нет. Слова - как у
    :func:`name_tokens` (нижний регистр, ё → е, без знаков): «помнишь, что я» и «помнишь что я» - одно."""
    said = " ".join(name_tokens(text))
    if has_word(said, SELF_MEMORY_ASK["condition"]):
        return False
    return has_form(said, SELF_MEMORY_ASK["whole"]) or (
        has_word(said, SELF_MEMORY_ASK["verbs"]) and has_form(said, SELF_MEMORY_ASK["self"]))


def asks_question(text: str, wake_words: Optional[Sequence[str]] = None) -> bool:
    """Реплика — вопрос или справка, а не просьба сделать (таблицы ``knowledge.QUESTION_LEADS``): первое
    слово после вейка и вводных (``ASK_LEAD_SKIP``: «а», «ну», «скажи», «подскажи») — вопросительное («как управлять
    роботом», «Робот, скажи сколько секунд займёт…»), или в реплике знак «?» или частица «ли» не после
    просьбы-модальности (``REQUEST_LEADS``: «можешь покекать роботом?» — просьба; «ты себя считаешь человеком или
    роботом?» — вопрос). Слова — как у :func:`name_tokens`."""
    rest = strip_wake_word(text, wake_words)
    tokens = name_tokens(rest)
    lead = next((token for token in tokens if token not in ASK_LEAD_SKIP), "")
    if lead in QUESTION_LEADS:
        return True
    marked = "?" in rest or bool(set(tokens) & set(STOP_QUESTION_PARTICLES))
    return marked and lead not in REQUEST_LEADS


def asks_reference(text: str, wake_words: Optional[Sequence[str]] = None) -> bool:
    """Реплика - справка, а не просьба сделать на роботе (решение Шифу 28.10: «время, поиск, вопросы - ответом в чат»): вопрос (:func:`asks_question`) или просьба найти/узнать/перевести/научить (``CHAT_REFERENCE_LEADS``: «найди,
    что пишет народ») без глагола, которым робота просят что-то сказать или сделать (``CHAT_ROBOT_ACT_VERBS``: «найди
    анекдот и прочитай вслух» - действие). Слова - как у :func:`name_tokens`."""
    if asks_question(text, wake_words):
        return True
    tokens = name_tokens(strip_wake_word(text, wake_words))
    lead = next((token for token in tokens if token not in ASK_LEAD_SKIP), "")
    return lead in CHAT_REFERENCE_LEADS and not set(tokens) & set(CHAT_ROBOT_ACT_VERBS)


def asks_robot_to_act(text: str, wake_words: Optional[Sequence[str]] = None) -> bool:
    """Просит ли реплика в чате сделать что-то РОБОТОМ: в ней есть слово из
    ``CHAT_ROBOT_ASK_FORMS`` («покекай роботом», «через робота», «вслух», «развлекай народ») и оно не названо темой (после
    слов ``CHAT_TOPIC_MARKERS``: «расскажи про народ», «переведи слово вслух» - предмет разговора, не адресат), а реплика -
    не справка (:func:`asks_reference`: «как управлять роботом?», «найди, что пишет народ»). Решает код по словам человека,
    а не по ответу модели; верный текстовый ответ на справку в чат не теряется и «ничего не сделал» к нему не клеится."""
    said = " ".join(name_tokens(text))
    topics = tuple(f"{marker} {form}" for marker in CHAT_TOPIC_MARKERS for form in CHAT_ROBOT_ASK_FORMS)
    asked = has_form(without_forms(said, topics)[0], CHAT_ROBOT_ASK_FORMS)
    return asked and not asks_reference(text, wake_words)


@dataclass(frozen=True)
class StopScope:
    """Охват ясного стопа (таблица ``knowledge.STOP_SCOPE``): после стоп-слова названа речь робота
    («хватит читать»), названа музыка, которую погасить («хватит музыки»), есть оговорка «музыку оставь»."""

    speech: bool = False
    music: bool = False
    keep_music: bool = False


NO_SCOPE = StopScope()


@dataclass(frozen=True)
class StopCall:
    """Разбор стоп-команды (В19): вердикт, стоп-слово и текст ПОСЛЕ него («хватит, спой другую» → «спой другую»).

    ``word``/``rest``/``words``/``scope`` заполнены только у ясного вердикта; у спорного ``word`` — первое стоп-слово
    фразы. ``words`` — все стоп-слова ведущей серии («всё, хватит, замолчи» → «хватит», «замолчи»): вид команды решает
    самое сильное из них (тишина — только по слову из ``SILENCE_WORDS``). ``scope`` — что названо после стопа
    (:func:`stop_scope`), ``rest`` — только непокрытая им часть (новая просьба).
    """

    verdict: str
    word: str = ""
    rest: str = ""
    words: Tuple[str, ...] = ()
    scope: StopScope = NO_SCOPE


Span = Tuple[str, int, int]  # слово (нижний регистр, ё → е), начало, конец


def stop_scope(rest: str) -> Tuple[StopScope, str]:
    """Хвост ясного стопа → ``(охват, остаток)`` по закрытой грамматике ``knowledge.STOP_SCOPE`` (решает код).

    Хвост делится на части союзами и знаками препинания; части съедаются по порядку, пока каждая покрыта таблицей
    (объекты, оговорка «оставь», служебные). Первая непокрытая часть и всё после неё — остаток; ни одна не покрыта —
    остаток весь хвост, как был. «читать, а музыку оставь» → речь + оставить музыку, «»; «музыки» → музыка, «»;
    «спой другую» → ничего, «спой другую»; «читать, а музыку сделай потише» → речь, «музыку сделай потише».
    Оговорка в остатке тоже оставляет музыку: «спой другую, а музыку оставь» → оставить музыку, «спой другую, а
    музыку оставь» (просьба целиком — LLM)."""
    text = rest or ""
    speech = music = keep = False
    parts = clauses(text, STOP_SCOPE.joins)
    for n, clause in enumerate(parts):
        parsed = _clause_scope(tuple(token for token, _, _ in clause))
        if parsed is None:
            tail = text[clause[0][1]:] if n else text
            keep = keep or _kept_later(parts[n + 1:])
            return StopScope(speech, music, keep), tail.strip(" ,.!?;:-–—")
        named, kept = parsed
        speech = speech or "speech" in named
        keep = keep or kept
        music = music or ("music" in named and not kept)  # с оговоркой названная музыка — что оставить
    return StopScope(speech, music, keep), ""


def clauses(text: str, joins: Sequence[str]) -> Tuple[Tuple[Span, ...], ...]:
    """Части фразы (одна реализация на хвост стопа и шаг голоса): граница — союз из ``joins`` (сам он ни в
    одну часть не входит) или знак препинания между словами. Слово части — ``(слово в нижнем регистре, ё → е,
    начало, конец)``: по началу первого слова части берётся остаток фразы."""
    spans = [(m.group(0).lower().replace("ё", "е"), m.start(), m.end()) for m in _TOKEN.finditer(text or "")]
    return _clauses(text or "", spans, joins)


def _clauses(text: str, spans: Sequence[Span], joins: Sequence[str]) -> Tuple[Tuple[Span, ...], ...]:
    out, current, prev_end = [], [], 0
    for span in spans:
        token, start, end = span
        join = token in joins
        if current and (join or _CLAUSE_BREAK.search(text[prev_end:start])):
            out.append(tuple(current))
            current = []
        prev_end = end
        if not join:
            current.append(span)
    return tuple(out + [tuple(current)] if current else out)


def music_off_rest(text: str) -> Optional[str]:
    """Просьба выключить музыку (``knowledge.MUSIC_OFF_*``, #4349) → остаток фразы после неё («» - остатка нет) или
    ``None``: формы выключения рядом с объектом музыки нет, перед формой «не», или до её части есть не служебные
    слова (их просьбу решает LLM). Играет ли музыка, решает вызывающий по снимку плеера, не этот разбор."""
    parts = clauses(text, STOP_SCOPE.joins)
    at = next((n for n, part in enumerate(parts) if _asks_music_off(tuple(t for t, _, _ in part))), None)
    if at is None or not all(_filler_part(part) for part in parts[:at]):
        return None
    tail = next((part for part in parts[at + 1:] if not _filler_part(part)), None)
    return (text or "")[tail[0][1]:].strip(" ,.!?;:-–—") if tail else ""


def _asks_music_off(tokens: Sequence[str]) -> bool:
    """В части есть форма ``MUSIC_OFF_WORDS``/``MUSIC_MUTE_WORDS`` без «не» перед ней и объект музыки не дальше
    ``MUSIC_OFF_NEAR`` слов; форма ``MUSIC_MUTE_WORDS`` («заглуши») - и без объекта, если прочие слова части служебные
    или объекты музыки («всё, заглушил»)."""
    return _off_near_object(tokens, (*MUSIC_OFF_WORDS, *MUSIC_MUTE_WORDS)) is not None or any(
        t in MUSIC_MUTE_WORDS and not (i and tokens[i - 1] in MUSIC_OFF_NEGATION)
        and all(o == t or o in MUSIC_OFF_FILLER or _music_object(o) for o in tokens) for i, t in enumerate(tokens))


def _music_object(token: str) -> bool:
    """Слово - объект музыки стопа (``MUSIC_OFF_OBJECT_FORMS`` целиком или основа ``MUSIC_OFF_OBJECT_STEMS``)."""
    return token in MUSIC_OFF_OBJECT_FORMS or token.startswith(MUSIC_OFF_OBJECT_STEMS)


def _off_near_object(tokens: Sequence[str], forms: Sequence[str]) -> Optional[Tuple[int, int]]:
    """Первая пара ``(форма, объект)``: форма из ``forms`` без «не» перед ней и объект музыки не дальше
    ``MUSIC_OFF_NEAR`` слов; нет - ``None``."""
    objects = [i for i, t in enumerate(tokens) if _music_object(t)]
    for i, t in enumerate(tokens):
        if t in forms and not (i and tokens[i - 1] in MUSIC_OFF_NEGATION):
            near = next((j for j in objects if abs(i - j) <= MUSIC_OFF_NEAR), None)
            if near is not None:
                return i, near
    return None


def music_stop_unwoken(text: str) -> Optional[str]:
    """Стоп музыки во фразе БЕЗ вейка (``knowledge.MUSIC_STOP_UNWOKEN_FORMS``, М11 n511): «врубай все глуши музыку» -
    ``"глуши музыку"``, команда хода, собранная кодом из найденных слов (глагол, затем объект: «музыку стоп» -
    ``"стоп музыку"``), остальное фразы в ход не идёт; формы рядом с объектом музыки нет или перед ней «не» - ``None``.
    Играет ли музыка, решает вызывающий по снимку плеера (``address.decide``), не этот разбор."""
    tokens = name_tokens(text)
    pair = _off_near_object(tokens, MUSIC_STOP_UNWOKEN_FORMS)
    return None if pair is None else f"{tokens[pair[0]]} {tokens[pair[1]]}"


def same_stop_rest(rest: str) -> bool:
    """Остаток после стопа музыки - тот же стоп (``knowledge.STOP_REST_VERBS``, М11 n608): «диджей выключай»,
    «музыку стоп», «выключай» - слова стопа, объекты музыки и служебные, хоть одно слово стопа; «ещё песню»,
    «не выключай», «спой» - нет (их решает модель)."""
    tokens = name_tokens(rest)
    return any(t in STOP_REST_VERBS for t in tokens) and all(
        t in STOP_REST_VERBS or t in MUSIC_OFF_FILLER or t in STOP_SCOPE.filler or _music_object(t) for t in tokens)


def music_stop_claimed(text: str) -> bool:
    """Речь робота утверждает, что музыку выключили или стало тихо (``knowledge.MUSIC_STOP_CLAIM``, М11 n712:
    «Тишина.», «музыку выключил») - по словам, как :func:`music_promises`. Правда ли это, решает вызывающий по
    состоянию музыки (``turn.stop_claim_false``), не этот разбор. Предложение-вопрос и предложение со словами
    ``MUSIC_STOP_CLAIM_UNLESS`` («если хочешь - будет тишина», «музыку не выключил») не утверждают. «Тишина»
    утверждает, только начиная часть предложения (``MUSIC_SILENCE_CLAIM_HEADS``): «Тишина.», «Всё, тишина.»; «раз
    тишина давит на уши» - пересказ, не утверждение (М12 n311)."""
    for sentence in _CLAIM_SENTENCE.findall(text or ""):
        tokens = name_tokens(sentence)
        if sentence.rstrip().endswith("?") or set(tokens) & set(MUSIC_STOP_CLAIM_UNLESS):
            continue
        if _promises(tokens, MUSIC_STOP_CLAIM) or _silence_heads_parts(_CLAIM_PART.split(sentence)):
            return True
    return False


def _silence_heads_parts(parts: Sequence[str]) -> bool:
    """Есть ли часть предложения, начинающаяся с «тишины» как утверждение, а не как подлежащее пересказа.
    Часть-вводитель прямой речи ``MUSIC_SILENCE_RETELL_LEADS`` («мол, тишина давит») отменяет claim в следующей
    части, потому что «тишина» там - объект чужой речи, а не сообщение робота о плеере."""
    retold = False
    for part in parts:
        if _silence_heads(part) and not retold:
            return True
        retold = _retelling_introducer(part)
    return False


def _retelling_introducer(part: str) -> bool:
    """Часть предложения - вводитель прямой речи (``MUSIC_SILENCE_RETELL_LEADS``) в отдельной части:
    «мол», «дескать»; служебные слова ``MUSIC_SILENCE_CLAIM_LEADS`` перед ним не в счёт."""
    tokens = [t for t in name_tokens(part) if t not in MUSIC_SILENCE_CLAIM_LEADS]
    return len(tokens) == 1 and tokens[0] in MUSIC_SILENCE_RETELL_LEADS


def _silence_heads(part: str) -> bool:
    """Часть предложения начинается словом тишины (``MUSIC_SILENCE_CLAIM_HEADS``) - после служебных слов
    ``MUSIC_SILENCE_CLAIM_LEADS`` или сразу: «всё тишина», «тишина борису не мешаем»; «раз тишина давит» - нет."""
    head = next((t for t in name_tokens(part) if t not in MUSIC_SILENCE_CLAIM_LEADS), "")
    return head in MUSIC_SILENCE_CLAIM_HEADS


#: Предложение речи: до знака конца включительно (последнее - и без знака).
_CLAIM_SENTENCE = re.compile(r"[^.!?…]+[.!?…]*")
#: Граница частей предложения для головы утверждения: запятая, точка с запятой, двоеточие, тире.
_CLAIM_PART = re.compile(r"[,;:—–]|\s-\s")


def _filler_part(part: Sequence[Span]) -> bool:
    return all(token in MUSIC_OFF_FILLER for token, _, _ in part)


def _kept_later(clauses: Sequence[Tuple[Span, ...]]) -> bool:
    """Есть ли среди частей остатка покрытая часть с оговоркой («…, а музыку оставь» после новой просьбы)."""
    parsed = (_clause_scope(tuple(token for token, _, _ in clause)) for clause in clauses)
    return any(part is not None and part[1] for part in parsed)


def _clause_scope(tokens: Sequence[str]) -> Optional[Tuple[FrozenSet[str], bool]]:
    """Часть хвоста по таблице: ``(названные объекты, есть ли оговорка «оставь»)``; чужое слово или дополнение без
    глагола своего объекта («рэпа» без «читать») — ``None``."""
    found: Dict[str, Set[str]] = {"stem": set(), "verb": set(), "complement": set()}
    keep, i = False, 0
    while i < len(tokens):
        phrase = next((p for p in STOP_SCOPE.keep if tuple(tokens[i:i + len(p)]) == p), None)
        if phrase is not None:
            keep, i = True, i + len(phrase)
            continue
        what, role = _stop_object(tokens[i])
        if not what and tokens[i] not in STOP_SCOPE.filler:
            return None
        found[role or "stem"].update((what,) if what else ())
        i += 1
    if not found["complement"] <= found["verb"]:
        return None
    return frozenset(found["stem"] | found["verb"]), keep


def _stop_object(token: str) -> Tuple[str, str]:
    """``(объект стопа — ключ STOP_SCOPE.objects, роль слова: stem/verb/complement)`` или ``("", "")``: слово с основы
    объекта; глагол — кроме повелительной формы («говори», «играй» — новая просьба); дополнение («рэп»)."""
    imperative = token.endswith(STOP_SCOPE.imperative_endings)
    for what, obj in STOP_SCOPE.objects.items():
        if token.startswith(obj.stems):
            return what, "stem"
        if token.startswith(obj.verbs) and not imperative:
            return what, "verb"
        if token.startswith(obj.complements):
            return what, "complement"
    return "", ""


def stop_verdict(text: str, wake_words: Optional[Sequence[str]] = None) -> str:
    """Стоп-команда ли фраза (В19, Шифу 20.10): :data:`STOP_CLEAR`, :data:`STOP_DISPUTED` или :data:`STOP_NONE`.

    Ясная — первое слово после вейка (ведущие «всё/ну/да…» из ``STOP_LEAD_WORDS`` и сами вейки не в счёт) —
    стоп-слово: «робот, стоп», «всё, хватит, спой другую». Спорная — стоп-слово дальше по фразе: «спой песню про
    стоп», «покажи анимацию стоп»; её решает Chooser (``grammar`` → хост, PR-6), речь до решения не рвётся. Одна
    функция на перебивание речи (stt_node → ``/dialog/interrupt_request``) и на Tier-1 грамматику.

    Команда — то, что ПОСЛЕ вейка: слова перед ним — хвост речи самого робота, который микрофон склеил с фразой
    человека (живой лог 21.10: «старой робот хватит» на сказке «…у корней старой сосны»). Вейк в конце фразы
    («хватит, робот») — команда перед ним.
    """
    return stop_command(text, wake_words).verdict


def stop_command(text: str, wake_words: Optional[Sequence[str]] = None) -> StopCall:
    """То же, что :func:`stop_verdict`, плюс стоп-слово, его охват (:func:`stop_scope`) и остаток команды после них
    (одна реализация разбора)."""
    words = _wake_table(wake_words)
    part = _command_part(text, words)
    spans = [(m.group(0).lower(), m.end()) for m in _TOKEN.finditer(part)]
    tokens = [t for t, _ in spans]
    skip = set(STOP_LEAD_WORDS) | {w.lower() for w in words}
    lead = next((i for i, t in enumerate(tokens) if t not in skip), None)
    if lead is not None and _clear_at(tokens, lead):
        scope, rest = stop_scope(_rest(part, spans, lead, skip))
        return StopCall(STOP_CLEAR, tokens[lead], rest, _stop_run(tokens, lead, skip), scope)
    first = next((t for t in tokens if _is_stop(t)), "")
    return StopCall(STOP_DISPUTED, first, words=(first,)) if first else StopCall(STOP_NONE)


def policy_word(text: str, wake_words: Optional[Sequence[str]] = None) -> Optional[str]:
    """Tier-1 переопределение политики планировщика (§5.6.4): ключ ``TIER1_POLICY`` или ``None``.

    Ясный стоп (:func:`stop_command`) — ``halt`` для форм «стой», иначе ``stop``; дальше «потом/после/когда
    закончишь» (``later``) и «прямо сейчас»/«сейчас» первым словом команды (``now``) — точными формами по границам
    слов: «последний» — не «после»."""
    words = _wake_table(wake_words)
    stop = stop_command(text, words)
    if stop.verdict == STOP_CLEAR:
        halt = TIER1_POLICY["halt"].words
        return "halt" if all(part in halt for part in stop.word.split("-")) else "stop"
    part = _command_part(text, words)
    tokens = [t.lower() for t in _TOKEN.findall(part)]
    skip = set(STOP_LEAD_WORDS) | {w.lower() for w in words}
    lead = next((t for t in tokens if t not in skip), "")
    for key in ("later", "now"):
        group = TIER1_POLICY[key]
        anywhere = tuple(w for w in group.words if w not in group.lead_only)
        if (anywhere and _pattern(anywhere, _RIGHT).search(part)) or lead in group.lead_only:
            return key
    return None


def _stop_run(tokens: Sequence[str], lead: int, skip: set) -> Tuple[str, ...]:
    """Стоп-слова ведущей серии: от ведущего до первого слова новой команды (вводные не в счёт)."""
    tail = next((i for i in range(lead + 1, len(tokens)) if not (_is_stop(tokens[i]) or tokens[i] in skip)),
                len(tokens))
    return tuple(t for t in tokens[lead:tail] if _is_stop(t))


def _rest(part: str, spans: Sequence[Tuple[str, int]], lead: int, skip: set) -> str:
    """Текст после ясного стопа без повторных стоп-слов и вводных («стоп, стоп, ну давай …» → «давай …»)."""
    tail = next((i for i in range(lead + 1, len(spans)) if not (_is_stop(spans[i][0]) or spans[i][0] in skip)), None)
    return part[spans[tail - 1][1]:].strip(" ,.!?;:-–—") if tail is not None else ""


def _clear_at(tokens: Sequence[str], lead: int) -> bool:
    """Ведущее слово — стоп-слово, и за ним не вопросительная частица («хватит ли …») и не манера речи робота
    («хватит тянуть»: просьба о темпе, а не стоп — :func:`speech_manner`; покрытую фразу решает шаг голоса
    ``grammar``, остальное — спорный стоп). «Стой, тороплюсь», «стоп, тяни» — ясный стоп: ведущее «стой/стоп» —
    не слово манеры."""
    after = tokens[lead + 1] if lead + 1 < len(tokens) else ""
    return _is_stop(tokens[lead]) and after not in STOP_QUESTION_PARTICLES and speech_manner(tokens, lead) is None


def speech_manner(tokens: Sequence[str], lead: int) -> Optional[Tuple[Tuple[str, str], int]]:
    """Манера речи робота с ведущим словом (``VOICE_STEP``): «хватит тянуть», «не тараторь», «хватит так
    тараторить» → ``((тул, действие), индекс слова манеры)`` — шаг, который её исправляет; иначе ``None``. Слова —
    в нижнем регистре; манера — точной формой (инфинитив или повелительная), а не основой: «хватит тянет» — не она.
    Одна реализация на грамматику шага, ясность стопа и срез тулов."""
    if lead >= len(tokens) or tokens[lead] not in VOICE_STEP.manner_leads:
        return None
    at = lead + 1
    if at < len(tokens) - 1 and tokens[at] in VOICE_STEP.manner_gap:
        at += 1
    step = VOICE_STEP.manners.get(tokens[at]) if at < len(tokens) else None
    return (step, at) if step is not None else None


def has_speech_manner(text: str) -> bool:
    """Есть ли во фразе манера речи робота с ведущим словом (:func:`speech_manner`): «хватит тянуть резину» — тоже
    (срез тулов открывает голос, решает модель)."""
    tokens = [t.lower().replace("ё", "е") for t in _TOKEN.findall(text or "")]
    return any(speech_manner(tokens, i) is not None for i in range(len(tokens)))


def wake_command(text: str, wake_words: Optional[Sequence[str]] = None) -> str:
    """Команда фразы с вейком — то, что ПОСЛЕ него (вейк в конце фразы — перед ним, вейка нет — вся фраза), без
    крайних знаков: слова перед вейком — хвост речи самого робота, который микрофон склеил с фразой человека (n811
    27.10: «четыре недели робот хватит читать а музыку оставь» под рэп). То же правило, что у :func:`stop_command`,
    — запасной разбор Tier-1 реплики с микрофона, когда фраза целиком не Tier-1 или спорна
    (``address.Addressed.command``, ``turn.tier1_of``)."""
    words = _wake_table(wake_words)
    return _command_part(text, words).strip(" ,.!?;:-–—")


def _command_part(text: str, words: Tuple[str, ...]) -> str:
    """Текст после первого вейка; вейк в конце фразы или без вейка — вся фраза без него."""
    match = _pattern(words, _RIGHT).search(text or "") if words else None
    if match is None:
        return text or ""
    after = (text or "")[match.end():]
    return after if _TOKEN.search(after) else (text or "")[:match.start()]


def _is_stop(token: str) -> bool:
    """Стоп-слово целиком; «стоп-стоп» — тоже (все части через дефис — стоп-слова), «стоп-кран» — нет."""
    return all(part in STOP_WORDS for part in token.split("-")) if token else False
