"""Слова Шифу об очереди канала → просьба с полями: какой пост и куда (#6310).

Разбирает код, а не модель (ADR-0148): ошибка стоит поста не в тот день, а окно модели бывает занято. Правило одно —
**понято каждое слово**: название поста, место («первым», «после рэпа», «на субботу»), глагол или служебное слово.
Осталось незнакомое слово — это не просьба об очереди, и сообщение идёт обычным путём, к агенту студии.

Пост узнаётся по слову из заголовка, хештега или текста — в любом падеже и письме: «хор» — «поёт хором», «рэп» —
«реп», «нокия» — «Nokia».
"""

from __future__ import annotations

import os
import re
from collections import Counter
from dataclasses import dataclass, field
from datetime import date, datetime, timedelta, timezone
from typing import Optional

import channel_lib as lib
import studio_text

LAST = 10_000  # место «последним»: дальше любой очереди
HEADLINE, TAG, BODY = 4, 2, 1  # вес слова: где оно встретилось в посте

_MOST = r"(?:сам(?:ое|ом|ый|ым|ой|ую|ая) )?"
# Место словами; порядок важен: «раньше всех» — раньше, чем «раньше», а «следом за» — раньше, чем «следом».
PLACES = (
    ("swap", r"местами"),
    ("instead", r"вместо|на место"),
    ("first", rf"(?:в |на )?{_MOST}(?:начал[оеу]|верх)"),
    ("last", rf"(?:в |на )?{_MOST}(?:конец|конце|хвост)"),
    ("first", rf"{_MOST}перв(?:ым|ой|ый|ую|ое|ая)"),
    ("next", r"(?:следующ|ближайш)(?:им|ей|ий|ую|ее|ая)"),
    ("last", rf"{_MOST}последн(?:им|ей|ий|юю|ее|яя)"),
    ("first", r"сначала|вначале|(?:раньше|вперед|впереди) всех"),
    ("last", r"напоследок|(?:позже|после) всех"),
    ("nth:2", r"втор(?:ым|ой|ое)"),
    ("nth:3", r"треть(?:им|ей|е)"),
    ("nth:4", r"четверт(?:ым|ой|ое)"),
    ("nth:5", r"пят(?:ым|ой|ое)"),
    ("ahead", r"вперед|впереди"),
    ("before", r"перед|до"),
    ("after", r"(?:сразу |вслед |следом )?за|(?:сразу )?после"),
    ("up", r"(?:по)?раньше|(?:по)?выше|подними|поднять"),
    ("down", r"(?:по)?позже|позднее|(?:по)?ниже|отложи(?:ть|м)?"),
    ("then", r"потом|затем|дальше|следом"),
)
# Место относительно другого поста: сторона. Слова из WEAK такими становятся, только если постов названо два:
# «хор раньше рэпа» — перед рэпом, а «хор раньше» — на слот раньше.
SIDES = {"before": "before", "ahead": "before", "up": "before", "instead": "before", "after": "after", "down": "after"}
WEAK = ("ahead", "up", "down")

WEEKDAYS = ("понедельник", "вторник", "сред", "четверг", "пятниц", "суббот", "воскресень")
MONTHS = ("январ", "феврал", "март", "апрел", "ма[яй]", "июн", "июл", "август", "сентябр", "октябр", "ноябр", "декабр")
DAY_RE = re.compile(
    r"\b(?:(?P<near>сегодня|послезавтра|завтра)"
    rf"|(?:(?:в|во|на|к) )?(?P<week>{'|'.join(WEEKDAYS)})\w{{0,2}}"
    r"|(?:на )?(?P<day>\d{1,2})\.(?P<month>\d{1,2})(?:\.(?:20)?\d\d)?"
    rf"|(?:на )?(?P<date>\d{{1,2}})(?:-?(?:го|е|ое))? (?P<name>{'|'.join(MONTHS)})\w{{0,2}}"
    r"|на (?P<only>\d{1,2})(?:-?(?:го|е|ое))?)\b"
)
NEAR = {"сегодня": 0, "завтра": 1, "послезавтра": 2}
NUMBER_RE = re.compile(r"\b(?:на )?([1-9])(?:-?(?:е|ое))? место\b")  # «на 2 место» — не число месяца

FILLER = frozenset(
    "а и но ну да ок окей так вот же ли бы то ка уж все еще уже тоже пока там тут это этот эту этого эти тот ту тем "
    "та те такой его ее их он она оно они который которая которую которое где о об про с со в во на к ко из у от для "
    "по мне меня нам я ты мы пожалуйста плиз слушай короче тогда лучше просто теперь снова опять только именно "
    "хорошо отлично привет спасибо чтобы чтоб студия студии давай давайте пусть пускай будет идет пойдет стоит хочу "
    "хотел надо нужно можно можешь можем может поменяй поменять поменяем смени".split()
)
THIS = frozenset("его ее этот эту".split())  # пост без названия: ответ на него или только что одобренный
ASKING = frozenset("когда почему зачем что чего какой какая какие какое кто сколько где".split())
POLITE = frozenset("можно можешь можем может давай давайте".split())
THING_RE = re.compile(
    r"(?:ролик\w{0,3}|видео|видос\w{0,4}|запис(?:ь|и|ью)|выпуск\w{0,2}|тем(?:а|у|ы|ой)|истори\w{1,2}"
    r"|черновик\w{0,2}|материал\w{0,2}|номер\w{0,2}|место|слот\w{0,2}|канал\w{0,2})$"
)
POST_RE = re.compile(r"пост(?:а|у|ом|е|ы|ов|ам|ами)?$")
QUEUE_RE = re.compile(r"(?:очеред\w{1,3}|публикаци\w{1,3})$")
ORDER_RE = re.compile(r"поряд(?:ок|ке|ка)$")
MOVE_RE = re.compile(
    r"(?:постав\w*|став(?:ь|им|ить)|перестав\w*|перенес\w*|передвин\w*|подвин\w*|сдвин\w*|двин\w*|перемест\w*"
    r"|пусти\w*|выпуст\w*|выпуска\w*|публику\w*|опублику\w*|вылож\w*|выклад\w*)$"
)
DROP_RE = re.compile(r"(?:сними|снять|снимем|убери|убрать|уберем|удали|удалить|выкинь|исключи)$")
HOLD_RE = re.compile(r"не(?:публику\w*|опублику\w*|выпуска\w*|выпуст\w*|выклад\w*)$")  # «не публикуй» — одно слово
OUT_RE = re.compile(r"(?:выйд\w{2,3}|выход\w{0,3})$")
SHOW_RE = re.compile(r"(?:покажи|показать|пришли|скинь|дай|напомни|список|посмотреть|глянуть)$")
UNDO_RE = re.compile(r"\b(?:верни(?:те)?|вернуть|откати|отмени(?:ть)? перестановку)\b")
UNDO_WORDS_RE = re.compile(r"\b(?:как было|обратно|назад|на место|прежний)\b")

TOKEN_RE = re.compile(r"@[a-z]+(?::[\d-]+)?|[a-zа-я0-9]+|[,?]")
WORD_RE = re.compile(r"[a-zа-я0-9]+")
CYRILLIC_RE = re.compile(r"[а-я]")
# Окончания слов: начало общее (от трёх букв), а дальше у обоих только они — слово одно.
ENDINGS = frozenset(
    "а у е ы и о я ю ь й ом ем ой ей ою ею ам ям ах ях ов ев ью ия ию ии ие ий ый ая яя ую юю ое ее ые ых их ым им ами "
    "ями ого его ому ему ыми ими ет ит ут ют ат ят ал ил ел ла ло ли ть ок ек ка ки ке ку ком кой ков".split()
) | {""}
NOT_RE = re.compile(r"\bне (?=[a-zа-я0-9])")


@dataclass
class Mark:
    """Понятый кусок просьбы: пост или место."""

    kind: str  # post или вид места из PLACES; day — дата
    value: object = None  # post — {имя файла: вес}; nth — номер; day — дата


@dataclass
class Said:
    """Сообщение, в котором понято каждое слово."""

    marks: list = field(default_factory=list)
    move: bool = False  # есть глагол перестановки: «поставь», «перенеси»
    this: bool = False  # пост назван местоимением: «его первым»
    queue: bool = False  # названа очередь
    order: bool = False  # назван порядок: дальше посты подряд
    named: bool = False  # назван пост или очередь: просьба точно не о кадрах черновика
    out: bool = False  # речь о выходе: «выйдет», «выходит»
    drop: bool = False  # «сними», «убери» — о посте, только если названа очередь: иначе просьба о черновике
    hold: bool = False  # «не публикуй»
    question: bool = False
    undo: bool = False


# --------------------------------------------------------------------------- пост по слову


def _plain(text: str) -> str:
    """Нижний регистр, без тегов и «ё»; «не замолчал» — одно слово: отрицание не теряется и не путается с местом."""
    low = re.sub(r"<[^>]+>", " ", text or "").lower().replace("ё", "е")
    return NOT_RE.sub("не", " ".join(low.split()))


def _same(first: str, second: str) -> bool:
    """Одно слово в разных формах («хора» — «хором», но не «хорошо») и в разном письме («нокией» — «Nokia»)."""
    first, second = first.replace("э", "е"), second.replace("э", "е")
    if any(first[at:] in ENDINGS and second[at:] in ENDINGS for at in range(3, _shared(first, second) + 1)):
        return True
    latin, other = studio_text.translit_key(first), studio_text.translit_key(second)
    if latin == other:
        return True
    mixed = bool(CYRILLIC_RE.search(first)) != bool(CYRILLIC_RE.search(second))
    shared = _shared(latin, other)
    return mixed and shared >= 4 and max(len(latin), len(other)) - shared <= 2


def _shared(first: str, second: str) -> int:
    return len(os.path.commonprefix([first, second]))


def _vocabulary(plan: list) -> dict:
    """Имя файла → [(вес, слова)]: заголовок, хештеги, текст поста."""
    return {
        post.name: [
            (HEADLINE, set(WORD_RE.findall(_plain(lib.headline(post.body))))),
            (TAG, set(WORD_RE.findall(_plain(" ".join(post.hashtags))))),
            (BODY, set(WORD_RE.findall(_plain(post.body)))),
        ]
        for post, _slot in plan
    }


def _hits(word: str, vocabulary: dict) -> dict:
    """В каких постах есть это слово и насколько оно там важно."""
    found = {}
    for name, places in vocabulary.items():
        weight = next((weight for weight, words in places if any(_same(word, other) for other in words)), 0)
        if weight:
            found[name] = weight
    return found


def _best(mark: Mark) -> list:
    """Посты, на которые слова подходят лучше всего; несколько — Шифу надо переспросить."""
    top = max(mark.value.values())
    return [name for name, weight in mark.value.items() if weight == top]


# --------------------------------------------------------------------------- разбор


def _day(match: re.Match, now: datetime) -> str:
    """Дата словами → место ``@day:2026-12-29``; такой даты нет — слова остаются как есть, просьба не понята."""
    today = now.astimezone(lib.SHIFU_TZ).date()
    said = match.groupdict()
    if said["near"]:
        found = today + timedelta(days=NEAR[said["near"]])
    elif said["week"]:
        found = today + timedelta(days=(WEEKDAYS.index(said["week"]) - today.weekday()) % 7)
        if found == today and now.astimezone(timezone.utc).hour >= 10:  # слот этого дня уже прошёл
            found += timedelta(days=7)
    else:
        number = int(said["day"] or said["date"] or said["only"])
        month = int(said["month"] or 0) or _month(said["name"])
        found = _coming(number, month, today)
    return f" @day:{found.isoformat()} " if found else match.group(0)


def _month(name: Optional[str]) -> int:
    return next((number for number, stem in enumerate(MONTHS, 1) if name and re.match(stem, name)), 0)


def _coming(number: int, month: int, today: date) -> Optional[date]:
    """Ближайшая такая дата, начиная с сегодня. Месяц 0 — не назван."""
    for ahead in range(366):
        day = today + timedelta(days=ahead)
        if day.day == number and month in (0, day.month):
            return day
    return None


def _marked(text: str, now: datetime) -> str:
    """Места в тексте — метками ``@first``, ``@day:…``."""
    text = NUMBER_RE.sub(r" @nth:\1 ", text)
    text = DAY_RE.sub(lambda match: _day(match, now), text)
    for kind, pattern in PLACES:
        text = re.sub(rf"\b(?:{pattern})\b", f" @{kind} ", text)
    return text


def _listen(text: str, plan: list, now: datetime) -> Optional[Said]:
    """Разобрать сообщение целиком. None — есть непонятное слово."""
    plain = _plain(text)
    said = Said(undo=bool(UNDO_RE.search(plain)))
    if said.undo:
        plain = UNDO_WORDS_RE.sub(" ", UNDO_RE.sub(" ", plain))
    vocabulary, tokens = _vocabulary(plan), TOKEN_RE.findall(_marked(plain, now))
    apart, start = False, True
    for token in tokens:
        if token in (",", "и") or MOVE_RE.match(token):
            apart = True
        if token.startswith("@"):
            said.marks.append(_place(token))
        elif token == "?" or (start and token in ASKING):  # «пост, где робот…» — не вопрос, «где пост» — вопрос
            said.question = True
        elif token != "," and not _known(token, said):
            hits = _hits(token, vocabulary)
            if not hits:
                return None
            _name(said.marks, hits, apart)
            apart = False
        start = start and (token in FILLER or token == "," or bool(SHOW_RE.match(token)))
    said.this = bool(THIS.intersection(tokens))
    said.question = said.question and not POLITE.intersection(tokens)
    said.marks = _joined(said.marks)
    return said


def _place(token: str) -> Mark:
    kind, _colon, value = token[1:].partition(":")
    if kind == "day":
        return Mark(kind, date.fromisoformat(value))
    return Mark(kind, int(value) if value else None)


def _known(word: str, said: Said) -> bool:
    """Служебное слово: отметить, что оно говорит о просьбе. False — слово о чём-то другом, может быть о посте."""
    if QUEUE_RE.match(word):
        said.queue = said.named = True
    elif ORDER_RE.match(word):
        said.order = True
    elif POST_RE.match(word):
        said.named = True
    elif HOLD_RE.match(word):
        said.hold = True
    elif DROP_RE.match(word):
        said.drop = True
    elif MOVE_RE.match(word):
        said.move = True
    elif OUT_RE.match(word):
        said.out = True
    else:
        return word in FILLER or bool(THING_RE.match(word) or SHOW_RE.match(word))
    return True


def _name(marks: list, hits: dict, apart: bool) -> None:
    """Слово о посте: продолжает название («обход склада») или называет другой пост («хор и рэп»)."""
    last = marks[-1] if marks and marks[-1].kind == "post" else None
    common = {name: last.value[name] + weight for name, weight in hits.items() if name in last.value} if last else {}
    if common and not (apart and _best(last) != _best(Mark("post", hits))):
        last.value = common
    else:
        marks.append(Mark("post", hits))


def _joined(marks: list) -> list:
    """Предлог внутри названия — не место: «снял мастерскую за один оборот», «показывает, кто перед ним»."""
    result: list = []
    for mark in marks:
        side = len(result) > 1 and result[-1].kind in ("before", "after") and result[-2].kind == "post"
        if mark.kind == "post" and side and _best(result[-2]) == _best(mark):
            result.pop()
            result[-1] = Mark("post", dict(Counter(result[-1].value) + Counter(mark.value)))
        else:
            result.append(mark)
    return result


# --------------------------------------------------------------------------- просьба


def read(text: str, plan: list, about: str = "", now: Optional[datetime] = None, undo: bool = False) -> Optional[dict]:
    """Просьба об очереди или None — слова о другом.

    ``plan`` — [(пост, слот)] в порядке выхода (``channel_studio.publication_plan``); ``about`` — пост, о котором речь
    и без названия (ответ на него, только что одобренный); ``undo`` — есть что возвращать.

    Поле ``do``: ``show``, ``undo``, ``place`` (место ``index``), ``offer`` (на день ``day`` слота в очереди нет,
    ближайший — ``index``), ``shift`` (на ``by`` слотов), ``before`` и ``after`` (пост ``other``), ``swap``, ``head``
    (посты ``posts`` подряд с начала), ``drop`` (снять с очереди). Пост — в ``post``; не ясно какой — он пуст, а в
    ``choice`` подходящие.
    """
    said = _listen(text, plan, now or datetime.now(timezone.utc))
    if said is None:
        return None
    places = [mark for mark in said.marks if mark.kind != "post"]
    if said.undo and not places:  # «верни рэп первым» — уже не «как было», а место
        return {"do": "undo"} if undo else None
    if said.drop or said.hold:
        one = not places and len(said.marks) <= 1 and (said.marks or said.this)
        return dict(_subject(said.marks, about), do="drop", named=said.named) if one and _off(said) else None
    show = {"do": "show", "named": said.named}
    if said.question:
        return show if said.queue or said.out or (said.named and said.marks) else None
    request = _several(said) or _anchored(said, about) or _single(said, about, plan)
    if request is not None:
        return dict(request, named=said.named)
    return show if said.queue and not said.marks and not said.move else None


def _off(said: Said) -> bool:
    """«Сними рэп с очереди», «не публикуй рэп». «Убери рэп» без очереди — просьба о черновике, а не о посте в ней."""
    return said.queue or (said.hold and not said.drop)


def _several(said: Said) -> Optional[dict]:
    """Несколько постов сразу: «хор и рэп местами», «сначала хор, потом рэп», «хор первым, рэп вторым», «порядок: …»."""
    posts = [_best(mark) for mark in said.marks if mark.kind == "post"]
    names = [found[0] for found in posts if len(found) == 1]
    if len(names) < 2 or len(names) != len(posts) or len(set(names)) != len(names):
        return None
    places = [mark for mark in said.marks if mark.kind != "post"]
    kinds = {mark.kind for mark in places}
    if kinds == {"swap"} and len(names) == 2:
        return {"do": "swap", "post": names[0], "other": names[1]}
    if (kinds <= {"first", "then"} and "then" in kinds) or (not places and said.order):
        return {"do": "head", "posts": names}
    numbers = [1 if mark.kind == "first" else mark.value for mark in places if mark.kind in ("first", "nth")]
    turns = [mark.kind == "post" for mark in said.marks]
    by_turns = turns in ([True, False] * len(names), [False, True] * len(names))
    if by_turns and sorted(numbers) == list(range(1, len(names) + 1)):
        return {"do": "head", "posts": [name for _number, name in sorted(zip(numbers, names))]}
    return None


def _anchored(said: Said, about: str) -> Optional[dict]:
    """Место относительно другого поста: «рэп после хора», «поставь перед складом», «хор вместо рэпа»."""
    posts = [mark for mark in said.marks if mark.kind == "post"]
    for index, mark in enumerate(said.marks[:-1]):
        anchor = said.marks[index + 1]
        if mark.kind not in SIDES or anchor.kind != "post" or (mark.kind in WEAK and len(posts) < 2):
            continue
        others = [post for post in posts if post is not anchor]
        clear = len(others) <= 1 and len(said.marks) == len(posts) + 1 and len(_best(anchor)) == 1
        if not clear or not (others or said.this or said.move):
            return None
        other = _best(anchor)[0]
        return dict(_subject(others, about), do=SIDES[mark.kind], other=other)
    return None


def _single(said: Said, about: str, plan: list) -> Optional[dict]:
    """Один пост и одно место: «хор первым», «рэп в конец», «склад на 29.12», «поставь его раньше».

    Пост не назван — нужен глагол или местоимение: «следующий» и «давай дальше» (ноябрь) были просьбой о новом
    черновике. Одно «первым» или «последним» понятно и так, если пост на слуху."""
    posts = [mark for mark in said.marks if mark.kind == "post"]
    places = [mark for mark in said.marks if mark.kind != "post"]
    if len(posts) > 1 or len(places) != 1:
        return None
    if not (posts or said.move or said.undo or said.this or (about and places[0].kind in ("first", "last"))):
        return None
    if posts and places[0].kind == "then" and said.marks[0] is places[0]:
        return None  # «хор потом» — позже, а «потом хор» — после чего-то, что не названо
    where = _where(places[0], plan)
    return dict(_subject(posts, about), **where) if where else None


def _where(place: Mark, plan: list) -> Optional[dict]:
    if place.kind in ("first", "next", "ahead"):
        return {"do": "place", "index": 0}
    if place.kind == "last":
        return {"do": "place", "index": LAST}
    if place.kind == "nth":
        return {"do": "place", "index": place.value - 1}
    if place.kind in ("up", "down", "then"):
        return {"do": "shift", "by": -1 if place.kind == "up" else 1}
    if place.kind != "day" or not plan:
        return None
    days = [slot.astimezone(lib.SHIFU_TZ).date() for _post, slot in plan]
    if place.value in days:
        return {"do": "place", "index": days.index(place.value)}
    nearest = min(range(len(days)), key=lambda index: abs((days[index] - place.value).days))
    return {"do": "offer", "index": nearest, "day": place.value.isoformat()}


def _subject(posts: list, about: str) -> dict:
    """Какой пост двигать. Не назван и не ясен из разговора — пусто и без вариантов: выбирать из всех."""
    if not posts:
        return {"post": about, "choice": []}
    names = _best(posts[0])
    return {"post": names[0], "choice": []} if len(names) == 1 else {"post": "", "choice": names}
