"""Счёт вслух по просьбе человека: числа и сегменты строит код (ADR-0148), правит его планировщик (ADR-0150 §5.6).

Сколько чисел просили, код знает из слов человека (:func:`asked_range`); до скольких модель досчитала - из слов
команды (:func:`reached`). n802 марафона М9: «посчитай вслух от одного до сорока» - модель ответила «Считаю, Саша.
Один… Десять.» и молча урезала счёт. Пообещала и не начала («Считаю до семидесяти, слушай внимательно.», #4339;
:func:`promised`) - то же: числа строит код, слова модели не звучат (в них её граница, что может быть выше
``COUNT_MAX``). Дальше ``COUNT_MAX`` код не считает и говорит об этом сам (``COUNT_CAPPED_PHRASE``). Модель отказалась
считать или переспросила - её ответ остаётся: код не считает за неё то, чего она не начинала.

Счёт вслух идёт выступлением по сегментам (:func:`staged`): ``COUNT_PER_SEGMENT`` чисел в сегменте, предложение на
число. Сегмент - то, что планировщик умеет править на границе (решение О7): звучащий дочитывается, не отданные на
звучание заменяются, речь не рвётся. Правка формы («и после каждого числа добавляй слово шаг», #4207, #4342) - это
сегменты идущего счёта в форме правки (:func:`reformed`): числа - идущего ряда, от модели - только слова формы
(:func:`series`), сказанное снимает владелец выступления. Решение Шифу 11.12.2026: счёт ведёт планировщик, как
оптимально; прежнее правило «реплику счёта резать на границе числа» (#4207, 04.11) снято - у сегментов оно не нужно.

У агента с текстовым каналом (чат) счёт - текст: урезанный моделью достраивает код (:func:`full_count`), как раньше.
Пределы и глаголы - в :mod:`.knowledge`, числительные - в :mod:`.plan.repeats`. Разбор - по словам и таблицам, без
регексов. Модуль чистый: без ROS и I/O.
"""

from __future__ import annotations

from collections import Counter
from dataclasses import replace
from typing import Dict, List, NamedTuple, Optional, Sequence, Tuple

from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog.command import Command, Performance
from rob_box_dialog.plan.repeats import NUMERAL_GENITIVE, NUMERAL_SAY, NUMERAL_WORDS, SENTENCE_END, cardinal, words

_VALUE: Dict[str, int] = {**NUMERAL_WORDS, **NUMERAL_GENITIVE}
#: Слова границ просьбы о счёте: «от M», «до N».
_BOUNDS = ("от", "до")
#: Знаки конца части фразы: элемент счёта - число и слова его формы до такого знака («Один шаг, два шага.»).
_CLAUSE_ENDS = SENTENCE_END + ",;:"


class Item(NamedTuple):
    """Элемент счёта: число, слова его формы после числа («шаг») и конец его части фразы в тексте (символ)."""

    number: int
    form: Tuple[str, ...]
    end: int


class Series(NamedTuple):
    """Счёт в реплике: текст до первого числа, элементы по порядку и текст после последнего."""

    lead: str
    items: Tuple[Item, ...]
    trailer: str


def _number_at(tokens: Sequence[str], i: int) -> Tuple[Optional[int], int]:
    """Число, что начинается со слова ``i`` (цифры, слово, составное «двадцать один» / «тридцати пяти»), и сколько
    слов оно заняло; не число - ``(None, 0)``. Составное - только в одном падеже: «до сорока. Один» - это 40 и 1, а не
    41 (#4320)."""
    word = tokens[i] if i < len(tokens) else ""
    if word.isdigit():
        return int(word), 1
    value = _VALUE.get(word)
    if value is None:
        return None, 0
    after = tokens[i + 1] if i + 1 < len(tokens) else ""
    unit = _VALUE.get(after) if (word in NUMERAL_GENITIVE) == (after in NUMERAL_GENITIVE) else None
    if 20 <= value <= 90 and value % 10 == 0 and unit is not None and 1 <= unit <= 9:
        return value + unit, 2
    return value, 1


def asked_range(text: str) -> Optional[Tuple[int, int]]:
    """Счёт, о котором просит реплика человека: ``(от, до)`` - глагол счёта (``knowledge.COUNT_VERBS``) и «до N»
    («от M» - начало, без него с одного); не просьба о счёте - ``None``."""
    tokens = words(text)
    if not set(tokens) & set(kn.COUNT_VERBS):
        return None
    bounds: Dict[str, int] = {}
    for i, token in enumerate(tokens):
        value, _ = _number_at(tokens, i + 1) if token in _BOUNDS and token not in bounds else (None, 0)
        if value is not None:
            bounds[token] = value
    if "до" not in bounds:
        return None
    return bounds.get("от", 1), bounds["до"]


def said_numbers(text: str, bounds: bool = True) -> Tuple[int, ...]:
    """Числа текста по порядку, составные - одним числом («Двадцать один.» - 21). ``bounds=False`` - без границ
    просьбы («до сорока», «от пяти»): это пересказ просьбы, а не счёт."""
    tokens = words(text)
    out: List[int] = []
    i = 0
    while i < len(tokens):
        value, used = _number_at(tokens, i)
        if value is not None and (bounds or not i or tokens[i - 1] not in _BOUNDS):
            out.append(value)
        i += used or 1
    return tuple(out)


def reached(cmd: Command) -> Tuple[int, ...]:
    """Числа, что звучат в команде: речь и сегменты выступления. Граница просьбы в словах модели - не досчитанное
    число (#4320: «Считаю до сорока. Один, …» читалось как 41, 2, … - счёт «полный», и код его не достраивал)."""
    parts = [cmd.speech or "", *(cmd.perform.segments if cmd.perform is not None else ())]
    return tuple(n for part in parts for n in said_numbers(part, bounds=False))


def short_count(cmd: Command, asked: Tuple[int, int]) -> bool:
    """Модель начала счёт (не меньше двух чисел), но до конца просьбы не дошла."""
    nums = reached(cmd)
    if len(nums) < 2:
        return False
    start, end = asked
    return (max(nums) < end) if end >= start else (min(nums) > end)


def promised(cmd: Command) -> bool:
    """Речь модели обещает счёт (#4339): глагол счёта 1-го лица (``knowledge.COUNT_PROMISE_VERBS``) без отрицания перед
    ним и без мнения после («считаю, что…»), либо глагол начала с предметом счёта («начинаю считать»). Переспрос
    (``ask``) - не обещание."""
    if cmd.ask:
        return False
    tokens = words(cmd.speech or "")
    for i, token in enumerate(tokens):
        before = set(tokens[max(0, i - 2):i])
        after = tokens[i + 1] if i + 1 < len(tokens) else ""
        if before & set(kn.COUNT_PROMISE_UNLESS_BEFORE):
            continue
        if token in kn.COUNT_PROMISE_VERBS and after not in kn.COUNT_PROMISE_UNLESS_AFTER:
            return True
        if token in kn.COUNT_PROMISE_STARTS and after in kn.COUNT_PROMISE_OBJECTS:
            return True
    return False


def owed(cmd: Command, asked: Tuple[int, int]) -> bool:
    """Счёт за моделью: начала и не досчитала (:func:`short_count`) или пообещала и не начала (:func:`promised`, меньше
    двух чисел)."""
    return short_count(cmd, asked) or (len(reached(cmd)) < 2 and promised(cmd))


def say(number: int) -> str:
    """Число 0…100 словами (именительный): «сорок два»."""
    if number in NUMERAL_SAY:
        return NUMERAL_SAY[number]
    return f"{NUMERAL_SAY[number - number % 10]} {NUMERAL_SAY[number % 10]}"


def count_text(numbers: Sequence[int]) -> str:
    """Числа словами, каждое - своим предложением: «Один. Два. Три.»."""
    return " ".join(f"{say(n).capitalize()}." for n in numbers)


def counted(asked: Tuple[int, int]) -> Tuple[Tuple[int, ...], bool]:
    """Числа счёта кодом (вверх или вниз) и урезан ли он до ``knowledge.COUNT_MAX``."""
    start, end = (min(n, kn.COUNT_MAX) for n in asked)
    step = 1 if end >= start else -1
    return tuple(range(start, end + step, step)), max(asked) > kn.COUNT_MAX


def full_count(cmd: Command, text: str) -> Optional[Command]:
    """Команда со счётом, построенным кодом, когда реплика ``text`` просила счёт до N, а модель досчитала меньше или
    только пообещала (:func:`owed`); иначе ``None`` - команда модели остаётся. Так счёт идёт у агента с текстовым
    каналом: весь влезает в речь - текстом; счёт вслух - :func:`staged`."""
    asked = asked_range(text)
    if asked is None or cmd.edit_pending or not owed(cmd, asked):
        return None
    numbers, capped = counted(asked)
    lead = phrases.text(kn.COUNT_CAPPED_PHRASE, top=_genitive(kn.COUNT_MAX)) if capped else ""
    whole = " ".join(part for part in (lead, count_text(numbers)) if part)
    if len(whole) <= kn.SPEECH_MAX_CHARS:
        return replace(cmd, speech=whole, perform=None, ask=None)
    step = kn.COUNT_PER_SEGMENT
    segments = [count_text(numbers[i:i + step]) for i in range(0, len(numbers), step)]
    if lead:
        segments[0] = f"{lead} {segments[0]}"
    return replace(cmd, speech=None, ask=None, perform=Performance(kind="poem", segments=tuple(segments)))


def _clauses(text: str) -> List[Tuple[int, int]]:
    """Части фразы ``(начало, конец)`` между знаками :data:`_CLAUSE_ENDS`."""
    out, start = [], 0
    for i, ch in enumerate(text + _CLAUSE_ENDS[0]):
        if ch in _CLAUSE_ENDS:
            out.append((start, i))
            start = i + 1
    return out


def _clause_items(clause: str, end: int) -> List[Item]:
    """Элементы одной части фразы: каждое число (не граница «до N») и слова после него до следующего числа."""
    tokens, out, i = words(clause), [], 0
    while i < len(tokens):
        value, used = _number_at(tokens, i)
        if value is not None and not (i and tokens[i - 1] in _BOUNDS):
            out.append(Item(value, (), end))
        elif value is None and out:
            out[-1] = out[-1]._replace(form=out[-1].form + (tokens[i],))
        i += used or 1
    return out


#: Часть фразы без чисел сразу за «число,»: номер элемента, её слова и конец в тексте.
_Loose = Tuple[int, Tuple[str, ...], int]


def series(text: str) -> Series:
    """Счёт реплики по элементам (:class:`Item`): «Считаю. Один шаг, два шага. Пришли.» - lead «Считаю.», (1, шаг),
    (2, шага), trailer «Пришли.». Слова части фразы перед её первым числом в форму не идут.

    Форма через запятую - тоже форма, если повторяется: «Восемь, шаг. Девять, шаг.» - (8, шаг), (9, шаг). Так модель
    ответила на правку «после каждого числа добавляй слово шаг» 12.12.2026 (запуск 48921012113): «шаг» после запятой
    уходил в концовку, и робот досчитал голыми числами, сказав «шаг.» отдельной репликой в конце. Слова после запятой,
    что встретились один раз («Один, два, три, вот и всё.»), формой не становятся - это концовка, как раньше."""
    items: List[Item] = []
    loose: List[_Loose] = []
    first = last = 0
    for start, end in _clauses(text):
        found = _clause_items(text[start:end], end)
        if not found and items and _after_number_comma(text, start, last, items[-1]):
            loose.append((len(items) - 1, tuple(words(text[start:end])), end))
        first = first if items or not found else start
        last = end if found else last
        items += found
    if not items:
        return Series(text.strip(), (), "")
    last = _attach_repeated(items, loose, last)
    return Series(text[:first].strip(), tuple(items), text[last:].lstrip(_CLAUSE_ENDS + " ").strip())


def _after_number_comma(text: str, start: int, last: int, item: Item) -> bool:
    """Часть фразы с ``start`` стоит сразу за «число,»: перед ней запятая (конец части с числом - ``last``), а слов
    формы у числа ещё нет."""
    return not item.form and last == start - 1 and text[last] == ","


def _attach_repeated(items: List[Item], loose: Sequence[_Loose], last: int) -> int:
    """Слова после запятой, что стоят так у двух и более чисел, - форма этих чисел (правит ``items``); возвращает
    конец счёта в тексте: дальше него - концовка."""
    repeated = {form for form, seen in Counter(tokens for _, tokens, _ in loose).items() if form and seen > 1}
    for index, tokens, end in loose:
        if tokens in repeated:
            items[index] = items[index]._replace(form=tokens, end=end)
            last = max(last, end)
    return last


def _counts(items: Sequence[Item]) -> bool:
    """Ряд счёта: не меньше двух чисел подряд с шагом 1 (вверх или вниз), все - в пределах ``COUNT_MAX``."""
    steps = {b.number - a.number for a, b in zip(items, items[1:])}
    return len(items) >= 2 and len(steps) == 1 and steps <= {1, -1} and max(i.number for i in items) <= kn.COUNT_MAX


def is_count(text: str) -> bool:
    """Реплика - счёт (:func:`_counts`)."""
    return _counts(series(text).items)


def counts_aloud(segments: Sequence[str]) -> str:
    """Счёт, что идёт сегментами выступления: их текст одной строкой, если это ряд счёта (:func:`is_count`) и числа -
    не меньше половины слов. «Сорок.» последним сегментом и концовка «И двадцать. Вот и всё, Саша.» - счёт; сказка, где
    герой считает «две, три», - нет. Не счёт - ``""``."""
    whole = " ".join(segments)
    tokens = words(whole)
    numbers = sum(1 for token in tokens if token.isdigit() or token in _VALUE)
    return whole if is_count(whole) and numbers * 2 >= len(tokens) else ""


def told_count(cmd: Command) -> str:
    """Счёт в ответе модели: речь-счёт или выступление-счёт (:func:`counts_aloud`) одной строкой; не счёт - ``""``.
    Порядковые читаются количественными (``plan.repeats.cardinal``): на «добавляй слово шаг» модель пишет и «Первый
    шаг, второй шаг, … сороковой шаг» (живой робот 11.12, 22:13Z) - это тот же счёт в другой форме."""
    speech = cardinal(cmd.speech or "")
    if speech and is_count(speech):
        return speech
    return counts_aloud([cardinal(segment) for segment in cmd.perform.segments]) if cmd.perform is not None else ""


def _sentence(number: int, form: Sequence[str]) -> str:
    return " ".join((say(number).capitalize(), *form)) + "."


def _own_count(cmd: Command, asked: Tuple[int, int]) -> Optional[Series]:
    """Счёт, что модель досчитала сама (речью или выступлением), как ряд: с числа, о котором просили, подряд. Не счёт с
    начала просьбы («Раз, два, три… сорок!» - «раз» не число таблиц, ряд с пропуском) - ``None``."""
    row = series(cmd.speech or " ".join(cmd.perform.segments if cmd.perform is not None else ()))
    return row if _counts(row.items) and row.items[0].number == asked[0] else None


def staged(cmd: Command, text: str) -> Optional[Command]:
    """Счёт вслух, о котором просила реплика ``text``, - выступлением по сегментам: ``COUNT_PER_SEGMENT`` чисел в
    сегменте, предложение на число. Короткий счёт - тоже (один-два сегмента): у реплики сегментов нет, и править её
    на границе планировщику нечем (ADR-0150 §5.6.4, О7; решение Шифу 11.12).

    Модель не досчитала или только пообещала (:func:`owed`) - числа строит код до ``COUNT_MAX``, её слова не звучат.
    Досчитала сама - числа и слова формы её («Один шаг. Два шага.»), слова до счёта идут в первый сегмент, после счёта
    - последним сегментом. Отказ, переспрос, правка идущего выступления и реплика без просьбы о счёте - ``None``:
    команда модели остаётся."""
    asked = asked_range(text)
    if asked is None or cmd.edit_pending:
        return None
    if owed(cmd, asked):
        numbers, capped = counted(asked)
        lead = phrases.text(kn.COUNT_CAPPED_PHRASE, top=_genitive(kn.COUNT_MAX)) if capped else ""
        sentences, trailer = [_sentence(n, ()) for n in numbers], ""
    else:
        row = _own_count(cmd, asked)
        if row is None:
            return None
        lead, trailer = row.lead, row.trailer
        sentences = [_sentence(item.number, item.form) for item in row.items]
    step = kn.COUNT_PER_SEGMENT
    segments = [" ".join(sentences[i:i + step]) for i in range(0, len(sentences), step)]
    segments[0] = " ".join(part for part in (lead, segments[0]) if part)
    return replace(cmd, speech=None, ask=None,
                   perform=Performance(kind="poem", segments=tuple(segments + ([trailer] if trailer else []))))


def _agreement(number: int) -> str:
    """Как число согласует слово после себя: «один шаг» / «два шага» / «пять шагов»; 11-14 - как «пять»."""
    if 11 <= number % 100 <= 14:
        return "many"
    return {1: "one", 2: "few", 3: "few", 4: "few"}.get(number % 10, "many")


def _forms(items: Sequence[Item]) -> Tuple[Dict[int, Tuple[str, ...]], Dict[str, Tuple[str, ...]], Tuple[str, ...]]:
    """Формы правки: у числа своя; у чисел того же согласования - самая частая среди них («пятнадцать» берёт форму
    от «пять», а не от «два»); и самая частая в правке - когда такого согласования в ней нет. Форма длиннее обычной
    для этой правки («пять шагов и так далее» при форме в одно слово) режется до обычной длины: хвост фразы модели -
    не слова формы."""
    width = Counter(len(i.form) for i in items).most_common(1)[0][0] if items else 0
    cut = [i._replace(form=i.form[:width]) for i in items]
    by_number = {i.number: i.form for i in cut}
    by_agreement: Dict[str, Counter] = {}
    for item in cut:
        by_agreement.setdefault(_agreement(item.number), Counter())[item.form] += 1
    common = Counter(i.form for i in cut).most_common(1)
    return (by_number, {kind: seen.most_common(1)[0][0] for kind, seen in by_agreement.items()},
            common[0][0] if common else ())


def _row_forms(numbers: Sequence[int], told: Series) -> List[Tuple[str, ...]]:
    """Форма каждого числа ``numbers`` по правке ``told``: у числа своя, иначе форма чисел того же согласования, иначе
    самая частая форма правки (:func:`_forms`)."""
    by_number, by_agreement, fallback = _forms(told.items)
    return [by_number[n] if n in by_number else by_agreement.get(_agreement(n), fallback) for n in numbers]


def formed(edit: str) -> bool:
    """Правка несёт слова формы («Один шаг, два шага»), а не голые числа («Шесть, семь, восемь.»)."""
    return any(_forms(series(edit).items)[0].values())


def reformed(segments: Sequence[str], edit: str) -> Tuple[str, ...]:
    """Счёт, что идёт сегментами ``segments``, целиком в форме правки ``edit`` (#4342): те же числа в тех же
    сегментах, предложение на число; концовка правки («Вот и всё.») - последним сегментом; сегмент без чисел (концовка
    прежнего счёта) в новый ряд не идёт.

    Так правка счёта-выступления ложится на план сегментов (ADR-0150 §5.6.4, О7): числа - идущего ряда, от модели -
    только форма, прислала она счёт целиком или урезала. Что из ряда уже отдано на звучание, знает владелец
    выступления: сказанное он снимает сам (``plan.repeats.drop_said``), а новая и прежняя версия одного сегмента
    называют одни числа - какая ни прозвучит на границе, счёт идёт подряд. Форма та же, что уже идёт, и концовки
    нет - ``()``: править нечего."""
    told = series(edit)
    rows = [series(segment).items for segment in segments]
    numbers = [item.number for items in rows for item in items]
    forms = dict(zip(numbers, _row_forms(numbers, told)))
    if not told.trailer and all(forms[item.number] == item.form for items in rows for item in items):
        return ()
    count = [" ".join(_sentence(item.number, forms[item.number]) for item in items) for items in rows if items]
    return tuple(count + ([told.trailer] if told.trailer else []))


def _genitive(number: int) -> str:
    return next(word for word, value in NUMERAL_GENITIVE.items() if value == number)


__all__ = ["Item", "Series", "asked_range", "count_text", "counted", "counts_aloud", "formed", "full_count",
           "is_count", "owed", "promised", "reached", "reformed", "said_numbers", "say", "series", "short_count",
           "staged", "told_count"]
