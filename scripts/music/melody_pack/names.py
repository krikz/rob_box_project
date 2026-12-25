"""Имена пьесы: под какими названиями её просят, если в архиве она «Nirvana - Come As You Are (easy piano)»."""

from __future__ import annotations

import re
import unicodedata
from collections import defaultdict

#: Слова об аранжировке, а не о пьесе: имя они только прячут.
ARRANGEMENT_WORDS = frozenset(
    """
    a ab acapella accordion advanced alto an and arr arrange arranged arrangement arreglo b bagpipe bagpipes band
    baritone bass bassoon bb beginner beginners brass bwv by c capella cappella cello choir chords chorus clarinet
    complete cover d db doublebass draft drums drumset duet duo e easier easy eb edit ensemble euphonium f final
    fingering fingerings flat flute for from full g gb glockenspiel grade guitar handbells hard harp in instrumental
    intermediate intro key keyboard kv lesson level long lyrics main major marimba melody minor movement music mvt new
    no oboe octet of official on op opus orchestra orchestral organ original ost part parts percussion piano piccolo
    practice quartet quintet recorder remix revised sab satb sax saxophone score septet sextet sharp sheet sheets short
    simple solo song soprano soundtrack ssa string strings tab tabs tema tenor the theme themes title to transcribed
    transcription transposed trio trombone trumpet ttbb tuba tutorial ukulele updated ver version viola violin vocal
    voice voices winds wip with woodwind woodwinds xylophone
    """.split()
)
#: Из них те, что в произнесённом названии лишние и по краям. Остальные («Song of Storms», «To Zanarkand») — его часть.
_TECHNICAL = ARRANGEMENT_WORDS - set(
    "a an and at b c d down e f from full g hard in key long lyrics main major minor movement music new no of on op"
    " opus original part song tema the theme themes title to voice voices".split()
)
_ARTICLES = frozenset(("a", "an", "the"))
#: Слова, по которым пьесу не узнать.
_WEAK = frozenset("your you my me i we us it this that".split())
#: Попурри и упражнения: одной темы у них нет.
_JUNK = re.compile(
    r"medley|mash ?-?up|megamix|untitled|compilation|popurri|pot ?pourri|exercise|scales?\b|warm ?-?up|sight ?-?reading"
    r"|\btest\b|\bpractice\b|\betude for\b|попурри|упражнени|гамм[аы]\b",
    re.I,
)
#: Песни вермахта и нацистов. Колонка их не споёт и в шутку.
_BANNED = re.compile(
    r"horst.?wessel|die fahne hoch|morschen knochen|\bss marschiert|panzerlied|teufelslied|\berika\b(?=.*(marsch|niel"
    r"|german|deutsch))|westerwald|wehrmacht|luftwaffe|\bnazi|hitler|third reich|dritte[sn]? reich|bomben auf engel",
    re.I,
)
_SPLIT = re.compile(
    r"\s+[-–—:|/~•·]+\s+|\s*[:|/()\[\]{}«»\"“”„_]+\s*|\s+-|-\s+|\.\s+|,\s+|;\s+|\bfrom\b|\bby\b|\baka\b"
    r"|\bfeat\.?\b|\bft\.?\b",
    re.I,
)
#: Имя, под которым живут разные пьесы. Само по себе, без остального названия, оно пьесу не называет.
_GENERIC = re.compile(
    r"(?:\d+(?:st|nd|rd|th)?|[ivxl]+|[a-z]|symphony|sonata|sonatina|concerto|prelude|suite|nocturne|ballade|caprice"
    r"|adagio|allegro|andante|largo|presto|minuet|minuetto|menuet|waltz|valse|etude|study|fugue|partita|sinfonia"
    r"|invention|air|aria|gavotte|gigue|bourree|sarabande|courante|allemande|rondo|scherzo|serenade|fantasia|impromptu"
    r"|mazurka|polonaise|requiem|mass|jazz|blues|rock|pop|anime|christmas|reprise|opening|ending|ed|tv|size|voicings"
    r"|leadsheet|playback|chord|symbol|your|me|i|you|my|this|that|sensation|bts|undertale|minecraft|pokemon|zelda"
    r"|disney|pentatonix|final fantasy)(?: (?:\d+(?:st|nd|rd|th)?|[ivxl]+))*"
)
_WORD = re.compile(r"[0-9a-zа-я]+(?:['’`][a-zа-я]+)*", re.I)
#: Часть имён каталог хранит испорченными: UTF-8 прочитан как Latin-1, и половина байтов потеряна. Восстанавливаем
#: только тех, кого спрашивают, а слово, где букв уже не узнать, выбрасываем.
_REPAIRED = {"DvoÅák": "Dvořák", "JanáÄek": "Janáček", "StanisÅaw": "Stanisław"}
_LOST = re.compile(
    r"\S*(?:[\x80-\xa0£¤¥¦§¨¬®¯±²³µ¶¹¼½¾×÷]|[Ͱ-Ͽ][À-ÿ]|[À-ÿ][Ͱ-Ͽ]|(?<=[a-zß-ÿ])[À-Þ]|(?<=[A-Z])[ÄÅÆÉ](?=[a-z])"
    r"|(?!ää|öö|[çñ][àáãéêíóôõú]|.ß|ß)[À-ÿ¡-¿]{2})\S*|(?<!\S)[ãåâäêëìíæçð](?!\S)"
)
_LOST_BRACKET = re.compile(r"(?<!\S)ã(?=\w)|ã(?=[A-Z])|â(?=\d)")


def readable(text: str) -> str:
    """Имя без испорченных слов: «Äåª» — не название."""
    for broken, name in _REPAIRED.items():
        text = text.replace(broken, name)
    return " ".join(_LOST.sub(" ", _LOST_BRACKET.sub(" ", text)).split())


def plain(text: str) -> str:
    """Строчные буквы без ударений; «ё» и «й» остаются собой: «ё» — «е», «й» — «й»."""
    marked = unicodedata.normalize("NFKD", str(text or "").lower().replace("ё", "е").replace("й", "\0"))
    return "".join(sign for sign in marked if not unicodedata.combining(sign)).replace("\0", "й")


def _same_length(text: str) -> str:
    """То же, но знак в знак: место слова в упрощённой строке — его место в исходной."""
    return "".join((plain(sign) or " ")[0] for sign in text)


def words_of(text: str) -> list:
    return [re.sub(r"['’`]", "", word) for word in _WORD.findall(plain(text))]


def _parts(title: str) -> list:
    """Всё название и его куски: «Rousseau: Billy Joel - Piano Man» — это и «Piano Man»."""
    return [part for part in (title, *_SPLIT.split(title)) if part]


def _people(composer: str) -> frozenset:
    return frozenset(word for word in words_of(composer) if len(word) > 2)


def _cores(part: str, people: frozenset) -> list:
    """Имена в куске названия: ключ без слов об аранжировке, написание, у которого такие слова убраны по краям, и весь
    кусок как есть. От «Piano Man», «Your Song» и «In Dreams» остаётся слово, по которому пьесу не узнать, — такие зовём
    целиком."""
    spelled = [(re.sub(r"['’`]", "", match[0]), match) for match in _WORD.finditer(_same_length(part))]
    left = [word for word, _ in spelled if word not in ARRANGEMENT_WORDS and word not in people]
    if not left:
        return []
    spelled = _without(spelled, people, people | {"by", "from"})
    whole = _between(part, spelled)
    spelled = _without(spelled, frozenset(), _TECHNICAL | people | {"in", "from", "and", "of", "op", "opus"})
    full = [word for word, _ in spelled if word not in _ARTICLES and word not in people]
    weak = set(left) <= _WEAK
    named = len(full) <= 4 and (weak or _hides(left, full))
    if not named:
        spelled = _without(spelled, (_TECHNICAL - {"for"}) | people | {"and", "of"}, frozenset())
    spelling, keys = _between(part, spelled), [" ".join(full)] * named + [" ".join(left)] * (not (named and weak))
    return [(key, spelling, whole) for key in dict.fromkeys(keys)]


def _hides(left: list, full: list) -> bool:
    """От названия осталось одно слово, а начиналось оно с другого: «Piano Man»."""
    return len(left) == 1 and full[0] in ARRANGEMENT_WORDS and not _GENERIC.fullmatch(left[0])


def _without(spelled: list, first: frozenset, last: frozenset) -> list:
    """Слова куска без лишних по краям."""
    start, end = 0, len(spelled)
    while end > start and spelled[end - 1][0] in last:
        end -= 1
    while start < end and spelled[start][0] in first:
        start += 1
    return spelled[start:end]


def _between(part: str, spelled: list) -> str:
    """Кусок названия от первого из этих слов до последнего."""
    start, end = spelled[0][1].start(), spelled[-1][1].end()
    end += re.match(r"[!?.]*", part[end:]).end()
    spelling = part[start:end].rstrip(".")
    return spelling + ")" * (spelling.count("(") - spelling.count(")"))


def names_of(title: str, composer: str = "") -> list:
    """Имена пьесы ``(ключ, написание)``: всё название, потом его куски. Место в списке — чем дальше, тем слабее."""
    people, found = _people(composer), {}
    for part in _parts(title):
        for key, spelling, _whole in _cores(part, people):
            found.setdefault(key, spelling)
    return list(found.items())


def called_in(key: str, records: list) -> str:
    """Как пьесу с этим ключом зовут её собственные записи ``(название, автор)``, от самой верной: так, как пишут хотя
    бы две из них («Flower Duet», а не «Flower»), иначе — без слов об аранжировке по краям."""
    same, found = defaultdict(list), []
    for title, author in records:
        people = _people(author)
        rows = [row[1:] for part in _parts(title) for row in _cores(part, people) if row[0] == key]
        if rows:
            found.append(min(rows, key=lambda row: len(row[1])))
            same[" ".join(words_of(found[-1][1]))].append(found[-1][1])
    if not found:
        return ""
    often = max(same.values(), key=lambda texts: (len(texts), -len(texts[0])))
    if len(often) >= 2:
        return min(often, key=lambda text: text.isupper() or text.islower())
    spelling, whole = found[0]
    return whole if len(words_of(spelling)) == 1 and len(words_of(whole)) <= 3 else spelling


def is_name(key: str, place: int) -> bool:
    """Просят ли пьесу таким именем. «Соната» целиком — имя, а кусок «соната» из длинного названия — нет."""
    if not 3 <= len(key) <= 60 or re.fullmatch(r"[\d ]+", key):
        return False
    return place == 0 or not _GENERIC.fullmatch(key)


def is_generic(key: str) -> bool:
    return _GENERIC.fullmatch(key) is not None


def is_song(title: str, composer: str = "") -> bool:
    """Пьеса ли это, а не попурри, упражнение или марш вермахта."""
    return not (_JUNK.search(title) or _BANNED.search(f"{title} {composer}"))
