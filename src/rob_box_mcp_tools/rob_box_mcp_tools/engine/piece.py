"""Одиночная пьеса: кандидаты произведения → выбор → перебор fail-open (ADR-0157 §2.3, §3.2, §3.3; PR-2, PR-3).

Кандидаты строит код (``works.WorkRef``): слова заказа делятся на композитора и название (композитор — слово, которое
в поле «композитор» каталога встречается чаще, чем в названиях; без индекса партитур — слово из ``artist`` записей
RTTTL, найденных поиском); пьесы с таким автором и названием нет — слова делит запись, где стоят они все
(:func:`as_written`). Тональность — слот. Партитуры — ``ScoreLibrary.work_candidates`` (поле ``composer``,
слово целиком), записи RTTTL — находки поиска темы и ``theme_links``, проверенные по ``artist``: «Mundian To Bach Ke»
(Panjabi MC) при «сыграй Баха» — не кандидат. Выбор — ``choice.DeterministicChooser`` (признаки §3.3, недавнее из
``music_history``); названо произведение — уровни: его партитуры, его RTTTL, затем остальное (ближайшее по
композитору), свежесть — внутри уровня (решение координатора 12.10: единственную годную партитуру «Токкаты» история
не выталкивает в рингтон). Не сложился ни один — поиск по названию целиком, затем ближайшее по словам заказа.
Названный композитор (#3604) — жёсткий фильтр: кандидаты не его не попадают в выбор (``candidates``), поиск по
названию целиком (он композитора не знает) при нём не запускается; его кандидатов нет вовсе — ``COMPOSER_MISSING``.
Как пьеса звучит, знают рингтоны с её названием: по ним судят партитуры (:mod:`.piece_tune`, #3609).
Просят любую из группы («новогоднюю песню», :class:`AnyOf`) — модель не нужна: играть можно каждую, выбирает кубик,
и недавно игравшая песня уступает другим.
"""

from __future__ import annotations

import logging
import time
from dataclasses import dataclass, replace
from itertools import islice
from typing import Any, Callable, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

from rob_box_music.choice import (DETERMINISTIC, Choice, ChoiceQuestion, DeterministicChooser, Option, play_stats,
                                  recency)
from rob_box_music.instruments import LeadChoice
from rob_box_music.knowledge import TITLE_EXACT, TITLE_PARTIAL, WORK_SCORE_CANDIDATES
from rob_box_music.rtttl import CONTOUR_NOTES, contour
from rob_box_music.spoken_title import spoken_title
from rob_box_music.works import RTTTL, SCORE, WorkCandidate, WorkRef, WorkWord, hook_words

from ..core.translit_ru import transliterate_ru
from .chooser_model import ChainModel
from .classic import ClassicPick, PieceMemory, pick_piece, pick_record, pick_score
from .full_names import address, spelled
from .piece_tune import PieceTune, first_question, piece_tune
from .same_piece import exactly_named, names_whole, signed_alone
from .score_library import PlanMaterials
from .search import Term, ThemeHits, part_query, short_words
from .sung_piece import sung_candidates, with_words

_LOG = logging.getLogger(__name__)
#: Записи RTTTL по ``id`` с названием для голоса: ``ids -> {id: (запись, название)}``.
RecordLookup = Callable[[Iterable[str]], Dict[str, Tuple[Dict[str, Any], str]]]
#: Ключ ``played``: заказ назвал композитора, а его кандидатов нет вовсе (#3604) — чужое вместо него код не ставит.
COMPOSER_MISSING = "composer_missing"
#: Кандидатов в строке лога выбора.
_LOG_CANDIDATES = 8
#: Столько секунд помнится последний поиск кандидатов: вопрос «знаешь пьесу?» и её заказ — один поиск (#3609).
_FOUND_S = 10.0
#: Сколько подходящих пьес пробовать собрать синтом, прежде чем петь без него (:meth:`PieceChain.asked`).
ASKED_TRIES = 6
#: Столько партитур с именем из заказа смотреть, чтобы среди чужих нашлись его собственные (:func:`own_scores`).
_SIGNED_SCORES = 64


def _played_mark(option: Option) -> str:
    return f" [играли {option.plays.count}]" if option.plays and option.plays.count else ""


def query_terms(hits: ThemeHits, work: str) -> Tuple[Term, ...]:
    """Слова заказа с написаниями в архиве — те, по которым искался поиск темы; подставной поиск строк не отдаёт —
    та же ``part_query`` без каталога RTTTL (семена реестра и звучание слова)."""
    parts = hits.query.parts if hits.query is not None else (part_query(None, work),)
    return tuple(t for p in parts for t in p.terms)


def work_word(term: Term) -> WorkWord:
    """Слово заказа для поиска по полям каталога: написания архива, само слово латиницей и как сказано."""
    return WorkWord(tuple(a.lower() for a in term.alts), tuple(x for x in term.latin[:2] if x), term.word)


def same_composer(composer: List[WorkWord], title: List[WorkWord], by_scores: List[WorkWord],
                  scores: Any) -> Tuple[List[WorkWord], List[WorkWord]]:
    """Слово, не совпавшее с остальными по композитору в индексе партитур, — не автор (#3608: «ебанем» звучит как
    фамилия, а общих партитур с «Вагнера» нет): оно уходит в название, иначе у автора «нет пьес»."""
    if len(by_scores) < 2:
        return composer, title
    core = scores.composer_core(by_scores)
    dropped = [w for w in by_scores if w not in core]
    return [w for w in composer if w not in dropped], title + dropped


def signed_by(word: WorkWord, others: Sequence[WorkWord], records: Mapping[str, Mapping[str, Any]]) -> bool:
    """Слово — имя автора записей RTTTL: стоит в ``artist``, и остальные слова заказа есть у тех же записей. Есть они
    только у чужих — это слово названия («братья марио»: «Da Brat» о Марио не пела, #3609)."""
    signed = [r for r in records.values() if word.named_in(r.get("artist"))]

    def fits(rows: Iterable[Mapping[str, Any]]) -> bool:
        return any(other.named_in(f"{r.get('title') or ''} {r.get('artist') or ''}") for r in rows for other in others)

    return bool(signed) and (fits(signed) or not fits(records.values()))


def work_ref(terms: Sequence[Term], key: str, scores: Any, records: Mapping[str, Mapping[str, Any]]) -> WorkRef:
    """Слова заказа → ``WorkRef``: композитор — по индексу партитур (``composer_role``), индекс не знает слова —
    по ``artist`` записей RTTTL (:func:`signed_by`). Обращение — не автор: «Mr. Blue Sky» — название (#3609)."""
    composer, title, by_scores = [], [], []
    said = [work_word(term) for term in terms]
    for word in said:
        role = False if address(word.said) else scores.composer_role(word)
        if role is None:
            role = signed_by(word, [other for other in said if other is not word], records)
        elif role:
            by_scores.append(word)
        (composer if role else title).append(word)
    composer, title = same_composer(composer, title, by_scores, scores)
    return WorkRef(tuple(composer), tuple(title), key)


def with_short_words(ref: WorkRef, work: str, scores: Any) -> WorkRef:
    """«Аве мария» — это «Ave Maria», а не «Maria» (#3609): короткое слово заказа (:func:`.search.short_words`) — слово
    названия, если есть партитура, где стоят и оно, и все остальные слова."""
    said = {word.said for word in (*ref.composer, *ref.title)}
    short = [(transliterate_ru(word), word) for word in short_words(work) if word not in said]
    if not short or not ref.title:
        return ref
    whole = replace(ref, title=(*(WorkWord((latin,), (latin,), word) for latin, word in short), *ref.title))
    exact = any(c.title_match >= TITLE_EXACT for c in scores.work_candidates(whole, 1))
    return whole if exact else ref


def in_catalog(ref: WorkRef, scores: Any, records: Mapping[str, Mapping[str, Any]]) -> bool:
    """Есть партитура или запись с полным названием заказа — и его автора, если он назван (тональность не в счёт)."""
    ref = replace(ref, key="")
    return any(c.title_match >= TITLE_EXACT for c in (*ref.rtttl(records), *scores.work_candidates(ref)))


def divided_by(record: Mapping[str, Any], said: Sequence[WorkWord]) -> Optional[Tuple[Tuple[WorkWord, ...], ...]]:
    """``(слова автора, слова названия)`` заказа по записи ``record``, где стоят они все; ``None`` — стоят не все."""
    title = tuple(word for word in said if word.named_in(record.get("title")))
    rest = tuple(word for word in said if word not in title)
    return (rest, title) if all(word.named_in(record.get("artist")) for word in rest) else None


def as_written(ref: WorkRef, scores: Any, records: Mapping[str, Mapping[str, Any]]) -> WorkRef:
    """Пьесы с таким автором и названием в каталоге нет — слова поделены неверно, если есть запись, где стоят они все:
    кто автор, говорит она (#3609). «Spice» и «Girls» чаще бывают в названиях, а «Holler» поют «Spice Girls»; Jean —
    автор многих партитур, а «Billie Jean» — название. Нет записи — довольно партитуры, которая так называется. Нет и
    её («вальс Глазунова») — слова остаются, как поделены."""
    if not ref.title or in_catalog(ref, scores, records):
        return ref
    said = (*ref.composer, *ref.title)
    parts = next(filter(None, (divided_by(record, said) for record in records.values())), None)
    if parts:
        return replace(ref, composer=parts[0], title=parts[1])
    whole = replace(ref, composer=(), title=said)
    return whole if in_catalog(whole, scores, {}) else ref


@dataclass(frozen=True)
class AnyOf(WorkRef):
    """Заказ любой пьесы из находок («новогоднюю песню», :mod:`.full_names`): ни автора, ни названия в нём нет."""


@dataclass(frozen=True)
class OneName(WorkRef):
    """Заказ любой пьесы исполнителя, названного одним словом: «Queen», «стинга» (:func:`.full_names.lone_name`)."""


def own_scores(scores: Any, ref: WorkRef, hooks: Sequence[frozenset]) -> List[WorkCandidate]:
    """Партитуры заказа. Имя из одного слова каталог находит и в чужих («Pink Floyd», «Danny Elfman»): из найденных
    остаются подписанные только им (:func:`.same_piece.signed_alone`)."""
    if not isinstance(ref, OneName):
        return scores.work_candidates(ref, hooks=hooks)
    found = scores.work_candidates(ref, _SIGNED_SCORES, hooks=hooks)
    return [c for c in found if signed_alone(ref.composer[0], c.composer)][:WORK_SCORE_CANDIDATES]


def order_ref(hits: ThemeHits, work: str, key: str, scores: Any, records: Mapping[str, Mapping[str, Any]]) -> WorkRef:
    """Заказ словами каталога: кто исполнитель, а что название, сказала сама запись, где стоят все его слова
    (``ThemeHits.signed``, :mod:`.full_names`); нет такой — :func:`work_ref`, а не названо ничего — :class:`AnyOf`."""
    if hits.signed is None:
        words = tuple(map(spelled, query_terms(hits, work)))
        return as_written(with_short_words(work_ref(words, key, scores, records), work, scores), scores, records)
    composer, title = (tuple(map(work_word, words)) for words in hits.signed)
    if len(composer) == 1 and not title:
        return OneName(composer, title, key)
    return WorkRef(composer, title, key) if composer or title else AnyOf(key=key)


def tunes(records: Mapping[str, Tuple[Dict[str, Any], str]]) -> Dict[str, Any]:
    """Ключ мелодии записи — контур начала (``rtttl.contour``, как у межсетовой свежести): версии одной мелодии
    («mundiant»/«mundiant_2») — одна мелодия для признака ``recent``."""
    keys = {i: contour(str(r.get("rtttl") or ""), CONTOUR_NOTES) for i, (r, _t) in records.items()}
    return {i: k for i, k in keys.items() if k is not None}


def only_it(ref: WorkRef, candidates: Sequence[WorkCandidate], confirmed: bool) -> bool:
    """Каталог подтвердил названное произведение, и ноты его есть: не собрались — похожее вместо него не играет (#3609:
    «в лесу родилась ёлочка» кончилась «A Little Respect»). Назван и автор — остаются его пьесы (#3604)."""
    return confirmed and ref.named and not ref.composer and any(c.title_match >= TITLE_EXACT for c in candidates)


def levels(ref: WorkRef, candidates: Sequence[WorkCandidate], confirmed: bool = False) -> List[List[WorkCandidate]]:
    """Уровни перебора: названо произведение — его партитуры, его RTTTL, остальное; назван только автор — один.
    ``confirmed`` — произведение подтверждено каталогом (слот ``work``, #3609): «своё» — только полное совпадение
    названия, частичное («Wedding March» Вагнера на «полёт валькирий Вагнера») уходит в «остальное» — свежесть
    названное произведение не вытесняет (решение Шифу 13.10); автор не назван — «остального» нет (:func:`only_it`)."""
    if not ref.named:
        return [list(candidates)]
    floor = TITLE_EXACT if confirmed and any(c.title_match >= TITLE_EXACT for c in candidates) else TITLE_PARTIAL
    own = [c for c in candidates if c.title_match >= floor]
    rest = [] if only_it(ref, candidates, confirmed) else [c for c in candidates if c not in own]
    return [[c for c in own if c.kind == SCORE], [c for c in own if c.kind == RTTTL], rest]


def composer_only(ref: WorkRef, candidates: Sequence[WorkCandidate]) -> List[WorkCandidate]:
    """Композитор, названный в заказе, — условие отбора, а не очки (#3604): чужие не доходят до Chooser."""
    return [c for c in candidates if c.composer_match] if ref.composer else list(candidates)


def whole_name(classic: Callable[..., ClassicPick], ref: WorkRef, work: str, seed: int,
               lead: Optional[LeadChoice], closed: bool = False) -> ClassicPick:
    """Поиск по названию целиком; композитора он не знает — при названном композиторе не запускается (#3604), как и
    когда похожее не нужно (``closed``, :func:`only_it`)."""
    if ref.composer or closed:
        return ClassicPick(work, False, "композитор или пьеса названы точно: поиск по названию целиком их не знает")
    return classic(work, seed=seed, **({"lead": lead} if lead else {}))


def composer_gap(ref: WorkRef, count: int) -> Dict[str, Any]:
    """``played`` отказа: композитор назван, а его кандидатов нет вовсе (:data:`COMPOSER_MISSING`); ``composer`` —
    имя автора словами человека (фразу о нём строит код, реплику целиком она не цитирует, #3608)."""
    if not (ref.composer and not count):
        return {}
    return {COMPOSER_MISSING: True, "composer": " ".join(w.said or w.spellings[0] for w in ref.composer)}


def chosen_of(pick: Optional[ClassicPick], candidates: Sequence[WorkCandidate]) -> Optional[WorkCandidate]:
    """Кандидат, из которого собрана пьеса ``pick``; пьесы нет или она не из кандидатов — ``None``."""
    return next((c for c in candidates if pick is not None and c.id == pick.melody_id), None)


def named_pick(ref: WorkRef, chosen: Optional[WorkCandidate], confirmed: bool = False, whole: bool = False) -> bool:
    """Пьесу назвал человек (#4015, ``played["named"]``): каталог подтвердил произведение заказа (``confirmed`` —
    ``RequestSlots.work_confirmed``: LLM или кэш её разборов, #3609; находка на слух — нет, её «названо» ставит
    ``engine_tools.classic_outcome``, #4016) и выбрано оно, а не другая пьеса автора; слово названия заказа, которое
    архив знает, стоит в названии выбранной (``WorkWord.named_in``), или она нашлась поиском по названию целиком
    (``whole``).
    ``title_match`` для этого не годится: слово без написания в архиве ``WorkRef.rtttl`` засчитывает найденным (запись
    нашёл поиск). Пьеса, подобранная по жанру, автору или «ближайшему» («спой что-нибудь классическое»), — не
    названная; просьбу сочинить песню («спой о море») решает грамматика (``engine_tools.song_asked``)."""
    if whole:
        return ref.named or confirmed
    if chosen is None:
        return False
    itself = confirmed and (not ref.named or chosen.title_match >= TITLE_EXACT)
    return itself or any(word.named_in(chosen.title) for word in ref.title)


def played_facts(work: str, pick: ClassicPick, failed: Sequence[Tuple[WorkCandidate, str]], named: bool,
                 replacement: Optional[str] = None) -> Dict[str, Any]:
    """``played`` — что играет заказ: пьеса, названа ли она, вместо чего и сколько партитур не собралось."""
    return {"work": work, "title": pick.title, "composer": pick.composer, "source": pick.source,
            "replacement_for": replacement, "scores_failed": sum(c.kind == SCORE for c, _why in failed),
            "named": named}


def asked_for(ref: WorkRef, candidate: WorkCandidate) -> bool:
    """Кандидат — то, о чём просили, а не похожее (#5542): названо произведение — партитура со всеми словами названия
    или запись рингтона, в чьём заголовке стоит слово названия; назван один автор («спой хором нирвану») — его
    сочинение; просят любую из группы («детскую песенку») — каждая её песня."""
    if isinstance(ref, AnyOf):
        return True
    if not ref.named:
        return bool(candidate.composer_match)
    if candidate.kind == SCORE:
        return candidate.title_match >= TITLE_EXACT
    return any(word.named_in(candidate.title) for word in ref.title)


def score_ids(candidates: Iterable[WorkCandidate]) -> List[str]:
    """Партитуры среди кандидатов: их ноты читаются с диска."""
    return [c.id for c in candidates if c.kind == SCORE]


def notes_only(work: str, asked: Sequence[WorkCandidate], tune: PieceTune, why: str) -> ClassicPick:
    """Пьеса, которую синт не собрал (``why``): песни нет, ноты есть (#5542). Партитура, где мелодия заказа слышнее;
    партитур нет — первая запись."""
    scores = [c for c in asked if c.kind == SCORE]
    chosen = max(scores, key=lambda c: tune.heard(c) or 0.0) if scores else asked[0]
    title, composer = spoken_title(chosen.title, chosen.composer)
    return ClassicPick(work, False, why, melody_id=chosen.id, title=title, composer=composer, source=chosen.kind,
                       work=chosen.title, theme=tune.references(chosen))


def choice_line(work: str, ref: WorkRef, first: str, choice: Choice, ranked: Sequence[Tuple[float, Option]],
                mute: Sequence[WorkCandidate]) -> str:
    """Выбор пьесы одной строкой лога: слова заказа, выбранная ``first`` и лучшие по очкам; ``mute`` — партитуры без
    мелодии заказа."""
    return (f"🎼 [classic] выбор «{work}»: композитор={[w.spellings[:2] for w in ref.composer]} "
            f"название={[w.spellings[:2] for w in ref.title]} тональность={ref.key or '—'} → {first} "
            f"({choice.provider}, уверенность {choice.confidence:.2f}); кандидаты: "
            + "; ".join(f"{s:.2f} {o.id} {o.label}{_played_mark(o)}" for s, o in ranked[:_LOG_CANDIDATES])
            + (f"; без мелодии заказа: {', '.join(f'{c.id} «{c.title}»' for c in mute)}" if mute else ""))


def keep_last(find: Callable[[str, str], Any], seconds: float,
              clock: Callable[[], float] = time.monotonic) -> Callable[[str, str], Any]:
    """``find`` с памятью последнего вопроса: тот же вопрос не позже ``seconds`` — тот же ответ без поиска."""
    last: Tuple[Any, float, Any] = (None, 0.0, None)

    def ask(work: str, key: str) -> Any:
        nonlocal last  # один кортеж — одно присваивание: замок не нужен
        question, asked, answer = last
        if question != (work, key) or clock() - asked > seconds:
            answer = find(work, key)
            last = ((work, key), clock(), answer)
        return answer
    return ask


class PieceChain:
    """Цепочка одиночной пьесы ``request_music(melody)``: что играть и в каком порядке пробовать."""

    def __init__(self, dj: Any, records: RecordLookup, words: Callable[[str], ThemeHits],
                 classic: Callable[..., ClassicPick], history: Any = None,
                 chooser: Optional[DeterministicChooser] = None, log: Callable[[], Any] = lambda: _LOG,
                 clock: Callable[[], float] = time.time) -> None:
        self._dj = dj
        self._records = records
        self._words = words
        self._classic = classic
        self.memory = PieceMemory(history)  # что одиночный заказ играл недавно (music_history, ADR-0146)
        self._chooser = chooser or DeterministicChooser()
        self._plain = DeterministicChooser()  # запасные уровни перебора — без модели
        self._dice = DeterministicChooser(ChainModel((), log))  # любая из группы: модели выбирать не из чего
        self._log = log
        self._clock = clock
        self._found = keep_last(self._search, _FOUND_S)

    def warm(self, word: str = "бах") -> Dict[str, float]:
        """Прогрев (#3577) — то, что первый заказ иначе строит сам: индекс партитур (~3 с на Pi, 138 тыс. строк),
        каталог RTTTL и его словарь поиска (``word`` — слово поиска), история. Мс по шагам — в лог."""
        steps: Dict[str, float] = {}
        for name, step in (("индекс партитур", lambda: self._dj._scores.index()),
                           ("каталог RTTTL", lambda: self._records(self._words(word).names)),
                           ("история", self.memory.recent)):
            started = time.perf_counter()
            try:
                step()
            except Exception as exc:  # noqa: BLE001 — прогрев не держит ноду: заказ построит сам
                self._log().warning(f"⚠️ [classic] прогрев «{name}» упал: {type(exc).__name__}: {exc}")
            steps[name] = round((time.perf_counter() - started) * 1000)
        self._log().info("🎼 [classic] прогрев: " + ", ".join(f"{k} {v:.0f} мс" for k, v in steps.items()))
        return steps

    def play(self, work: str, key: str, seed: int, lead: Optional[LeadChoice], fresh: bool = False,
             confirmed: bool = False) -> Tuple[Optional[ClassicPick], Dict[str, Any], List[str], int]:
        """Произведение → поиск по названию целиком (``find_record``) → ближайшее по словам заказа.
        ``(песня | None, played, отказы, сколько было кандидатов)``. ``fresh`` («продолжай играть Вагнера», #3599) —
        только то, что недавно не играло (``music_history``): кандидаты из истории отбрасываются, поиск по названию
        целиком и «ближайшее» не подставляются; ничего нового не сложилось, а сыгранное есть — ``played["repeats"]``
        (названия сыгранного, свежие первыми) вместо песни. ``confirmed`` — произведение подтверждено каталогом
        (слот ``work``, #3609): первым перебирается оно само (:func:`levels`), а есть его ноты и автор не назван —
        только оно (:func:`only_it`)."""
        if fresh:
            return self._play_fresh(work, key, seed, lead, confirmed)
        pick, failed, count, ref, chosen = self._work_pick(work, key, seed, lead, confirmed)
        closed = only_it(ref, self.candidates(work, key)[1], confirmed)
        replacement = work if pick is not None and ref.named and chosen and not chosen.title_match else None
        named = named_pick(ref, chosen, confirmed)
        if pick is None:
            old = whole_name(self._classic, ref, work, seed, lead, closed)
            pick, count = (old, count + 1) if old.found else (None, count)
            named = named_pick(ref, None, confirmed, old.found)  # не нашлось и здесь — «ближайшее» не названо
        if pick is None and not closed:
            near, more, extra = self._near_pick(work, key, seed, lead, [c.id for c, _why in failed])
            pick, failed, count, replacement = near, failed + more, count + extra, work if near else None
        reasons = [why for _c, why in failed]
        if pick is None:
            return None, composer_gap(ref, count), reasons, count
        return pick, played_facts(work, pick, failed, named, replacement), reasons, count

    def _play_fresh(self, work: str, key: str, seed: int, lead: Optional[LeadChoice], confirmed: bool = False):
        """Следующая пьеса, которой нет в недавно сыгранном (:meth:`play` с ``fresh``)."""
        ref, candidates, records = self.candidates(work, key)
        recent, same = self.memory.recent(), tunes(records)
        fresh = [c for c in candidates if not recency(c.id, recent, same)]
        repeats = [c.title for c in sorted((c for c in candidates if recency(c.id, recent, same)),
                                           key=lambda c: -recency(c.id, recent, same))]
        tune = self._tune(ref, candidates, records)
        pick, failed = pick_piece(self._order(work, ref, fresh, records, tune, confirmed),
                                  self._builder(records, tune, work, seed, lead))
        reasons = [why for _c, why in failed]
        if pick is None:
            return None, ({"repeats": repeats} if repeats else {}), reasons, len(candidates)
        named = named_pick(ref, chosen_of(pick, fresh), confirmed)
        return pick, played_facts(work, pick, failed, named), reasons, len(candidates)

    def record(self, melody_id: str) -> Dict[str, Any]:
        """Запись каталога рингтонов: ноты выбранной пьесы для хора (#5542). Нет такой — ``KeyError``."""
        return self._records([melody_id])[melody_id][0]

    def asked(self, work: str, key: str, seed: int,
              confirmed: bool = False) -> Optional[Tuple[ClassicPick, Dict[str, Any]]]:
        """Пьеса, о которой просили (:func:`asked_for`), без подмены похожей (#5542, хор) и её ``played``; нет такой —
        ``None``. Первой берётся та, которую собирает и синт: она звучит, пока хор раскладывают. Синту не по силам ни
        одна (в партитуре нет аккордов) — ``found=False``, без песни, но с нотами: хору хватит мелодии и баса. Ноты
        со словами — отдельно (``ClassicPick.sung``): синту слова ни к чему, а хору не нужны аккорды."""
        ref, candidates, records = self.candidates(work, key)
        worded = sung_candidates(self._dj._scores, ref)
        tune = self._tune(ref, [*candidates, *worded], records)
        order = self._order(work, ref, candidates, records, tune, confirmed)
        fit = (c for c in order if asked_for(ref, c) and not tune.mute(c))  # чужая мелодия попытку не занимает
        asked = list(islice(fit, ASKED_TRIES))
        pick, failed = pick_piece(asked, self._builder(records, tune, work, seed, None))
        self._log().info(f"🎼 [classic] просили «{work}»: подходит {len(asked)} из {len(order)}, синт собирает "
                         f"{pick.melody_id if pick else '—'}; отказы: {'; '.join(why for _c, why in failed) or '—'}")
        if not asked:
            return None
        pick = with_words(pick or notes_only(work, asked, tune, failed[0][1]),
                          (c for c in worded if asked_for(ref, c)), tune)
        self._log().info(f"🎼 [classic] «{work}» со словами: {pick.sung or 'нет'}")
        return pick, played_facts(work, pick, failed, True)

    def knows(self, work: str, key: str = "", music: bool = False) -> bool:
        """Заказ назвал пьесу точно (:func:`.same_piece.exactly_named`); ничего не играет."""
        ref, candidates, _records = self.candidates(work, key)
        return exactly_named(ref, candidates, music)

    def candidates(self, work: str, key: str = "") -> Tuple[WorkRef, List[WorkCandidate], Dict[str, Any]]:
        """``(WorkRef, кандидаты: партитуры и RTTTL, записи RTTTL)`` по словам произведения — без звука (их же
        читает офлайн-оценка ``scripts/research/jev_eval.py --domain music``); повтор вопроса — из памяти
        (:func:`keep_last`)."""
        return self._found(work, key)

    def _search(self, work: str, key: str) -> Tuple[WorkRef, List[WorkCandidate], Dict[str, Any]]:
        marks = [time.perf_counter()]
        hits = self._dj.work_hits(work)
        marks.append(time.perf_counter())
        records = self._records(hits.names)
        plain = {i: r for i, (r, _t) in records.items()}
        scores = self._dj._scores
        ref = order_ref(hits, work, key, scores, plain)
        marks.append(time.perf_counter())
        rtttl = ref.rtttl(plain)
        hooks = hook_words(plain[c.id] for c in rtttl)  # узнаваемость партитуры — хук того же произведения (#3577)
        found = own_scores(scores, ref, hooks)
        marks.append(time.perf_counter())
        steps = zip(("поиск мелодий", "слова заказа", "партитуры"), marks, marks[1:])  # где уходит бюджет (#3608)
        self._log().info(f"🎼 [classic] кандидаты «{work}» по шагам: "
                         + ", ".join(f"{name} {(b - a) * 1000:.0f} мс" for name, a, b in steps))
        return ref, composer_only(ref, [*found, *rtttl]), records

    def _work_pick(self, work: str, key: str, seed: int, lead: Optional[LeadChoice], confirmed: bool = False):
        marks = [time.perf_counter()]
        ref, candidates, records = self.candidates(work, key)
        marks.append(time.perf_counter())
        tune = self._tune(ref, candidates, records)
        build = self._builder(records, tune, work, seed, lead)
        order = self._order(work, ref, candidates, records, tune, confirmed)
        marks.append(time.perf_counter())
        pick, failed = pick_piece(order, build)
        marks.append(time.perf_counter())
        stages = zip(("кандидаты", "выбор", "сборка"), marks, marks[1:])  # бюджет старта 2.5 с (#3577)
        self._log().info(f"🎼 [classic] время «{work}»: "
                         + ", ".join(f"{name} {(b - a) * 1000:.0f} мс" for name, a, b in stages))
        return pick, failed, len(candidates), ref, chosen_of(pick, order)

    def _near_pick(self, work: str, key: str, seed: int, lead: Optional[LeadChoice], tried: Iterable[str]):
        """Ближайшее по словам заказа (композитор: «Токката Баха» → мелодии «Баха»): каждое слово — прямым поиском,
        без LLM, кандидаты — по композитору, если он назван; уже перебранное не повторяется."""
        records: Dict[str, Tuple[Dict[str, Any], str]] = {}
        terms: List[Term] = []
        for word in dict.fromkeys(w for w in work.split() if len(w) >= 4):
            hits = self._words(word)
            records.update(self._records([h for h in hits.names if h not in tried and h not in records]))
            terms += query_terms(hits, word)
        plain = {i: r for i, (r, _t) in records.items()}
        ref = WorkRef(work_ref(terms, key, self._dj._scores, plain).composer)
        candidates = ref.rtttl(plain)
        tune = self._tune(ref, candidates, records)
        order = self._order(work, ref, candidates, records, tune)
        pick, failed = pick_piece(order, self._builder(records, tune, work, seed, lead))
        return pick, failed, len(candidates)

    def _tune(self, ref: WorkRef, candidates: Sequence[WorkCandidate],
              records: Mapping[str, Tuple[Dict[str, Any], str]]) -> PieceTune:
        return piece_tune(ref, candidates, records,
                          PlanMaterials(self._dj._scores, score_ids(candidates), self._log()))

    def _builder(self, records: Mapping[str, Tuple[Dict[str, Any], str]], tune: PieceTune, work: str, seed: int,
                 lead: Optional[LeadChoice]) -> Callable[[WorkCandidate], ClassicPick]:
        def build(c: WorkCandidate) -> ClassicPick:
            if c.kind == RTTTL:
                return pick_record(records[c.id][0], records[c.id][1], work, seed=seed, lead=lead)
            return pick_score(tune.materials, [c.id], work, seed=seed, references=tune.references(c), lead=lead,
                              match_min=tune.bar(c))
        return build

    def questions(self, work: str, ref: WorkRef, candidates: Sequence[WorkCandidate],
                  records: Mapping[str, Tuple[Dict[str, Any], str]], confirmed: bool = False) -> List[ChoiceQuestion]:
        """Вопросы выбора по уровням (:func:`levels`): признаки кандидатов + ``recent`` и счётчик сыгранного (``Plays``)
        из истории (один источник — :class:`PieceMemory`)."""
        recent, same, played, now = self.memory.recent(), tunes(records), self.memory.played(), self._clock()
        state = {"composer": [w.spellings for w in ref.composer], "title": [w.spellings for w in ref.title],
                 "key": ref.key, "recent": list(recent)}
        return [ChoiceQuestion(work, tuple(Option(c.id, {**c.features(), "recent": recency(c.id, recent, same)},
                                                  f"{c.kind} «{c.title}» {c.composer}".strip(),
                                                  play_stats(c.id, played, now, same)) for c in level), state)
                for level in levels(ref, candidates, confirmed) if level]

    def _order(self, work: str, ref: WorkRef, candidates: Sequence[WorkCandidate],
               records: Mapping[str, Tuple[Dict[str, Any], str]], tune: PieceTune,
               confirmed: bool = False) -> List[WorkCandidate]:
        """Очередь перебора: по уровням, внутри уровня — ``Chooser``; выбор и признаки — в лог. Модель (цепочка/тень,
        #3564) спрашивается один раз — о первом уровне, где есть что играть; остальные упорядочивает код, иначе
        каждый уровень добавлял бы свои дедлайны к бюджету старта. Спорят версии одной пьесы — код решает и первый,
        ближайшее к заказу название вперёд; просят любую из группы — кубик (:meth:`_judge`). Партитуры без мелодии
        заказа до модели не доходят и стоят на своём уровне последними: сборка их отвергнет, человек услышит,
        сколько партитур не подошло (:func:`.piece_tune.first_question`, #3609)."""
        questions = self.questions(work, ref, candidates, records, confirmed)
        if not questions:
            return []
        by_id = {c.id: c for c in candidates}
        first = first_question(ref, questions, by_id, tune)
        choice, ids = self._judge(ref, first.decided).order(first.question)
        near = first.near if choice.provider == DETERMINISTIC else ()  # решил код или модель не ответила
        spare = [i for level in questions for i in self._plain.order(level)[1]]
        queue = dict.fromkeys([*near, *ids, *first.mute, *spare])
        self._log().info(choice_line(work, ref, next(iter(queue)), choice, self._plain.rank(first.question),
                                     [by_id[i] for i in first.mute]))
        place = {option.id: n for n, level in enumerate(questions) for option in level.options}
        return [by_id[i] for i in sorted(queue, key=place.__getitem__)]

    def _judge(self, ref: WorkRef, decided: bool) -> DeterministicChooser:
        """Кто называет первую пьесу: спорят версии одной (``decided``) — код, просят любую — кубик, иначе — модель."""
        if decided:
            return self._plain
        return self._dice if isinstance(ref, AnyOf) else self._chooser


def whole_title(pieces: PieceChain, work: str) -> bool:
    """Заказ ``work`` назвал пьесу каталога целиком (:func:`.same_piece.names_whole`). Следом её играют — второй раз
    каталог не ищет (:func:`keep_last`)."""
    ref, candidates, _records = pieces.candidates(work)
    return names_whole(ref, candidates, work)


__all__ = ["COMPOSER_MISSING", "PieceChain", "RecordLookup", "levels", "query_terms", "tunes", "whole_title",
           "work_ref", "work_word"]
