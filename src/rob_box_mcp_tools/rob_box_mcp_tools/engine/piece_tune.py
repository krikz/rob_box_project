"""Как звучит заказанная пьеса: рингтоны с её названием судят партитуры, похожие на заказ только названием (#3609).

Замер 24.12, «сыграй имперский марш»: каталог дал «The Imperial Quick Step March» и «IMPERIAL GUARDS MARCH», модель
выбрала вторую. Мелодии марша нет ни в одной, но сборка этого не увидела: эталонами служили все рингтоны, где есть хоть
одно слово заказа, и чужой марш прошёл по «Wedding March». Здесь судят рингтоны, чьё название ближе всех к заказу.
Партитура без их мелодии до модели не доходит, а партитуры с одной и той же мелодией — версии одной пьесы: между ними
выбирает код.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from typing import Any, Dict, FrozenSet, List, Mapping, Optional, Sequence, Tuple

from rob_box_music.arrange.hook import reference_contours, same_tune, theme_fit
from rob_box_music.choice import ChoiceQuestion, DeterministicChooser
from rob_box_music.knowledge import CLASSIC_REF_MATCH_MIN, PIECE_SAME_TUNE_MIN, TITLE_EXACT
from rob_box_music.works import RTTTL, SCORE, WorkCandidate, WorkRef, title_head

from .same_piece import one_author, rivals, same_piece, title_gap

#: Годность мелодии, с которой партитура с лишними словами и чужим автором — всё-таки заказ. Замер 24.12 по 7668 парам
#: «случайный рингтон — партитура»: годность от 0,7 — у каждой шестой пары, от 0,95 — у двух из тысячи. «Take my life
#: and let it be» на «let it be» даёт 0,64–0,75, «Linkin Park Numb» на «numb» — 1,0.
STRANGER_MATCH_MIN = 0.95


@dataclass(frozen=True)
class PieceTune:
    """Мелодия заказа и ноты партитур: ``refs`` — рингтоны-эталоны, ``exact`` — те из них, что зовутся ровно как заказ,
    ``named`` — все кандидаты с таким названием, ``bars`` — какая доля эталона нужна партитуре, ``free`` — партитуры,
    которые эталонам не отвергнуть, ``tunes`` — все рингтоны среди кандидатов, ``materials`` — ноты партитур (с диска,
    по одной)."""

    refs: Tuple[str, ...] = ()
    exact: Tuple[str, ...] = ()
    named: FrozenSet[str] = frozenset()
    bars: Mapping[str, float] = field(default_factory=dict)
    free: FrozenSet[str] = frozenset()
    tunes: Mapping[str, str] = field(default_factory=dict)
    materials: Mapping[str, Any] = field(default_factory=dict)

    def bar(self, candidate: WorkCandidate) -> float:
        return self.bars.get(candidate.id, CLASSIC_REF_MATCH_MIN)

    def _fit(self, candidate: WorkCandidate, refs: Sequence[str]) -> Optional[float]:
        """Годность лучшего из ``refs`` в голосах партитуры: ``None`` — сравнить нельзя, 0 — нот нет."""
        try:
            return theme_fit(self.materials[candidate.id], refs)
        except (KeyError, ValueError):
            return 0.0

    def heard(self, candidate: WorkCandidate) -> Optional[float]:
        """Насколько в партитуре слышна мелодия заказа; ``None`` — судить некому. Партитуре из ``free`` эталон только
        показывает место темы: узнался — хорошо, не узнался — он о другой пьесе."""
        fit = self._fit(candidate, self.refs) if self.refs and candidate.kind == SCORE else None
        return None if fit is None or (candidate.id in self.free and fit < self.bar(candidate)) else fit

    def references(self, candidate: WorkCandidate) -> Tuple[str, ...]:
        """Эталоны, по которым сборка ищет в партитуре главный мотив."""
        return self.refs if self.heard(candidate) is not None else ()

    def mute(self, candidate: WorkCandidate) -> bool:
        """Мелодии заказа в партитуре нет — сборка её отвергнет."""
        heard = self.heard(candidate)
        return heard is not None and heard < self.bar(candidate)

    def found(self, candidate: WorkCandidate) -> bool:
        """Партитура и есть заказ: зовётся ровно так, и мелодию подтвердил рингтон с тем же названием."""
        return candidate.id in self.named and (self._fit(candidate, self.exact) or 0.0) >= PIECE_SAME_TUNE_MIN

    def _one_tune(self, near: Sequence[WorkCandidate]) -> bool:
        """Во всех ``near`` одна мелодия — это версии одной пьесы, как бы их ни назвали."""
        if all(c.id in self.tunes for c in near):
            return all(same_tune(self.tunes[near[0].id], self.tunes[c.id]) for c in near[1:])
        return any(all((self._fit(c, (ref,)) or 0.0) >= PIECE_SAME_TUNE_MIN for c in near) for ref in self.refs)

    def settled(self, near: Sequence[WorkCandidate]) -> bool:
        """Модели выбирать не из чего: первый из ``near`` — сам заказ (:meth:`found`), или мелодия одна у всех, кто
        зовётся ровно как заказ («So Yesterday» трём «Yesterday» не соперник); таких меньше двух — у всех ``near``."""
        named = [c for c in near if c.id in self.named]
        return self.found(near[0]) or self._one_tune(named if len(named) > 1 else near)


def _plain(ref: WorkRef, candidate: WorkCandidate) -> bool:
    """Кандидат зовётся ровно так, как сказано в заказе (назван один автор — так не зовётся никто)."""
    return bool(ref.title) and title_gap(ref, candidate) == (0, 0)


def _judged(ref: WorkRef, score: WorkCandidate, judges: Sequence[WorkCandidate], whole: bool) -> bool:
    """Вправе ли ``judges`` отвергнуть партитуру. Рингтон, названный ровно как заказ, — вправе. Рингтон с лишними
    словами («I'm A Believer» на «believer») не судит ни партитуру с точным названием, ни заказ из одного слова; а
    рингтон, где стоит не весь заказ (``whole``), — ни одну партитуру, где он стоит весь."""
    if score.title_match < TITLE_EXACT or any(_plain(ref, judge) for judge in judges):
        return True
    return whole and len(ref.title) > 1 and not _plain(ref, score)


def _bar(ref: WorkRef, score: WorkCandidate, judges: Sequence[WorkCandidate]) -> float:
    """Какая доля эталона нужна партитуре: зовётся ровно как заказ или автор тот же, что у рингтона, — обычная; чужой —
    почти весь эталон."""
    known = _plain(ref, score) or any(one_author(ref, (judge, score)) for judge in judges)
    return CLASSIC_REF_MATCH_MIN if known else STRANGER_MATCH_MIN


def _judges(ref: WorkRef, candidates: Sequence[WorkCandidate],
            tunes: Mapping[str, str]) -> Tuple[Tuple[WorkCandidate, ...], bool]:
    """Рингтоны-эталоны и стоит ли в их названиях весь заказ. Эталоны — те, в чьём названии слов заказа больше всего
    (пустая запись, как «Menuet» и «Swan Lake» архива, не судит). Слов заказа нет ни в одном: автор назван — это другие
    его пьесы («Ode To Joy» на «лунную сонату Бетховена»), судить некому; не назван — поиск нашёл рингтоны иначе (связь
    реестра, звучание), они и есть заказ."""
    ringtones = [c for c in candidates if c.id in tunes and reference_contours((tunes[c.id],))]
    said = {c.id: sum(word.named_in(title_head(c.title)) for word in ref.title) for c in ringtones if c.title_match}
    most = max(said.values(), default=0)
    judges = tuple(c for c in ringtones if said.get(c.id) == most and (most or not ref.composer))
    return judges, most in (0, len(ref.title))


def piece_tune(ref: WorkRef, candidates: Sequence[WorkCandidate], records: Mapping[str, Tuple[Dict[str, Any], str]],
               materials: Mapping[str, Any]) -> PieceTune:
    """Мелодия заказа по находкам поиска: эталоны выбирает :func:`_judges`, ``materials`` читаются, только когда
    понадобятся."""
    tunes = {c.id: str(records[c.id][0].get("rtttl") or "") for c in candidates if c.kind == RTTTL}
    scores = [c for c in candidates if c.kind == SCORE]
    judges, whole = _judges(ref, candidates, tunes)
    named = frozenset(c.id for c in candidates if _plain(ref, c))
    return PieceTune(refs=tuple(tunes[c.id] for c in judges),
                     exact=tuple(tunes[c.id] for c in judges if c.id in named), named=named,
                     bars={c.id: _bar(ref, c, judges) for c in scores},
                     free=frozenset(c.id for c in scores if not _judged(ref, c, judges, whole)),
                     tunes=tunes, materials=materials)


@dataclass(frozen=True)
class FirstQuestion:
    """С чего начать выбор: ``near`` — соперники, ближайшее к заказу название первым; ``decided`` — выбирать не из
    чего, модель не нужна; ``mute`` — партитуры без мелодии заказа, в вопрос они не входят."""

    question: ChoiceQuestion
    near: Tuple[str, ...]
    decided: bool
    mute: Tuple[str, ...] = ()


def first_question(ref: WorkRef, questions: Sequence[ChoiceQuestion], candidates: Mapping[str, WorkCandidate],
                   tune: PieceTune) -> FirstQuestion:
    """Первый из уровней ``questions``, где есть из чего выбирать. Ноты читаются только у тех, кого не разделить по
    очкам (:func:`.same_piece.rivals`); партитура без мелодии заказа — вон из вопроса, и соперники сличаются заново."""
    mute: List[str] = []
    for left in questions:
        while left.options:
            near = sorted((candidates[i] for i in rivals(DeterministicChooser().rank(left))),
                          key=lambda c: title_gap(ref, c))
            if len(near) > 1 and same_piece(ref, near):
                return FirstQuestion(left, tuple(c.id for c in near), True, tuple(mute))
            strangers = [c.id for c in near if tune.mute(c)]
            if not strangers:
                near.sort(key=lambda c: (title_gap(ref, c), not tune.found(c)))
                decided = len(near) > 1 and tune.settled(near)  # один впереди всех — и так решит сам ``Chooser``
                return FirstQuestion(left, tuple(c.id for c in near), decided, tuple(mute))
            mute += strangers
            left = replace(left, options=tuple(o for o in left.options if o.id not in strangers))
    return FirstQuestion(questions[0], tuple(mute), True, tuple(mute))


__all__ = ["FirstQuestion", "PieceTune", "first_question", "piece_tune"]
