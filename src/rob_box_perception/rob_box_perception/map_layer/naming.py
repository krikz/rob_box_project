"""Каков Предмет на вид и как его зовут: ответ облачной модели и слово человека (ADR-0169 §3, #4369).

Модель рассматривает и придумывает, решает код. Её кличка — одно-два слова кириллицей, по которым Предмет не спутать ни
с человеком, ни с другим Предметом, ни с названием вещи: «поезжай к Дивану» — это к какому? Человек зовёт вещь, как
хочет, и последнее слово за ним: от его клички нужно лишь, чтобы она была русскими словами, не занята и не одним
названием вещи.
"""

from __future__ import annotations

import re
from dataclasses import replace
from typing import Dict, FrozenSet, Iterable, Mapping, Sequence, Tuple

from rob_box_core.epithets import check_llm_epithet

from rob_box_nav_common.map_item_words import CLASS_WORDS, item_word
from rob_box_perception.map_layer.model import (
    CANDIDATE,
    CONFIRMED,
    GONE,
    HUMAN,
    NAMED,
    ROBOT,
    UNNAMED,
    LayerEvent,
    MapItem,
    Portrait,
)
from rob_box_perception.map_layer.params import PortraitParams
from rob_box_perception.map_layer.portraits import NO, YES, Answer

#: Больше примет не записываем; длиннее трёх слов — уже не примета, а рассказ.
_MAX_FEATURES = 4
_MAX_FEATURE_WORDS = 3
#: Кличка от человека: столько слов, столько знаков.
_HUMAN_WORDS = 3
_HUMAN_LENGTH = range(2, 31)
#: Чья кличка остаётся у слившихся Предметов: сначала данная человеком, потом придуманная роботом.
_NICKNAME_RANK = {HUMAN: 0, ROBOT: 1, "": 2}


def needs_portrait(item: MapItem, now: float, params: PortraitParams) -> bool:
    """Пора спросить модель о Предмете: он не описан, попытки остались, с прошлой прошёл час."""
    portrait = item.portrait
    if item.state != CONFIRMED or is_described(portrait) or portrait.tries >= params.max_tries:
        return False
    # Часы ушли назад (стенд, новый прогон) — отметка прошлого не держит.
    return portrait.asked_at is None or not 0.0 <= now - portrait.asked_at < params.pause_sec


def is_described(portrait: Portrait) -> bool:
    """Спрашивать модель больше не о чем: кличка есть, а если её дал человек — есть и приметы."""
    return bool(portrait.nickname) and (portrait.nickname_source == ROBOT or bool(portrait.features))


def after_answer(
    item: MapItem, answer: Answer, busy: Mapping[str, str], now: float, params: PortraitParams
) -> LayerEvent:
    """Предмет после ответа модели и что сказать о нём в журнале. ``busy`` — занятые имена и клички: чьи они.

    Назвал Предмет человек — от модели ему нужны одни приметы, а её приговор не в счёт.
    """
    portrait = replace(item.portrait, asked_at=now)
    if answer.trouble:
        return _unnamed(replace(item, portrait=portrait), answer.trouble)
    portrait = replace(portrait, tries=portrait.tries + 1)
    if answer.matches_class == NO:
        if portrait.nickname_source != HUMAN:
            portrait = replace(portrait, rejections=portrait.rejections + 1)
        seen = replace(item, portrait=portrait)
        if portrait.rejections < params.rejections_to_drop:
            return _unnamed(seen, "модель говорит, что это другая вещь")
        return LayerEvent(GONE, replace(seen, state=GONE), detail="vlm_rejected: модель снова видит другую вещь")
    if answer.matches_class != YES:
        return _unnamed(replace(item, portrait=portrait), "на снимке не разобрать")
    features = features_from(answer.features)
    portrait = replace(portrait, features=features, rejections=0)
    listed = ", ".join(features) or "примет нет"
    if not portrait.nickname:
        nickname, problem = nickname_from(answer.nickname, busy)
        if problem:
            return _unnamed(replace(item, portrait=portrait), f"кличка «{answer.nickname}» — {problem}; {listed}")
        portrait = replace(portrait, nickname=nickname, nickname_source=ROBOT)
    return LayerEvent(NAMED, replace(item, portrait=portrait), detail=f"«{portrait.nickname}»: {listed}")


def _unnamed(item: MapItem, why: str) -> LayerEvent:
    return LayerEvent(UNNAMED, item, detail=why)


def features_from(told: Iterable[str]) -> Tuple[str, ...]:
    """Приметы по-русски, короткие, без знаков препинания и повторов."""
    features = []
    for one in told:
        words = re.findall(r"[\w-]+", one.lower())
        if len(words) <= _MAX_FEATURE_WORDS and re.search("[а-яё]", one.lower()):
            features.append(" ".join(words))
    return tuple(dict.fromkeys(features))[:_MAX_FEATURES]


def nickname_from(told: str, busy: Mapping[str, str]) -> Tuple[str, str]:
    """Кличка из ответа модели и пусто — либо пусто и чем она не годится."""
    nickname, problem = check_llm_epithet(told, short=True)
    if nickname is None:
        return "", problem
    if not re.fullmatch("[а-яё -]+", nickname.lower()):
        return "", "не по-русски"
    stems = _stems(nickname)
    if stems & _CLASS_STEMS:
        return "", "так зовут саму вещь"
    for name, whose in busy.items():
        if same_name(name, nickname):
            return "", f"занято, «{name}» — {whose}"
    return nickname, ""


def human_nickname(told: str, busy: Mapping[str, str]) -> Tuple[str, str]:
    """Кличка, которую дал человек, и пусто — либо пусто и чем она не годится, готовой фразой."""
    nickname = " ".join(re.sub(r"[«»„“”\"'.,!?;:()]", " ", told).split())
    if not nickname:
        return "", "новая кличка не сказана"
    said, stems = f"кличка «{nickname}»", _stems(nickname)
    if not stems or not re.fullmatch("[а-яё -]+", nickname.lower()):
        return "", f"{said} не подходит: нужны русские слова без цифр"
    if len(nickname.split()) > _HUMAN_WORDS or len(nickname) not in _HUMAN_LENGTH:
        return "", f"{said} не подходит: нужно до трёх слов, от 2 до 30 букв"
    if stems <= _CLASS_STEMS:
        return "", f"{said} не подходит: так зовут саму вещь"
    for name, whose in busy.items():
        if same_name(name, nickname):
            return "", f"{said} занята: {whose}"
    return nickname[0].upper() + nickname[1:], ""


def renamed(item: MapItem, nickname: str) -> LayerEvent:
    """Предмет, который назвал человек. Человек его видит — это уже не кандидат, и приговор модели снят."""
    before = item.portrait.nickname
    portrait = replace(item.portrait, nickname=nickname, nickname_source=HUMAN, rejections=0)
    state = CONFIRMED if item.state == CANDIDATE else item.state
    detail = f"«{nickname}» — так назвал человек"
    if before and before != nickname:
        detail = f"{detail}, раньше «{before}»"
    return LayerEvent(NAMED, replace(item, state=state, portrait=remember(portrait, before)), detail=detail)


def remember(portrait: Portrait, *nicknames: str) -> Portrait:
    """Записать клички в прежние; нынешней среди них нет."""
    former = dict.fromkeys((*portrait.former, *nicknames))
    return replace(portrait, former=tuple(one for one in former if one and one != portrait.nickname))


def one_portrait(items: Sequence[MapItem]) -> Portrait:
    """Портрет слившихся Предметов: кличка, данная человеком, важнее придуманной роботом, остальные — прежние."""
    named = min(items, key=lambda one: _NICKNAME_RANK[one.portrait.nickname_source]).portrait
    return remember(named, *(name for one in items for name in (*one.portrait.former, one.portrait.nickname)))


def without_nickname(portrait: Portrait) -> Portrait:
    """Кличка досталась другому Предмету: у этого она теперь прежняя."""
    return remember(replace(portrait, nickname="", nickname_source=""), portrait.nickname)


def busy_names(nicknames: Iterable[Tuple[str, MapItem]], people: Iterable[str]) -> Dict[str, str]:
    """Занятые клички и имена людей: чьи они."""
    busy = {nickname: f"это {item_word(item.class_name)}" for nickname, item in nicknames}
    busy.update((name, "так зовут человека") for name in people)
    return busy


def same_name(one: str, other: str) -> bool:
    """Клички, которых на слух не различить: одна звучит в другой целиком, в любом падеже."""
    left, right = _stems(one), _stems(other)
    return bool(left and right) and (left <= right or right <= left)


def _stems(phrase: str) -> FrozenSet[str]:
    """Слова без падежных окончаний: «к Рыжику» и «Рыжик» — одно и то же имя."""
    words = re.findall(r"[а-яё]+", phrase.lower())
    return frozenset(word.replace("ё", "е").rstrip("аяоеуюыийь") for word in words)


_CLASS_STEMS = frozenset(stem for words in CLASS_WORDS.values() for word in words for stem in _stems(word))
