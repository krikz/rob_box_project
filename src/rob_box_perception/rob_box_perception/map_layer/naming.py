"""Что из ответа облачной модели взять Предмету: приметы, кличку или приговор «это не он» (ADR-0169 §3, #4369).

Модель рассматривает и придумывает, решает код. Кличка — одно-два слова кириллицей, по которым Предмет не спутать ни с
человеком, ни с другим Предметом, ни с названием вещи: «поезжай к Дивану» — это к какому?
"""

from __future__ import annotations

import re
from dataclasses import replace
from typing import FrozenSet, Iterable, Mapping, Tuple

from rob_box_core.epithets import check_llm_epithet

from rob_box_nav_common.map_item_words import CLASS_WORDS
from rob_box_perception.map_layer.model import CONFIRMED, GONE, NAMED, ROBOT, UNNAMED, LayerEvent, MapItem
from rob_box_perception.map_layer.params import PortraitParams
from rob_box_perception.map_layer.portraits import NO, YES, Answer

#: Больше примет не записываем; длиннее трёх слов — уже не примета, а рассказ.
_MAX_FEATURES = 4
_MAX_FEATURE_WORDS = 3


def needs_portrait(item: MapItem, now: float, params: PortraitParams) -> bool:
    """Пора спросить модель о Предмете: клички нет, попытки остались, с прошлой прошёл час."""
    portrait = item.portrait
    if item.state != CONFIRMED or portrait.nickname or portrait.tries >= params.max_tries:
        return False
    # Часы ушли назад (стенд, новый прогон) — отметка прошлого не держит.
    return portrait.asked_at is None or not 0.0 <= now - portrait.asked_at < params.pause_sec


def after_answer(
    item: MapItem, answer: Answer, busy: Mapping[str, str], now: float, params: PortraitParams
) -> LayerEvent:
    """Предмет после ответа модели и что сказать о нём в журнале. ``busy`` — занятые имена и клички: чьи они."""
    portrait = replace(item.portrait, asked_at=now)
    if answer.trouble:
        return _unnamed(replace(item, portrait=portrait), answer.trouble)
    portrait = replace(portrait, tries=portrait.tries + 1)
    if answer.matches_class == NO:
        portrait = replace(portrait, rejections=portrait.rejections + 1)
        seen = replace(item, portrait=portrait)
        if portrait.rejections < params.rejections_to_drop:
            return _unnamed(seen, "модель говорит, что это другая вещь")
        return LayerEvent(GONE, replace(seen, state=GONE), detail="vlm_rejected: модель снова видит другую вещь")
    if answer.matches_class != YES:
        return _unnamed(replace(item, portrait=portrait), "на снимке не разобрать")
    features = features_from(answer.features)
    nickname, problem = nickname_from(answer.nickname, busy)
    portrait = replace(portrait, features=features, rejections=0)
    listed = ", ".join(features) or "примет нет"
    if problem:
        return _unnamed(replace(item, portrait=portrait), f"кличка «{answer.nickname}» — {problem}; {listed}")
    portrait = replace(portrait, nickname=nickname, nickname_source=ROBOT)
    return LayerEvent(NAMED, replace(item, portrait=portrait), detail=f"«{nickname}»: {listed}")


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
        taken = _stems(name)
        if taken and (stems <= taken or taken <= stems):
            return "", f"занято, «{name}» — {whose}"
    return nickname, ""


def _stems(phrase: str) -> FrozenSet[str]:
    """Слова без падежных окончаний: «к Рыжику» и «Рыжик» — одно и то же имя."""
    words = re.findall(r"[а-яё]+", phrase.lower())
    return frozenset(word.replace("ё", "е").rstrip("аяоеуюыийь") for word in words)


_CLASS_STEMS = frozenset(stem for words in CLASS_WORDS.values() for word in words for stem in _stems(word))
