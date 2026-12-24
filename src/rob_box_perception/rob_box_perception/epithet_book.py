"""Кличка записи лица: материал для модели, занятые клички, решение по ответу и запись (#3781, ADR-0164 §4.1).

Когда спрашивать модель, решает ``face_epithet``; здесь - что ей рассказать о человеке и что сделать с ответом. Правила
общие с голосом (``rob_box_core.persona``), пишет ``FaceStore.set_epithet`` (ADR-0148).
"""

from __future__ import annotations

import textwrap
from typing import Any, Dict, Iterable, List, NamedTuple, Optional, Tuple

from rob_box_core import epithets, persona

from rob_box_perception import face_deeds
from rob_box_perception.epithet_exchange import VoiceRoster
from rob_box_perception.face_store import PAIR_KEY, EpithetRow, epithet_rows, record_dir


class Draft(NamedTuple):
    """Вопрос модели о записи; об ответе решают по нему же."""

    row: EpithetRow
    material: persona.PersonaMaterial
    #: Голос, с которым новая кличка будет общей (``VoiceRoster.pair``).
    pair: Optional[str]

    @property
    def born(self) -> bool:
        """Кличка рождается заново: голос появился, сменился или его не стало."""
        return self.pair != self.row.paired_with

    @property
    def prompt(self) -> str:
        """Запрос модели; при рождении прежняя кличка в нём не подсказана."""
        return persona.build_proposal_prompt(self.material, current_epithet=None if self.born else self.row.epithet)


class EpithetBook:
    """Записи галереи глазами клички, рядом - клички и речь голосов (``voices``)."""

    def __init__(self, store: Any, voices: VoiceRoster, session_id: str) -> None:
        self._store = store
        self._voices = voices
        self._session_id = session_id

    def rows(self) -> Dict[str, EpithetRow]:
        """Записи по id, старые первыми."""
        return {row.person_id: row for row in epithet_rows(self._store)}

    def taken(self, row: EpithetRow, rows: Dict[str, EpithetRow]) -> List[str]:
        """Чужие клички: остальных записей и голосов, кроме связанного с этой."""
        others = [other.epithet for other in rows.values() if other.person_id != row.person_id]
        return persona.taken_union(others, self._voices.taken(row.speaker_id))

    def material(self, row: EpithetRow, encounter_count: int, *, has_snapshot: bool) -> persona.PersonaMaterial:
        """Материал описания. Дела человека (``face_deeds``) и речь его голоса - факты: по ним ``persona.decide`` с
        отжигом меняет кличку и на поздней встрече. Речь последней: материал берёт хвост списка."""
        facts = [
            *face_deeds.load_deeds(record_dir(self._store, row.person_id)),
            *textwrap.wrap(self._voices.speech(row.speaker_id), persona.ITEM_MAX_LEN),
        ]
        return persona.collect_material(
            row.person_id, self._session_id, has_snapshot=has_snapshot, encounter_count=encounter_count,
            facts=face_deeds.neutral_deeds(facts, epithet=row.epithet),
        )

    def draft(self, person_id: str, encounter_count: int) -> Optional[Draft]:
        """Вопрос модели о записи по её снимку; ``None`` - записи уже нет."""
        row = self.rows().get(person_id)
        if row is None:
            return None
        return Draft(row, self.material(row, encounter_count, has_snapshot=True), self._voices.pair(row))

    def settle(self, draft: Draft, raw: Any, now: float) -> Optional[Tuple[bool, str]]:
        """Проверить ответ модели, решить и записать.

        Returns:
            Принята ли предложенная кличка и решение строкой журнала; ``None`` - записи не стало, пока модель думала.
        """
        rows = self.rows()
        row = rows.get(draft.row.person_id)
        if row is None:
            return None
        taken = self.taken(row, rows)
        names = [other.name for other in rows.values() if other.name]
        verdict = persona.check_proposal(raw, draft.material, taken=taken, names=names, now=now)
        # Кличка «запекается» отжигом (слово владельца 18.12.2026): порог смены остывает со встречами, поздно сменить
        # её может только лучше обоснованная (persona.change_cost / anneal_threshold).
        current, reason = _standing(row, taken, draft.born)
        decision = persona.decide(
            draft.material, verdict, current=current, taken=taken, anneal=True, current_reason=reason,
        )
        # Кличка отклонена - пара остаётся прежней: общую кличку спросим ещё раз.
        pair = draft.pair if verdict.epithet else row.paired_with
        if not self._store.set_epithet(
            row.person_id, decision.epithet, decision.reason, persona_meta=_meta(decision, pair),
        ):
            return None
        return bool(verdict.epithet), persona.decision_log_line(row.person_id[:8], decision) + _pair_note(row, pair)


def _standing(row: EpithetRow, taken: Iterable[str], born: bool) -> Tuple[Optional[str], Optional[str]]:
    """Прежняя кличка и её причина, с которыми спорит новая (``persona.decide``). Данную человеком не трогаем никогда;
    занятую другим не держим; при рождении клички пары (``born``) прежнюю не бережёт и отжиг - она без голоса."""
    if row.reason == epithets.REASON_USER_OVERRIDE:
        return row.epithet, row.reason
    clash = epithets.normalize_epithet(row.epithet) in {epithets.normalize_epithet(label) for label in taken}
    return None if clash else row.epithet, None if born else row.reason


def _meta(decision: persona.EpithetDecision, pair: Optional[str]) -> Optional[Dict[str, Any]]:
    """Описание для записи и голос, с которым кличка общая (``PAIR_KEY``); ``None`` - описание прежнее."""
    if decision.description is None:
        return None
    meta = decision.description.to_meta()
    if pair:
        meta[PAIR_KEY] = pair
    return meta


def _pair_note(row: EpithetRow, pair: Optional[str]) -> str:
    """Что сказать в журнале о паре: только когда голос сменился."""
    if pair == row.paired_with:
        return ""
    return f"; общая с голосом {pair[:8]}" if pair else "; голоса у лица больше нет"
