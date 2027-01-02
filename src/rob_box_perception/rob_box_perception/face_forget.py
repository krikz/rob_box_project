#!/usr/bin/env python3
"""face_forget.py - «забудь меня»: лицо стирает его владелец (ADR-0123 §11, #7152).

``FaceStore.forget`` стирает запись целиком - снимки, кличку, описание, дела. Здесь - чьё лицо стирать: просит человек
голосом, поэтому запись ищется по связи с его голосом (``face_voice_binding``), и находится их столько, сколько связано.
Лицо без связи с голосом не трогается: кто стоит рядом, чужим «забудь меня» не стирается. Копии записи в бэкапах склеек
(``face_merge.backup_records``) уходят тоже: «сам бэкап не удалится» - не повод хранить снимки забытого.
"""

from __future__ import annotations

import logging
import shutil
from pathlib import Path
from typing import List

from .face_store import FaceStore

logger = logging.getLogger(__name__)

#: Чьё лицо забыть, в поле ``person_id`` запроса: ``voice:<speaker_id>``.
VOICE_PREFIX = "voice:"


def bound_to(store: FaceStore, speaker_id: str) -> List[str]:
    """Полные id записей лиц, связанных с этим голосом - узнанным по имени или ещё безымянным."""
    if not speaker_id:
        return []
    return [str(person["person_id"]) for person in store.people()
            if speaker_id in (person.get("speaker_id"), person.get("unnamed_voice"))]


def forget_by_voice(store: FaceStore, speaker_id: str, backup_root: Path) -> List[str]:
    """Стереть лица этого голоса и их копии в бэкапах; полные id стёртых."""
    gone = [person_id for person_id in bound_to(store, speaker_id) if store.forget(person_id)]
    for person_id in gone:
        for copy in Path(backup_root).glob(f"*/{person_id}"):
            shutil.rmtree(copy, ignore_errors=True)
    logger.info("face_forget: голос %s - стёрто лиц %d: %s", speaker_id[:8], len(gone), [i[:8] for i in gone])
    return gone


__all__ = ["VOICE_PREFIX", "bound_to", "forget_by_voice"]
