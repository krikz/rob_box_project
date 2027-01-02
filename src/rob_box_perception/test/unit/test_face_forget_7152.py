"""«Забудь меня» (ADR-0123 §11, #7152): лицо, связанное с голосом, стирает владелец - вместе с копиями в бэкапах склеек.

Настоящий ``FaceStore`` во временной папке; чужие лица и лица без связи с этим голосом остаются.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

_PKG_ROOT = Path(__file__).resolve().parents[2]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

pytest.importorskip("cv2")

from rob_box_perception import people_service as ps  # noqa: E402
from rob_box_perception.face_store import MODE_EXHIBITION, MODE_WORKSHOP, FaceStore, link_voice  # noqa: E402

pytestmark = pytest.mark.unit
SASHA, GUEST = "spk-sasha", "spk-guest"


def _met(store, index):
    vector = np.zeros(512, dtype=np.float32)
    vector[index] = 1.0
    return store.record_encounter(vector).person_id


@pytest.fixture(params=[MODE_WORKSHOP, MODE_EXHIBITION])
def stand(tmp_path, request):
    """Саша (имя и голос), гость с безымянным голосом, Борис с чужим голосом и лицо без голоса - в обоих режимах."""
    store = FaceStore(root=str(tmp_path / "faces"), mode=request.param)
    sasha, guest, boris, silent = (_met(store, index) for index in range(4))
    link_voice(store, sasha, SASHA, "Саша")
    link_voice(store, guest, GUEST, "")
    link_voice(store, boris, "spk-boris", "Борис")
    service = ps.PeopleService(store, backup_root=tmp_path / "backup")
    return store, service, {"sasha": sasha, "guest": guest, "boris": boris, "silent": silent}


def _ids(store):
    return {person["person_id"] for person in store.people()}


@pytest.mark.parametrize("voice, who", [(SASHA, "sasha"), (GUEST, "guest")])
def test_the_face_of_this_voice_goes_in_every_mode(stand, voice, who):
    store, service, people = stand
    reply = service.handle(ps.OP_FORGET, person_id=f"voice:{voice}")
    assert reply.ok and reply.data == {"ids": [people[who]]}
    assert _ids(store) == {person for name, person in people.items() if name != who}
    assert not (Path(store._root) / people[who]).exists()
    assert service.handle(ps.OP_FORGET, person_id=f"voice:{voice}").data == {"ids": []}, "второй раз стирать нечего"


def test_copies_in_the_merge_backups_go_too(stand, tmp_path):
    store, service, people = stand
    kept, gone = tmp_path / "backup/20261227T000000Z-x" / people["boris"], tmp_path / "backup/a" / people["sasha"]
    for folder in (kept, gone):
        folder.mkdir(parents=True)
        (folder / "reference.jpg").write_bytes(b"jpeg")
    service.handle(ps.OP_FORGET, person_id=f"voice:{SASHA}")
    assert kept.exists() and not gone.exists()


@pytest.mark.parametrize("whose", ["", "voice:", "spk-sasha", "voice: "])
def test_without_a_voice_nothing_is_forgotten(stand, whose):
    store, service, people = stand
    reply = service.handle(ps.OP_FORGET, person_id=whose)
    assert not reply.ok and reply.reason == "bad_id" and _ids(store) == set(people.values())
