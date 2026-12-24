"""Issue #4156 — ничья: второй профиль вплотную к лучшему, голос между двумя людьми не выбирает.

Живой случай 30.10.2026: «Литвин» 0.845, безымянный профиль 0.844, разрыв 0.000 — робот назвал имя вслух. Правило про
«другое имя рядом» (#2809, #2889) безымянных не считало: имени у них нет, сравнивать нечего. Но безымянный профиль —
такой же человек, просто не представившийся, и счёт 0.845 против 0.844 значит «один из двух», а не «Литвин».

Ничья меньше ``name_tie_gap`` (0.05) делает имя спорным при любом счёте, в том числе выше ``name_confidence_band_high``.
Откуда 0.05 и чего правило стоит — docs/dialog/voice_models_2026-12-24.md.

Узел не поднимаем (``object.__new__``, как в соседних тестах #2809 и #2889).
"""

from __future__ import annotations

import json
import sys
import types
from pathlib import Path
from unittest.mock import MagicMock

import numpy as np
import pytest

_audio_common = types.ModuleType("audio_common_msgs")
_audio_common_msg = types.ModuleType("audio_common_msgs.msg")
_audio_common_msg.AudioData = MagicMock
sys.modules.setdefault("audio_common_msgs", _audio_common)
sys.modules.setdefault("audio_common_msgs.msg", _audio_common_msg)

for _hw in ("pyaudio", "usb", "usb.core", "usb.util", "sounddevice"):
    sys.modules.setdefault(_hw, MagicMock())

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

from rob_box_core.speaker_wire import speaker_result_to_payload  # noqa: E402

from rob_box_voice import speaker_id_node as sid_node  # noqa: E402
from rob_box_voice.utils.speaker_embeddings import SpeakerMatch  # noqa: E402

BAND_HIGH = 0.80
MIN_GAP = 0.15


def _match(speaker_id: str, name: str, score: float) -> SpeakerMatch:
    return SpeakerMatch(speaker_id=speaker_id, name=name, confidence=score)


LITVIN = _match("3103dcf7", "Литвин", 0.845)


def _classify(best, *others, **kwargs):
    return sid_node.classify_name_confidence(best, [best, *others], band_high=BAND_HIGH, min_gap=MIN_GAP, **kwargs)


@pytest.mark.parametrize("name", ["", "Дэнчик"], ids=["безымянный", "с другим именем"])
@pytest.mark.parametrize("score", [0.845, 0.844, 0.80])
def test_tie_is_contested_however_high_the_score(name, score):
    rival = _match("fcdbb976", name, score)

    assert _classify(LITVIN, rival) == sid_node.NAME_TENTATIVE_CONTESTED
    assert not sid_node.is_name_confident(LITVIN, [LITVIN, rival], band_high=BAND_HIGH, min_gap=MIN_GAP)


def test_tie_is_found_behind_the_namesake():
    """Второй в списке — дубль «Литвина», ничья сидит третьей строкой."""
    twin, nameless = _match("e15a8be1", "литвин ", 0.844), _match("fcdbb976", "", 0.840)

    assert _classify(LITVIN, twin) == sid_node.NAME_CONFIDENT, "тёзка — не соперник"
    assert _classify(LITVIN, twin, nameless) == sid_node.NAME_TENTATIVE_CONTESTED


def test_clear_lead_keeps_the_name():
    assert _classify(LITVIN) == sid_node.NAME_CONFIDENT, "соперника нет"
    assert _classify(LITVIN, _match("fcdbb976", "", 0.79)) == sid_node.NAME_CONFIDENT
    assert _classify(LITVIN, _match("1ae4b0ac", "Дэнчик", 0.79)) == sid_node.NAME_CONFIDENT


def test_tie_with_a_nameless_voice_is_not_a_question_by_name_either():
    """Полоса 0.72–0.80: «Дэнчик, это ты?» спрашиваем, когда похож один. Двое похожих — без имени."""
    owner = _match("1ae4b0ac", "Дэнчик", 0.767)

    assert _classify(owner, _match("fcdbb976", "", 0.66)) == sid_node.NAME_TENTATIVE_SINGLE
    assert _classify(owner, _match("fcdbb976", "", 0.74)) == sid_node.NAME_TENTATIVE_CONTESTED


def test_zero_gap_turns_the_rule_off():
    assert _classify(LITVIN, _match("fcdbb976", "", 0.845), tie_gap=0.0) == sid_node.NAME_CONFIDENT


# ── Узел: от вектора до /voice/speaker/result ─────────────────────────────────


@pytest.fixture()
def node():
    instance = object.__new__(sid_node.SpeakerIdNode)
    instance._e2e_mode_active = False
    instance._name_confidence_band_high = BAND_HIGH
    instance._name_confidence_min_gap = MIN_GAP
    instance._name_tie_gap = sid_node.NAME_TIE_GAP
    instance._sample_rate = 16000
    instance._recent_embeddings = []
    instance._pending_register_lock = MagicMock()
    instance._pending_register_name = None
    instance._result_pub = MagicMock()
    instance.get_logger = MagicMock(return_value=MagicMock())
    instance._log_identify_candidates = MagicMock()
    instance._apply_growth_session = MagicMock()
    instance._inconclusive_reason = MagicMock(return_value=None)
    instance._db = MagicMock()
    instance._db.embed_audio_ex.return_value = types.SimpleNamespace(
        embedding=np.ones(192, dtype=np.float32), raw_sec=4.0, voiced_sec=3.7
    )
    instance._db.identify.return_value = LITVIN
    instance._db.identify_candidates.return_value = [LITVIN, _match("fcdbb976", "", 0.844)]
    return instance


def _published(node) -> dict:
    node._result_pub.publish.reset_mock()
    node._process_utterance(b"\x00\x00" * 16000, utterance_id="utt-4156")
    node._result_pub.publish.assert_called_once()
    return speaker_result_to_payload(node._result_pub.publish.call_args.args[0])


def test_live_litvin_case_publishes_no_name(node):
    payload = _published(node)

    assert payload["is_known"] is True and payload["name"] is None
    assert payload["tentative_kind"] == sid_node.NAME_TENTATIVE_CONTESTED
    assert "Литвин" not in json.dumps(payload, ensure_ascii=False)


def test_gap_changes_on_a_running_node(node):
    """``ros2 param set /speaker_id_node name_tie_gap …`` — без перезапуска, как соседние числа (#2809)."""
    result = node.parameters_callback([types.SimpleNamespace(name="name_tie_gap", value=0.0)])

    assert result.successful is True
    assert _published(node)["name"] == "Литвин"
