"""#6702 — порядок проходов Yandex STT по готовой фразе задаётся параметром ``yandex_phase_order``.

На роботе первым ``FULL_DATA`` (замер 24.12.2026: ошибок столько же, ответ за 0,45 с вместо 2,25), при пустом ответе —
``REAL_TIME`` (+ ``speech_analysis``). Запасной порядок узла без параметра — прежний, до #6702. Проверяем: порядок в
конфиге робота, разбор параметра (опечатка не оставляет робота без распознавания), остановку на первом тексте,
``speaker_tag`` только от ``REAL_TIME``, настоящий ``_recognize_yandex`` узла с подменённым проходом.

Без ROS: rclpy/std_msgs/vosk/grpc — заглушки, как в ``test_issue_4175_yandex_deadline_keeps_final.py``.
"""

from __future__ import annotations

import importlib
import logging
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest
import yaml

from rob_box_core.msg_stub import install_dialog_msgs_stub
from rob_box_voice.core import yandex_phases
from rob_box_voice.core.yandex_phases import DEFAULT_ORDER, FULL_DATA, REAL_TIME, first_text, parse_order

install_dialog_msgs_stub()

AUDIO = b"\x10\x00" * 16000
ROBOT_CONFIG = "docker/sound/config/voice_assistant/stt_node.yaml"


# ── конфиг робота ─────────────────────────────────────────────────────────────────────────────────────────────────


def test_robot_asks_full_data_first_and_real_time_only_after_an_empty_answer():
    root = next(parent for parent in Path(__file__).resolve().parents if (parent / ROBOT_CONFIG).is_file())
    config = yaml.safe_load((root / ROBOT_CONFIG).read_text(encoding="utf-8"))
    order = parse_order(config["stt_node"]["ros__parameters"]["yandex_phase_order"])
    assert order == (FULL_DATA, REAL_TIME)


# ── разбор параметра ──────────────────────────────────────────────────────────────────────────────────────────────


def test_default_order_is_the_order_before_6702():
    assert DEFAULT_ORDER == (REAL_TIME, FULL_DATA)
    assert parse_order(["REAL_TIME", "FULL_DATA"]) == (REAL_TIME, FULL_DATA)


def test_full_data_first_and_single_phase_orders_are_accepted():
    assert parse_order(["full_data", " real_time "]) == (FULL_DATA, REAL_TIME)
    assert parse_order(["FULL_DATA"]) == (FULL_DATA,)


@pytest.mark.parametrize(
    "value",
    [[], ["REAL_TIME", "REAL_TIME"], ["FULL"], ["REAL_TIME", "BATCH"], "FULL_DATA", None, 5],
)
def test_a_typo_falls_back_to_the_default_order(value):
    assert parse_order(value) == DEFAULT_ORDER


# ── порядок и остановка ───────────────────────────────────────────────────────────────────────────────────────────


def _phases(answers):
    calls = []

    def run_phase(phase):
        calls.append(phase)
        return answers.get(phase)

    return run_phase, calls


def test_first_text_stops_at_the_first_phase_with_text():
    run_phase, calls = _phases({FULL_DATA: "робот привет", REAL_TIME: "чужой текст"})
    assert first_text((FULL_DATA, REAL_TIME), run_phase) == ("робот привет", FULL_DATA)
    assert calls == [FULL_DATA]


def test_second_phase_runs_only_after_an_empty_first_and_says_why():
    run_phase, calls = _phases({FULL_DATA: "", REAL_TIME: "робот привет"})
    reasons = []
    assert first_text((FULL_DATA, REAL_TIME), run_phase, on_next=lambda done, nxt: reasons.append((done, nxt))) == (
        "робот привет",
        REAL_TIME,
    )
    assert calls == [FULL_DATA, REAL_TIME]
    assert reasons == [(FULL_DATA, REAL_TIME)]


def test_all_phases_empty_gives_nothing():
    run_phase, calls = _phases({})
    assert first_text(DEFAULT_ORDER, run_phase) == (None, None)
    assert calls == list(DEFAULT_ORDER)


# ── stt_node: настоящий _recognize_yandex с подменённым проходом ──────────────────────────────────────────────────


class _RosNode:
    def __init__(self, *a, **kw):
        pass


def _forget_stt_node() -> None:
    import rob_box_voice

    sys.modules.pop("rob_box_voice.stt_node", None)
    if hasattr(rob_box_voice, "stt_node"):
        delattr(rob_box_voice, "stt_node")


@pytest.fixture
def stt_node_module(monkeypatch):
    grpc_stub = MagicMock()
    grpc_stub.RpcError = type("RpcError", (Exception,), {})
    stubs = {
        "rclpy": SimpleNamespace(init=None, shutdown=None, spin=None, ok=lambda: False),
        "rclpy.node": SimpleNamespace(Node=_RosNode),
        "rclpy.qos": MagicMock(),
        "std_msgs": MagicMock(),
        "std_msgs.msg": MagicMock(),
        "audio_common_msgs": MagicMock(),
        "audio_common_msgs.msg": MagicMock(),
        "vosk": MagicMock(),
        "grpc": grpc_stub,
    }
    for name, module in stubs.items():
        monkeypatch.setitem(sys.modules, name, module)
    _forget_stt_node()
    yield importlib.import_module("rob_box_voice.stt_node")
    _forget_stt_node()


def _node(module, answers, order=None):
    """Узел из ``__new__``: проход Yandex подменён — отвечает ``answers[фаза]`` и, как настоящий, ставит tag."""
    node = module.STTNode.__new__(module.STTNode)
    node.sample_rate = 16000
    node.get_logger = lambda: logging.getLogger("test_issue_6702_stt_node")
    node._last_speaker_tag = "старый"
    if order is not None:
        node.yandex_phase_order = order
    node.phase_calls = []

    def fake_phase(audio_bytes, *, phase, enable_speech_analysis):
        node.phase_calls.append((phase, enable_speech_analysis))
        text = answers.get(phase)
        if text and enable_speech_analysis:
            node._last_speaker_tag = "1"  # как _recognize_yandex_phase: tag ставит только REAL_TIME с текстом
        return text

    node._recognize_yandex_phase = fake_phase
    return node


def test_node_without_the_parameter_keeps_the_old_order(stt_node_module):
    node = _node(stt_node_module, {REAL_TIME: "", FULL_DATA: "робот привет"})
    assert node._recognize_yandex(AUDIO) == "робот привет"
    assert node.phase_calls == [(REAL_TIME, True), (FULL_DATA, False)]
    assert node._last_speaker_tag is None  # текст не от REAL_TIME — тега нет


def test_node_full_data_first_answers_without_real_time(stt_node_module):
    node = _node(stt_node_module, {FULL_DATA: "робот привет", REAL_TIME: "не должен зваться"}, order=(FULL_DATA, REAL_TIME))
    assert node._recognize_yandex(AUDIO) == "робот привет"
    assert node.phase_calls == [(FULL_DATA, False)]
    assert node._last_speaker_tag is None


def test_node_real_time_text_keeps_its_speaker_tag(stt_node_module):
    node = _node(stt_node_module, {FULL_DATA: "", REAL_TIME: "робот привет"}, order=(FULL_DATA, REAL_TIME))
    assert node._recognize_yandex(AUDIO) == "робот привет"
    assert node.phase_calls == [(FULL_DATA, False), (REAL_TIME, True)]
    assert node._last_speaker_tag == "1"


def test_node_nothing_heard_resets_the_tag(stt_node_module):
    node = _node(stt_node_module, {}, order=yandex_phases.DEFAULT_ORDER)
    assert node._recognize_yandex(AUDIO) is None
    assert node._last_speaker_tag is None
