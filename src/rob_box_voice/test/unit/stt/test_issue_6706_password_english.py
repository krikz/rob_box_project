"""#6706 — «emerge», который русский STT не расслышал, слушаем второй раз по-английски.

Робот, 23.12.2026 15:07–15:12 UTC: владелец сказал «emerge» восемь раз, робот ответил на два. Четыре записи Yandex
вернул пустыми при громком звуке, две написал «элерович» и «эльрович». Проверяем на настоящем ``stt_node`` с подменённым
проходом Yandex: какая запись уходит второй раз с ``en-US``, что из английского ответа становится репликой, что остаётся
от русского захода и что язык и порядок проходов узла возвращаются даже после отказа.

Английские ответы — настоящие: ``emerge`` и русские слова синтезом (Yandex TTS с шумом и эхом комнаты), распознаны тем
же ``FULL_DATA`` + ``en-US`` 23.12.2026.

Без ROS: rclpy/std_msgs/vosk/grpc — заглушки, как в ``test_issue_6702_yandex_phase_order.py``.
"""

from __future__ import annotations

import importlib
import logging
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from rob_box_core.msg_stub import install_dialog_msgs_stub
from rob_box_core.stt_hypotheses import SttHypotheses
from rob_box_voice.core import password_stt
from rob_box_voice.core.call_response import EMERGE, UNFOLD, password_of
from rob_box_voice.core.password_stt import ENGLISH, MAX_PHRASE_S, worth_asking
from rob_box_voice.core.yandex_phases import FULL_DATA, REAL_TIME
from rob_box_voice.stt_fallback import STTTimeoutError

install_dialog_msgs_stub()

RUSSIAN = "ru-RU"
RATE = 16000


def _pcm(seconds: float) -> bytes:
    return b"\x10\x00" * int(RATE * seconds)


#: Одно слово на роботе: предзапись, слово и хвост тишины — 4,6–5,1 с.
ONE_WORD = _pcm(4.9)


# ── что en-US пишет на «emerge» и на обычные русские слова ────────────────────────────────────────────────────────


@pytest.mark.parametrize("heard", ["emerge", "emergy", "emergik", "emmersch", "immertsch", "emirci", "Emergency"])
def test_english_hearing_of_emerge_is_the_password(heard):
    assert password_of(heard) == EMERGE


@pytest.mark.parametrize(
    "heard",
    ["energia", "image", "emoze", "emotion", "ireg", "umerla", "nomer", "amerika", "sumerki", "niemendln", "noch"],
)
def test_english_hearing_of_russian_words_is_not_a_password(heard):
    assert password_of(heard) is None


# ── когда спрашивать ──────────────────────────────────────────────────────────────────────────────────────────────


def _attempt(provider="yandex", reason="empty"):
    return SimpleNamespace(provider=provider, reason=reason)


@pytest.mark.parametrize(
    "text, attempts, audio_s, asked",
    [
        (None, [_attempt()], 4.9, True),
        (None, [_attempt()], MAX_PHRASE_S + 0.1, False),  # длинная запись — не одно слово
        (None, [_attempt(reason="timeout")], 4.9, False),  # Yandex не ответил — второй раз не ждём
        (None, [_attempt(reason="timeout"), _attempt("vosk")], 4.9, False),
        (None, [], 4.9, False),  # провайдеров нет
        ("имеешь", [_attempt(reason="ok")], 4.9, True),  # так русский STT пишет «emerge»
        ("имеешь", [_attempt("minimax", "ok")], 4.9, False),
        ("эмердж", [_attempt(reason="ok")], 4.9, False),  # пароль уже есть
        ("робот привет", [_attempt(reason="ok")], 4.9, False),
    ],
)
def test_worth_asking(text, attempts, audio_s, asked):
    assert worth_asking(text, attempts, audio_s) is asked


# ── stt_node: настоящая цепочка с подменённым проходом Yandex ─────────────────────────────────────────────────────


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


def _node(module, answers):
    """Узел из ``__new__``: проход Yandex отвечает ``answers[язык]`` (исключение — бросает) и, как настоящий, пишет
    гипотезы и тег голоса."""
    node = module.STTNode.__new__(module.STTNode)
    params = {
        "stt_provider_chain": ["yandex"],
        "minimax_stt_enabled": False,
        "minimax_stt_api_key": "",
        "minimax_stt_api_key_env": "MINIMAX_API_KEY_UNSET_FOR_TESTS_6706",
        "minimax_stt_timeout_s": 1.0,
        "minimax_stt_max_retries": 0,
        "provider_dead_ttl_s": 300.0,
        "provider_dead_ttl_transient_s": 30.0,
        "stt_phrase_budget_s": 20.0,
        "provider_state_file": "",
    }
    node.get_parameter = lambda name: SimpleNamespace(value=params.get(name))
    node.get_logger = lambda: logging.getLogger("test_issue_6706_stt_node")
    node._init_provider_chain_params()
    node.yandex_stub = object()
    node.yandex_timeout_s, node.yandex_max_retries, node.retry_backoff_s = 5.0, 0, 0.0
    node.min_text_chars, node.sample_rate = 3, RATE
    node.yandex_language = RUSSIAN
    node.recognizer, node._vosk_available = None, False
    node._last_speaker_tag, node._last_hypotheses = None, None
    node.calls = []

    def fake_phase(audio_bytes, *, phase, enable_speech_analysis):
        node.calls.append((node.yandex_language, phase))
        answer = answers.get(node.yandex_language)
        if isinstance(answer, Exception):
            raise answer
        node._last_hypotheses = SttHypotheses(0.9, (f"{node.yandex_language} другой текст",)) if answer else None
        if answer and enable_speech_analysis:
            node._last_speaker_tag = "1"
        return answer

    node._recognize_yandex_phase = fake_phase
    return node


def _outcomes(attempts):
    return [(attempt.provider, attempt.reason, attempt.text) for attempt in attempts]


def test_empty_russian_answer_is_heard_in_english(stt_node_module):
    node = _node(stt_node_module, {ENGLISH: "emergy"})
    text, attempts = stt_node_module._recognize_for_source(node, ONE_WORD, "respeaker")
    assert text == EMERGE  # само слово, а не «emergy»: по словам своё эхо узнаёт эхо-окно
    assert node.calls == [(RUSSIAN, REAL_TIME), (RUSSIAN, FULL_DATA), (ENGLISH, FULL_DATA)]
    assert _outcomes(attempts) == [("yandex", "empty", None), ("yandex", "ok", "emergy")]


def test_a_near_miss_becomes_the_password_only_by_english(stt_node_module):
    node = _node(stt_node_module, {RUSSIAN: "имеешь", ENGLISH: "emerge"})
    text, _attempts = stt_node_module._recognize_for_source(node, ONE_WORD, "respeaker")
    assert text == EMERGE

    node = _node(stt_node_module, {RUSSIAN: "имеешь", ENGLISH: "image"})
    text, attempts = stt_node_module._recognize_for_source(node, ONE_WORD, "respeaker")
    assert text == "имеешь"
    assert _outcomes(attempts) == [("yandex", "ok", "имеешь")]


def test_unfold_works_the_same_way(stt_node_module):
    node = _node(stt_node_module, {ENGLISH: "Unfold."})
    text, _attempts = stt_node_module._recognize_for_source(node, ONE_WORD, "respeaker")
    assert text == UNFOLD


def test_english_guess_about_noise_never_becomes_a_phrase(stt_node_module, caplog):
    node = _node(stt_node_module, {ENGLISH: "thank you"})
    with caplog.at_level(logging.INFO, logger="test_issue_6706_stt_node"):
        text, attempts = stt_node_module._recognize_for_source(node, ONE_WORD, "respeaker")
    assert text is None
    assert _outcomes(attempts) == [("yandex", "empty", None)]
    assert any("[пароль #6706]" in line and "не пароль" in line for line in caplog.messages)


@pytest.mark.parametrize(
    "russian, audio",
    [
        (None, _pcm(MAX_PHRASE_S + 1.0)),
        ("робот привет", ONE_WORD),
        ("анфолд", ONE_WORD),
        (STTTimeoutError("срок"), ONE_WORD),
    ],
    ids=["длинная", "обычная фраза", "пароль и так слышен", "Yandex не ответил"],
)
def test_other_phrases_cost_no_second_pass(stt_node_module, russian, audio):
    node = _node(stt_node_module, {RUSSIAN: russian, ENGLISH: "emerge"})
    text, _attempts = stt_node_module._recognize_for_source(node, audio, "respeaker")
    assert text == (russian if isinstance(russian, str) else None)
    assert ENGLISH not in [language for language, _phase in node.calls]


@pytest.mark.parametrize("source", ["ptt", "wake"])
def test_headset_sources_are_left_alone(stt_node_module, source):
    node = _node(stt_node_module, {ENGLISH: "emerge"})
    text, _attempts = stt_node_module._recognize_for_source(node, ONE_WORD, source)
    assert text is None
    assert ENGLISH not in [language for language, _phase in node.calls]


@pytest.mark.parametrize("english", ["emerge", "image", None, STTTimeoutError("срок")])
def test_the_node_is_left_as_the_russian_pass_left_it(stt_node_module, english):
    node = _node(stt_node_module, {RUSSIAN: "имеешь", ENGLISH: english})
    order = node.yandex_phase_order
    stt_node_module._recognize_for_source(node, ONE_WORD, "respeaker")
    assert node.calls[-1] == (ENGLISH, FULL_DATA)
    assert node.yandex_language == RUSSIAN
    assert node.yandex_phase_order == order
    assert node._last_hypotheses == SttHypotheses(0.9, ("ru-RU другой текст",))
    assert node._last_speaker_tag == "1"


def test_state_returns_even_when_the_chain_itself_breaks(stt_node_module, monkeypatch):
    node = _node(stt_node_module, {RUSSIAN: "имеешь"})
    order = node.yandex_phase_order

    def broken(*_args, **_kwargs):
        raise RuntimeError("цепочка упала")

    monkeypatch.setattr(stt_node_module, "_run_recognition", broken)
    with pytest.raises(RuntimeError):
        password_stt._in_english(node, ONE_WORD)
    assert node.yandex_phase_order == order
