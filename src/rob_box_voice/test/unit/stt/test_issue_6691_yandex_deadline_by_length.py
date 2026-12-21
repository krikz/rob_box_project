"""#6691 — срок Yandex STT растёт с длиной фразы: длинная фраза не уходит в таймаут и не выключает живой Yandex.

Робот 21.12.2026 07:37Z: фраза 10,97 с — ``yandex:timeout(5096ms)``, Yandex «мёртв» 30 с, следующие фразы распознаёт
только MiniMax (пусто). Loki 17–21.12: ответ Yandex приходит через ~0,275 с на секунду звука + 0,32 с; с плоским
сроком 5 с фразы 8–15 с упирались в срок (максимум ok 5,03 с).

Вторая половина: 4 из 12 «таймаутов» за 17–21.12 — вовсе не таймауты. Обе фазы Yandex (REAL_TIME → FULL_DATA) вернули
ответ за 5,08–5,46 с суммарно, каждая — в своём дедлайне gRPC, но мягкий срок цепочки мерил обе фазы сроком одной и
выбрасывал готовый ответ (``ProviderPolicy.accept_late``).

Проверяем поведение: формулу срока; политику цепочки (мягкий срок, худший случай вызова и сторож растут вместе); саму
цепочку на медленном поддельном провайдере; дедлайн gRPC у ``stt_node`` — тот же, что у политики цепочки; две фазы,
ответившие позже срока одной фазы, — ответ, а не таймаут.

Без ROS: rclpy/std_msgs/vosk/grpc — заглушки, как в ``test_issue_4175_yandex_deadline_keeps_final.py``.
"""

from __future__ import annotations

import importlib
import logging
import sys
import time
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from rob_box_core.msg_stub import install_dialog_msgs_stub
from rob_box_voice.stt_fallback import (
    YANDEX_STT_PHASES,
    YANDEX_TIMEOUT_MARGIN_S,
    YANDEX_TIMEOUT_PER_AUDIO_S,
    ProviderDeadCache,
    ProviderPolicy,
    audio_timeout_s,
    pcm_seconds,
    select_recognition,
    yandex_call_limit_s,
)

install_dialog_msgs_stub()

PHRASE = "робот расскажи длинную историю про пещеру горного короля"


def _pcm(seconds: float, sample_rate: int = 16000) -> bytes:
    """PCM int16 mono заданной длины."""
    return b"\x10\x00" * int(sample_rate * seconds)


# ── формула срока ─────────────────────────────────────────────────────────────────────────────────────────────────


def test_short_phrase_keeps_the_flat_timeout():
    assert audio_timeout_s(5.0, 3.0, YANDEX_TIMEOUT_PER_AUDIO_S, YANDEX_TIMEOUT_MARGIN_S) == 5.0
    assert audio_timeout_s(5.0, 7.5, YANDEX_TIMEOUT_PER_AUDIO_S, YANDEX_TIMEOUT_MARGIN_S) == 5.0


def test_long_phrase_timeout_grows_with_its_length():
    assert audio_timeout_s(5.0, 10.0, YANDEX_TIMEOUT_PER_AUDIO_S, YANDEX_TIMEOUT_MARGIN_S) == pytest.approx(6.0)
    assert audio_timeout_s(5.0, 15.0, YANDEX_TIMEOUT_PER_AUDIO_S, YANDEX_TIMEOUT_MARGIN_S) == pytest.approx(8.25)


def test_worst_answer_seen_on_the_robot_fits_under_the_deadline():
    """Худший ответ Yandex на фразе 15 с по данным робота: подгонка 0,275·d + 0,32 плюс наибольший остаток 2,7 с."""
    worst_s = 0.275 * 15.0 + 0.32 + 2.7
    assert audio_timeout_s(5.0, 15.0, YANDEX_TIMEOUT_PER_AUDIO_S, YANDEX_TIMEOUT_MARGIN_S) > worst_s


def test_zero_rate_or_empty_audio_disables_the_growth():
    assert audio_timeout_s(5.0, 15.0, 0.0, 1.5) == 5.0
    assert audio_timeout_s(5.0, 0.0, YANDEX_TIMEOUT_PER_AUDIO_S, YANDEX_TIMEOUT_MARGIN_S) == 5.0


def test_pcm_seconds_counts_int16_mono():
    assert pcm_seconds(_pcm(2.5)) == pytest.approx(2.5)
    assert pcm_seconds(_pcm(2.0, sample_rate=8000), 8000) == pytest.approx(2.0)


# ── политика цепочки ──────────────────────────────────────────────────────────────────────────────────────────────


def _yandex_policy(**overrides) -> ProviderPolicy:
    values = dict(
        timeout_s=5.0,
        max_retries=1,
        call_limit_s=yandex_call_limit_s(5.0),
        timeout_per_audio_s=YANDEX_TIMEOUT_PER_AUDIO_S,
        timeout_margin_s=YANDEX_TIMEOUT_MARGIN_S,
    )
    values.update(overrides)
    return ProviderPolicy(**values)


def test_policy_for_a_long_phrase_scales_timeout_call_limit_and_guard_together():
    policy = _yandex_policy()
    long_phrase = policy.for_audio(15.0)
    assert long_phrase.timeout_s == pytest.approx(8.25)
    # Две фазы Yandex (REAL_TIME, затем FULL_DATA) — каждая со своим дедлайном, худший случай растёт так же.
    assert long_phrase.call_limit_s == pytest.approx(YANDEX_STT_PHASES * 8.25)
    assert long_phrase.hang_limit_s == pytest.approx(YANDEX_STT_PHASES * 8.25 + policy.hang_grace_s)
    assert long_phrase.max_retries == policy.max_retries


def test_policy_for_a_short_phrase_or_without_growth_is_the_same_object():
    policy = _yandex_policy()
    assert policy.for_audio(3.0) is policy
    flat = ProviderPolicy(timeout_s=5.0, call_limit_s=yandex_call_limit_s(5.0))
    assert flat.for_audio(15.0) is flat


# ── цепочка на медленном поддельном провайдере ────────────────────────────────────────────────────────────────────


class _Slow:
    """Провайдер, отвечающий через ``delay_s`` (как Yandex на длинном звуке)."""

    def __init__(self, name: str, delay_s: float, text: str):
        self.name = name
        self.delay_s = delay_s
        self.text = text
        self.calls = 0

    def recognize(self, audio_bytes: bytes):
        self.calls += 1
        time.sleep(self.delay_s)
        return self.text


def _run_chain(audio: bytes, yandex: _Slow):
    """Цепочка yandex → minimax: срок Yandex 0,2 с плоско, 0,075 с на секунду звука (8 с фразы — 0,6 с)."""
    minimax = _Slow("minimax", 0.0, "")
    cache = ProviderDeadCache(ttl_s=300.0, transient_ttl_s=30.0)
    policies = {
        "yandex": ProviderPolicy(timeout_s=0.2, timeout_per_audio_s=0.075, timeout_margin_s=0.0, hang_grace_s=1.0),
        "minimax": ProviderPolicy(timeout_s=1.0),
    }
    text, attempts = select_recognition(
        [yandex, minimax],
        audio,
        policies=policies,
        dead_cache=cache,
        max_total_s=None,
    )
    return text, attempts, cache, minimax


def test_long_phrase_answered_within_its_own_deadline_is_accepted():
    """Фраза 8 с, срок 0,6 с: Yandex ответил за 0,3 с — ok, фолбек не зовётся, Yandex не «мёртв»."""
    yandex = _Slow("yandex", 0.3, PHRASE)
    text, attempts, cache, minimax = _run_chain(_pcm(8.0), yandex)
    assert text == PHRASE
    assert [(attempt.provider, attempt.reason) for attempt in attempts] == [("yandex", "ok")]
    assert minimax.calls == 0
    assert not cache.is_dead("yandex")


def test_short_phrase_keeps_the_flat_deadline():
    """Фраза 1 с, срок прежние 0,2 с, у провайдера нет своих дедлайнов на проход: медленный ответ — таймаут и фолбек."""
    yandex = _Slow("yandex", 0.3, "робот привет")
    _text, attempts, cache, minimax = _run_chain(_pcm(1.0), yandex)
    assert (attempts[0].provider, attempts[0].reason) == ("yandex", "timeout")
    assert minimax.calls == 1
    assert cache.is_dead("yandex")


def test_late_answer_of_a_provider_with_own_phase_deadlines_is_an_answer():
    """``accept_late``: вызов вернулся позже ``timeout_s`` (две фазы по своему дедлайну) — это ответ.

    Пустой ответ при выключенном фолбеке на пустом: цепочка кончается на Yandex, он не «мёртв», MiniMax не зовётся.
    """
    yandex = _Slow("yandex", 0.3, "")
    minimax = _Slow("minimax", 0.0, "чужой текст")
    cache = ProviderDeadCache(ttl_s=300.0, transient_ttl_s=30.0)
    policies = {
        "yandex": ProviderPolicy(timeout_s=0.2, accept_late=True, hang_grace_s=1.0),
        "minimax": ProviderPolicy(timeout_s=1.0),
    }
    text, attempts = select_recognition(
        [yandex, minimax],
        _pcm(1.0),
        policies=policies,
        dead_cache=cache,
        max_total_s=None,
        fallback_on_empty=False,
    )
    assert text is None
    assert [(attempt.provider, attempt.reason) for attempt in attempts] == [("yandex", "empty")]
    assert minimax.calls == 0
    assert not cache.is_dead("yandex")


def test_late_text_of_a_provider_with_own_phase_deadlines_is_accepted():
    yandex = _Slow("yandex", 0.3, PHRASE)
    policies = {"yandex": ProviderPolicy(timeout_s=0.2, accept_late=True, hang_grace_s=1.0)}
    text, attempts = select_recognition([yandex], _pcm(1.0), policies=policies, max_total_s=None)
    assert text == PHRASE
    assert [(attempt.provider, attempt.reason) for attempt in attempts] == [("yandex", "ok")]


# ── stt_node: дедлайн gRPC тот же, что у политики цепочки ─────────────────────────────────────────────────────────


class _RosNode:
    def __init__(self, *a, **kw):
        pass


class _RpcError(Exception):
    def __init__(self, code: str):
        super().__init__(code)
        self._code = code

    def code(self):
        return self._code

    def details(self):
        return "Deadline Exceeded"


def _forget_stt_node() -> None:
    import rob_box_voice

    sys.modules.pop("rob_box_voice.stt_node", None)
    if hasattr(rob_box_voice, "stt_node"):
        delattr(rob_box_voice, "stt_node")


@pytest.fixture
def stt_node_module(monkeypatch):
    grpc_stub = MagicMock()
    grpc_stub.RpcError = _RpcError
    grpc_stub.StatusCode = SimpleNamespace(
        DEADLINE_EXCEEDED="DEADLINE_EXCEEDED",
        UNAUTHENTICATED="UNAUTHENTICATED",
        PERMISSION_DENIED="PERMISSION_DENIED",
        RESOURCE_EXHAUSTED="RESOURCE_EXHAUSTED",
        UNAVAILABLE="UNAVAILABLE",
    )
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


def _event(kind: str, text: str = "", index: int = 0):
    """Ответ стрима v3: ``final`` с текстом или ``eou_update``."""
    response = SimpleNamespace(
        WhichOneof=lambda _oneof: kind,
        audio_cursors=SimpleNamespace(final_index=index),
    )
    if kind == "final":
        alternatives = [SimpleNamespace(text=text, start_time_ms=0, end_time_ms=1000)] if text else []
        response.final = SimpleNamespace(alternatives=alternatives)
    return response


def _recording_stub(events):
    """Стаб Yandex: запоминает дедлайн каждого прохода и отдаёт ``events``."""
    deadlines = []

    def streaming(gen, metadata=None, timeout=None):
        deadlines.append(timeout)
        return iter(events)

    return SimpleNamespace(RecognizeStreaming=MagicMock(side_effect=streaming)), deadlines


def _node(module, *, scaled: bool, chain=("yandex",), minimax_text=None):
    """STTNode без ROS: параметры срока — как в ``stt_node.yaml`` (``scaled``) или без них (узел из ``__new__``)."""
    node = module.STTNode.__new__(module.STTNode)
    params = {
        "stt_provider_chain": list(chain),
        "minimax_stt_enabled": minimax_text is not None,
        "minimax_stt_api_key": "FAKE" if minimax_text is not None else "",
        "minimax_stt_api_key_env": "MINIMAX_API_KEY_UNSET_FOR_TESTS_6691",
        "minimax_stt_timeout_s": 1.0,
        "minimax_stt_max_retries": 0,
        "provider_dead_ttl_s": 300.0,
        "provider_dead_ttl_transient_s": 30.0,
        "stt_phrase_budget_s": 20.0,
        "provider_state_file": "",
    }
    node.get_parameter = lambda name: SimpleNamespace(value=params.get(name))
    node.get_logger = lambda: logging.getLogger("test_issue_6691_stt_node")
    node._init_provider_chain_params()
    node.yandex_timeout_s, node.yandex_max_retries, node.retry_backoff_s = 5.0, 0, 0.0
    if scaled:
        node.yandex_timeout_per_audio_s = YANDEX_TIMEOUT_PER_AUDIO_S
        node.yandex_timeout_margin_s = YANDEX_TIMEOUT_MARGIN_S
    node.min_text_chars, node.sample_rate = 3, 16000
    node.yandex_api_key, node.yandex_model, node.yandex_language = "FAKE", "general", "ru-RU"
    node.eou_profile, node.eou_profiles = "balanced", {"balanced": {"type": 0, "max_pause_ms": 1000}}
    node.recognizer, node._vosk_available, node._last_speaker_tag = None, False, None
    node._offer_interrupt = lambda text: None
    node.yandex_channel = SimpleNamespace(close=lambda: None)
    node.initialize_yandex = lambda: None  # шов создания gRPC-канала: сеть в тесте не нужна
    if minimax_text is not None:
        node._minimax_calls = []
        node._recognize_minimax = lambda audio_bytes: node._minimax_calls.append(1) or minimax_text
    return node


def test_grpc_deadline_of_a_long_phrase_grows_like_the_chain_policy(stt_node_module):
    node = _node(stt_node_module, scaled=True)
    node.yandex_stub, deadlines = _recording_stub([_event("final", PHRASE), _event("eou_update")])
    audio = _pcm(15.0)

    text = node._recognize_yandex_phase(audio, phase="REAL_TIME", enable_speech_analysis=True)

    assert text == PHRASE
    assert deadlines == [pytest.approx(8.25)]
    chain_policy = node._provider_policies()["yandex"].for_audio(pcm_seconds(audio, node.sample_rate))
    assert chain_policy.timeout_s == pytest.approx(deadlines[0])


def test_grpc_deadline_of_a_short_phrase_stays_flat(stt_node_module):
    node = _node(stt_node_module, scaled=True)
    node.yandex_stub, deadlines = _recording_stub([_event("final", "робот стоп"), _event("eou_update")])

    node._recognize_yandex_phase(_pcm(2.0), phase="REAL_TIME", enable_speech_analysis=True)

    assert deadlines == [5.0]


def test_node_without_the_new_parameters_keeps_the_old_deadline(stt_node_module):
    """Узел из ``__new__`` без параметров #6691 (так собирают его старые тесты) — срок от длины не зависит."""
    node = _node(stt_node_module, scaled=False)
    node.yandex_stub, deadlines = _recording_stub([_event("final", PHRASE), _event("eou_update")])

    node._recognize_yandex_phase(_pcm(15.0), phase="REAL_TIME", enable_speech_analysis=True)

    assert deadlines == [5.0]
    assert node._provider_policies()["yandex"].for_audio(15.0).timeout_s == 5.0


def test_long_phrase_deadline_exceeded_names_its_own_deadline(stt_node_module):
    """Дедлайн всё же вышел — ошибка называет срок этой фразы, а не плоские 5 с (видно в ``stt_attempt``)."""
    node = _node(stt_node_module, scaled=True)

    def streaming(gen, metadata=None, timeout=None):
        def _iter():
            raise _RpcError("DEADLINE_EXCEEDED")
            yield  # pragma: no cover — генератор

        return _iter()

    node.yandex_stub = SimpleNamespace(RecognizeStreaming=MagicMock(side_effect=streaming))
    with pytest.raises(stt_node_module.STTTimeoutError, match=r"8\.25"):
        node._recognize_yandex_phase(_pcm(15.0), phase="REAL_TIME", enable_speech_analysis=True)


def _two_phase_stub(delays):
    """Стаб Yandex: каждый проход через свою задержку отдаёт пустой final и EOU (шум, как на роботе 07:37Z)."""
    deadlines = []

    def streaming(gen, metadata=None, timeout=None):
        delay = delays[len(deadlines)]
        deadlines.append(timeout)

        def _iter():
            time.sleep(delay)
            yield _event("final", "")
            yield _event("eou_update")

        return _iter()

    return SimpleNamespace(RecognizeStreaming=MagicMock(side_effect=streaming)), deadlines


def test_two_phases_answering_past_one_phase_deadline_are_an_answer_not_a_timeout(stt_node_module):
    """Робот 07:37:13Z: REAL_TIME пусто за 4,35 с, FULL_DATA пусто за 0,73 с — 5,08 с при сроке фазы 5 с.

    Было ``yandex:timeout`` → Yandex «мёртв» 30 с и фраза у MiniMax. Теперь ``empty``: фолбек на пустом выключен,
    Yandex жив.
    """
    node = _node(stt_node_module, scaled=False, chain=("yandex", "minimax"), minimax_text="чужой текст")
    node.yandex_timeout_s = 0.2
    node.yandex_stub, deadlines = _two_phase_stub([0.15, 0.1])

    text, attempts = node._recognize_with_fallback(_pcm(2.0))

    assert len(deadlines) == 2  # обе фазы прошли, каждая — в своём дедлайне
    assert [(attempt.provider, attempt.reason) for attempt in attempts] == [("yandex", "empty")]
    assert attempts[0].latency_ms > 200  # дольше срока одной фазы: без accept_late это был бы timeout
    assert text is None
    assert node._minimax_calls == []
    assert not node._provider_dead_cache.is_dead("yandex")


def test_node_yandex_policy_accepts_late_answers_and_minimax_does_not(stt_node_module):
    policies = _node(stt_node_module, scaled=True, chain=("yandex", "minimax"), minimax_text="")._provider_policies()
    assert policies["yandex"].accept_late is True
    assert policies["minimax"].accept_late is False
