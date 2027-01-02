"""#7419 — своё распознавание в цепочке ``stt_node``: слушает фразу рядом с облаком и отдаёт её, когда облако молчит.

Настоящие ``_recognize_for_source``, ``_build_provider_chain``, ``_provider_policies`` и ``select_recognition``;
подменены модель и ответ Yandex. Без ROS: заглушки те же, что в ``test_issue_6702_yandex_phase_order.py``.
"""

from __future__ import annotations

import importlib
import logging
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from rob_box_core.msg_stub import install_dialog_msgs_stub

install_dialog_msgs_stub()

AUDIO = b"\x10\x00" * 16000


class _RosNode:
    def __init__(self, *a, **kw):
        pass


def _forget_stt_node() -> None:
    import rob_box_voice

    sys.modules.pop("rob_box_voice.stt_node", None)
    if hasattr(rob_box_voice, "stt_node"):
        delattr(rob_box_voice, "stt_node")


@pytest.fixture
def module(monkeypatch):
    grpc_stub = MagicMock()
    grpc_stub.RpcError = type("RpcError", (Exception,), {})
    stubs = {
        "rclpy": SimpleNamespace(init=None, shutdown=None, spin=None, ok=lambda: False),
        "rclpy.node": SimpleNamespace(Node=_RosNode),
        "grpc": grpc_stub,
    }
    for name in ("rclpy.qos", "std_msgs", "std_msgs.msg", "audio_common_msgs", "audio_common_msgs.msg", "vosk"):
        stubs[name] = MagicMock()
    for name, stub in stubs.items():
        monkeypatch.setitem(sys.modules, name, stub)
    _forget_stt_node()
    yield importlib.import_module("rob_box_voice.stt_node")
    _forget_stt_node()


class Model:
    """Вместо GigaAM: одни и те же слова на любую фразу."""

    def __init__(self, words):
        self.words, self.counted = words, 0

    def create_stream(self):
        return SimpleNamespace(result=SimpleNamespace(text="", tokens=[], timestamps=[]), accept_waveform=lambda rate, wave: None)

    def decode_stream(self, stream):
        self.counted += 1
        stream.result.text = self.words
        stream.result.tokens, stream.result.timestamps = list(self.words), [number / 10 for number in range(len(self.words))]


@pytest.fixture
def robot(module, monkeypatch):
    """Узел из ``__new__``: порядок и повторы - как у робота, облако отвечает ``cloud()``."""
    from rob_box_voice.stt_hang_guard import HangGuard

    made = []

    def make(cloud, model):
        node = module.STTNode.__new__(module.STTNode)
        log = logging.getLogger("test_issue_7419")
        node.get_logger = lambda: log
        node.provider_chain = list(module.DEFAULT_STT_PROVIDER_CHAIN)
        node.sample_rate, node.yandex_language, node.yandex_stub = 16000, "ru-RU", object()
        node.yandex_timeout_s, node.yandex_max_retries, node.retry_backoff_s = 5.0, 0, 0.0
        node.min_text_chars, node.stt_phrase_budget_s, node.stt_fallback_on_empty = 3, 20.0, False
        node.minimax_stt_enabled, node.minimax_stt_api_key = False, ""
        node.minimax_stt_timeout_s, node.minimax_stt_max_retries = 5.0, 0
        node.recognizer, node._vosk_available = None, False
        node._provider_dead_cache, node._hang_guard = None, HangGuard()
        node._log_provider_state = lambda *a, **kw: None
        node._echo = SimpleNamespace(quiet_s=lambda: 1.0, reply_open=lambda: False)
        node._recognize_yandex = lambda audio: cloud()
        node._own_stt = module.own_stt.OwnStt(MagicMock(), lambda: model)
        monkeypatch.setattr(module.password_stt, "recognize", lambda node, audio: node._recognize_with_fallback(audio))
        made.append(node._own_stt)
        return node

    yield make
    for own in made:
        own._pool.shutdown(wait=True)


def _answers(attempts):
    return [(attempt.provider, attempt.reason) for attempt in attempts]


def test_silent_cloud_costs_no_phrase(module, robot):
    model = Model("робот который час")

    def cloud():
        raise module.STTTimeoutError("срок вышел")

    text, attempts = module._recognize_for_source(robot(cloud, model), AUDIO, module._SRC_RESPEAKER)
    assert text == "робот который час" and _answers(attempts) == [("yandex", "timeout"), ("gigaam", "ok")]
    assert model.counted == 1  # рядом с облаком и для цепочки фраза разобрана один раз


def test_the_answer_is_still_the_one_of_the_cloud_and_local_words_stay_local(module, robot):
    model = Model("робот который пас")
    node = robot(lambda: "робот который час", model)
    text, attempts = module._recognize_for_source(node, AUDIO, module._SRC_RESPEAKER)
    assert text == "робот который час" and _answers(attempts) == [("yandex", "ok")]
    assert node._own_stt.text(AUDIO) == "робот который пас" and model.counted == 1


def test_the_cloud_that_heard_nothing_is_not_corrected(module, robot):
    """Пустой ответ - не отказ (ADR-0124 §2.5): робот молчит."""
    text, attempts = module._recognize_for_source(robot(lambda: "", Model("да")), AUDIO, module._SRC_RESPEAKER)
    assert not text and _answers(attempts) == [("yandex", "empty")]


def test_a_robot_without_the_model_hears_as_before(module, robot):
    def cloud():
        raise module.STTTimeoutError("срок вышел")

    node = robot(cloud, None)
    node._own_stt = module.own_stt.OwnStt(MagicMock(), MagicMock(side_effect=FileNotFoundError("нет файла")))
    assert isinstance(node._own_stt._model.exception(5), FileNotFoundError)
    assert not node._own_stt.ready
    assert [provider.name for provider in node._build_provider_chain()] == ["yandex"]
    text, attempts = module._recognize_for_source(node, AUDIO, module._SRC_RESPEAKER)
    assert text is None and _answers(attempts) == [("yandex", "timeout")]


def test_the_effective_provider_and_the_health_report_skip_a_disabled_local_model(module, robot):
    from rob_box_voice.core.provider_health import stt_provider_states
    from rob_box_voice.stt_fallback import ProviderDeadCache

    node = robot(lambda: "", Model(""))
    node.provider_chain = ["yandex", "gigaam", "vosk"]
    node._provider_dead_cache = ProviderDeadCache()
    node._provider_dead_cache.mark_dead("yandex", "timeout")
    node._own_stt._model.result(5)
    assert node._effective_provider() == "gigaam"
    assert [state.name for state in stt_provider_states(node)] == node.provider_chain
    node._own_stt = None
    assert node._effective_provider() == "vosk"
    assert [state.name for state in stt_provider_states(node)] == ["yandex", "vosk"]


@pytest.mark.parametrize("echo", [True, False])
def test_the_node_compares_after_checking_echo(module, robot, monkeypatch, echo):
    node = robot(lambda: "робот который час", Model("погода"))
    node.wake_words = ["робот"]
    node.publish_state = MagicMock()
    admission = MagicMock(note=None, dropped=False)
    admission.echo.return_value = SimpleNamespace(note="echo") if echo else None
    node._echo = MagicMock()
    node._echo.admit.return_value = admission
    monkeypatch.setattr(module.speech_chunks, "publish", MagicMock())
    monkeypatch.setattr(module, "is_metrics_enabled", lambda: False)
    node._process_audio(SimpleNamespace(data=AUDIO), module._SRC_RESPEAKER)
    own = node._own_stt
    own._pool.submit(lambda: None).result(5)
    rows = [c.args[0] for c in own._log.info.call_args_list if "[own-pair]" in c.args[0]]
    if echo:
        assert not rows
        module.speech_chunks.publish.assert_not_called()
    else:
        assert len(rows) == 1 and "cloud_call=1 own_call=0 cloud_words=3 own_words=1 edits=3" in rows[0]
        module.speech_chunks.publish.assert_called_once()


def test_the_dialog_gets_the_phrase_in_which_the_robot_is_called(module, robot, monkeypatch):
    """n805 (марафон 01.01.2027): облако - «рогат все хватит замолчи», и «замолчи» ушло в бэклог."""
    node = robot(lambda: "рогат все хватит замолчи", Model("робот все хватит замолчи"))
    node.wake_words = ["робот"]
    node.publish_state = MagicMock()
    admission = MagicMock(note=None, dropped=False)
    admission.echo.return_value = None
    node._echo = MagicMock()
    node._echo.admit.return_value = admission
    monkeypatch.setattr(module.speech_chunks, "publish", MagicMock())
    monkeypatch.setattr(module, "is_metrics_enabled", lambda: False)
    monkeypatch.setattr(module, "_dialog_text", lambda node, text, admission: text)
    node._process_audio(SimpleNamespace(data=AUDIO), module._SRC_RESPEAKER)
    assert module.speech_chunks.publish.call_args.args[1] == "робот все хватит замолчи"


def test_a_request_said_quietly_and_in_two_breaths_is_one_request(module, robot, monkeypatch):
    """Обычный голос приносит ухо, кусок за куском: «робот» ждёт продолжения, а болтовня до него в просьбу не попадает."""
    from rob_box_voice.core.far_calls import FarCalls
    from rob_box_voice.core.speech_chunks import SpeechChunks, _on_mark

    said = {len(AUDIO) * seconds: text for seconds, text in ((3, "а мы вчера"), (2, "робот"), (1, "который час"))}
    node = robot(lambda: pytest.fail("облаку обычный голос не отдаём"), Model(""))
    node._own_stt._decode = lambda pcm: (said[len(pcm)], [(letter, 0.05 * at) for at, letter in enumerate(said[len(pcm)])])
    node.wake_words, node._speech_chunks, node.publish_state, node.publish_result = ["робот"], SpeechChunks(), MagicMock(), MagicMock()
    admission = MagicMock(note=None, dropped=False)
    admission.echo.return_value = None
    node._echo = MagicMock()
    node._echo.admit.return_value, node._echo.quiet_s.return_value, node._echo.reply_open.return_value = admission, 1000.0, False
    monkeypatch.setattr(module, "is_metrics_enabled", lambda: False)
    monkeypatch.setattr(module, "_dialog_text", lambda node, text, admission: text)

    def send(piece, mark):
        if piece.pcm:
            node._speech_chunks.on_mark(mark)
            node._process_audio(SimpleNamespace(data=piece.pcm), module._SRC_RESPEAKER)
        else:
            _on_mark(node, mark)

    calls = node._far_calls = FarCalls(node._own_stt, lambda: node.wake_words, lambda: False, send, MagicMock())
    for first, size in ((0.0, 3), (3.0, 2), (5.0, 1), (6.0, 0)):
        calls.on_speech(AUDIO * size, first)
        node._own_stt._pool.submit(lambda: None).result(10)
    (said_to_robot,) = node.publish_result.call_args_list
    assert said_to_robot.args == ("робот который час",) and said_to_robot.kwargs["provider"] == "gigaam"
