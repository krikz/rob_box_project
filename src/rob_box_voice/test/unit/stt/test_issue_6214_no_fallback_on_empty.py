"""Пустой ответ STT-провайдера — не отказ: фолбек на нём не зовут (#6214).

Сутки робота 17–18.12.2026: 185 фраз с ``yandex:empty``. Дальше MiniMax «распознал» 38 из них — и все 38 мусор
(``You.`` 20 раз, ``Thank you.``, эхо реплик робота, английская речь ролика рядом); остальное — снова пусто у MiniMax и
у Vosk. Квота MiniMax (429), секунды фразы и мусор в бэклоге диалога — впустую. Теперь микрофон диалога на ``empty``
цепочку останавливает (параметр ``stt_fallback_on_empty`` stt_node, по умолчанию выключен); таймаут, ошибка и квота
идут фолбеку, как прежде; грип шлема и прямой вызов ``select_recognition`` по умолчанию — прежнее поведение.

Без rclpy, сети и vosk: провайдеры — заглушки. Нода (параметр по умолчанию, микрофон диалога) — в
``test_stt_node_fallback::TestRecognizeWithFallback``.
"""

from __future__ import annotations

from pathlib import Path

import yaml

from rob_box_voice.stt_fallback import ProviderPolicy, select_recognition

AUDIO = b"\x00\x00" * 8000  # 1 секунда тишины 16 кГц
REPO_ROOT = Path(__file__).resolve().parents[5]
POLICIES = {
    "yandex": ProviderPolicy(timeout_s=5.0, max_retries=0),
    "minimax": ProviderPolicy(timeout_s=5.0, max_retries=0),
    "vosk": ProviderPolicy(timeout_s=10.0, max_retries=0),
}


class _StubProvider:
    """Провайдер с заранее заданным ответом; исключение — отказ."""

    def __init__(self, name, result):
        self.name = name
        self.result = result
        self.calls = 0

    def recognize(self, audio_bytes):
        self.calls += 1
        if isinstance(self.result, BaseException):
            raise self.result
        return self.result


def _chain(yandex_result):
    return (_StubProvider("yandex", yandex_result), _StubProvider("minimax", "You."),
            _StubProvider("vosk", "а а"))


def _recognize(providers, fallback_on_empty):
    return select_recognition(list(providers), AUDIO, retry_backoff_s=0.0, policies=POLICIES,
                              fallback_on_empty=fallback_on_empty)


def test_empty_answer_stops_the_chain_when_the_fallback_on_empty_is_off():
    yandex, minimax, vosk = _chain(None)
    text, attempts = _recognize((yandex, minimax, vosk), fallback_on_empty=False)
    assert text is None, "пусто - rejected(empty): молчим, без «You.» в бэклог"
    assert [(a.provider, a.reason) for a in attempts] == [("yandex", "empty")]
    assert minimax.calls == 0 and vosk.calls == 0


def test_a_failure_still_goes_to_the_fallback():
    yandex, minimax, vosk = _chain(ConnectionError("UNAVAILABLE"))
    minimax.result = "робот, который час"
    text, attempts = _recognize((yandex, minimax, vosk), fallback_on_empty=False)
    assert text == "робот, который час"
    assert [a.provider for a in attempts] == ["yandex", "minimax"]


def test_an_empty_fallback_after_a_failure_stops_too():
    yandex, minimax, vosk = _chain(ConnectionError("UNAVAILABLE"))
    minimax.result = None
    text, attempts = _recognize((yandex, minimax, vosk), fallback_on_empty=False)
    assert text is None and vosk.calls == 0
    assert [(a.provider, a.reason) for a in attempts] == [("yandex", "error"), ("minimax", "empty")]


def test_the_old_behaviour_by_default_of_the_function():
    yandex, minimax, vosk = _chain(None)
    text, attempts = select_recognition([yandex, minimax, vosk], AUDIO, retry_backoff_s=0.0, policies=POLICIES)
    assert minimax.calls == 1 and [a.provider for a in attempts][:2] == ["yandex", "minimax"]


def test_both_configs_switch_the_fallback_on_empty_off_explicitly():
    for path in (REPO_ROOT / "src/rob_box_voice/config/stt_node.yaml",
                 REPO_ROOT / "docker/sound/config/voice_assistant/stt_node.yaml"):
        params = yaml.safe_load(path.read_text(encoding="utf-8"))["stt_node"]["ros__parameters"]
        assert params["stt_fallback_on_empty"] is False, path
