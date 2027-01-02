"""Химера — голос каталога, который зовут как любой другой (#5492, слово Шифу 11.12).

«Химера также переключается как и другие голоса … я могу сказать говори химерой детским … или химера — тогда
включится химера мужской». Здесь — сторона ``tts_node``: цепочка провайдеров, владелец голоса, конвейер синтеза и
реестр имён хода. Грамматику Tier-1 держит ядро (``rob_box_dialog``, тест ``test_issue_5492_voice_elsewhere``).
"""

from __future__ import annotations

import json
import sys
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

_PACKAGE_ROOT = Path(__file__).resolve().parents[3]  # rob_box_voice/
sys.path.insert(0, str(_PACKAGE_ROOT))

from test.unit.tts.conftest import _install_all_mocks  # noqa: E402

_install_all_mocks()

import numpy as np  # noqa: E402
import pytest  # noqa: E402

from rob_box_dialog_host import tts_voice_registry as registry  # noqa: E402
from rob_box_voice.core import turn_context  # noqa: E402
from rob_box_voice.core.tts_stream import PcmStream  # noqa: E402
from rob_box_voice.core.voice_owner import PROVIDERS, VoiceOwner, engine_refusal, read_state  # noqa: E402
from rob_box_voice.tts_node import (TTSNode, _LIVE_VOICE_PARAMS, _synthesize_chimera,  # noqa: E402
                                    _without_fallback_guests, chain_for_line, chain_for_requested)
from rob_box_voice.tts_providers import SileroTTSProvider  # noqa: E402
from rob_box_voice.tts_providers.chimera import ChimeraError  # noqa: E402

DEFAULT = ["minimax", "yandex", "silero"]
WITH_CHIMERA = ["chimera", "minimax", "yandex", "silero"]


# ── цепочка: Химера звучит только по просьбе ──────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize("current, provider, expected", [
    (DEFAULT, "chimera", WITH_CHIMERA),                          # выбрали Химеру: она первой, запасные за ней
    (["silero"], "chimera", WITH_CHIMERA),
    (WITH_CHIMERA, "minimax", DEFAULT),                          # выбрали другой голос: Химера из цепочки уходит
    (WITH_CHIMERA, "yandex", ["yandex", "minimax", "silero"]),
    (WITH_CHIMERA, "silero", ["silero"]),
    (WITH_CHIMERA, "chimera", WITH_CHIMERA),
])
def test_chain_for_requested_with_chimera(current, provider, expected):
    assert chain_for_requested(provider, current) == expected


@pytest.mark.parametrize("chain, expected", [
    (["minimax", "chimera", "yandex", "silero"], DEFAULT),       # запасной Химера не бывает
    (["minimax", "yandex", "silero", "chimera"], DEFAULT),
    (["chimera"], ["chimera", "silero"]),                        # Silero — последний рубеж и за Химерой
    (["chimera", "chimera", "minimax"], ["chimera", "minimax", "silero"]),
])
def test_normalized_chain_keeps_chimera_only_in_front(chain, expected):
    assert TTSNode._normalize_provider_chain(chain) == expected
    assert _without_fallback_guests(chain)[0] == chain[0]


def test_default_chain_and_startup_provider_do_not_know_chimera():
    """Сама собой Химера не включается: ни в цепочке по умолчанию, ни в цепочке от параметра ``provider``."""
    assert "chimera" not in TTSNode._default_provider_chain()
    for provider in ("minimax", "yandex", "silero"):
        assert "chimera" not in TTSNode._chain_from_provider(provider)


class _ChainNode:
    """Та часть ``TTSNode``, что решает цепочку и голос: настоящие ``_on_set_provider`` и ``_effective_provider``."""

    _on_set_provider = TTSNode._on_set_provider
    _effective_provider = TTSNode._effective_provider
    _normalize_provider_chain = staticmethod(TTSNode._normalize_provider_chain)
    _param_for_set_voice_provider = staticmethod(TTSNode._param_for_set_voice_provider)

    def __init__(self, chain, refusal=""):
        self.provider_chain = list(chain)
        self._provider_dead_until = {}
        self.published = []
        self.voices = {}
        self.warmed = []
        self._chimera_tts = SimpleNamespace(refusal=lambda: refusal, chosen=lambda: self.warmed.append("chimera"))

    def get_logger(self):
        return SimpleNamespace(info=lambda *a, **k: None, warning=lambda *a, **k: None)

    def _provider_is_dead(self, name):
        return False

    def _publish_provider_state(self, reason, provider=None, voice=None):
        self.published.append((reason, provider, voice))

    def _apply_set_voice(self, param, display, provider, voice, source):
        self.voices[param] = voice


def _owner(tmp_path, node):
    events = []
    return VoiceOwner(node, str(tmp_path / "tts_voice_state.json"), lambda *a: events.append(a)), events


def _request(owner, **payload):
    owner.on_request(SimpleNamespace(data=json.dumps(payload, ensure_ascii=False)))


# ── владелец голоса ────────────────────────────────────────────────────────────────────────────────────────────────


def test_chimera_is_a_provider_of_the_catalog_with_its_own_live_parameter():
    assert "chimera" in PROVIDERS and set(PROVIDERS) == set(registry.PROVIDER_VOICES)
    assert _LIVE_VOICE_PARAMS["chimera_voice"] == ("Химера", "chimera")
    assert TTSNode._param_for_set_voice_provider("chimera") == ("chimera_voice", "Химера")
    assert TTSNode._resolve_set_voice_provider({}, "chimera_child") == "chimera"


def test_tier1_request_with_provider_puts_chimera_on_air(tmp_path):
    """«говори химерой детским» → ``set_voice{voice: chimera_child, provider: chimera}`` → событие и цепочка согласны."""
    node = _ChainNode(DEFAULT)
    owner, events = _owner(tmp_path, node)
    _request(owner, request_id="r1", voice="chimera_child", provider="chimera")
    assert events == [("r1", "chimera_child", "chimera_child", "chimera", "")]
    assert node.provider_chain == WITH_CHIMERA and node._effective_provider() == "chimera"
    assert node.voices == {"chimera_voice": "chimera_child"}
    assert read_state(str(tmp_path / "tts_voice_state.json")) == {
        "provider": "chimera", "requested": "chimera_child", "applied": "chimera_child"}  # переживёт рестарт


@pytest.mark.parametrize("asked, applied", [
    ("Химера", "chimera_male"), ("Химера детская", "chimera_child"), ("Химера детский", "chimera_child"),
    ("Химера женская", "chimera_female"), ("chimera_female", "chimera_female"),
])
def test_voice_named_without_provider_is_found_in_the_catalog(tmp_path, asked, applied):
    """Модель назвала голос без провайдера: владелец находит его в каталоге, а не отвечает «голос недоступен»."""
    node = _ChainNode(DEFAULT)
    owner, events = _owner(tmp_path, node)
    _request(owner, request_id="r2", voice=asked)
    assert events == [("r2", asked, applied, "chimera", "")]
    assert node._effective_provider() == "chimera"


def test_another_voice_takes_chimera_off_the_chain(tmp_path):
    """«говори голосом надёжного мужика» из Химеры: голос MiniMax находится по имени, Химера из цепочки уходит."""
    node = _ChainNode(WITH_CHIMERA)
    owner, events = _owner(tmp_path, node)
    _request(owner, request_id="r3", voice="Надёжный мужчина")
    assert events == [("r3", "Надёжный мужчина", "Russian_ReliableMan", "minimax", "")]
    assert node.provider_chain == DEFAULT


def test_default_voice_request_returns_the_robot_to_its_usual_chain(tmp_path):
    node = _ChainNode(WITH_CHIMERA)
    owner, events = _owner(tmp_path, node)
    provider, voice = registry.robot_default_voice()
    _request(owner, request_id="r4", voice=voice, provider=provider)
    assert events[0][2:] == (voice, provider, "") and node.provider_chain == DEFAULT


def test_a_generic_word_does_not_switch_the_robot_to_chimera(tmp_path):
    """«male» — слово о поле, а не имя голоса: по нему каталог чужого провайдера не ищется."""
    node = _ChainNode(DEFAULT)
    owner, events = _owner(tmp_path, node)
    _request(owner, request_id="r5", voice="male")
    assert events == [("r5", "male", "male-qn-qingse", "minimax", "voice_unavailable")]
    assert node.provider_chain == DEFAULT


@pytest.mark.parametrize("refusal", ["missing_binary", "sha_mismatch", "missing_data"])
def test_engine_that_cannot_sound_is_refused_and_nothing_changes(tmp_path, refusal):
    node = _ChainNode(DEFAULT, refusal=refusal)
    owner, events = _owner(tmp_path, node)
    _request(owner, request_id="r6", voice="chimera_male", provider="chimera")
    assert events == [("r6", "chimera_male", "", "chimera", f"engine_unavailable:{refusal}")]
    assert node.provider_chain == DEFAULT and node.voices == {}
    assert not (tmp_path / "tts_voice_state.json").exists()


def test_restore_does_not_bring_back_an_engine_that_is_gone(tmp_path):
    working = _ChainNode(DEFAULT)
    owner, _ = _owner(tmp_path, working)
    _request(owner, request_id="r7", voice="chimera_female", provider="chimera")

    restored = _ChainNode(DEFAULT)
    _owner(tmp_path, restored)[0].restore()
    assert restored.provider_chain == WITH_CHIMERA and restored.voices == {"chimera_voice": "chimera_female"}

    broken = _ChainNode(DEFAULT, refusal="missing_binary")
    _owner(tmp_path, broken)[0].restore()
    assert broken.provider_chain == DEFAULT and broken.voices == {}


def test_choosing_chimera_tells_its_adapter_and_other_voices_do_not(tmp_path):
    """Выбран голос Химеры - адаптер узнаёт об этом (и просит прогреть расстановщик ударений); выбран другой - нет."""
    node = _ChainNode(DEFAULT)
    owner, _ = _owner(tmp_path, node)
    _request(owner, request_id="r8", voice="Russian_ReliableMan", provider="minimax")
    assert node.warmed == []
    _request(owner, request_id="r9", voice="chimera_child", provider="chimera")
    assert node.warmed == ["chimera"]

    restored = _ChainNode(DEFAULT)  # рестарт при звучащей Химере: прогрев просят снова
    _owner(tmp_path, restored)[0].restore()
    assert restored.warmed == ["chimera"]

    refused = _ChainNode(DEFAULT, refusal="missing_binary")  # движка нет: голос не выбран, греть нечего
    refused_owner, _ = _owner(tmp_path / "refused", refused)
    _request(refused_owner, request_id="r10", voice="chimera_male", provider="chimera")
    assert refused.warmed == []


def test_engine_refusal_asks_only_adapters_that_can_refuse():
    assert engine_refusal(SimpleNamespace(_chimera_tts=SimpleNamespace(refusal=lambda: "sha_mismatch")), "chimera") \
        == "sha_mismatch"
    assert engine_refusal(SimpleNamespace(_yandex_tts=object()), "yandex") == ""
    assert engine_refusal(SimpleNamespace(), "minimax") == ""


# ── конвейер синтеза ───────────────────────────────────────────────────────────────────────────────────────────────


class _Chimera:
    sample_rate = 48000
    piece_timeout_s = 3.0

    def __init__(self, error=None, sentences=(0.3, 0.15)):
        self.error = error
        self.sentences = sentences  # длительности кусков (с), которые отдаёт синтез по мере счёта
        self.asked = []
        self.streamed = []
        self.verses = []

    def prepare(self, text, beat_s=0.0):
        return f"<{text}>"

    def verse_np(self, text, bar_s, *, voice=None):
        self.verses.append((text, bar_s, voice))
        if self.error is not None:
            raise self.error
        return np.zeros(480, dtype=np.float32)

    def synthesize_np(self, text, *, voice=None):
        self.asked.append((text, voice))
        if self.error is not None:
            raise self.error
        return np.zeros(480, dtype=np.float32)

    def pieces(self, text, *, voice=None):
        self.streamed.append((text, voice))
        if self.error is not None:
            raise self.error
        for seconds in self.sentences:
            yield np.full(int(seconds * self.sample_rate), 0.5, dtype=np.float32)


def _synth_node(chain, chimera):
    node = TTSNode.__new__(TTSNode)
    node.provider_chain = chain
    node.cloud_tts_budget_s = 8.0
    node._provider_is_dead = lambda name: False
    node._ros_log = MagicMock()
    node.get_logger = lambda: node._ros_log
    node._sap_reset_provider_fail_streak = MagicMock()
    node._mark_provider_dead = MagicMock()
    node.minimax_voice, node.minimax_model, node.minimax_streaming = "Russian_ReliableMan", "speech-02-hd", False
    node.chimera_voice = "chimera_male"
    node._chimera_tts = chimera
    node.minimax_calls = []

    def minimax_http(text, *, voice=None, language=None, budget_deadline=None):
        node.minimax_calls.append(text)
        return {"audio_np": np.ones(160, dtype=np.float32), "sample_rate": 16000}

    node._synthesize_minimax = minimax_http
    node.audio_output_sample_rate = 16000
    node.published = []
    node._prepare_audio_for_topic = lambda audio, sample_rate: audio[:: sample_rate // 16000]
    node._publish_audio = lambda audio: node.published.append(len(audio))
    return node


def _ctx():
    return {"audio_np": None, "sample_rate": 16000, "used_provider": None, "used_voice": None, "result": {}}


def _speaker_ctx():
    """Реплика в динамик без «бурундука»: её можно играть по мере синтеза (``tts_stream.allowed``)."""
    return {**_ctx(), "stream_ok": True}


def _wait_done(stream, timeout_s=3.0):
    deadline = time.monotonic() + timeout_s
    while not stream.done:
        assert time.monotonic() < deadline, "синтез кусками не закончился"
        time.sleep(0.005)


def test_chain_with_chimera_in_front_synthesizes_by_chimera_and_does_not_call_the_cloud():
    chimera = _Chimera()
    node = _synth_node(WITH_CHIMERA, chimera)
    ctx = _ctx()
    node._sap_run_provider_chain(None, None, "Привет, я робот.", "speaker", ctx)
    assert (ctx["used_provider"], ctx["used_voice"], ctx["sample_rate"]) == ("chimera", "chimera_male", 48000)
    assert chimera.asked == [("<Привет, я робот.>", "chimera_male")]  # текст готовит адаптер (``prepare``)
    assert node.minimax_calls == []
    node._mark_provider_dead.assert_not_called()


def test_to_the_speaker_chimera_sounds_piece_by_piece_and_the_topic_gets_each_once():
    """12.12.2026: реплика целиком начинала звучать через 2-8 с. В динамик она идёт кусками, по мере счёта."""
    chimera = _Chimera()
    node = _synth_node(WITH_CHIMERA, chimera)
    ctx = _speaker_ctx()
    node._sap_run_provider_chain(None, None, "Привет. Я робот.", "speaker", ctx)

    stream = ctx["audio_np"]
    assert isinstance(stream, PcmStream) and ctx["result"]["already_published"]
    assert (ctx["used_provider"], ctx["used_voice"], ctx["sample_rate"]) == ("chimera", "chimera_male", 16000)
    assert chimera.streamed == [("<Привет. Я робот.>", "chimera_male")] and chimera.asked == []
    assert node.minimax_calls == []
    node._mark_provider_dead.assert_not_called()

    _wait_done(stream)
    first, second = int(0.3 * 16000), int(0.15 * 16000)
    assert stream.error is None and len(stream) == first + second
    assert node.published == [first, second]
    node._sap_publish_for_sink(stream, 16000, "speaker", "chimera", ctx["result"], None, "chimera_male")
    assert node.published == [first, second]  # целый буфер вторым разом в топик не идёт


def test_what_is_played_whole_is_still_one_render():
    """Пред-синтез выступления, шлем и «бурундук» потоком не играются: им нужна реплика целиком."""
    chimera = _Chimera()
    node = _synth_node(WITH_CHIMERA, chimera)
    ctx = {**_ctx(), "stream_ok": False}
    node._sap_run_provider_chain(None, None, "Привет. Я робот.", "headset", ctx)
    assert isinstance(ctx["audio_np"], np.ndarray) and ctx["sample_rate"] == 48000 and ctx["result"] == {}
    assert chimera.asked == [("<Привет. Я робот.>", "chimera_male")] and chimera.streamed == []


@pytest.mark.parametrize("reason, dead", [("engine_failed", True), ("nothing_to_say", False)])
def test_refusal_before_the_first_piece_of_a_stream_goes_down_the_chain_as_before(reason, dead):
    node = _synth_node(WITH_CHIMERA, _Chimera(ChimeraError(reason)))
    ctx = _speaker_ctx()
    node._sap_run_provider_chain(None, None, "Привет, я робот.", "speaker", ctx)
    assert ctx["used_provider"] == "minimax" and node.minimax_calls == ["Привет, я робот."]
    assert ctx["result"].get("already_published") is None
    assert node._mark_provider_dead.called is dead


def test_a_line_voice_of_the_catalog_reaches_the_engine_and_a_foreign_one_falls_to_the_chosen():
    chimera = _Chimera()
    node = _synth_node(WITH_CHIMERA, chimera)
    node.chimera_voice = "chimera_female"
    _synthesize_chimera(node, "chimera_child", None, "реплика роли", _ctx())
    _synthesize_chimera(node, "Russian_ReliableMan", None, "чужой голос", _ctx())
    _synthesize_chimera(node, None, None, "без голоса", _ctx())
    assert [voice for _, voice in chimera.asked] == ["chimera_child", "chimera_male", "chimera_female"]


def test_a_line_asked_in_the_chimera_voice_is_hers_whoever_is_on_air():
    """#5542, «зачитай рэп химерой»: робот говорит MiniMax, куплеты приходят с голосом Химеры и тактом подложки."""
    chimera = _Chimera()
    node = _synth_node(DEFAULT, chimera)
    ctx = {**_ctx(), "beat_s": 2.0}
    node._sap_run_provider_chain("chimera_child", None, "Раз.\nДва.", "speaker", ctx)
    assert (ctx["used_provider"], ctx["used_voice"]) == ("chimera", "chimera_child")
    assert chimera.verses == [("<Раз.\nДва.>", 2.0, "chimera_child")] and node.minimax_calls == []
    assert ctx["result"] == {"downbeat_s": 0.0}  # куплет спет по нотам от начала такта (A19)
    node._sap_run_provider_chain(None, None, "Дальше своим голосом.", "speaker", _ctx())
    assert node.minimax_calls == ["Дальше своим голосом."] and node.provider_chain == DEFAULT
    assert chain_for_line("Russian_ReliableMan", DEFAULT) == chain_for_line(None, DEFAULT) == DEFAULT


def test_a_rap_line_chimera_cannot_read_goes_to_the_usual_voice():
    node = _synth_node(DEFAULT, _Chimera(ChimeraError("missing_binary")))
    ctx = {**_ctx(), "beat_s": 2.0}
    node._sap_run_provider_chain("chimera_male", None, "Раз.\nДва.", "speaker", ctx)
    assert ctx["used_provider"] == "minimax" and len(node.minimax_calls) == 1


def test_engine_failure_marks_chimera_dead_and_the_next_provider_reads_the_line():
    node = _synth_node(WITH_CHIMERA, _Chimera(ChimeraError("engine_failed", "render код 1")))
    ctx = _ctx()
    node._sap_run_provider_chain(None, None, "Привет, я робот.", "speaker", ctx)
    assert ctx["used_provider"] == "minimax" and node.minimax_calls == ["Привет, я робот."]
    (name, error), _ = node._mark_provider_dead.call_args
    assert name == "chimera" and error.reason == "engine_failed"


def test_a_line_without_a_syllable_is_read_by_the_next_provider_and_chimera_stays_alive():
    node = _synth_node(WITH_CHIMERA, _Chimera(ChimeraError("nothing_to_say")))
    ctx = _ctx()
    node._sap_run_provider_chain(None, None, "?!", "speaker", ctx)
    assert ctx["used_provider"] == "minimax"
    node._mark_provider_dead.assert_not_called()


def test_without_chimera_in_the_chain_the_engine_is_never_asked():
    chimera = _Chimera()
    node = _synth_node(DEFAULT, chimera)
    ctx = _ctx()
    node._sap_run_provider_chain(None, None, "Привет.", "speaker", ctx)
    assert ctx["used_provider"] == "minimax" and chimera.asked == []


# ── реестр имён хода и ударения ──────────────────────────────────────────────────────────────────────────────────


def test_turn_voices_are_own_voices_then_references_to_the_rest():
    node = SimpleNamespace(_actual_tts_provider="minimax", _actual_tts_voice="male-qn-qingse")
    voices = turn_context.tts_voices(node)
    own = registry.named_voices_for("minimax")
    assert voices[:len(own)] == own
    refs = [entry[0] for entry in voices[len(own):]]
    assert "chimera:chimera_child" in refs and "yandex:alena" in refs
    assert all(registry.VOICE_REF_SEP in ref for ref in refs)
    assert not any(ref.startswith("minimax:") for ref in refs)


class _Accentor:
    """Расстановщик пакета v5 (``SileroStress.__call__``): текст и флаги; по умолчанию правит и омографы «ё»."""

    def __init__(self):
        self.flags = []

    def __call__(self, text, put_stress=True, put_stress_homo=True, put_yo=True, put_yo_homo=True,
                 stress_single_vowel=True):
        self.flags.append({"put_stress_homo": put_stress_homo, "put_yo": put_yo, "put_yo_homo": put_yo_homo})
        text = text.replace("привет", "прив+ет")
        return text.replace("все", "вс+ё") if put_yo_homo else text.replace("все", "вс+е")


def test_silero_accent_answers_only_while_the_model_is_loaded():
    silero = SileroTTSProvider(logger=MagicMock())
    assert silero.accent("привет, робот") == "привет, робот"  # сам вызов модель не грузит
    silero.model = SimpleNamespace(packages=[SimpleNamespace(accentor=_Accentor())])
    assert silero.accent("привет, робот") == "прив+ет, робот"


def test_silero_accent_does_not_turn_vse_into_vsyo():
    """«все узлы на месте» расстановщик читал «всё узлы» (приветствие после старта, 12.12.2026): омографы «ё» он
    не трогает, слово остаётся таким, каким его написали. Ударения омографов и «ё» в остальных словах — как были."""
    accentor = _Accentor()
    silero = SileroTTSProvider(logger=MagicMock())
    silero.model = SimpleNamespace(packages=[SimpleNamespace(accentor=accentor)])
    assert silero.accent("все узлы на месте") == "вс+е узлы на месте"
    assert accentor.flags == [{"put_stress_homo": True, "put_yo": True, "put_yo_homo": False}]


def test_silero_accent_failure_leaves_the_text():
    def broken(_text, **_flags):
        raise RuntimeError("jit")

    silero = SileroTTSProvider(logger=MagicMock())
    silero.model = SimpleNamespace(packages=[SimpleNamespace(accentor=broken)])
    assert silero.accent("привет") == "привет"
