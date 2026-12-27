"""Готовые реплики: сказанное однажды робот повторяет с диска - сразу, без сети и своим голосом.

Журнал робота, 18-27.12.2026: 543 реплики из 1268 (43 %) слово в слово повторяют прежние, а в минуты, когда висел
туннель роутера (#7011), их вместо голоса робота говорил Yandex.
"""

from __future__ import annotations

import dataclasses
import os
import wave
from unittest.mock import MagicMock

import numpy as np
import pytest
from rob_box_llm import TTSFormat, TTSSettings

from test.unit.tts.test_provider_chain import _bind_dead_cache, _playback_node, _stream_node

from rob_box_voice.core import phrase_store, tts_stream
from rob_box_voice.core.phrase_store import MAX_CHARS, PhraseStore, fingerprint
from rob_box_voice.tts_node import TTSNode
from rob_box_voice.tts_providers import YandexTTSProvider

PHRASE = "Включаю музыку."
RATE = 16000


def _speech(seconds: float = 0.5) -> np.ndarray:
    return (0.3 * np.sin(np.arange(int(seconds * RATE)) / 20.0)).astype(np.float32)


# -- отпечаток --------------------------------------------------------------------------------------------------------

SETTINGS = TTSSettings(model="speech-02-hd", voice="male-qn-qingse", language="Russian", speed=1.0, sample_rate=16000)


@pytest.mark.parametrize("changed", [
    {"voice": "female-shaonv"}, {"speed": 1.2}, {"pitch": 2}, {"volume": 2.0}, {"model": "speech-2.6-turbo"},
    {"language": "English"}, {"emotion": "happy"}, {"pronunciation_dict": {"tone": ["робот/robot"]}},
], ids=lambda changed: next(iter(changed)))
def test_what_changes_the_sound_makes_another_phrase(changed):
    assert fingerprint(PHRASE, dataclasses.replace(SETTINGS, **changed)) != fingerprint(PHRASE, SETTINGS)


def test_another_text_is_another_phrase_and_packing_is_not():
    whole = dataclasses.replace(SETTINGS, sample_rate=32000, format=TTSFormat.WAV)
    assert fingerprint(PHRASE, whole) == fingerprint(PHRASE, SETTINGS), "поток и HTTP - один и тот же голос"
    assert fingerprint("Включаю музыку!", SETTINGS) != fingerprint(PHRASE, SETTINGS)


# -- папка ------------------------------------------------------------------------------------------------------------


def test_stored_phrase_is_read_back_as_it_sounded(tmp_path):
    store, audio = PhraseStore(tmp_path / "tts"), _speech()
    store.write("a", audio, RATE)
    ready, rate = store.read("a")
    assert rate == RATE and ready.dtype == np.float32
    np.testing.assert_allclose(ready, audio, atol=1 / 32768)
    assert [path.name for path in (tmp_path / "tts").iterdir()] == ["a.wav"], "черновик не остаётся"


def test_loud_phrase_does_not_wrap_around(tmp_path):
    store = PhraseStore(tmp_path)
    store.write("a", np.array([1.2, 1.0, -1.0, -1.2], dtype=np.float32), RATE)
    ready, _rate = store.read("a")
    assert ready[:2].min() > 0.99 and ready[2:].max() < -0.99, "перегруз обрезается, а не меняет знак"


def test_unknown_phrase_is_none(tmp_path):
    assert PhraseStore(tmp_path / "нет").read("a") is None


@pytest.mark.parametrize("damage", [
    lambda whole: whole[: len(whole) // 2], lambda whole: b"", lambda whole: b"not a sound at all",
], ids=["half", "empty", "garbage"])
def test_damaged_file_is_removed_as_if_never_stored(tmp_path, damage):
    """Плату обесточили посреди записи: половину фразы робот не говорит, а в следующий раз файл пишется заново."""
    store, file = PhraseStore(tmp_path), tmp_path / "a.wav"
    store.write("a", _speech(), RATE)
    file.write_bytes(damage(file.read_bytes()))
    assert store.read("a") is None
    assert not file.exists()


def test_the_longest_unsaid_phrase_goes_first(tmp_path):
    store = PhraseStore(tmp_path, max_phrases=2)
    for age, key in enumerate(("old", "new")):
        store.write(key, _speech(), RATE)
        os.utime(tmp_path / f"{key}.wav", (1000 + age, 1000 + age))
    store.read("old")  # прозвучала снова - теперь она свежее "new"
    store.write("third", _speech(), RATE)
    assert sorted(path.stem for path in tmp_path.glob("*.wav")) == ["old", "third"]


def test_folder_comes_from_the_environment(tmp_path, monkeypatch):
    monkeypatch.delenv("TTS_CACHE_DIR", raising=False)
    assert phrase_store.open_store() is None
    monkeypatch.setenv("TTS_CACHE_DIR", str(tmp_path))
    phrase_store.open_store().write("a", _speech(), RATE)
    assert (tmp_path / "a.wav").exists()


# -- реплика узла -----------------------------------------------------------------------------------------------------


def _talking_node(monkeypatch, folder, outcome="done"):
    """Узел с потоком MiniMax, живым Yandex, кэшем «мёртвых» и папкой готовых реплик."""
    node, opened = _stream_node(monkeypatch, outcome)
    _bind_dead_cache(node)
    node.get_logger = lambda: node.logger
    node._minimax_settings = TTSNode._minimax_settings.__get__(node, type(node))
    node._yandex_tts = YandexTTSProvider("fake-key", object(), logger=MagicMock())
    node._yandex_tts.synthesize_np = MagicMock(return_value=np.zeros(2205, dtype=np.float32))
    node._phrase_store = PhraseStore(folder)
    return node, opened


def _say(node, text=PHRASE, **how):
    TTSNode._synthesize_and_play(node, text, None, "sid", **how)


def _warnings(node) -> str:
    return " ".join(str(call.args[0]) for call in node.logger.warning.call_args_list)


def test_said_once_sounds_from_disk_next_time(monkeypatch, tmp_path):
    node, opened = _talking_node(monkeypatch, tmp_path)
    _say(node)
    opened.assert_called_once()
    node._publish_audio.assert_not_called()  # поток отдал свои куски в топик сам

    _say(node)
    opened.assert_called_once()  # второй раз MiniMax не спрашивали
    played = node.playback_manager.play_audio.call_args.kwargs
    assert played["sample_rate"] == RATE and len(played["audio_data"]) == 8000
    node._publish_audio.assert_called_once()  # звук робота в топике есть и у готовой реплики
    assert node._publish_tts_finished.call_args.kwargs["success"] is True
    assert any("💾 Готовая реплика, 0.5 с" in str(call.args[0]) for call in node.logger.info.call_args_list)


def test_known_phrase_keeps_the_robot_voice_while_minimax_rests(monkeypatch, tmp_path):
    node, opened = _talking_node(monkeypatch, tmp_path)
    _say(node)
    node._mark_provider_dead("minimax", RuntimeError("туннель висит"))

    _say(node)
    node._yandex_tts.synthesize_np.assert_not_called()
    node.playback_manager.play_audio.assert_called_once()
    _say(node, "А этого робот ещё не говорил.")
    node._yandex_tts.synthesize_np.assert_called_once()
    opened.assert_called_once()


def test_reply_synthesized_whole_is_kept_at_its_own_rate(monkeypatch, tmp_path):
    """Поток выключен (бурундук, параметр): HTTP отдаёт 32 кГц - так реплика и лежит."""
    node, _opened = _talking_node(monkeypatch, tmp_path)
    node.minimax_streaming = False
    _say(node)
    with wave.open(str(next(tmp_path.glob("*.wav")))) as phrase:
        assert (phrase.getframerate(), phrase.getnchannels(), phrase.getsampwidth()) == (32000, 1, 2)
    _say(node)
    node._synthesize_minimax.assert_called_once()


def test_another_voice_is_synthesized_anew(monkeypatch, tmp_path):
    node, opened = _talking_node(monkeypatch, tmp_path)
    _say(node)
    _say(node, voice="female-shaonv")
    assert opened.call_count == 2


@pytest.mark.parametrize("outcome", [tts_stream.BROKEN, "stopped", "failed"])
def test_phrase_cut_short_is_not_kept(monkeypatch, tmp_path, outcome):
    """Оборвалась, перебили, динамик занят: половина фразы не должна звучать каждый следующий раз."""
    node, _opened = _talking_node(monkeypatch, tmp_path, outcome)
    monkeypatch.setattr("rob_box_voice.core.tts_cut.say", lambda *_args: True)
    _say(node)
    assert list(tmp_path.iterdir()) == []


def test_unfinished_stream_is_not_kept(tmp_path):
    node, stream = MagicMock(), tts_stream.PcmStream(RATE)
    stream.put(_speech())
    node._phrase_store = PhraseStore(tmp_path)
    phrase_store.keep(node, {"phrase": "a", "audio_np": stream, "sample_rate": RATE, "used_provider": "minimax"})
    assert list(tmp_path.iterdir()) == []


def test_spare_voice_is_not_kept(monkeypatch, tmp_path):
    node, _opened = _talking_node(monkeypatch, tmp_path)
    monkeypatch.setattr(tts_stream, "open_for_playback", MagicMock(side_effect=RuntimeError("нет звука")))
    _say(node)
    node._yandex_tts.synthesize_np.assert_called_once()
    assert list(tmp_path.iterdir()) == []


@pytest.mark.parametrize("how", [
    {"text": "а" * (MAX_CHARS + 1)}, {"beat_s": 0.5}, {"sink": "headset"}, {"chain": ["yandex", "silero"]},
], ids=["long", "rap", "headset", "yandex-first"])
def test_what_is_never_taken_from_disk(tmp_path, how):
    node, ctx = _playback_node(), {"beat_s": how.get("beat_s", 0.0)}
    node._phrase_store = MagicMock()
    chain, sink = how.get("chain", ["minimax", "yandex", "silero"]), how.get("sink", "speaker")
    assert not phrase_store.take(node, chain, None, None, how.get("text", PHRASE), sink, ctx)
    node._phrase_store.read.assert_not_called()
    assert "phrase" not in ctx, "и на диск такая реплика не попадёт"


def test_node_without_a_folder_speaks_as_before(monkeypatch, tmp_path):
    node, opened = _talking_node(monkeypatch, tmp_path)
    node._phrase_store = None
    _say(node)
    opened.assert_called_once()
    assert node._publish_tts_finished.call_args.kwargs["success"] is True


@pytest.mark.parametrize("fault", ["read", "write"])
def test_store_failure_does_not_silence_the_robot(monkeypatch, tmp_path, fault):
    node, opened = _talking_node(monkeypatch, tmp_path)
    monkeypatch.setattr(node._phrase_store, fault, MagicMock(side_effect=PermissionError("папка чужая")))
    _say(node)
    opened.assert_called_once()
    assert node._publish_tts_finished.call_args.kwargs["success"] is True
    assert "Готовая реплика не" in _warnings(node) and "папка чужая" in _warnings(node)
