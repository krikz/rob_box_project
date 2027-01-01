"""Unit tests for TTS provider fallback chain (issue #1083).

Covers the kanban task ``t_424e8172``:

* ``minimax → yandex → silero`` priority chain (config-driven via
  ``provider_chain`` ROS parameter, derived from ``provider`` otherwise);
* failover on provider error — MiniMax 2056 quota goes to Yandex (NOT
  straight to Silero), Yandex gRPC failure goes to Silero;
* dead-provider cache with TTL (long for quota/auth, short for transient),
  so a dead MiniMax isn't hammered on every turn;
* ``_synthesize_and_play`` end-to-end chain walk with fake provider
  failures (acceptance: fake failure of each provider → correct next
  in chain).

Tests use the ``conftest.py`` rclpy/grpc/torch stubs so the module can be
imported without the heavy ROS2 stack; node stubs are bare classes with
just the attributes the hot path reads (same contract as
``test_minimax_integration._make_fake_node``).
"""
from __future__ import annotations

import sys
import threading
import time
from pathlib import Path
from unittest.mock import MagicMock

import numpy as np
import pytest

_PACKAGE_ROOT = Path(__file__).resolve().parents[3]  # rob_box_voice/
sys.path.insert(0, str(_PACKAGE_ROOT))

from test.unit.tts.conftest import FinalsSpy, _install_all_mocks  # noqa: E402

_install_all_mocks()

from rob_box_voice import tts_node  # noqa: E402
from rob_box_voice.tts_node import TTSNode  # noqa: E402
from rob_box_voice.tts_providers import SileroTTSProvider, YandexTTSProvider  # noqa: E402

# Real MiniMax error classes (imported by tts_node when rob_box_llm is
# available). Used to verify long-TTL classification for quota errors.
MiniMaxTTSAuthError = tts_node.MiniMaxTTSAuthError
MiniMaxTTSRateLimitError = tts_node.MiniMaxTTSRateLimitError


# ── Pure chain helpers (no node needed) ──────────────────────────────────────


def test_default_provider_chain_is_minimax_yandex_silero() -> None:
    assert TTSNode._default_provider_chain() == ["minimax", "yandex", "silero"]


def test_chain_from_provider_minimax() -> None:
    # The core fix for #1083: provider=minimax must fall back to Yandex
    # (not Silero) when MiniMax dies.
    assert TTSNode._chain_from_provider("minimax") == ["minimax", "yandex", "silero"]


def test_chain_from_provider_yandex_backcompat() -> None:
    # Back-compat: provider=yandex stays yandex → silero (no MiniMax).
    assert TTSNode._chain_from_provider("yandex") == ["yandex", "silero"]


def test_chain_from_provider_silero_only() -> None:
    assert TTSNode._chain_from_provider("silero") == ["silero"]


@pytest.mark.parametrize(
    "chain,expected",
    [
        (["minimax", "yandex", "silero"], ["minimax", "yandex", "silero"]),
        # Silero mid-chain is moved to the end (invariant: always last).
        (["silero", "minimax", "yandex"], ["minimax", "yandex", "silero"]),
        # Unknown providers are dropped.
        (["bogus", "minimax", "nope"], ["minimax", "silero"]),
        # Duplicates are removed.
        (["minimax", "minimax", "yandex"], ["minimax", "yandex", "silero"]),
        # Missing silero → appended at the end.
        (["yandex"], ["yandex", "silero"]),
        # Empty chain → default full chain.
        ([], ["minimax", "yandex", "silero"]),
        # Explicit silero-only is legit (provider=silero mode).
        (["silero"], ["silero"]),
    ],
)
def test_normalize_provider_chain(chain: list[str], expected: list[str]) -> None:
    assert TTSNode._normalize_provider_chain(chain) == expected


def test_effective_provider_chain_uses_attribute_first() -> None:
    node = _bare_node()
    node.provider_chain = ["yandex", "silero"]
    node.provider = "minimax"  # must be ignored — attribute wins
    assert TTSNode._effective_provider_chain(node) == ["yandex", "silero"]


def test_effective_provider_chain_falls_back_to_provider() -> None:
    node = _bare_node()
    node.provider = "yandex"
    assert TTSNode._effective_provider_chain(node) == ["yandex", "silero"]


# ── Dead-provider cache with TTL ─────────────────────────────────────────────


class _Bare:
    """Minimal node stub: attributes only, no methods (contract for stubs)."""


def _bare_node() -> _Bare:
    return _Bare()


def _bind_dead_cache(node: _Bare) -> _Bare:
    """Attach the real dead-cache methods to a bare stub."""
    node.provider_dead_ttl_s = 300.0
    node.provider_dead_ttl_transient_s = 30.0
    node._provider_dead_until = {}
    node._provider_dead_reason = {}
    node.get_logger = MagicMock()
    node._provider_is_dead = TTSNode._provider_is_dead.__get__(node, type(node))  # type: ignore[attr-defined]
    node._mark_provider_dead = TTSNode._mark_provider_dead.__get__(node, type(node))  # type: ignore[attr-defined]
    node._provider_dead_until_s = TTSNode._provider_dead_until_s.__get__(node, type(node))  # type: ignore[attr-defined]
    return node


def test_dead_cache_quota_error_uses_long_ttl() -> None:
    node = _bind_dead_cache(_bare_node())
    # 2056 Token Plan limit — реальный класс ошибки квоты (TTSAuthError).
    TTSNode._mark_provider_dead(
        node,
        "minimax",
        MiniMaxTTSAuthError(
            "MiniMax auth error, NO retry: 2056 Token Plan usage limit reached",
            provider="minimax",
        ),
    )
    # Long TTL (default 300 s) for a quota error.
    assert node._provider_dead_until["minimax"] > time.monotonic() + 250
    assert TTSNode._provider_is_dead(node, "minimax") is True


def test_dead_cache_asked_too_often_rests_for_half_a_minute() -> None:
    """2062 - лимит частоты той же подписки: ключ и деньги целы, свой голос вернётся через полминуты, а не через пять."""
    node = _bind_dead_cache(_bare_node())
    error = MiniMaxTTSRateLimitError("minimax API error 2062: Token Plan rate limit reached", provider="minimax")
    TTSNode._mark_provider_dead(node, "minimax", error)
    assert 25.0 < node._provider_dead_until["minimax"] - time.monotonic() <= 30.0


def test_dead_cache_expires_after_ttl() -> None:
    """A deadline in the past means the provider is live again.

    Was `ttl_s=0.01` plus `time.sleep(0.02)`. `time.monotonic()` ticks about
    every 15.6 ms on Windows, which is longer than both, so either assertion
    could land on the wrong side of the deadline — the test failed roughly
    one run in five with nothing to show for it. Expiry is a comparison, so
    move the deadline instead of waiting for it.
    """
    node = _bind_dead_cache(_bare_node())
    TTSNode._mark_provider_dead(node, "minimax", RuntimeError("boom"), ttl_s=60.0)
    assert TTSNode._provider_is_dead(node, "minimax") is True
    node._provider_dead_until["minimax"] = time.monotonic() - 1.0
    assert TTSNode._provider_is_dead(node, "minimax") is False


def test_dead_cache_skip_logs_remaining_seconds() -> None:
    node = _bind_dead_cache(_bare_node())
    TTSNode._mark_provider_dead(node, "minimax", RuntimeError("boom"), ttl_s=60.0)
    remaining = TTSNode._provider_dead_until_s(node, "minimax")
    assert 0.0 < remaining <= 60.0


# ── _synthesize_and_play chain walk (fake provider failures) ─────────────────


def _playback_node() -> _Bare:
    """Node stub with everything _synthesize_and_play touches after synth."""
    node = _bare_node()
    node.provider = "minimax"
    node.stop_requested = False
    node.minimax_streaming = False
    node.minimax_model = "speech-02-hd"
    node.minimax_voice = "male-qn-qingse"
    node._synthesize_minimax = MagicMock(
        return_value={"audio_np": np.zeros(800, dtype=np.float32), "sample_rate": 32000}
    )
    node.publish_state = MagicMock()
    node._publish_audio = MagicMock()
    # Shared logger: ``self.get_logger()`` must return the SAME mock every
    # call so tests can inspect warn/info/error via ``node.logger.*``.
    node.logger = MagicMock()
    node.get_logger = lambda: node.logger
    node.chipmunk_mode = False
    node.pitch_shift = 1.0
    node.volume_gain = 1.0
    node.device_index = None
    node.current_stream = None
    node.playback_manager = MagicMock()
    node.playback_manager.play_audio.return_value = True
    node.cleanup_playback_noise = MagicMock()
    node._speech = FinalsSpy()  # #4252 ч.2: финал реплики — у владельца речи
    node.audio_output_sample_rate = 16000
    node._prepare_audio_for_topic = TTSNode._prepare_audio_for_topic.__get__(node, type(node))  # type: ignore[attr-defined]

    # Silero fallback prerequisites: warm-load event already set, a fake
    # model, and a stub _synthesize_silero returning real float32 audio.
    node._silero_loaded = threading.Event()
    node._silero_loaded.set()
    node._silero_tts = SileroTTSProvider(logger=MagicMock())
    node._silero_tts.model = MagicMock(name="FakeSileroModel")
    node.silero_sample_rate = 48000
    node.silero_put_stress_homo = True
    node._silero_tts.synthesize_np = MagicMock(
        return_value=np.zeros(4800, dtype=np.float32)
    )
    return node


def _run_and_play(node) -> None:
    TTSNode._synthesize_and_play(
        node,
        "hello",
        None,
        None,
    )


def test_chain_minimax_alive_first_priority() -> None:
    """All three alive → MiniMax is used (first priority)."""
    node = _playback_node()
    node._yandex_tts = YandexTTSProvider("fake-key", object(), logger=MagicMock())
    node._yandex_tts.synthesize_np = MagicMock(return_value=np.zeros(2205, dtype=np.float32))
    node.minimax_streaming = False
    node._synthesize_minimax = MagicMock(
        return_value={"audio_np": np.zeros(800, dtype=np.float32), "sample_rate": 32000}
    )

    _run_and_play(node)

    node._synthesize_minimax.assert_called_once()
    node._yandex_tts.synthesize_np.assert_not_called()
    node._silero_tts.synthesize_np.assert_not_called()
    node._publish_audio.assert_called_once()


def test_chain_minimax_quota_2056_goes_to_yandex_not_silero() -> None:
    """Acceptance: MiniMax 2056 quota → Yandex (NOT Silero)."""
    node = _playback_node()
    node._yandex_tts = YandexTTSProvider("fake-key", object(), logger=MagicMock())
    node._yandex_tts.synthesize_np = MagicMock(return_value=np.zeros(2205, dtype=np.float32))
    node.minimax_streaming = False
    node._synthesize_minimax = MagicMock(
        side_effect=RuntimeError("MiniMax auth error, NO retry: 2056 Token Plan usage limit reached")
    )

    _run_and_play(node)

    node._synthesize_minimax.assert_called_once()
    node._yandex_tts.synthesize_np.assert_called_once()
    node._silero_tts.synthesize_np.assert_not_called()
    node._publish_audio.assert_called_once()
    # Honest log: the switch to Yandex is visible in docker logs.
    warn_msgs = " ".join(str(c) for c in node.logger.warning.call_args_list)
    assert "переключаюсь на Yandex" in warn_msgs


def test_chain_minimax_and_yandex_dead_goes_to_silero() -> None:
    """Acceptance: MiniMax+Yandex dead → Silero, robot still answers."""
    node = _playback_node()
    node._yandex_tts = YandexTTSProvider("fake-key", object(), logger=MagicMock())
    node._yandex_tts.synthesize_np = MagicMock(
        side_effect=RuntimeError("Yandex gRPC отвалился: simulated")
    )
    node.minimax_streaming = False
    node._synthesize_minimax = MagicMock(
        side_effect=RuntimeError("MiniMax auth error, NO retry: 2056 Token Plan usage limit reached")
    )

    _run_and_play(node)

    node._synthesize_minimax.assert_called_once()
    node._yandex_tts.synthesize_np.assert_called_once()
    node._silero_tts.synthesize_np.assert_called_once()
    node._publish_audio.assert_called_once()


def test_chain_dead_cache_skips_minimax() -> None:
    """Dead cache: MiniMax marked dead → skipped on the next turn."""
    node = _playback_node()
    _bind_dead_cache(node)
    node._yandex_tts = YandexTTSProvider("fake-key", object(), logger=MagicMock())
    node._yandex_tts.synthesize_np = MagicMock(return_value=np.zeros(2205, dtype=np.float32))
    node.minimax_streaming = False
    node._synthesize_minimax = MagicMock(
        side_effect=RuntimeError("MiniMax auth error, NO retry: 2056 Token Plan usage limit reached")
    )

    # First turn: MiniMax fails → marked dead → Yandex answers.
    _run_and_play(node)
    assert TTSNode._provider_is_dead(node, "minimax") is True

    # Second turn: MiniMax is in the dead cache → skipped, Yandex again,
    # MiniMax's synthesize is NOT called again (no hammering).
    calls_after_first = node._synthesize_minimax.call_count
    _run_and_play(node)
    assert node._synthesize_minimax.call_count == calls_after_first, (
        "dead-cached MiniMax must not be called again until TTL expiry"
    )
    assert node._yandex_tts.synthesize_np.call_count == 2


def test_chain_provider_yandex_backcompat_skips_minimax() -> None:
    """provider=yandex → chain [yandex, silero]; MiniMax never called."""
    node = _playback_node()
    node.provider = "yandex"
    node._yandex_tts = YandexTTSProvider("fake-key", object(), logger=MagicMock())
    node._yandex_tts.synthesize_np = MagicMock(return_value=np.zeros(2205, dtype=np.float32))
    node.minimax_streaming = False
    node._synthesize_minimax = MagicMock(
        return_value={"audio_np": np.zeros(800, dtype=np.float32), "sample_rate": 32000}
    )

    _run_and_play(node)

    node._synthesize_minimax.assert_not_called()
    node._yandex_tts.synthesize_np.assert_called_once()
    node._publish_audio.assert_called_once()


def test_chain_ttl_expiry_retries_minimax_first() -> None:
    """Edge: MiniMax recovers (TTL expired) → tried first again.

    Same flake as `test_dead_cache_expires_after_ttl`, missed when that one
    was fixed: `ttl_s=0.01` plus `time.sleep(0.02)` against a
    `time.monotonic()` that ticks every 15.6 ms on Windows
    (`GetTickCount64`). If the tick landed between the mark and the check
    below, the deadline was already in the past and the freshly-killed
    provider read back as live — `assert ... is True` failed about one run
    in twenty, in a full suite run and standalone alike. Expiry is a
    comparison, so move the deadline instead of waiting for it.
    """
    node = _playback_node()
    _bind_dead_cache(node)
    node._yandex_tts = YandexTTSProvider("fake-key", object(), logger=MagicMock())
    node._yandex_tts.synthesize_np = MagicMock(return_value=np.zeros(2205, dtype=np.float32))
    node.minimax_streaming = False
    node._synthesize_minimax = MagicMock(
        return_value={"audio_np": np.zeros(800, dtype=np.float32), "sample_rate": 32000}
    )

    # Mark MiniMax dead with a real TTL, then expire it by moving the
    # deadline into the past — no wall-clock waiting.
    TTSNode._mark_provider_dead(node, "minimax", RuntimeError("quota"), ttl_s=60.0)
    assert TTSNode._provider_is_dead(node, "minimax") is True
    node._provider_dead_until["minimax"] = time.monotonic() - 1.0
    assert TTSNode._provider_is_dead(node, "minimax") is False

    _run_and_play(node)

    # MiniMax is tried first again (and succeeds).
    node._synthesize_minimax.assert_called_once()
    node._yandex_tts.synthesize_np.assert_not_called()


# ── Issue #2096 — empty text must never mark a provider dead ─────────────────
#
# Live incident (voice-assistant, 2026-09-07): ``_on_avatar_tts_request``
# passed ``chunk_data.get("text", "")`` (always empty for payloads built by
# ``supervisor_node._publish_grip_tts``/``_publish_avatar_tts``, which only
# send ``ssml``) straight into the synthesis chain. MiniMax raised
# ``TTSBadRequestError("text is empty")`` — a defect of the *caller*, not the
# provider — but ``_sap_synthesize_minimax`` marked MiniMax dead for 30s
# regardless, cascading the same fate onto Yandex (and exhausting Silero),
# so the NEXT (non-empty!) TTS request from ANY caller — including TARS's
# own personality voice — went silent for 30 seconds. These tests pin the
# fix at the single choke-point ``_synthesize_and_play`` uses for every
# caller (dialogue_callback, speaker and headset alike):
# an empty/whitespace ``text`` must short-circuit BEFORE any provider is
# touched, and must never populate ``_provider_dead_until``.


def test_chain_empty_text_never_calls_a_provider_or_marks_dead() -> None:
    node = _playback_node()
    _bind_dead_cache(node)
    node._yandex_tts = YandexTTSProvider("fake-key", object(), logger=MagicMock())
    node._yandex_tts.synthesize_np = MagicMock(return_value=np.zeros(2205, dtype=np.float32))
    # Canary: if the guard regresses, calling ANY provider fails the test
    # loudly instead of quietly cascading into a 30s dead-mark.
    node._synthesize_minimax = MagicMock(
        side_effect=AssertionError("minimax MUST NOT be called for empty text (#2096)")
    )
    # ``_publish_tts_finished`` no-ops on a falsy speech_id — bind the real
    # method and give it one so we can assert the caller-visible signal.
    node._publish_tts_finished = TTSNode._publish_tts_finished.__get__(node, type(node))  # type: ignore[attr-defined]

    TTSNode._synthesize_and_play(
        node, "", None, "sid-empty-1"
    )

    node._synthesize_minimax.assert_not_called()
    node._yandex_tts.synthesize_np.assert_not_called()
    node._silero_tts.synthesize_np.assert_not_called()
    assert node._provider_dead_until == {}, (
        f"empty text must not mark any provider dead: {node._provider_dead_until}"
    )
    # Caller still gets a finished(success=False) — it must not hang.
    (final,) = node._speech.finals
    assert (final["speech_id"], final["success"], final["error"]) == ("sid-empty-1", False, "empty_text")


def test_chain_whitespace_only_text_never_calls_a_provider_or_marks_dead() -> None:
    node = _playback_node()
    _bind_dead_cache(node)
    node._yandex_tts = YandexTTSProvider("fake-key", object(), logger=MagicMock())
    node._yandex_tts.synthesize_np = MagicMock(
        side_effect=AssertionError("yandex MUST NOT be called for whitespace-only text (#2096)")
    )
    node._synthesize_minimax = MagicMock(
        side_effect=AssertionError("minimax MUST NOT be called for whitespace-only text (#2096)")
    )

    TTSNode._synthesize_and_play(
        node, "   \n\t  ", None, None
    )

    node._synthesize_minimax.assert_not_called()
    node._yandex_tts.synthesize_np.assert_not_called()
    node._silero_tts.synthesize_np.assert_not_called()
    assert node._provider_dead_until == {}


def test_chain_nonempty_text_after_empty_guard_still_uses_minimax() -> None:
    """Sanity: the empty-text guard must not swallow real requests."""
    node = _playback_node()
    _bind_dead_cache(node)
    node._yandex_tts = YandexTTSProvider("fake-key", object(), logger=MagicMock())
    node._yandex_tts.synthesize_np = MagicMock(return_value=np.zeros(2205, dtype=np.float32))

    _run_and_play(node)  # text="hello" — non-empty

    node._synthesize_minimax.assert_called_once()
    node._yandex_tts.synthesize_np.assert_not_called()
    assert node._provider_dead_until == {}


# ── #3930: поток MiniMax в динамик ───────────────────────────────────────────


def _stream_node(monkeypatch, outcome="done"):
    from rob_box_voice.core import tts_stream

    node = _playback_node()
    node.minimax_streaming = True
    node.minimax_timeout = 2.0
    # всё, что читает ``TTSNode._minimax_settings`` (настройки одни для HTTP и потока)
    node.minimax_speed, node.minimax_language = 1.0, "ru"
    node.minimax_sample_rate, node.minimax_format = 32000, tts_node.TTSFormat.PCM
    node.minimax_emotion = node.minimax_pitch_raw = node.minimax_volume_raw = ""
    node.minimax_pronunciation_dict_raw = ""
    node._publish_tts_finished = MagicMock()
    node._release_play_seq = MagicMock()
    stream = tts_stream.PcmStream(16000)
    stream.put(np.full(8000, 0.3, dtype=np.float32))
    stream.finish(tts_stream.BROKEN if outcome == tts_stream.BROKEN else None)
    opened = MagicMock(return_value={"audio_np": stream, "sample_rate": 16000,
                                     "already_published": True, "stream": stream})
    monkeypatch.setattr(tts_stream, "open_for_playback", opened)
    node.playback_manager.play_stream.return_value = ("done" if outcome == tts_stream.BROKEN else outcome, 0)
    return node, opened


def test_stream_speaker_reply_plays_through_play_stream_not_play_audio(monkeypatch) -> None:
    node, opened = _stream_node(monkeypatch)
    _run_and_play(node)
    opened.assert_called_once()
    node._synthesize_minimax.assert_not_called()  # HTTP целиком не ждём
    node.playback_manager.play_audio.assert_not_called()
    node.playback_manager.play_stream.assert_called_once()
    kwargs = node._publish_tts_finished.call_args.kwargs
    assert kwargs["success"] is True and kwargs["duration_sec"] == 0.5


def test_stream_broken_after_sound_closes_reply_with_error(monkeypatch) -> None:
    from rob_box_voice.core import tts_cut, tts_stream

    node, _ = _stream_node(monkeypatch, outcome=tts_stream.BROKEN)
    said = []
    monkeypatch.setattr(tts_cut, "say", lambda n, error, speech_id: said.append((error, speech_id)) or True)
    TTSNode._synthesize_and_play(node, "длинная фраза", "dlg", "sid-cut")
    kwargs = node._publish_tts_finished.call_args.kwargs
    assert kwargs["success"] is False and kwargs["error"] == tts_stream.BROKEN
    assert said == [(tts_stream.BROKEN, "sid-cut")]


def test_stream_failure_before_sound_falls_back_to_yandex(monkeypatch) -> None:
    from rob_box_voice.core import tts_stream

    node = _playback_node()
    node.minimax_streaming = True
    node._yandex_tts = YandexTTSProvider("fake-key", object(), logger=MagicMock())
    node._yandex_tts.synthesize_np = MagicMock(return_value=np.zeros(2205, dtype=np.float32))
    monkeypatch.setattr(tts_stream, "open_for_playback", MagicMock(side_effect=RuntimeError("нет звука")))
    _run_and_play(node)
    node._yandex_tts.synthesize_np.assert_called_once()
    node.playback_manager.play_audio.assert_called_once()


def test_headset_sink_streams_to_the_operator_not_through_the_speaker(monkeypatch) -> None:
    """#5710: реплика в шлем синтезируется потоком; куски отдаёт сам поток, поток динамика не открывается."""
    from rob_box_voice.core import tts_stream

    node, speaker_stream = _stream_node(monkeypatch)
    audio = np.full(8000, 0.3, dtype=np.float32)
    headset_stream = MagicMock(return_value={"audio_np": audio, "sample_rate": 16000, "already_published": True})
    monkeypatch.setattr(tts_stream, "open_for_headset", headset_stream)
    node._publish_headset_audio = MagicMock()
    TTSNode._synthesize_and_play(node, "hello", None, "sid-h", sink="headset")
    headset_stream.assert_called_once()
    assert headset_stream.call_args.args[1] == "hello"
    assert headset_stream.call_args.args[-1] == "sid-h", "ключ кусков и признак отмены - speech_id реплики"
    speaker_stream.assert_not_called()
    node._synthesize_minimax.assert_not_called()  # HTTP целиком не ждём
    node._publish_headset_audio.assert_not_called()  # куски уже ушли из потока: второй раз реплика не отдаётся
    node._publish_audio.assert_not_called()  # динамик робота молчит
    node.playback_manager.play_stream.assert_not_called()
    node.playback_manager.play_audio.assert_not_called()
    kwargs = node._publish_tts_finished.call_args.kwargs
    assert kwargs["success"] is True and kwargs["duration_sec"] == 0.5


def test_headset_sink_without_streaming_goes_whole_and_in_pieces(monkeypatch) -> None:
    """Поток выключен параметром: реплика в шлем синтезируется целиком и режется, как до #5710."""
    from rob_box_voice.core import tts_stream

    node, speaker_stream = _stream_node(monkeypatch)
    node.minimax_streaming = False
    headset_stream = MagicMock()
    monkeypatch.setattr(tts_stream, "open_for_headset", headset_stream)
    node._publish_headset_audio = MagicMock()
    TTSNode._synthesize_and_play(node, "hello", None, "sid-h", sink="headset")
    headset_stream.assert_not_called()
    speaker_stream.assert_not_called()
    node._synthesize_minimax.assert_called_once()
    node._publish_headset_audio.assert_called_once()


def test_headset_stream_failure_before_sound_falls_back_to_yandex(monkeypatch) -> None:
    """Ни одного звука к сроку - отказ поставщика: реплика в шлем уходит голосом Yandex, целиком и кусками."""
    from rob_box_voice.core import tts_stream

    node = _playback_node()
    node.minimax_streaming = True
    node._yandex_tts = YandexTTSProvider("fake-key", object(), logger=MagicMock())
    node._yandex_tts.synthesize_np = MagicMock(return_value=np.zeros(2205, dtype=np.float32))
    node._publish_tts_finished = MagicMock()
    node._release_play_seq = MagicMock()
    node._publish_headset_audio = MagicMock()
    monkeypatch.setattr(tts_stream, "open_for_headset", MagicMock(side_effect=RuntimeError("нет звука")))
    TTSNode._synthesize_and_play(node, "hello", None, "sid-h", sink="headset")
    node._yandex_tts.synthesize_np.assert_called_once()
    node._publish_headset_audio.assert_called_once()
    assert node._publish_tts_finished.call_args.kwargs["success"] is True
