#!/usr/bin/env python3
"""Tests for rob_box_telegram.voice_processor module."""

import asyncio
import sys
import tempfile
import textwrap
import time
import unittest
from pathlib import Path
from unittest.mock import AsyncMock, patch

import numpy as np

from rob_box_telegram import voice_processor
from rob_box_telegram.voice_processor import transcribe_voice
from rob_box_telegram.voice_transcode import ogg_duration_s, split_at_pauses

#: ``vosk`` for the child process: the text is what ``heard(bytes)`` returns, TRACE — when a model came and went.
FAKE_VOSK = """
import json, os, time

def note(word):
    with open(os.environ["TRACE"], "a") as trace:
        trace.write(word + "\\n")

def SetLogLevel(level): pass

def Model(path): note("model")

class KaldiRecognizer:
    def __init__(self, model, rate): self.size = 0
    def AcceptWaveform(self, chunk): self.size += len(chunk)
    def FinalResult(self):
        time.sleep(0.2)
        text = heard(self.size)
        note("done")
        return json.dumps({"text": text})

"""


class TestTranscribeVoice(unittest.IsolatedAsyncioTestCase):
    """Tests for voice transcription dispatch."""

    async def test_unknown_method_returns_none(self):
        result = await transcribe_voice(b"audio", method="unknown")
        self.assertIsNone(result)

    @patch("rob_box_telegram.voice_processor._transcribe_vosk", new_callable=AsyncMock)
    @patch("rob_box_telegram.voice_processor._transcribe_yandex", new_callable=AsyncMock)
    async def test_routes_to_yandex(self, mock_yandex, mock_vosk):
        mock_yandex.return_value = "привет"
        result = await transcribe_voice(b"ogg_data", method="yandex", language="ru-RU")
        mock_yandex.assert_called_once_with(b"ogg_data", "ru-RU")
        mock_vosk.assert_not_called()
        self.assertEqual(result, "привет")

    @patch("rob_box_telegram.voice_processor._transcribe_vosk", new_callable=AsyncMock)
    @patch("rob_box_telegram.voice_processor._transcribe_yandex", new_callable=AsyncMock)
    async def test_yandex_failure_falls_back_to_vosk(self, mock_yandex, mock_vosk):
        # 2026-09-03: Yandex balance ran out — must degrade to the local
        # model instead of the caller seeing "не удалось распознать".
        mock_yandex.return_value = None
        mock_vosk.return_value = "привет"
        result = await transcribe_voice(b"ogg_data", method="yandex", language="ru-RU")
        mock_yandex.assert_called_once_with(b"ogg_data", "ru-RU")
        mock_vosk.assert_called_once_with(b"ogg_data")
        self.assertEqual(result, "привет")

    @patch("rob_box_telegram.voice_processor._transcribe_whisper", new_callable=AsyncMock)
    async def test_routes_to_whisper(self, mock_whisper):
        mock_whisper.return_value = "hello"
        result = await transcribe_voice(b"ogg_data", method="whisper", language="en-US")
        mock_whisper.assert_called_once_with(b"ogg_data", "en-US")
        self.assertEqual(result, "hello")


class TestYandexSTT(unittest.IsolatedAsyncioTestCase):
    """Tests for Yandex STT backend."""

    @patch.dict("os.environ", {"YANDEX_API_KEY": "", "YANDEX_FOLDER_ID": ""})
    async def test_missing_api_key(self):
        from rob_box_telegram.voice_processor import _transcribe_yandex

        result = await _transcribe_yandex(b"audio", "ru-RU")
        self.assertIsNone(result)


class TestLongVoice(unittest.IsolatedAsyncioTestCase):
    """Yandex refuses 30 s and longer: 29.12.2026 three long voices of the owner fell to Vosk and came out as mush."""

    RATE = 16000

    def speech(self, seconds, pauses):
        """Noise instead of speech, silent for half a second around every pause."""
        sound = np.random.default_rng(1).integers(-8000, 8000, int(seconds * self.RATE)).astype(np.int16)
        for pause in pauses:
            sound[int((pause - 0.25) * self.RATE) : int((pause + 0.25) * self.RATE)] = 0
        return sound.tobytes()

    def test_duration_is_read_from_the_last_page(self):
        voice = Path(__file__).parent / "fixtures" / "voice_2s_440hz_opus.ogg"
        self.assertAlmostEqual(ogg_duration_s(voice.read_bytes()), 2.0, delta=0.1)
        self.assertEqual(ogg_duration_s(b"not an ogg"), 0.0)

    def test_parts_fit_the_limit_and_are_cut_in_the_pauses(self):
        pcm = self.speech(70.0, pauses=(5.0, 21.0, 47.0, 60.0))
        parts = split_at_pauses(pcm, 29.0)
        self.assertEqual(b"".join(parts), pcm)
        self.assertLessEqual(max(len(part) for part in parts), 29.0 * self.RATE * 2)
        ends = np.cumsum([len(part) / 2 / self.RATE for part in parts])[:-1]
        self.assertEqual(len(ends), 2)
        for end, pause in zip(ends, (21.0, 47.0)):
            self.assertAlmostEqual(end, pause, delta=0.25)

    def test_short_recording_stays_whole(self):
        pcm = self.speech(12.0, pauses=(6.0,))
        self.assertEqual(split_at_pauses(pcm, 29.0), [pcm])

    async def transcribe(self, answers):
        """Text of a 70 s voice when Yandex answers so to its parts; and how often Vosk was asked."""
        pcm = self.speech(70.0, pauses=(21.0, 47.0))
        order = {part: answer for part, answer in zip(split_at_pauses(pcm, 29.0), answers)}
        asked = []

        async def ask(audio, language, audio_format):
            asked.append(audio_format["format"])
            return order[audio]

        module = "rob_box_telegram.voice_processor."
        with patch.dict("os.environ", {"YANDEX_API_KEY": "key"}), patch(module + "_ask_yandex", side_effect=ask), patch(
            module + "ogg_duration_s", return_value=70.0
        ), patch(module + "ogg_to_pcm16k", return_value=pcm), patch(
            module + "_vosk_text", new_callable=AsyncMock, return_value="восклый кусок"
        ) as vosk:
            text = await transcribe_voice(b"long ogg")
        self.assertEqual(asked, ["lpcm"] * 3)
        return text, vosk.call_count

    async def test_parts_are_joined_in_order(self):
        self.assertEqual(await self.transcribe(("раз", "", "три")), ("раз три", 0))

    async def test_only_the_lost_part_goes_to_vosk(self):
        self.assertEqual(await self.transcribe(("раз", None, "три")), ("раз восклый кусок три", 1))

    async def test_without_yandex_the_whole_voice_goes_to_vosk(self):
        self.assertEqual(await self.transcribe((None, None, None)), ("восклый кусок", 1))


class TestVoskSTT(unittest.IsolatedAsyncioTestCase):
    """Tests for the local Vosk STT fallback."""

    @patch("rob_box_telegram.voice_processor.ogg_to_pcm16k")
    async def test_transcode_failure_returns_none(self, mock_transcode):
        from rob_box_telegram.voice_processor import VoiceTranscodeError, _transcribe_vosk

        mock_transcode.side_effect = VoiceTranscodeError("corrupt ogg")
        result = await _transcribe_vosk(b"not-really-ogg")
        self.assertIsNone(result)

    async def vosk(self, model, *recordings, timeout=30.0):
        """Texts of the recordings when the child finds such a ``vosk`` module; and what the module noted."""
        with tempfile.TemporaryDirectory() as folder:
            (Path(folder) / "vosk.py").write_text(FAKE_VOSK + textwrap.dedent(model), encoding="utf-8")
            module = "rob_box_telegram.voice_processor."
            with patch.dict("os.environ", {"PYTHONPATH": folder, "TRACE": f"{folder}/trace"}), patch(
                module + "VOSK_MODEL_PATH", folder
            ), patch(module + "VOSK_TIMEOUT_S", timeout):
                texts = await asyncio.gather(*(voice_processor._vosk_text(pcm) for pcm in recordings))
            trace = Path(folder) / "trace"
            return texts, trace.read_text(encoding="utf-8").split() if trace.exists() else []

    async def test_the_model_does_not_stay_in_the_bot(self):
        # 30.12.2026: 244 MB of it stayed after one long voice, the bot stood at its limit for a day and was killed.
        texts, _trace = await self.vosk("def heard(size): return f'байт {size}'", b"\x00\x01" * 5000)
        self.assertEqual(texts, ["байт 10000"])
        self.assertNotIn("vosk", sys.modules)

    async def test_two_voices_take_turns(self):
        _texts, trace = await self.vosk("def heard(size): return 'да'", b"\x00" * 10, b"\x00" * 10)
        self.assertEqual(trace, ["model", "done"] * 2)

    async def test_silence_and_a_broken_model_are_no_text(self):
        self.assertEqual((await self.vosk("def heard(size): return ''", b"\x00" * 10))[0], [None])
        with self.assertLogs("rob_box_telegram.voice_processor", "ERROR") as log:
            self.assertEqual((await self.vosk("def heard(size): raise MemoryError('мало')", b"\x00" * 10))[0], [None])
        self.assertIn("MemoryError", log.output[0])

    async def test_a_model_that_hangs_is_killed(self):
        started = time.monotonic()
        hangs = "def heard(size): time.sleep(60)"
        self.assertEqual((await self.vosk(hangs, b"\x00" * 10, timeout=1.0))[0], [None])
        self.assertLess(time.monotonic() - started, 20)

    async def test_model_missing_returns_none(self):
        with patch("rob_box_telegram.voice_processor.VOSK_MODEL_PATH", "/nowhere"):
            self.assertIsNone(await voice_processor._vosk_text(b"\x00\x00" * 100))


class TestWhisperSTT(unittest.IsolatedAsyncioTestCase):
    """Tests for Whisper STT backend."""

    @patch.dict("os.environ", {"OPENAI_API_KEY": ""})
    async def test_missing_api_key(self):
        from rob_box_telegram.voice_processor import _transcribe_whisper

        result = await _transcribe_whisper(b"audio", "ru-RU")
        self.assertIsNone(result)


if __name__ == "__main__":
    unittest.main()
