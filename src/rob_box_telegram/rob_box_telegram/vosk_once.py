#!/usr/bin/env python3
"""
vosk_once.py — one voice message through the local Vosk model, in a process of its own.

    python3 vosk_once.py <model folder>  < pcm, 16 kHz, mono, s16le  > text

The model takes 330 MB while it works and never gave 244 of them back: after the first voice of the owner
longer than 30 s the bot stood at its limit of 512 MB for a day, and on 30.12.2026 the kernel killed it.
When a process ends, all of it is free again; and if the memory does run out, it is this process that dies,
not the bot.
"""

import json
import sys

SAMPLE_RATE_HZ = 16000
CHUNK_BYTES = 4096


def recognize(model_path: str, pcm: bytes) -> str:
    """Text of the recording, empty when nothing was said."""
    from vosk import KaldiRecognizer, Model, SetLogLevel

    SetLogLevel(-1)  # silence Kaldi's stderr spam
    recognizer = KaldiRecognizer(Model(model_path), SAMPLE_RATE_HZ)
    for at in range(0, len(pcm), CHUNK_BYTES):
        recognizer.AcceptWaveform(pcm[at : at + CHUNK_BYTES])
    return json.loads(recognizer.FinalResult()).get("text", "").strip()


if __name__ == "__main__":
    sys.stdout.buffer.write(recognize(sys.argv[1], sys.stdin.buffer.read()).encode("utf-8"))
