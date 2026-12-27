"""Отчёт о поездке по журналу (``scripts/dialog/ride_report.py``): тишина меряется по событиям речи, а не по строкам.

Строки - из журнала стенда HIL 27.12.2026 05:44:59-05:45:47Z, лишнее вырезано.
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "dialog"))

import logparse  # noqa: E402
import ride_report as rr  # noqa: E402

LOG = """\
[dialog_node-3] [INFO] [1798350299.888576914] [dialog_node]: 🎤 STT: Робот, объедь столовую и вернись в холл
[dialog_node-3] [INFO] [1798350301.212792162] [dialog_node]: 🧭 [turn-v2] вереница route: шагов 2 turn=dc6d75eed1a7
[tts_node-4] [INFO] [1798350301.218877449] [tts_node]: 🔊 TTS: speech_id=1e512bbf, voice=default, text='Объезжаю столовую.'
[tts_node-4] [INFO] [1798350302.0] [tts_node]: 🗣️ SpeechEvent started speech_id=1e512bbf agent=personality epoch=0
[tts_node-4] [INFO] [1798350307.0] [tts_node]: 🗣️ SpeechEvent finished speech_id=1e512bbf agent=personality epoch=0
[dialog_node-3] [INFO] [1798350311.0] [dialog_node]: 🎭 [turn-v2] лицо вереницы: emotion=wink ttl_ms=5000 turn=dc6d75eed1a7
[dialog_node-3] [INFO] [1798350321.0] [dialog_node]: 🎭 [turn-v2] лицо вереницы: emotion=happy ttl_ms=5000 turn=dc6d75eed1a7
[tts_node-4] [INFO] [1798350328.249656807] [tts_node]: 🔊 TTS: speech_id=384e81bb, voice=default, text='Восемь сорок пять.'
[tts_node-4] [INFO] [1798350329.0] [tts_node]: 🗣️ SpeechEvent started speech_id=384e81bb agent=personality epoch=0
[tts_node-4] [INFO] [1798350330.0] [tts_node]: 🗣️ SpeechEvent started speech_id=0verlap1 agent=operator epoch=0
[tts_node-4] [INFO] [1798350332.0] [tts_node]: 🗣️ SpeechEvent finished speech_id=0verlap1 agent=operator epoch=0
[tts_node-4] [INFO] [1798350334.0] [tts_node]: 🗣️ SpeechEvent finished speech_id=384e81bb agent=personality epoch=0
[tts_node-4] [INFO] [1798350340.0] [tts_node]: 🗣️ SpeechEvent started speech_id=unended1 agent=personality epoch=0
"""


@pytest.fixture
def lines(tmp_path):
    path = tmp_path / "voice-assistant.log"
    path.write_text(LOG, encoding="utf-8")
    return logparse.read_lines(path)


def test_silence_is_from_the_end_of_one_reply_to_the_start_of_the_next(lines):
    said = rr.speeches(lines)
    assert [item.text for item in said] == ["Объезжаю столовую.", "Восемь сорок пять.", "?"], "без конца - не реплика"
    [pause] = rr.pauses(said, rr.around(lines))
    assert (pause.seconds, pause.faces, pause.then) == (22.0, 2, "Восемь сорок пять.")


def test_report_shows_the_words_of_the_person_and_the_longest_pause(lines):
    text = rr.render(lines)
    assert "05:44:59 человек: Робот, объедь столовую и вернись в холл" in text
    assert "05:45:02   робот: Объезжаю столовую.  (5 с)" in text
    assert "пауз длиннее 10 с: 1" in text and "молчал   22 с  05:45:07–05:45:29, лиц 2" in text


def test_journal_without_speech_is_told_so(tmp_path, capsys):
    path = tmp_path / "empty.log"
    path.write_text("[dialog_node-3] [INFO] [1798350299.8] [dialog_node]: 🎤 STT: Робот\n", encoding="utf-8")
    assert rr.main([str(path)]) == 0 and "речи в журнале нет" in capsys.readouterr().out


def test_window_of_loki_needs_both_ends():
    with pytest.raises(SystemExit):
        rr.main(["--since", "2026-12-27T05:44:00Z"])
