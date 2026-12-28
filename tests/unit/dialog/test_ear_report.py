"""Своё ухо против облака по журналу (``scripts/dialog/ear_report.py``): фразы сводятся по id, эхо и шлем - мимо."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "dialog"))

import ear_report as er  # noqa: E402
import logparse  # noqa: E402

#: Ухо пишет из своего потока: строка фразы ``b2`` пришла раньше, чем облако взялось за неё.
LOG = """\
[stt_node-5] [INFO] [1798400000.1] [stt_node]: 🎤 Получена фраза: 4.57с (146304 bytes) id=a1
[stt_node-5] [INFO] [1798400000.4] [stt_node]: 👂 [ear] b2 robot=0.03@1.2 stop=0.01@2.0 | 5.00 с звука за 380 мс
[stt_node-5] [INFO] [1798400000.5] [stt_node]: 👂 [ear] a1 robot=0.97@1.3 stop=0.02@2.0 | 4.57 с звука за 350 мс
[stt_node-5] [INFO] [1798400000.6] [stt_node]: ✅ ПРИНЯТО (respeaker): робот который час
[stt_node-5] [INFO] [1798400001.1] [stt_node]: 🎤 Получена фраза: 5.00с (160000 bytes) id=b2
[stt_node-5] [INFO] [1798400001.6] [stt_node]: ✅ ПРИНЯТО (respeaker): ребята пойдёмте обедать
[stt_node-5] [INFO] [1798400002.1] [stt_node]: 🎤 Получена фраза: 4.00с (128000 bytes) id=c3
[stt_node-5] [WARN] [1798400002.6] [stt_node]: ❌ ОТКЛОНЕНО (пустое) reason=rejected_empty
[stt_node-5] [INFO] [1798400002.7] [stt_node]: 👂 [ear] c3 robot=0.55@0.9 stop=0.01@2.0 | 4.00 с звука за 300 мс
[stt_node-5] [INFO] [1798400003.1] [stt_node]: 🎤 Получена фраза: 4.10с (131200 bytes) id=d4
[stt_node-5] [INFO] [1798400003.2] [stt_node]: 👂 [ear] d4 robot=0.99@1.0 stop=0.01@2.0 | 4.10 с звука за 300 мс
[stt_node-5] [INFO] [1798400003.6] [stt_node]: 🔁 [echo] фраза совпадает с речью робота speech_id=x — не беру ('я робот')
[stt_node-5] [INFO] [1798400004.1] [stt_node]: 🎤 Получена фраза: 2.00с (64000 bytes) id=e5
[stt_node-5] [INFO] [1798400004.6] [stt_node]: ✅ ПРИНЯТО (wake): тарс покажи карту
[stt_node-5] [INFO] [1798400005.1] [stt_node]: 🎤 Получена фраза: 6.00с (192000 bytes) id=f6
[stt_node-5] [INFO] [1798400005.4] [stt_node]: 👂 [ear] f6 robot=0.31@4.4 stop=0.01@2.0 | 6.00 с звука за 400 мс
[stt_node-5] [INFO] [1798400005.6] [stt_node]: ✅ ПРИНЯТО (respeaker): какая сегодня погода робокс
"""
NAMES = ["роббокс", "робокс", "робот"]


@pytest.fixture
def lines(tmp_path):
    path = tmp_path / "voice-assistant.log"
    path.write_text(LOG, encoding="utf-8")
    return logparse.read_lines(path)


def test_phrases_meet_by_id_and_echo_and_the_helmet_are_not_counted(lines):
    found = er.phrases(lines)
    assert [(phrase.text, phrase.heard) for phrase in found] == [
        ("робот который час", 0.97), ("ребята пойдёмте обедать", 0.03), ("", 0.55),
        ("какая сегодня погода робокс", 0.31),
    ]


@pytest.mark.parametrize("text,kind", [
    ("робот который час", er.CALLED), ("ну что робокс поехали", er.CALLED), ("какая погода робот", er.CALLED),
    ("в саду за старым домом жил робот и никого не ждал", er.OTHER), ("ребята обедать", er.OTHER), ("", er.SILENT),
    ("заводские роботы повторяют", er.OTHER),
])
def test_a_call_is_the_name_at_the_edge_of_the_phrase(text, kind):
    assert er.kind(text, NAMES) == kind


def test_the_table_says_what_would_be_lost_and_what_would_still_leave(lines):
    text = er.render(er.phrases(lines), NAMES, show=True)
    assert "| звали, 2 | 50% | 50% | 50% | 50% |" in text
    assert "| слова без имени, 1 | 0% | 0% | 0% | 0% |" in text and "| слов нет, 1 | 100% | 0% | 0% | 0% |" in text
    assert "| ушло бы в облако из 4 | 2 | 1 | 1 | 1 |" in text
    assert "0.31 «какая сегодня погода робокс»" in text


def test_words_of_people_are_shown_only_when_asked(lines):
    assert "погода" not in er.render(er.phrases(lines), NAMES)


def test_names_are_the_ones_of_the_robot():
    assert {"робот", "роббокс"} <= set(er.wake_words())


def test_journal_without_the_ear_is_told_so(tmp_path, capsys):
    path = tmp_path / "old.log"
    row = "[stt_node-5] [INFO] [1798400000.1] [stt_node]: 🎤 Получена фраза: 4.57с (1 bytes)\n"
    path.write_text(row, encoding="utf-8")
    assert er.main([str(path)]) == 0 and "в журнале нет" in capsys.readouterr().out
