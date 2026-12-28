"""Своё распознавание против облака по журналу (``own_stt_report.py``): фразы сводятся по id, эхо и шлем - мимо."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "dialog"))

import logparse  # noqa: E402
import own_stt_report as report  # noqa: E402

#: Своё распознавание пишет из своего потока: строка фразы ``b2`` пришла раньше, чем облако взялось за неё.
LOG = """\
[stt_node-5] [INFO] [1798400000.1] [stt_node]: 🎤 Получена фраза: 4.57с (146304 bytes) id=a1
[stt_node-5] [INFO] [1798400000.4] [stt_node]: 👂 [own] b2 'ребята пойдемте обедать' | 5.00 с звука за 600 мс
[stt_node-5] [INFO] [1798400000.5] [stt_node]: 👂 [own] a1 'робот который час' | 4.57 с звука за 520 мс
[stt_node-5] [INFO] [1798400000.6] [stt_node]: ✅ ПРИНЯТО (respeaker): робот который час
[stt_node-5] [INFO] [1798400001.1] [stt_node]: 🎤 Получена фраза: 5.00с (160000 bytes) id=b2
[stt_node-5] [INFO] [1798400001.6] [stt_node]: ✅ ПРИНЯТО (respeaker): ребята пойдёмте обедать
[stt_node-5] [INFO] [1798400002.1] [stt_node]: 🎤 Получена фраза: 4.00с (128000 bytes) id=c3
[stt_node-5] [WARN] [1798400002.6] [stt_node]: ❌ ОТКЛОНЕНО (пустое) reason=rejected_empty
[stt_node-5] [INFO] [1798400002.7] [stt_node]: 👂 [own] c3 'робот стой' | 4.00 с звука за 480 мс
[stt_node-5] [INFO] [1798400003.1] [stt_node]: 🎤 Получена фраза: 4.10с (131200 bytes) id=d4
[stt_node-5] [INFO] [1798400003.2] [stt_node]: 👂 [own] d4 'я робот' | 4.10 с звука за 490 мс
[stt_node-5] [INFO] [1798400003.6] [stt_node]: 🔁 [echo] фраза совпадает с речью робота speech_id=x — не беру ('я робот')
[stt_node-5] [INFO] [1798400004.1] [stt_node]: 🎤 Получена фраза: 2.00с (64000 bytes) id=e5
[stt_node-5] [INFO] [1798400004.6] [stt_node]: ✅ ПРИНЯТО (wake): тарс покажи карту
[stt_node-5] [INFO] [1798400005.1] [stt_node]: 🎤 Получена фраза: 6.00с (192000 bytes) id=f6
[stt_node-5] [INFO] [1798400005.4] [stt_node]: 👂 [own] f6 'какая сегодня погода ребус' | 6.00 с звука за 700 мс
[stt_node-5] [INFO] [1798400005.6] [stt_node]: ✅ ПРИНЯТО (respeaker): какая сегодня погода робокс
"""
NAMES = ["роббокс", "робокс", "робот"]


@pytest.fixture
def lines(tmp_path):
    path = tmp_path / "voice-assistant.log"
    path.write_text(LOG, encoding="utf-8")
    return logparse.read_lines(path)


def test_phrases_meet_by_id_and_echo_and_the_helmet_are_not_counted(lines):
    assert [(phrase.cloud, phrase.own, phrase.ms) for phrase in report.phrases(lines)] == [
        ("робот который час", "робот который час", 520), ("ребята пойдёмте обедать", "ребята пойдемте обедать", 600),
        ("", "робот стой", 480), ("какая сегодня погода робокс", "какая сегодня погода ребус", 700),
    ]


@pytest.mark.parametrize("text,called", [
    ("робот который час", True), ("ну что робокс поехали", True), ("какая погода робот", True),
    ("в саду за старым домом жил робот и никого не ждал", False), ("ребята обедать", False), ("", False),
    ("заводские роботы повторяют", False),
])
def test_a_call_is_the_name_at_the_edge_of_the_phrase(text, called):
    assert report.called(text, NAMES) is called


@pytest.mark.parametrize("left,right,apart", [
    ("робот стоп", "робот стоп", 0), ("робот включи свет", "робот свет", 1), ("", "робот", 1), ("а б в", "г д е", 3),
])
def test_distance_counts_words_to_fix(left, right, apart):
    assert report.distance(left.split(), right.split()) == apart


def test_the_table_says_who_heard_the_call_and_how_far_the_words_are(lines):
    text = report.render(report.phrases(lines), NAMES)
    assert "Фраз 4, слова услышали оба - в 3." in text
    assert "| услышали оба | 1 |" in text and "| только облако | 1 |" in text and "| только своё | 1 |" in text
    assert "Слово в слово - 2 из 3, разошлись 10% слов." in text
    assert "Облако слов не услышало, своё услышало - 1, наоборот - 0." in text
    assert "Своё считает 560 мс, девять из десяти - до 700 мс." in text


def test_words_of_people_are_shown_only_when_asked(lines):
    heard = report.phrases(lines)
    assert "погода" not in report.render(heard, NAMES)
    shown = report.render(heard, NAMES, show=True)
    assert "облако «какая сегодня погода робокс» | своё «какая сегодня погода ребус»" in shown


def test_names_are_the_ones_of_the_robot():
    assert {"робот", "роббокс"} <= set(report.wake_words())


def test_journal_without_own_words_is_told_so(tmp_path, capsys):
    path = tmp_path / "old.log"
    row = "[stt_node-5] [INFO] [1798400000.1] [stt_node]: 🎤 Получена фраза: 4.57с (1 bytes)\n"
    path.write_text(row, encoding="utf-8")
    assert report.main([str(path)]) == 0 and "в журнале нет" in capsys.readouterr().out
