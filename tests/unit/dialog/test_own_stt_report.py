"""В отчёт попадают только пары чисел с платы: по порядку чужих строк сопоставлять слова нельзя."""

from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "dialog"))

import own_stt_report as report  # noqa: E402

PREFIX = "[stt_node-5] [INFO] [1798400000.1] [stt_node]: "
ONE = "👂 [own-pair] cloud_call=1 own_call=1 cloud_words=3 own_words=3 edits=0 ms=520"
EMPTY = "👂 [own-pair] cloud_call=0 own_call=0 cloud_words=0 own_words=0 edits=0 ms=100"
LOG = [
    PREFIX + ONE,
    PREFIX + "👂 [own-pair] cloud_call=0 own_call=0 cloud_words=3 own_words=3 edits=0 ms=600",
    PREFIX + "👂 [own-pair] cloud_call=0 own_call=1 cloud_words=0 own_words=2 edits=2 ms=480",
    PREFIX + "👂 [own-pair] cloud_call=1 own_call=0 cloud_words=4 own_words=4 edits=1 ms=700",
]


def test_the_table_says_who_heard_the_call_and_how_far_the_words_are():
    text = report.render(report.pairs(LOG))
    assert "Пар 4, слова услышали оба — в 3." in text
    assert "| услышали оба | 1 |" in text and "| только Яндекс | 1 |" in text and "| только своё | 1 |" in text
    assert "Слово в слово — 2 из 3. Правок на 100 слов Яндекса — 10.0." in text
    assert "Только своё вернуло слова — 1, только Яндекс — 0." in text
    assert "медиана 560 мс, девять из десяти — до 700 мс" in text
    assert "эталона нет" in text


@pytest.mark.parametrize("line", [
    "👂 [own] a1 'текст' | 4.57 с звука за 520 мс", "✅ ПРИНЯТО (respeaker): слова", "[echo] фраза",
    ONE[:-4], ONE + " слова", "✅ ПРИНЯТО (wake): " + ONE, ONE.replace("own_call=1", "own_call=2"),
])
def test_no_words_no_guessed_pairs_and_no_partial_metrics(line):
    assert report.pairs([PREFIX + line]) == []


def test_empty_pairs_give_no_false_agreement():
    assert "Слов у обоих разом нет" in report.render(report.pairs([EMPTY]))


def test_loki_requests_only_pairs(monkeypatch):
    rows = Mock(return_value=LOG)
    monkeypatch.setitem(sys.modules, "log_watch", SimpleNamespace(fetch_lines=rows))
    assert report.from_loki("2026-12-29T00:00:00Z", "2026-12-30T00:00:00Z") == LOG
    assert rows.call_args.kwargs["line_filter"] == r"\[own-pair\] cloud_call="


def test_the_reader_never_prints_transcripts(tmp_path, capsys):
    path = tmp_path / "voice-assistant.log"
    path.write_text(PREFIX + "ПРИНЯТО (respeaker): секрет", encoding="utf-8")
    assert report.main([str(path)]) == 0 and "в журнале нет" in capsys.readouterr().out
    with path.open("a", encoding="utf-8") as stream:
        stream.write("\n" + PREFIX + ONE + "\n")
    assert report.main([str(path)]) == 0
    out = capsys.readouterr().out
    assert "Пар 1" in out and "секрет" not in out
    with pytest.raises(SystemExit, match="2"):
        report.main([str(path), "--show"])
