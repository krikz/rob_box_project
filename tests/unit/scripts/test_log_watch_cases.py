"""Кейсы смотрителя (#4033 шаг 2а): агрегация по сигнатуре, без текстов фраз, журнал вне репо."""

from __future__ import annotations

import json
import re
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "observability"))

import log_cases as lc  # noqa: E402
import log_watch as lw  # noqa: E402

B = 1793743000.0
SECRET = "СЕКРЕТНАЯ_РЕПЛИКА_ЧЕЛОВЕКА"
PHRASE = "хватид музыку"
CLEAN = "включи музыку громче"


def _stt(ts: float, body: str) -> str:
    return f"[stt_node-5] [WARN] [{ts:.9f}] [stt_node]: [stt_attempt] {body}"


def _dialog(ts: float, body: str) -> str:
    return f"[dialog_node-3] [INFO] [{ts:.9f}] [dialog_node]: {body}"


def _accepted(ts: float, phrase: str) -> str:
    return _stt(ts, f"yandex:ok(80ms) -> accepted '{phrase}'")


def _widened(ts: float, tools: str) -> str:
    return _dialog(ts, f"🧾 [command] tool_not_available → в запрос добавлены тулы [{tools}]")


def _refused(ts: float) -> str:
    tail = "approach_person 0123456789ab/0 rejected person_not_in_view"
    return _dialog(ts, f"📨 [execute] событие {tail} ход_ждёт=True запрос=True")


def _voiced(ts: float, reply: str) -> str:
    return _dialog(ts, f"🔊 TTS: speech_id=ab12, gain=1.0, text='{reply}'")


def _turn_end(ts: float, status: str, reason: str) -> str:
    head = "📊 [turn] turn_id=0123456789ab epoch=1 agent=personality stage=done"
    return _dialog(ts, f"{head} status={status} latency_ms=1 llm_calls=1 llm_provider=x tokens=1 reason={reason}")


DEAF = [
    _stt(B + 0.0, f"yandex:empty(1ms) -> rejected {SECRET}"),
    _stt(B + 10.0, "minimax:dead(0ms)->yandex:timeout(9ms) -> rejected"),
    _stt(B + 20.0, "yandex:timeout(9ms)->vosk:error(1ms) -> rejected"),
]
ODD = [
    _accepted(B + 100.0, PHRASE),
    _accepted(B + 130.0, PHRASE),
    _accepted(B + 400.0, "глуж музыку"),
]


def _only(lines, kind):
    """Единственный кейс вида ``kind`` в окне."""
    cases, _ = lc.build_cases(lines)
    (case,) = [case for case in cases if case.kind == kind]
    return case


def test_series_case_carries_reason_and_duration():
    case = _only(DEAF, "series")
    assert case.code.startswith("deaf:")
    assert "stt_rejected=3" in case.code and "duration_s" not in case.code
    assert case.duration_s == 20 and case.signature


def test_phrases_the_cloud_did_not_answer_are_one_case():
    """Первая фраза ``DEAF`` отклонена как пустая — облако ответило, она в счёт потерянных не идёт."""
    lost = _only(DEAF, "stt_cloud")
    assert lost.code == "no_answer" and lost.times == [B + 10.0, B + 20.0]


def test_a_refused_tool_is_a_case_with_its_code():
    case = _only([_refused(B), _refused(B + 90000.0)], "refused")
    assert case.code == "approach_person:person_not_in_view" and case.count == 2


def test_a_request_is_counted_once_though_the_robot_says_it_twice():
    """Ответ модели и он же в озвучке — одна просьба; ответ модели метки времени не несёт, время — строки до него."""
    answer = "[dialog_node-3] 🔎 LLM RESPONSE: content='Не умею варить кофе.' finish=stop"
    lines = [_accepted(B, CLEAN), answer, _voiced(B + 5.0, "Не умею варить кофе.")]
    case = _only([*lines, _voiced(B + 100.0, "Кофе варить не умею.")], "cannot")
    assert case.code == "варить кофе" and case.times == [B, B + 100.0]


@pytest.mark.parametrize(
    "status, reason, code",
    [
        ("failed", "deadline", "failed:deadline"),
        ("finished", "invalid_salvaged:bad_segments", "repaired:invalid_salvaged:bad_segments"),
    ],
)
def test_a_failed_turn_and_an_answer_fixed_by_the_code_are_cases(status, reason, code):
    assert _only([_turn_end(B, status, reason)], "turn").code == code


def test_a_turn_that_went_well_is_not_a_case():
    cases, _ = lc.build_cases([_turn_end(B, "finished", "-")])
    assert [case for case in cases if case.kind == "turn"] == []


def test_times_are_of_people_not_of_the_marathon():
    """Марафон просит по сценарию: в журнале его случаи посчитаны, во времена для карточки не идут."""
    lines = [
        _refused(B),
        _dialog(B + 10.0, "🧪 [e2e] e2e-БД: /tmp/a.db"),
        _refused(B + 20.0),
        _dialog(B + 30.0, "🧪 [e2e] e2e-БД: off"),
        _refused(B + 40.0),
    ]
    case = _only(lines, "refused")
    assert case.count == 3 and case.times == [B, B + 40.0]
    assert case.as_dict(False)["times"] == [lc._iso(B), lc._iso(B + 40.0)]


def test_signature_is_stable_twelve_hex_and_splits_inputs():
    one = lc._signature("odd_stt", "missing=-;extra=1;heard=глуш", lc.SOURCE_LOKI)
    same = lc._signature("odd_stt", "missing=-;extra=1;heard=глуш", lc.SOURCE_LOKI)
    assert one == same
    assert re.fullmatch(r"[0-9a-f]{12}", one)
    by_kind = lc._signature("series", "missing=-;extra=1;heard=глуш", lc.SOURCE_LOKI)
    by_code = lc._signature("odd_stt", "missing=глуш;extra=0;heard=-", lc.SOURCE_LOKI)
    by_source = lc._signature("odd_stt", "missing=-;extra=1;heard=глуш", "loki:other")
    assert len({one, by_kind, by_code, by_source}) == 4


def test_same_signature_aggregates_not_duplicates():
    cases, _ = lc.build_cases(ODD[:2])
    assert len(cases) == 1, [c.code for c in cases]
    assert cases[0].kind == "odd_stt" and cases[0].count == 2
    assert cases[0].first_ts == B + 100.0 and cases[0].last_ts == B + 130.0


def test_different_distortion_is_another_case():
    cases, _ = lc.build_cases(ODD)
    codes = {c.code for c in cases}
    assert len(cases) == 2, codes
    assert all(c.kind == "odd_stt" for c in cases)
    assert all("музык" in c.code for c in cases)
    assert all("хватид" not in c.code and "глуж" not in c.code for c in cases)


@pytest.mark.parametrize("phrase", [
    "робот говорю нормально", "Говорю медленнее", "всох в глуши музыку", "робот всё глушу музыку",
])
def test_a_command_the_core_heard_itself_is_not_a_case(phrase):
    """Распознаватель пишет «говорю» вместо «говори» каждый раз (#7152), ядро это чинит: робот команду выполнил."""
    assert lc.build_cases([_accepted(B, phrase)])[0] == []


def test_the_name_of_the_robot_does_not_hide_a_misheard_command():
    cases, _ = lc.build_cases([_accepted(B, "робот хватид музыку"), _accepted(B + 5.0, PHRASE)])
    assert [case.count for case in cases] == [2]


def test_default_output_has_no_phrase_text():
    summary = lc.cases_summary(DEAF + ODD, B - 10, B + 3000)
    dumped = json.dumps(summary, ensure_ascii=False)
    assert SECRET not in dumped and PHRASE not in dumped
    for word in ("хватид", "глуж"):
        assert word not in dumped
    assert PHRASE not in lc.render_cases(summary)
    assert all("samples" not in item for item in summary["cases"]["items"])


def test_uncovered_tool_is_a_case_without_request_text():
    lines = [_widened(B + 5.0, "'make_tea', 'make_tea'"), _widened(B + 50.0, "'make_tea'")]
    cases, _ = lc.build_cases(lines)
    assert len(cases) == 1 and cases[0].count == 2
    assert cases[0].kind == "uncovered" and cases[0].code == "tool_not_available:make_tea"
    assert SECRET not in cases[0].code


def test_clean_command_and_chatter_are_not_cases():
    lines = [
        _accepted(B + 1.0, "сегодня хорошая музыка на улице и вообще"),
        _accepted(B + 2.0, CLEAN),
    ]
    cases, _ = lc.build_cases(lines)
    assert cases == []


def test_empty_window_says_no_events():
    summary = lc.cases_summary([], B - 10, B + 100)
    assert summary["status"] == "no_events"
    text = lc.render_cases(summary)
    assert "нет" in text and "Кейсов 0" not in text


def test_min_count_hides_rare_cases():
    summary = lc.cases_summary(ODD, B - 10, B + 3000, min_count=2)
    assert summary["cases"]["total"] == 1
    assert summary["cases"]["items"][0]["count"] == 2


def test_journal_written_outside_repo_without_phrases(tmp_path):
    journal = tmp_path / "journal"
    private = tmp_path / "private"
    lines = DEAF + ODD
    cases, harness = lc.build_cases(lines)
    assert harness is False
    path = lc.write_journal(cases, journal, harness, private)
    assert path.parent == journal and path.suffix == ".json"
    body = path.read_text(encoding="utf-8")
    assert SECRET not in body and PHRASE not in body
    md = list(journal.glob("*.md"))
    assert md and PHRASE not in md[0].read_text(encoding="utf-8")
    assert not private.exists()
    assert not str(path).startswith(str(REPO))


def test_private_samples_only_for_harness_window(tmp_path):
    journal, private = tmp_path / "j", tmp_path / "p"
    live = [_accepted(B + 1.0, PHRASE), _accepted(B + 2.0, PHRASE)]
    cases, harness = lc.build_cases(live)
    lc.write_journal(cases, journal, harness, private)
    assert harness is False and not private.exists()

    marked = [f"[dialog_node-3] [INFO] [{B:.9f}] [dialog_node]: 🧪 [e2e] e2e-БД: /tmp/x.db", *live]
    cases, harness = lc.build_cases(marked)
    assert harness is True
    lc.write_journal(cases, journal, harness, private)
    samples = list(private.glob("*.json"))
    assert samples and PHRASE in samples[0].read_text(encoding="utf-8")
    assert all(PHRASE not in p.read_text(encoding="utf-8") for p in journal.iterdir())


def test_old_cli_unchanged(tmp_path, capsys):
    log = tmp_path / "x.log"
    log.write_text("\n".join(DEAF), encoding="utf-8")
    out = tmp_path / "s.json"
    assert lw.main(["--lines-file", str(log), "--json", str(out)]) == 0
    saved = json.loads(out.read_text(encoding="utf-8"))
    assert saved["mode"] == "dry_run" and "cases" not in saved
    assert "Робот глух: 1" in capsys.readouterr().out


def test_cases_cli_writes_journal_and_json(tmp_path, capsys):
    log = tmp_path / "x.log"
    log.write_text("\n".join(ODD[:2]), encoding="utf-8")
    journal = tmp_path / "journal"
    out = tmp_path / "c.json"
    rc = lw.main(["--lines-file", str(log), "--cases", "--journal-dir", str(journal), "--json", str(out)])
    assert rc == 0
    saved = json.loads(out.read_text(encoding="utf-8"))
    assert saved["mode"] == "cases" and saved["cases"]["total"] == 1
    assert PHRASE not in capsys.readouterr().out
    written = list(journal.glob("*.json"))
    assert written and PHRASE not in written[0].read_text(encoding="utf-8")
