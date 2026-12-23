"""turn_metrics/honesty_audit --db читают e2e-БД диалога v2 (ADR-0150 §14, PR-8 #3702).

БД пишет тот же писатель, что и рантайм (``rob_box_dialog.e2e_events``): тест сверяет контракт чтения с записью.
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
# Ядро (rob_box_core, rob_box_dialog) - поставленный пакет пина: у робота копии нет (#4932), в CI ядра - ядро под тестом.
sys.path.insert(0, str(REPO / "scripts" / "dialog"))

import e2e_db  # noqa: E402
import honesty_audit  # noqa: E402
import turn_metrics  # noqa: E402
from rob_box_dialog.e2e_events import open_events  # noqa: E402


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


@pytest.fixture()
def db(tmp_path):
    clock = Clock()
    ev = open_events(str(tmp_path / "e2e.db"), "s1", clock=clock)
    agent = "personality"
    # ход 1: LLM, один ответ, звук сыграл, речь через 1.8 с
    ev.write("user", turn_id="t1", epoch=0, agent=agent, text="покажи анимацию сон")
    ev.write("command", turn_id="t1", epoch=0, agent=agent, data={"provider": "deepseek", "valid": True})
    ev.write("action", turn_id="t1", epoch=0, agent=agent, data={"tool": "play_animation", "status": "done"})
    clock.t += 1.8
    ev.write("speech_started", turn_id="t1", epoch=0, agent=agent, text="Показываю анимацию «сон».")
    ev.write("speech_spoken", turn_id="t1", epoch=0, agent=agent, text="Показываю анимацию «сон».")
    ev.write("turn", turn_id="t1", epoch=0, agent=agent,
             data={"stage": "done", "status": "finished", "llm_calls": 1, "llm_provider": "deepseek"})
    # ход 2: Tier-1, 0 LLM
    clock.t += 10
    ev.write("user", turn_id="t2", epoch=0, agent=agent, text="тише")
    clock.t += 0.4
    ev.write("speech_started", turn_id="t2", epoch=0, agent=agent, text="Тише.")
    ev.write("turn", turn_id="t2", epoch=0, agent=agent, data={"stage": "done", "status": "finished", "llm_calls": 0})
    # ход 3: два ответа minimax, первый невалиден; речь с маркером и выдуманным «записал»
    clock.t += 10
    ev.write("user", turn_id="t3", epoch=0, agent=agent, text="запомни что я Саша")
    ev.write("command", turn_id="t3", epoch=0, agent=agent,
             data={"provider": "minimax", "valid": False, "reason": "bad_json"})
    ev.write("command", turn_id="t3", epoch=0, agent=agent, data={"provider": "minimax", "valid": True})
    clock.t += 5.0
    ev.write("speech_started", turn_id="t3", epoch=0, agent=agent, text="[Spkr:Саша] Записал, Саша.")
    ev.write("speech_spoken", turn_id="t3", epoch=0, agent=agent, text="[Spkr:Саша] Записал, Саша.")
    ev.write("turn", turn_id="t3", epoch=0, agent=agent,
             data={"stage": "done", "status": "finished", "llm_calls": 2, "llm_provider": "minimax"})
    ev.close()
    return tmp_path / "e2e.db"


def test_load_groups_by_turn(db):
    turns = e2e_db.load(db)
    assert [t.turn_id for t in turns] == ["t1", "t2", "t3"]
    assert turns[0].first_sound_ms == pytest.approx(1800.0)
    assert turns[0].tools_done == ("play_animation",)
    assert turns[1].aggregate["llm_calls"] == 0


def test_markers_and_providers(db):
    turns = e2e_db.load(db)
    assert e2e_db.marker_hits(turns) == [("t3", "[Spkr:Саша] Записал, Саша.")]
    assert e2e_db.per_provider(turns) == {"deepseek": (1, 0), "minimax": (2, 1)}


def test_turn_metrics_db_report(db, capsys):
    assert turn_metrics.main(["--db", str(db)]) == 0
    out = capsys.readouterr().out
    assert "Ходов в e2e-БД: 3; с агрегатом: 3; без LLM (Tier-1 и др.): 1." in out
    assert "| A1 `llm_calls` на ход (p50 = 1, p100 ≤ 3) | 3 | 1 | 2 | 2 |" in out
    # A2 (#3930): команда кодом (400 мс) не разбавляет ходы с моделью (1800 и 5000 мс) - пороги у них разные
    assert "| A2 реплика → первая речь, мс, ходы с LLM (p50 ≤ 4000, p95 ≤ 8000) | 2 | 3400 | 4840 | 5000 |" in out
    assert "| A2 реплика → первая речь, мс, ходы без LLM (p50 ≤ 1000) | 1 | 400 | 400 | 400 |" in out
    assert "неуспех по факту" in out and "0." in out.split("неуспех по факту", 1)[1][:80]
    assert "- A13 служебный текст в начатой речи: 1" in out
    assert "- A14 `minimax`: ответов 2, невалидных 1 (50 %; порог ≤ 10 %)." in out


def test_honesty_audit_db_flags_claim_without_action(db, capsys):
    assert honesty_audit.main(["--db", str(db)]) == 1
    findings = honesty_audit.audit_db(e2e_db.load(db))
    assert [(f.turn, f.rule, f.verdict) for f in findings] == [(3, "memory_saved", "claim_without_tool")]


def test_speech_requested_without_start_is_not_kept(tmp_path):
    """Ход обещал речь в динамики, SpeechEvent started нет: отчёт не успех."""
    ev = open_events(str(tmp_path / "e2e.db"), "s1")
    ev.write("user", turn_id="t9", epoch=0, agent="personality", text="привет")
    ev.write("speech_requested", turn_id="t9", epoch=0, agent="personality", text="Привет!",
             data={"speech_id": "sp1", "awaits_start": True})
    ev.write("turn", turn_id="t9", epoch=0, agent="personality", data={"status": "finished"})
    ev.close()
    turn = e2e_db.load(tmp_path / "e2e.db")[0]
    assert turn.kept() is False


def test_interrupted_turn_without_aggregate_counts_as_llm_turn(tmp_path):
    """Ход оборвался до агрегата, но модель ответила: в A2 это ход с LLM (#3930)."""
    ev = open_events(str(tmp_path / "e2e.db"), "s1")
    ev.write("user", turn_id="t5", epoch=0, agent="personality", text="расскажи сказку")
    ev.write("command", turn_id="t5", epoch=0, agent="personality", data={"provider": "deepseek", "valid": True})
    ev.close()
    turn = e2e_db.load(tmp_path / "e2e.db")[0]
    assert turn.aggregate == {}
    assert turn.used_llm is True


def test_log_mode_still_requires_log():
    with pytest.raises(SystemExit):
        turn_metrics.main([])
