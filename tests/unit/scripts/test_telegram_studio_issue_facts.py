"""Закрытый issue — факт для поста, только если закрыт как сделанный (20.12).

«Issue #3780 закрыт: живое лицо — фон-эффекты под чертами» читается как «сделали», а среди 182 таких фактов сессии
20.12 девять закрыты как «не будем делать» (NOT_PLANNED). И восстановление потерянного факта не работало вовсе:
«gh pr view --json» отдаёт объект, а run_gh принимал только список.
"""

import json
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import studio_facts as facts_mod  # noqa: E402

EVIDENCE = [{"body": "Проверено на стенде: 12 из 12, run 42"}]


def gh(answer):
    """Подставной gh: отдаёт заданный JSON и запоминает команду."""
    calls = []

    def run(cmd, **kwargs):
        calls.append(cmd)
        return subprocess.CompletedProcess(cmd, 0, json.dumps(answer, ensure_ascii=False), "")

    return run, calls


def test_only_issues_closed_as_done_become_facts(monkeypatch):
    run, calls = gh([
        {"number": 3780, "title": "feat(face): живое лицо — фон-эффекты", "stateReason": "COMPLETED", "comments": EVIDENCE,
         "url": "u", "closedAt": "2026-11-17T20:00:00Z"},
        {"number": 3567, "title": "feat(face): огонь под чертами", "stateReason": "NOT_PLANNED", "comments": EVIDENCE,
         "url": "u", "closedAt": "2026-11-18T20:00:00Z"},
        {"number": 4000, "title": "старый ответ без причины", "comments": EVIDENCE, "url": "u", "closedAt": "2026-11-18"},
    ])  # fmt: skip
    monkeypatch.setattr(facts_mod.subprocess, "run", run)
    withdrawn = []
    facts = facts_mod.collect_closed_issues("krikz/rob_box_project", "2026-11-01", withdrawn)
    assert [fact["claim"].split(":")[0] for fact in facts] == ["Issue #3780 закрыт", "Issue #4000 закрыт"]
    assert facts[0]["state_reason"] == "COMPLETED" and withdrawn == ["issue:3567"]
    assert "stateReason" in calls[0][calls[0].index("--json") + 1]


def test_waiting_issue_facts_are_checked_in_one_query(monkeypatch):
    answer = {"data": {"repository": {"i3567": {"stateReason": "NOT_PLANNED"}, "i3780": {"stateReason": "COMPLETED"},
                                      "i4952": {"stateReason": "DUPLICATE"}}}}  # fmt: skip
    run, calls = gh(answer)
    monkeypatch.setattr(facts_mod.subprocess, "run", run)
    not_done, done = facts_mod.not_done_issues("krikz/rob_box_project", ["3780", "3567", "4952", "x"])
    assert not_done == {"issue:3567", "issue:4952"} and done == {"issue:3780"}
    assert len(calls) == 1 and calls[0][:3] == ["gh", "api", "graphql"]
    query = calls[0][-1]
    assert 'repository(owner: "krikz", name: "rob_box_project")' in query and "i3567: issue(number: 3567)" in query
    monkeypatch.setattr(facts_mod.subprocess, "run", lambda *a, **k: subprocess.CompletedProcess(a, 1, "", "сеть"))
    assert facts_mod.not_done_issues("krikz/rob_box_project", ["3780"]) == (set(), set()), "нет ответа — ничего не снимаем"


def test_lost_facts_are_restored_again_and_a_not_planned_issue_is_not(monkeypatch):
    pr = {"number": 4555, "title": "feat(dialog): ответ тула", "body": "", "mergedAt": "2026-11-09T10:00:00Z", "files": [],
          "url": "u"}  # fmt: skip
    run, _calls = gh(pr)
    monkeypatch.setattr(facts_mod.subprocess, "run", run)
    fact = facts_mod.refetch_fact_by_key("krikz/rob_box_project", "pr:4555")
    assert fact["claim"] == "PR #4555 влит в develop: feat(dialog): ответ тула" and fact["key"] == "pr:4555"
    run, _calls = gh({"number": 3567, "title": "огонь", "stateReason": "NOT_PLANNED", "comments": EVIDENCE, "url": "u"})
    monkeypatch.setattr(facts_mod.subprocess, "run", run)
    assert facts_mod.refetch_fact_by_key("krikz/rob_box_project", "issue:3567") == {}
