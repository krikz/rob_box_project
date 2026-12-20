"""Факты дневника — только правки, влитые в develop; правки самой студии — кухня (20.12).

После правки давности (#6509) темой дневника стал бы PR #6411 «шесть патчей робота на Nav2 1.5.4»: он влит в ветку
перехода на Lyrical, на роботе его нет, а факт говорил «влит в develop» — сборщик брал PR в любую ветку.
"""

import json
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import studio_facts as facts_mod  # noqa: E402
import studio_topic as topic  # noqa: E402


def gh(answer):
    calls = []

    def run(cmd, **kwargs):
        calls.append(cmd)
        return subprocess.CompletedProcess(cmd, 0, json.dumps(answer, ensure_ascii=False), "")

    return run, calls


def test_only_develop_merges_become_diary_facts(monkeypatch):
    run, calls = gh([
        {"number": 6166, "title": "feat(quest): карточка «кто перед роботом»", "body": "", "mergedAt": "2026-12-17T10:00:00Z",
         "files": [], "url": "u", "baseRefName": "develop"},
        {"number": 6411, "title": "fix(nav2): шесть патчей робота на Nav2 1.5.4", "body": "", "mergedAt": "2026-12-20T06:23:59Z",
         "files": [], "url": "u", "baseRefName": "feature/lyrical"},
    ])  # fmt: skip
    monkeypatch.setattr(facts_mod.subprocess, "run", run)
    facts = facts_mod.collect_merged_prs("krikz/rob_box_project", "2026-12-17")
    assert [fact["claim"] for fact in facts] == ["PR #6166 влит в develop: feat(quest): карточка «кто перед роботом»"]
    assert facts[0]["base"] == "develop"
    command = calls[0]
    assert command[command.index("--base") + 1] == "develop" and "baseRefName" in command[command.index("--json") + 1]


def test_waiting_pr_facts_are_checked_for_their_branch(monkeypatch):
    answer = {"data": {"repository": {"p6411": {"baseRefName": "feature/lyrical"}, "p6166": {"baseRefName": "develop"},
                                      "p6018": {"baseRefName": "main"}}}}  # fmt: skip
    run, calls = gh(answer)
    monkeypatch.setattr(facts_mod.subprocess, "run", run)
    other, develop = facts_mod.not_develop_prs("krikz/rob_box_project", ["6411", "6166", "6018"])
    assert other == {"pr:6411", "pr:6018"} and develop == {"pr:6166"}
    assert len(calls) == 1 and "p6411: pullRequest(number: 6411) { baseRefName }" in calls[0][-1]


def test_a_lost_fact_from_another_branch_is_not_restored(monkeypatch):
    run, _calls = gh({"number": 6411, "title": "fix(nav2): патчи", "body": "", "mergedAt": "2026-12-20T06:23:59Z", "files": [],
                      "url": "u", "baseRefName": "feature/lyrical"})  # fmt: skip
    monkeypatch.setattr(facts_mod.subprocess, "run", run)
    assert facts_mod.refetch_fact_by_key("krikz/rob_box_project", "pr:6411") == {}


def test_studio_changes_are_kitchen_for_the_diary():
    assert topic.is_kitchen("PR #6488 влит в develop: fix(studio): прогон — считать достигнутые цели, а не поставленные")
    assert topic.is_kitchen("feat(studio): свои боты каналов и разные хозяева")
    assert not topic.is_kitchen("feat(quest,studio): карточка на пульте и в ролике"), "смешанная область — не кухня"
