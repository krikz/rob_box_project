"""Карточка смотрителя логов (#4033): порог, галочки, дописки, открытие и закрытие. GitHub — в памяти."""

from __future__ import annotations

import json
import re
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "observability"))

import log_card as card  # noqa: E402
import log_cases as lc  # noqa: E402
import log_words as words  # noqa: E402

NOW = "2026-12-24T06:00:00Z"
APPROACH = ("refused", "approach_person:person_not_in_view")
COFFEE = ("cannot", "варить кофе")
THREE = ["2026-12-20T10:00:00Z", "2026-12-21T10:00:00Z", "2026-12-21T11:00:00Z"]


class Hub:
    """Карточки в памяти: отвечает на те же вызовы ``gh``, которые делает ``log_card``."""

    def __init__(self):
        self.issues = {}
        self.comments = []
        self.labels = []
        self.writes = 0

    def __call__(self, args, stdin=""):
        args = list(args)
        if args[:2] == ["label", "create"]:
            self.labels.append(args[2])
            return ""
        verb = args[args.index("-X") + 1] if "-X" in args else "GET"
        url = next(part for part in args if part.startswith("repos/"))
        if verb == "GET":
            return json.dumps(list(self.issues.values()))
        self.writes += 1
        if url.endswith("/comments"):
            self.comments.append(stdin)
            return "{}"
        given = dict(part.split("=", 1) for part in args if "=" in part and not part.startswith("repos/"))
        if verb == "POST":
            number = len(self.issues) + 1
            self.issues[number] = {"number": number, "state": "open", "body": stdin, "closed_at": None}
            assert given["labels[]"] == card.LABEL and given["title"]
            return json.dumps(self.issues[number])
        issue = self.issues[int(url.rsplit("/", 1)[1])]
        issue.update(body=stdin, state=given["state"], closed_at=NOW if given["state"] == "closed" else None)
        return json.dumps(issue)

    @property
    def only(self):
        (issue,) = self.issues.values()
        return issue

    def edit(self, old, new):
        assert self.only["body"].count(old) == 1, old
        self.only["body"] = self.only["body"].replace(old, new)

    def close(self, when):
        self.only.update(state="closed", closed_at=when)


@pytest.fixture
def hub():
    return Hub()


def _journal(folder, name, *cases, schema=lc.SCHEMA):
    rows = [
        {
            "signature": lc._signature(kind, code, lc.SOURCE_LOKI),
            "kind": kind,
            "code": code,
            "public": public,
            "times": times,
        }
        for (kind, code), times, public in cases
    ]
    folder.mkdir(exist_ok=True)
    (folder / f"cases-{name}.json").write_text(json.dumps({"schema": schema, "cases": rows}), encoding="utf-8")


def _run(folder, hub, now=NOW, apply=True):
    return card.run(folder, card.REPO_SLUG, apply, now, hub)


def _rows(hub):
    return {row.kind: row for row in card.read_rows(hub.only["body"]).values()}


def test_nothing_repeats_and_no_card_appears(tmp_path, hub, capsys):
    _journal(tmp_path, "a", (APPROACH, THREE[:2], True))
    assert _run(tmp_path, hub) == 0
    assert hub.issues == {} and hub.writes == 0
    assert "заводить нечего" in capsys.readouterr().out


def test_a_repeated_refusal_opens_one_card(tmp_path, hub):
    _journal(tmp_path, "a", (APPROACH, THREE, True))
    assert _run(tmp_path, hub) == 0
    assert _run(tmp_path, hub) == 0
    assert hub.only["state"] == "open" and hub.labels == [card.LABEL] and hub.comments == []
    line = next(line for line in hub.only["body"].splitlines() if "- [ ]" in line)
    assert "подъезд к человеку — человека нет в кадре" in line
    assert "3 раза (20.12, 21.12), последний 21.12 11:00 UTC" in line


def test_neighbour_runs_count_a_case_once(tmp_path, hub):
    """Окно прогона с запасом в час: случай на стыке суток лежит в двух журналах."""
    _journal(tmp_path, "a", (APPROACH, THREE[:2], True))
    _journal(tmp_path, "b", (APPROACH, THREE[1:2], True))
    _run(tmp_path, hub)
    assert hub.issues == {}


@pytest.mark.parametrize(
    "kind, times, enough",
    [
        ("refused", THREE, True),
        ("refused", THREE[1:] + ["2026-12-21T12:00:00Z", "2026-12-21T13:00:00Z"], False),  # разом, в один день
        ("refused", THREE[:2], False),
        ("cannot", THREE[:2], True),
        ("cannot", THREE[1:], False),
        ("cannot", THREE[1:] + ["2026-12-21T12:00:00Z"], True),
    ],
)
def test_the_threshold(kind, times, enough):
    assert card.reached(kind, times) is enough


def test_a_tick_settles_the_row_and_closes_the_card(tmp_path, hub):
    _journal(tmp_path, "a", (APPROACH, THREE, True))
    _run(tmp_path, hub)
    hub.edit("- [ ]", "- [x]")
    _run(tmp_path, hub)
    assert hub.only["state"] == "closed" and hub.comments == [card.ALL_DONE]
    assert _rows(hub)["refused"].done == NOW
    writes = hub.writes
    _run(tmp_path, hub, "2026-12-25T06:00:00Z")
    assert hub.writes == writes, "закрытую карточку без нового не трогаем"


def test_after_a_tick_only_new_cases_count(tmp_path, hub):
    _journal(tmp_path, "a", (APPROACH, THREE, True))
    _run(tmp_path, hub)
    hub.edit("- [ ]", "- [x]")
    _run(tmp_path, hub)
    later = ["2026-12-25T10:00:00Z", "2026-12-26T10:00:00Z", "2026-12-26T11:00:00Z"]
    _journal(tmp_path, "b", (APPROACH, later[:2], True))
    _run(tmp_path, hub, "2026-12-27T06:00:00Z")
    assert hub.only["state"] == "closed"
    _journal(tmp_path, "c", (APPROACH, later[2:], True))
    _run(tmp_path, hub, "2026-12-27T07:00:00Z")
    assert hub.only["state"] == "open"
    row = _rows(hub)["refused"]
    assert row.box is False and row.since == NOW and "снова 3 раза (25.12, 26.12)" in row.words
    assert "подъезд к человеку" in hub.comments[-1]
    _run(tmp_path, hub, "2026-12-28T06:00:00Z")
    assert "снова 3 раза" in _rows(hub)["refused"].words, "вернувшаяся строка не берёт в счёт разобранное"


def test_an_unticked_row_counts_from_the_start(tmp_path, hub):
    _journal(tmp_path, "a", (APPROACH, THREE, True), (COFFEE, THREE, True))
    _run(tmp_path, hub)
    hub.edit("- [ ] **подъезд", "- [x] **подъезд")
    _run(tmp_path, hub)
    assert _rows(hub)["refused"].done == NOW and hub.only["state"] == "open"
    hub.edit("- [x] **подъезд", "- [ ] **подъезд")
    _run(tmp_path, hub)
    row = _rows(hub)["refused"]
    assert row.box is False and not row.done and "— 3 раза" in row.words


def test_a_closed_card_settles_every_row(tmp_path, hub):
    _journal(tmp_path, "a", (APPROACH, THREE, True), (COFFEE, THREE, True))
    _run(tmp_path, hub)
    hub.close("2026-12-24T09:00:00Z")
    _run(tmp_path, hub, "2026-12-25T06:00:00Z")
    assert hub.only["state"] == "closed" and hub.comments == []
    _journal(tmp_path, "b", (COFFEE, ["2026-12-25T10:00:00Z", "2026-12-26T10:00:00Z"], True))
    _run(tmp_path, hub, "2026-12-27T06:00:00Z")
    rows = _rows(hub)
    assert hub.only["state"] == "open" and rows["cannot"].box is False
    assert rows["refused"].box is True and rows["refused"].done == "2026-12-24T09:00:00Z"


def test_a_note_of_a_person_survives(tmp_path, hub):
    """GitHub возвращает тело с ``\\r\\n``: дописка в конце строки не должна потеряться или раздвоиться."""
    _journal(tmp_path, "a", (APPROACH, THREE, True))
    _run(tmp_path, hub)
    hub.only["body"] = re.sub(r"(<!-- lw:refused:\w+ -->)", r"\1 чинит Кузнец, #1234", hub.only["body"])
    hub.only["body"] = hub.only["body"].replace("\n", "\r\n")
    for _ in range(3):
        _run(tmp_path, hub)
    assert _rows(hub)["refused"].note == "чинит Кузнец, #1234"
    assert hub.only["body"].count("чинит Кузнец") == 1


def test_a_request_waits_for_a_decision_and_a_failure_fades(tmp_path, hub):
    _journal(tmp_path, "a", (APPROACH, THREE, True), (COFFEE, THREE, True))
    _run(tmp_path, hub)
    _run(tmp_path, hub, "2027-01-20T06:00:00Z")
    rows = _rows(hub)
    assert set(rows) == {"cannot"} and rows["cannot"].box is False
    assert "3 раза (20.12, 21.12)" in rows["cannot"].words, "счёт — каким набрался, а не ноль за окно"
    assert hub.only["state"] == "open"


def test_a_settled_row_is_forgotten_in_a_month(tmp_path, hub):
    _journal(tmp_path, "a", (APPROACH, THREE, True), (COFFEE, THREE, True))
    _run(tmp_path, hub)
    hub.edit("- [ ] **подъезд", "- [x] **подъезд")
    _run(tmp_path, hub)
    _run(tmp_path, hub, "2027-01-20T06:00:00Z")
    assert "refused" in _rows(hub)
    _run(tmp_path, hub, "2027-01-24T06:00:00Z")
    assert "refused" not in _rows(hub)


def test_a_topic_with_a_name_is_shown_only_as_a_count(tmp_path, hub):
    secret = ("cannot", "звонить василию")
    _journal(tmp_path, "a", (secret, THREE, False))
    _run(tmp_path, hub)
    body = hub.only["body"]
    assert "васили" not in body.lower() and "звонить" not in body
    assert lc._signature(*secret, lc.SOURCE_LOKI) in body and "3 раза" in body


def test_rare_cases_are_one_number(tmp_path, hub):
    _journal(
        tmp_path,
        "a",
        (APPROACH, THREE, True),
        (("refused", "find_person:timeout"), THREE[:1], True),
        (("odd_stt", "missing=стоп;extra=0;heard=-"), THREE[:1], True),
        (("refused", "find_person:no_response"), THREE[:2], True),
        (COFFEE, THREE[:1], True),
    )
    _run(tmp_path, hub)
    body = hub.only["body"]
    assert "Ниже порога: 4" in body and "и ещё 2 — только в журнале" in body
    assert "поиск человека — исполнитель не ответил" in body and "варить кофе" in body
    assert "не расслышал" not in body


def test_deaf_series_and_chatter_stay_in_the_journal(tmp_path, hub):
    _journal(
        tmp_path,
        "a",
        (("series", "deaf:stt_rejected=3"), THREE, True),
        (("odd_stt", "missing=-;extra=1;heard=музык"), THREE, True),
    )
    _run(tmp_path, hub)
    assert hub.issues == {}


def test_old_and_broken_journals_are_skipped(tmp_path, hub, capsys):
    _journal(tmp_path, "a", (APPROACH, THREE, True), schema=1)
    (tmp_path / "cases-b.json").write_text("{", encoding="utf-8")
    assert _run(tmp_path, hub) == 1, "журналов с временем случаев нет — карточку не трогаем"
    assert hub.writes == 0
    said = capsys.readouterr()
    assert "cases-b.json не читается" in said.err and "не трогаю" in said.out


def test_without_the_flag_nothing_is_written(tmp_path, hub, capsys):
    _journal(tmp_path, "a", (APPROACH, THREE, True))
    assert _run(tmp_path, hub, apply=False) == 0
    assert hub.writes == 0 and hub.labels == []
    assert "подъезд к человеку" in capsys.readouterr().out


def test_a_foreign_card_with_the_label_is_not_ours(tmp_path, hub):
    hub.issues[1] = {"number": 1, "state": "open", "body": "просто карточка", "closed_at": None}
    _journal(tmp_path, "a", (APPROACH, THREE, True))
    _run(tmp_path, hub)
    assert hub.issues[1]["body"] == "просто карточка" and card.MARK in hub.issues[2]["body"]


def test_a_huge_card_drops_what_is_below_the_threshold(monkeypatch):
    rows = [card.Row("refused", f"{number:012x}", "**подпись** — 2 раза") for number in range(5)]
    sheet = card.Sheet(active=[card.Row("refused", "f" * 12, "**главное** — 9 раз", False)], below=rows)
    whole = card.render(sheet, NOW)
    assert "Ниже порога" in whole
    monkeypatch.setattr(card, "MAX_BODY", len(whole) - 1)
    small = card.render(sheet, NOW)
    assert "Ниже порога" not in small and "главное" in small


@pytest.mark.parametrize(
    "kind, code, said",
    [
        ("refused", "request_music:music_source", "музыка — не нашлось, чем сыграть"),
        ("refused", "?:lock_held", "незнакомый тул — руль занят"),
        ("refused", "new_tool:new_code", "new_tool — new_code"),
        ("turn", "failed:deadline", "ход не уложился в срок"),
        ("turn", "repaired:invalid_salvaged:bad", "ответ модели не годился, поправил код: invalid_salvaged:bad"),
        ("series", "no_speech:actions_only", "сделал и ничего не сказал"),
        ("series", "no_speech:tier1:stop", "быстрый ответ без слов: stop"),
        (
            "uncovered",
            "tool_not_available:observe,new_tool",
            "модель позвала то, чего не было в запросе: наблюдение, new_tool",
        ),
        ("odd_stt", "missing=стоп;extra=1;heard=музык", "не расслышал слово команды: стоп (услышал: музык)"),
        ("cannot", "звать <b>@all</b> в #1", "звать b all /b в 1"),
    ],
)
def test_codes_in_words(kind, code, said):
    assert words.title(kind, code) == said


def test_tool_words_are_the_words_of_the_bridge_and_the_tools_exist():
    """Лента мостика и карточка зовут тулы одинаково; снятый тул в таблице не остаётся."""
    source = (REPO / "src/rob_box_quest/webxr_client/src/state/mind_feed.ts").read_text(encoding="utf-8")
    table = source.split("export const TOOL_WORDS", 1)[1].split("};", 1)[0]
    bridge = dict(re.findall(r'^\s+(\w+): "([^"]+)"', table, re.MULTILINE))
    assert bridge and {name: words.TOOL_WORDS.get(name) for name in bridge} == bridge
    catalog = json.loads((REPO / "docker/sound/config/tool_catalog.json").read_text(encoding="utf-8"))
    assert set(words.TOOL_WORDS) <= {tool["name"] for tool in catalog["tools"]}
