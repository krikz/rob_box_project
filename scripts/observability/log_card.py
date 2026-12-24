#!/usr/bin/env python3
"""Карточка смотрителя логов (#4033): одна на всё — чего просили, а робот не смог, и на чём он спотыкается.

Раз в сутки читает журналы кейсов за две недели (``log_cases.write_journal``, их пишет ``log_watch_daily.sh`` на хосте
студии) и ведёт одну карточку GitHub с меткой ``log-watch`` — вместо отдельной на каждую находку:

* кейс набрал порог — строка с пустой галочкой; карточка открыта, пока такие строки есть;
* человек поставил галочку или закрыл карточку — разобрано: дальше считаются только новые случаи. Наберут порог —
  строка вернётся, а карточка откроется сама;
* галочку сняли — кейс снова считается целиком;
* просьба («робот не умеет») ждёт решения, сколько бы ни прошло; сбой, который перестал повторяться, уходит сам;
* дописка в конце строки (после невидимой метки) переживает обновление.

Репозиторий публичный: в карточку идут коды словами, счёт и дни. Реплик людей нет и в журнале, а тема с именем или
незнакомым названием показана одним счётом — слова остаются на хосте, искать по сигнатуре.

    python3 scripts/observability/log_card.py --journal-dir ~/log-watcher/journal           # показать, ничего не трогая
    python3 scripts/observability/log_card.py --journal-dir ~/log-watcher/journal --apply   # обновить карточку
"""

from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
from dataclasses import dataclass, field, replace
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Callable, Dict, Iterable, List, Optional, Sequence, Set, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parent))
import log_cases as lc  # noqa: E402
import log_words as lw  # noqa: E402

REPO_SLUG = "krikz/rob_box_project"
LABEL = "log-watch"
MARK = "<!-- log-watch-card -->"
TITLE = "Смотритель логов: чего просили, а робот не смог"
WINDOW_DAYS = 14
#: Разобранная строка живёт дольше окна: иначе старые случаи посчитались бы заново.
KEEP_DONE_DAYS = 30
#: Порог: три случая в два разных дня. Просьбе, которую робот не умеет, хватает двух дней или трёх раз.
MIN_TIMES, MIN_DAYS = 3, 2
MAX_BELOW = 20
#: GitHub принимает тело до 65 536 знаков.
MAX_BODY = 60_000

SECTIONS: Tuple[Tuple[str, Tuple[str, ...]], ...] = (
    ("Просили, а робот не умеет", (lc.CASE_CANNOT,)),
    ("Взялся, а не вышло", (lc.CASE_REFUSED,)),
    ("Сбои хода", (lc.CASE_STT_CLOUD, lc.CASE_TURN, lc.CASE_SERIES, lc.CASE_UNCOVERED)),
    ("Недослышанные команды", (lc.CASE_ODD,)),
)
INTRO = (
    "Карточку ведёт смотритель логов (`scripts/observability/log_card.py`, раз в сутки): что повторяется в журнале "
    "робота. Реплик людей здесь нет, только коды словами и счёт.\n\n"
    "- Разобрали или решили не делать — галочка; закрыть карточку — то же для всех строк сразу. Повторится столько "
    "же раз — строка вернётся.\n"
    "- Дописывать можно в конец строки: дописка сохранится. Остальное тело переписывается.\n"
    f"- Порог за {WINDOW_DAYS} дней: сбою — {MIN_TIMES} раза и не в один день; "
    f"просьбе — {MIN_TIMES} раза или {MIN_DAYS} разных дня.\n"
    "- Код в конце строки — сигнатура кейса в журнале на хосте студии (`docs/runbooks/log-watch.md`)."
)
ALL_DONE = "Разбирать больше нечего, закрываю. Наберёт порог что-то ещё — открою снова."

Gh = Callable[[Sequence[str], str], str]


# --- журнал ---
@dataclass
class Entry:
    """Кейс за окно: вид, код и время каждого случая вне харнесса."""

    signature: str
    kind: str
    code: str
    public: bool = True
    times: Set[str] = field(default_factory=set)


def read_journals(journal_dir: Path, since: str) -> Tuple[Dict[str, Entry], int]:
    """Кейсы из ``cases-*.json`` и сколько журналов прочитано. Соседние прогоны перекрываются — случай один раз."""
    entries: Dict[str, Entry] = {}
    read = 0
    for path in sorted(journal_dir.glob("cases-*.json")):
        try:
            payload = json.loads(path.read_text(encoding="utf-8"))
        except ValueError as exc:
            print(f"журнал {path.name} не читается: {exc}", file=sys.stderr)
            continue
        if payload.get("schema", 0) < 2:  # до карточки время случаев не писали
            continue
        read += 1
        for case in payload["cases"]:
            _take(entries, case, since)
    return {signature: entry for signature, entry in entries.items() if entry.times}, read


def _take(entries: Dict[str, Entry], case: Dict[str, object], since: str) -> None:
    kind, code = str(case["kind"]), str(case["code"])
    if not in_card(kind, code):
        return
    signature = str(case["signature"])
    entry = entries.setdefault(signature, Entry(signature, kind, code))
    entry.public = entry.public and bool(case.get("public", True))
    entry.times.update(str(when) for when in case["times"] if str(when) >= since)


def in_card(kind: str, code: str) -> bool:
    """Серии «глух» и лишние слова рядом с командой — почти всегда речь в комнате: только в журнал."""
    if kind == lc.CASE_SERIES:
        return code.startswith("no_speech:")
    return not (kind == lc.CASE_ODD and code.startswith("missing=-;"))


def reached(kind: str, times: Iterable[str]) -> bool:
    """Набрал ли кейс порог: повторяется, а не случился разом."""
    kept = set(times)
    days = {when[:10] for when in kept}
    if kind == lc.CASE_CANNOT:
        return len(days) >= MIN_DAYS or len(kept) >= MIN_TIMES
    return len(kept) >= MIN_TIMES and len(days) >= MIN_DAYS


# --- строки карточки ---
@dataclass(frozen=True)
class Row:
    """Строка карточки: ``box`` — галочка (``None`` — строка без неё), ``done`` — когда разобрали, ``since`` — после
    какого разбора кейс вернулся, ``note`` — дописка человека."""

    kind: str
    signature: str
    words: str
    box: Optional[bool] = None
    done: str = ""
    since: str = ""
    note: str = ""

    def line(self) -> str:
        box = "" if self.box is None else ("[x] " if self.box else "[ ] ")
        when = f" done:{self.done}" if self.done else (f" since:{self.since}" if self.since else "")
        note = f" {self.note}" if self.note else ""
        return f"- {box}{self.words} <!-- lw:{self.kind}:{self.signature}{when} -->{note}"


_ROW = re.compile(
    r"^\s*[-*] (?:\[(?P<box>[ xX])\] )?(?P<words>\*\*.*?)\s*"
    r"<!-- lw:(?P<kind>[a-z_]+):(?P<signature>[0-9a-f]{12})(?: (?P<mark>done|since):(?P<when>[0-9TZ:-]+))? -->"
    r"[ \t]*(?P<note>.*?)\s*$"
)


def read_rows(body: str) -> Dict[str, Row]:
    """Строки из тела карточки, какими их оставили смотритель и люди."""
    rows: Dict[str, Row] = {}
    for line in body.splitlines():
        found = _ROW.match(line)
        if not found:
            continue
        got = found.groupdict()
        box = None if got["box"] is None else got["box"] != " "
        when = {got["mark"]: got["when"]} if got["mark"] else {}
        rows[got["signature"]] = Row(got["kind"], got["signature"], got["words"], box, note=got["note"], **when)
    return rows


def decided(row: Row, now: str, closed_at: str) -> Row:
    """Что решил человек с прошлого раза: галочка или закрытая карточка — разобрано, снятая галочка — считать заново."""
    if row.box is None:
        return row
    if row.box:
        return replace(row, done=row.done or now, since="")
    if closed_at:
        return replace(row, box=True, done=closed_at, since="")
    return replace(row, done="") if row.done else row


@dataclass
class Sheet:
    """Разложенные строки: ждут разбора, разобраны, ниже порога."""

    active: List[Row] = field(default_factory=list)
    done: List[Row] = field(default_factory=list)
    below: List[Row] = field(default_factory=list)
    #: Разовые случаи: в карточке — только числом.
    rare: int = 0


def lay_out(entries: Dict[str, Entry], rows: Dict[str, Row], now: str) -> Sheet:
    """Кейсы журнала и прежние строки → новые строки. ``rows`` — уже после :func:`decided`."""
    sheet = Sheet()
    order = sorted(entries.values(), key=lambda entry: (-len(entry.times), entry.kind, entry.code))
    for entry in order:
        _place(sheet, entry, rows.get(entry.signature))
    for row in rows.values():
        if row.signature not in entries:
            _keep(sheet, row)
    oldest = _ago(now, KEEP_DONE_DAYS)
    sheet.done = sorted((row for row in sheet.done if row.done >= oldest), key=lambda row: row.done, reverse=True)
    return sheet


def _place(sheet: Sheet, entry: Entry, row: Optional[Row]) -> None:
    since = (row.done or row.since) if row else ""
    times = sorted(when for when in entry.times if when > since)
    note = row.note if row else ""
    words = f"**{lw.title(entry.kind, entry.code, entry.public)}** — {_counted(times, since)} `{entry.signature}`"
    if reached(entry.kind, times):
        sheet.active.append(Row(entry.kind, entry.signature, words, False, since=since, note=note))
    elif row and (row.done or _waits(row)):
        _keep(sheet, row)
    elif note or len(times) > 1 or (times and entry.kind == lc.CASE_CANNOT):
        sheet.below.append(Row(entry.kind, entry.signature, words, since=since, note=note))
    elif times:
        sheet.rare += 1


def _keep(sheet: Sheet, row: Row) -> None:
    """Строка без новых случаев: разобранная и ждущая решения просьба остаются как были, сбой уходит."""
    if row.done:
        sheet.done.append(row)
    elif _waits(row):
        sheet.active.append(row)


def _waits(row: Row) -> bool:
    return row.box is False and row.kind == lc.CASE_CANNOT


def _counted(times: Sequence[str], since: str) -> str:
    """``6 раз (17.12, 18.12), последний 18.12 01:41 UTC``; у вернувшейся строки — «снова»."""
    if not times:
        return "новых случаев нет"
    days = sorted({when[:10] for when in times})
    shown = [_day(day) for day in days] if len(days) <= 4 else [f"{_day(days[0])}–{_day(days[-1])}, {len(days)} дней"]
    again = "снова " if since else ""
    last = times[-1]
    return f"{again}{len(times)} {_plural(len(times))} ({', '.join(shown)}), последний {_day(last)} {last[11:16]} UTC"


def _day(when: str) -> str:
    return f"{when[8:10]}.{when[5:7]}"


def _plural(number: int) -> str:
    return "раза" if number % 10 in (2, 3, 4) and number % 100 not in (12, 13, 14) else "раз"


def _ago(now: str, days: int) -> str:
    return _iso(datetime.strptime(now, lc.ISO).replace(tzinfo=timezone.utc) - timedelta(days=days))


def _iso(when: datetime) -> str:
    return when.strftime(lc.ISO)


# --- тело ---
def render(sheet: Sheet, now: str) -> str:
    """Тело карточки. Не влезает — «ниже порога» уходит первым."""
    body = _render(sheet, now)
    return body if len(body) <= MAX_BODY else _render(replace(sheet, below=[]), now)


def _render(sheet: Sheet, now: str) -> str:
    out = [MARK, INTRO, ""]
    for heading, kinds in SECTIONS:
        lines = [row.line() for row in sheet.active if row.kind in kinds]
        if lines:
            out += [f"## {heading}", "", *lines, ""]
    if not sheet.active:
        out += ["Разбирать нечего.", ""]
    out += _folded("Разобрано", [row.line() for row in sheet.done])
    below = sorted(sheet.below, key=lambda row: not row.note)  # строки с допиской человека — вперёд
    lines = [row.line() for row in below[:MAX_BELOW]]
    more = len(below) - len(lines) + sheet.rare
    if more:
        lines.append(f"- и ещё {more} — только в журнале")
    out += _folded("Ниже порога", lines, len(below) + sheet.rare)
    out.append(f"Обновлено {_day(now)} {now[11:16]} UTC, окно {WINDOW_DAYS} дней.")
    return "\n".join(out) + "\n"


def _folded(heading: str, lines: Sequence[str], total: Optional[int] = None) -> List[str]:
    if not lines:
        return []
    count = len(lines) if total is None else total
    return ["<details>", f"<summary>{heading}: {count}</summary>", "", *lines, "", "</details>", ""]


# --- карточка на GitHub ---
@dataclass(frozen=True)
class Card:
    number: int
    is_open: bool
    body: str
    closed_at: str


def call_gh(args: Sequence[str], stdin: str = "") -> str:
    done = subprocess.run(["gh", *args], input=stdin, capture_output=True, text=True, encoding="utf-8", timeout=60)
    if done.returncode != 0:
        raise SystemExit(f"gh {' '.join(args[:3])}: код {done.returncode}: {done.stderr.strip()[:300]}")
    return done.stdout


def find_card(gh: Gh, repo: str) -> Optional[Card]:
    """Карточка с нашей меткой в теле: открытая, а нет такой — последняя закрытая."""
    listed = json.loads(gh(["api", f"repos/{repo}/issues?labels={LABEL}&state=all&per_page=50"], ""))
    cards = [
        Card(item["number"], item["state"] == "open", item["body"], item.get("closed_at") or "")
        for item in listed
        if MARK in (item.get("body") or "") and "pull_request" not in item
    ]
    return max(cards, key=lambda card: (card.is_open, card.number), default=None)


def update(gh: Gh, repo: str, card: Optional[Card], sheet: Sheet, now: str) -> str:
    """Завести, обновить, открыть или закрыть карточку. Возвращает, что сделано, словами для журнала."""
    body = render(sheet, now)
    waiting = len(sheet.active)
    if card is None:
        return _create(gh, repo, body, waiting) if waiting else "карточки нет, и заводить нечего"
    if not card.is_open and not waiting:
        return f"#{card.number} закрыта, нового нет"
    target = f"repos/{repo}/issues/{card.number}"
    state = ["-f", f"state={'open' if waiting else 'closed'}"]
    if not waiting:
        state += ["-f", "state_reason=completed"]
    gh(["api", "-X", "PATCH", target, *state, "-F", "body=@-"], body)
    if card.is_open == bool(waiting):
        return f"#{card.number} обновлена, ждут разбора: {waiting}"
    comment = _returned(sheet.active) if waiting else ALL_DONE
    gh(["api", "-X", "POST", f"{target}/comments", "-F", "body=@-"], comment)
    return f"#{card.number} {'открыта снова, ждут разбора: ' + str(waiting) if waiting else 'закрыта, разобрано всё'}"


def _returned(active: Sequence[Row]) -> str:
    names = [row.words.split("**")[1] for row in active]
    return "Открываю снова, порог набрало:\n\n" + "\n".join(f"- {name}" for name in names)


def _create(gh: Gh, repo: str, body: str, waiting: int) -> str:
    about = "Повторяющиеся просьбы и сбои из журнала робота, ведёт смотритель логов"
    gh(["label", "create", LABEL, "-R", repo, "--force", "--color", "0E8A16", "--description", about], "")
    fields = ["-f", f"title={TITLE}", "-f", f"labels[]={LABEL}", "-F", "body=@-"]
    made = json.loads(gh(["api", "-X", "POST", f"repos/{repo}/issues", *fields], body))
    return f"#{made['number']} заведена, ждут разбора: {waiting}"


def run(journal_dir: Path, repo: str, apply: bool, now: str, gh: Gh = call_gh) -> int:
    """Журналы → карточка. Без ``apply`` только показывает тело. Код 1 — журналов нет вовсе."""
    entries, read = read_journals(journal_dir, _ago(now, WINDOW_DAYS))
    if not read:
        print(f"журналов кейсов в {journal_dir} нет: карточку не трогаю")
        return 1
    card = find_card(gh, repo)
    closed_at = card.closed_at if card and not card.is_open else ""
    rows = read_rows(card.body) if card else {}
    sheet = lay_out(entries, {key: decided(row, now, closed_at) for key, row in rows.items()}, now)
    if not apply:
        print(render(sheet, now))
        return 0
    print(f"карточка смотрителя: {update(gh, repo, card, sheet, now)}; журналов {read}")
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or "").split("\n\n")[0])
    parser.add_argument("--journal-dir", type=Path, required=True, help="каталог журналов log_watch.py --cases")
    parser.add_argument("--repo", default=REPO_SLUG)
    parser.add_argument("--apply", action="store_true", help="записать в GitHub (без флага — только показать)")
    args = parser.parse_args(argv)
    return run(args.journal_dir, args.repo, args.apply, _iso(datetime.now(tz=timezone.utc)))


if __name__ == "__main__":
    sys.exit(main())
