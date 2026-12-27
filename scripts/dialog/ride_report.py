#!/usr/bin/env python3
"""Поездка по журналу робота: что и когда он говорил, сколько молчал и чем занимал паузу (ADR-0165 §9.5).

    python scripts/dialog/ride_report.py <журнал voice-assistant>
    python scripts/dialog/ride_report.py --since 2026-12-27T05:44:00Z --until 2026-12-27T05:48:00Z   # из Loki мастерской

Меряет то, что слышит человек: тишину от конца одной реплики до начала следующей (``SpeechEvent`` владельца речи), а не
расстояние между строками журнала. Печатает ленту - слова человека, реплики робота с длиной, шаги вереницы, лица пауз - и
самые долгие паузы. Пороги слов по дороге (``CHAIN_AWKWARD_PAUSE_S``, ``CHAIN_COMMENT_EVERY_S``) судят по этим числам: на
объезде 23.12.2026 робот молчал до 344 с, после слов по дороге (27.12.2026) - до 22 с.

Журнал - тот же, что у ``turn_metrics.py`` (``logparse``); только чтение.
"""

from __future__ import annotations

import argparse
import re
import sys
import tempfile
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

REPO = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(REPO / "scripts" / "dialog"), str(REPO / "scripts" / "observability")]
import logparse  # noqa: E402

#: Паузу длиннее стольких секунд человек замечает: их число - в итоге.
LONG_S = 10.0
#: Сколько самых долгих пауз печатать.
SHOWN = 12
SPEECH = re.compile(r"SpeechEvent (?P<kind>started|finished|cancelled) speech_id=(?P<id>\S+)")
TEXT = re.compile(r"TTS: speech_id=(?P<id>[^,]+),.*?text='(?P<text>.*)'\s*$")
LINES = r"SpeechEvent (started|finished|cancelled)|TTS: speech_id=|вереница|лицо вереницы|STT:"


@dataclass(frozen=True)
class Said:
    """Реплика робота: когда зазвучала и отзвучала, с."""

    start: float
    end: float
    text: str


@dataclass(frozen=True)
class Pause:
    """Тишина между репликами: ``faces`` - сколько лиц показал, ``then`` - чем её кончил."""

    start: float
    end: float
    faces: int
    then: str

    @property
    def seconds(self) -> float:
        return self.end - self.start


def speeches(lines: Sequence[logparse.LogLine]) -> List[Said]:
    """Реплики по событиям речи; не дозвучала к концу журнала - её нет."""
    texts, begun, said = {}, {}, []
    for line in lines:
        text, event = TEXT.search(line.msg), SPEECH.search(line.msg)
        if text:
            texts[text["id"]] = text["text"]
        elif event and line.ts is not None and event["kind"] == "started":
            begun.setdefault(event["id"], line.ts)
        elif event and line.ts is not None and event["id"] in begun:
            said.append(Said(begun.pop(event["id"]), line.ts, texts.get(event["id"], "?")))
    return sorted(said, key=lambda item: item.start)


def around(lines: Sequence[logparse.LogLine]) -> List[Tuple[float, str]]:
    """Что было рядом с речью: слова человека, шаги вереницы, лица пауз."""
    rows = []
    for line in lines:
        if line.ts is None:
            continue
        if logparse.STT_MARK in line.msg:
            rows.append((line.ts, "человек: " + line.msg.split(logparse.STT_MARK, 1)[1].strip()))
        elif "вереница" in line.msg or "лицо вереницы" in line.msg:
            rows.append((line.ts, line.msg.split("[turn-v2] ", 1)[-1]))
    return rows


def pauses(said: Sequence[Said], rows: Sequence[Tuple[float, str]]) -> List[Pause]:
    """Паузы между репликами по порядку; реплики внахлёст паузы не дают."""
    faces, out = [at for at, text in rows if text.startswith("лицо вереницы")], []
    quiet_from = said[0].end if said else 0.0
    for item in said[1:]:
        if item.start > quiet_from:
            shown = sum(quiet_from <= at <= item.start for at in faces)
            out.append(Pause(quiet_from, item.start, shown, item.text))
        quiet_from = max(quiet_from, item.end)
    return out


def clock(at: float) -> str:
    return datetime.fromtimestamp(at, timezone.utc).strftime("%H:%M:%S")


def render(lines: Sequence[logparse.LogLine]) -> str:
    said, rows = speeches(lines), around(lines)
    if not said:
        return "речи в журнале нет"
    silent = pauses(said, rows)
    tape = [(at, text[:150]) for at, text in rows]
    tape += [(item.start, f"  робот: {item.text[:110]}  ({item.end - item.start:.0f} с)") for item in said]
    total, spoken = said[-1].end - said[0].start, sum(item.end - item.start for item in said)
    out = [f"{clock(at)} {text}" for at, text in sorted(tape)]
    out += ["", f"всего {total:.0f} с, речи {spoken:.0f} с, пауз длиннее {LONG_S:.0f} с: "
                f"{sum(item.seconds > LONG_S for item in silent)}"]
    out += [f"  молчал {item.seconds:4.0f} с  {clock(item.start)}–{clock(item.end)}, лиц {item.faces}; потом «{item.then[:70]}»"
            for item in sorted(silent, key=lambda pause: -pause.seconds)[:SHOWN]]
    return "\n".join(out)


def moment(text: str) -> float:
    return datetime.fromisoformat(text.replace("Z", "+00:00")).timestamp()


def from_loki(since: str, until: str) -> List[logparse.LogLine]:
    """Окно журнала из Loki мастерской (``log_watch.fetch_lines``)."""
    import log_watch  # noqa: PLC0415 - сеть нужна только здесь

    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / "voice-assistant.log"
        path.write_text("\n".join(log_watch.fetch_lines(moment(since), moment(until), line_filter=LINES)), encoding="utf-8")
        return logparse.read_lines(path)


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("log", nargs="?", type=Path, help="журнал voice-assistant (docker logs)")
    ap.add_argument("--since", help="начало окна Loki, UTC: 2026-12-27T05:44:00Z")
    ap.add_argument("--until", help="конец окна Loki, UTC")
    args = ap.parse_args(argv)
    if args.log is None and not (args.since and args.until):
        ap.error("нужен файл журнала или --since и --until")
    sys.stdout.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    print(render(logparse.read_lines(args.log) if args.log is not None else from_loki(args.since, args.until)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
