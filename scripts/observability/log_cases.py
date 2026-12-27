#!/usr/bin/env python3
"""Кейсы смотрителя логов (#4033): сбои, странные распознавания, отказы и «не умею», дедуп по сигнатуре.

Поверх детекторов ``scripts/dialog/turn_failures.py`` (их не трогает). Из строк берёт только коды: причину
серии, слова команды, которых не хватило или которые лишние, имя тула вне среза, отказ тула, исход хода, тему из
слов самого робота (``log_requests.py``). Фразу человека в кейс не кладёт. Сигнатура — sha256 от (вид,
нормализованный код, источник): одинаковые кейсы схлопываются в частоту и первое/последнее время. Длительность серии
в сигнатуру не входит (две серии одной причины — один кейс), в журнале остаётся самая длинная.

``times`` — время каждого случая вне окон харнесса: по ним карточка (``log_card.py``) считает просьбы людей, а не
сценарии марафона, и не считает дважды то, что попало в два соседних прогона.

Фраза целиком — только в приватный каталог и только из окна харнесса (``🧪 [e2e] e2e-БД: <файл>`` … ``off``).
Реплики людей мастерской в репо не попадают: журнал пишется вне репо, в сводке — счётчики и коды.
"""

from __future__ import annotations

import hashlib
import json
import re
import sys
from collections import Counter
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Set, Tuple

REPO = Path(__file__).resolve().parents[2]
for _pkg in ("rob_box_dialog",):
    _src = str(REPO / "src" / _pkg)
    if _src not in sys.path:
        sys.path.insert(0, _src)
sys.path.insert(0, str(REPO / "scripts" / "dialog"))
import log_requests as lr  # noqa: E402
import turn_failures as tf  # noqa: E402

from rob_box_dialog import knowledge as kn  # noqa: E402
from rob_box_dialog.grammar import match  # noqa: E402
from rob_box_dialog.heard import repair  # noqa: E402
from rob_box_dialog.session import SessionSnapshot  # noqa: E402
from rob_box_dialog.words import name_tokens  # noqa: E402

SCHEMA = 2
#: Время в журнале: строка сравнивается как время.
ISO = "%Y-%m-%dT%H:%M:%SZ"
CASE_SERIES, CASE_ODD, CASE_UNCOVERED = "series", "odd_stt", "uncovered"
#: Просили, а робот не умеет (код — тема); тул отказал (``<тул>:<код>``); облако распознавания не ответило; ход упал
#: или ответ модели чинил код.
CASE_CANNOT, CASE_REFUSED, CASE_STT_CLOUD, CASE_TURN = "cannot", "refused", "stt_cloud", "turn"
SOURCE_LOKI = "loki:voice-assistant"
#: Одна просьба даёт до двух строк с одной темой: ответ модели и он же в озвучке. С повтором в тот же миг — одна.
SAME_REQUEST_S = 60.0
#: Короткая фраза: длиннее — болтовня, где слово команды попалось по пути, а не искажение команды.
MAX_TOKENS = 6
#: Лишних слов больше двух — уже не «недослышал команду», а другая речь.
MAX_EXTRA = 2
#: Близким считается слово команды от 4 букв и ровно на одну правку (замена, вставка или пропуск).
NEAR_MIN = 4

_QUOTED = re.compile(r"'([^']*)'")
_ACCEPTED = "-> accepted"
_WIDENED = re.compile(r"tool_not_available → в запрос добавлены тулы \[([^\]]*)\]")
_TOOL_NAME = re.compile(r"'([A-Za-z_][A-Za-z0-9_]*)'")
_TURN_OUTCOME = re.compile(r"📊 \[turn\] turn_id=.*?\bstatus=(\S+) .*\breason=(\S+)")
#: Причины конца хода, где ответ модели не годился и его поправил код (ядро: ``command``, ``chain``, ``query``).
REPAIRED_PREFIXES: Tuple[str, ...] = ("invalid_salvaged:", "chain_salvaged:", "query_fallback:", "recognized:unknown")

_FILLER: Set[str] = {
    w.lower().replace("ё", "е") for w in (*kn.GRAMMAR_FILLER, *kn.STOP_LEAD_WORDS, *kn.ADDRESS_FILLER_WORDS)
}
_WAKE: Set[str] = {w.lower().replace("ё", "е") for w in (*kn.WAKE_SLIP_TARGETS, *kn.MUSIC_ADDRESS_WORDS)}
#: Разговор, в котором ничего не происходит: музыки нет, вопросов нет - команда понятна сама по себе.
_QUIET = SessionSnapshot(agent="personality", session_id="log-watch", epoch=0, started_at=0.0)


def _iso(ts: float) -> str:
    return datetime.fromtimestamp(ts, tz=timezone.utc).strftime(ISO)


def _signature(kind: str, code: str, source: str) -> str:
    raw = f"{kind}|{code}|{source}".encode("utf-8")
    return hashlib.sha256(raw).hexdigest()[:12]  # дедуп кейсов, не секрет


def command_lexicon() -> Tuple[str, ...]:
    """Ключевые слова команд из таблиц knowledge: точные формы и основы, без вейка и служебных."""
    forms = (
        *kn.STOP_WORDS,
        *kn.MUSIC_OFF_WORDS,
        *kn.MUSIC_MUTE_WORDS,
        *kn.YES_WORDS,
        *kn.NO_WORDS,
        *kn.MUSIC_AMBIGUOUS_WORDS,
        *kn.PLAY_VERBS,
    )
    stems = (
        *kn.MUSIC_STEMS,
        *kn.MUSIC_GROUP_EXTRA_STEMS,
        *kn.SILENCE_WORDS,
        *kn.UNSILENCE_WORDS,
        *(stem for stems in kn.VOLUME_STEMS.values() for stem in stems),
        *(word for words in kn.VOLUME_LEVEL_WORDS.values() for word in words),
        *kn.VOLUME_NOUN_STEMS,
        *kn.SHOW_QUEUE_VERB_STEMS,
        *kn.MOTION_VERB_STEMS,
        *kn.MOTION_TURN_STEMS,
    )
    seen: Dict[str, None] = {}
    for word in (*forms, *stems):
        norm = word.lower().replace("ё", "е")
        if norm and norm not in _FILLER and norm not in _WAKE and len(norm) >= 3:
            seen.setdefault(norm, None)
    return tuple(seen)


_LEXICON: Optional[Tuple[str, ...]] = None


def lexicon() -> Tuple[str, ...]:
    global _LEXICON
    if _LEXICON is None:
        _LEXICON = command_lexicon()
    return _LEXICON


def _one_off(left: str, right: str) -> bool:
    """Ровно одна правка: замена буквы, лишняя или пропущенная. Короткие слова не сравнивает."""
    if abs(len(left) - len(right)) > 1 or min(len(left), len(right)) < NEAR_MIN:
        return False
    if len(left) == len(right):
        return sum(a != b for a, b in zip(left, right)) == 1
    short, long = (left, right) if len(left) < len(right) else (right, left)
    skipped = False
    at = 0
    for ch in short:
        if at < len(long) and long[at] == ch:
            at += 1
            continue
        if skipped:
            return False
        skipped = True
        at += 1
        if at > len(long) or long[at - 1] == ch:
            return False
    return True


def _hits(tokens: Sequence[str]) -> Tuple[Tuple[str, ...], Set[str]]:
    """Слова команды, услышанные точно, и сами токены, которые их дали."""
    found: Dict[str, None] = {}
    matched: Set[str] = set()
    for token in tokens:
        for key in lexicon():
            if token == key or (len(key) >= NEAR_MIN and token.startswith(key) and len(token) - len(key) <= 3):
                found.setdefault(key, None)
                matched.add(token)
                break
    return tuple(sorted(found)), matched


def _near(tokens: Sequence[str], heard: Sequence[str]) -> Tuple[Tuple[str, str], ...]:
    """Недослышанные слова команды: токен на одну правку от словаря, сам в словарь не попал."""
    heard_set = set(heard)
    pairs: Dict[Tuple[str, str], None] = {}
    for token in tokens:
        if token in heard_set or token in _FILLER or token in _WAKE or len(token) < NEAR_MIN:
            continue
        for key in lexicon():
            if key not in heard_set and _one_off(token, key):
                pairs.setdefault((token, key), None)
    return tuple(sorted(pairs))


def _odd_code(tokens: Sequence[str]) -> Optional[str]:
    """Код странного распознавания или ``None``. Чистое слово команды и длинная болтовня — не кейс."""
    if not tokens or len(tokens) > MAX_TOKENS:
        return None
    heard, matched = _hits(tokens)
    near = _near(tokens, heard)
    extra = tuple(sorted(t for t in tokens if t not in matched and t not in _FILLER and t not in _WAKE))
    if not heard and not near:
        return None
    if not extra and not near:
        return None
    if len(extra) > MAX_EXTRA:
        return None
    missing = tuple(sorted({key for _, key in near}))
    extra_n = len(extra) - len(near)
    return f"missing={','.join(missing) or '-'};extra={extra_n};heard={','.join(heard) or '-'}"


def _misheard(text: str) -> Optional[str]:
    """Код странного распознавания принятой фразы - такой, какой она дошла до робота: без обращения и с починкой ядра
    (``heard.repair``: «говорю нормально» - это «говори нормально»). Команду, которую ядро поняло само, без модели,
    робот расслышал: в карточку #7152 такие шли и после починки."""
    words = text.split()
    while words and set(name_tokens(words[0])) <= _WAKE:
        words = words[1:]
    heard = repair(" ".join(words)).text
    return None if match(heard, _QUIET) is not None else _odd_code(name_tokens(heard))


def _widened_tools(line: str) -> Tuple[str, ...]:
    found = _WIDENED.search(line)
    if not found:
        return ()
    return tuple(sorted(set(_TOOL_NAME.findall(found.group(1)))))


def _accepted_text(line: str) -> str:
    """Текст принятой фразы из ``-> accepted '...'``; пусто, если кавычек нет."""
    if _ACCEPTED not in line:
        return ""
    found = _QUOTED.search(line.split(_ACCEPTED, 1)[1])
    return found.group(1) if found else ""


@dataclass(frozen=True)
class Found:
    """Один случай до дедупа. ``sample`` — фраза человека; ``public`` — код можно показать вне хоста."""

    kind: str
    code: str
    ts: float
    sample: str = ""
    duration: int = 0
    public: bool = True


@dataclass
class Case:
    """Кейс после дедупа: вид, код без текста, источник, частота, время случаев; ``times`` — только вне харнесса."""

    kind: str
    code: str
    source: str
    count: int = 0
    first_ts: float = 0.0
    last_ts: float = 0.0
    duration_s: int = 0
    signature: str = ""
    public: bool = True
    times: List[float] = field(default_factory=list)
    samples: List[str] = field(default_factory=list)

    def add(self, found: Found, harness: bool) -> None:
        """Случай в кейс. Фраза запоминается только из окна харнесса, время для карточки — только вне его."""
        if not self.count:
            self.first_ts = found.ts
        self.count += 1
        self.last_ts = found.ts
        self.duration_s = max(self.duration_s, found.duration)
        self.public = self.public and found.public
        if not harness:
            self.times.append(found.ts)
        elif found.sample and found.sample not in self.samples:
            self.samples.append(found.sample)

    def as_dict(self, with_samples: bool) -> Dict[str, object]:
        out: Dict[str, object] = {
            "signature": self.signature,
            "kind": self.kind,
            "code": self.code,
            "source": self.source,
            "count": self.count,
            "first_utc": _iso(self.first_ts),
            "last_utc": _iso(self.last_ts),
            "public": self.public,
            "times": sorted({_iso(ts) for ts in self.times}),
        }
        if self.duration_s:
            out["duration_s"] = self.duration_s
        if with_samples and self.samples:
            out["samples"] = list(self.samples)
        return out


def _series_cases(verdicts: Sequence[tf.Verdict]) -> List[Found]:
    """Серия сбоя: вид, причина без длительности (она не в сигнатуре), время конца, длина серии."""
    out: List[Found] = []
    for verdict in verdicts:
        if verdict.kind == tf.DEAF:
            duration = max(0, int(round(verdict.ts - verdict.since))) if verdict.since else 0
            out.append(Found(CASE_SERIES, f"deaf:{verdict.reason}", verdict.ts, duration=duration))
        elif verdict.kind == tf.NO_SPEECH:
            out.append(Found(CASE_SERIES, f"no_speech:{verdict.reason}", verdict.ts))
    return out


def _saw_stack(lines: Iterable[str]) -> bool:
    """Есть ли в окне хоть одна строка голосового стека: пустое окно — не «0 кейсов»."""
    return any("[stt_attempt]" in line or "[dialog_node]" in line for line in lines)


def _line_cases(lines: Iterable[str]) -> List[Found]:
    """Кейсы строк. Ответ модели (``LLM RESPONSE``) метки времени не несёт — берётся время строки перед ним."""
    out: List[Found] = []
    asked: Dict[str, float] = {}
    ts: Optional[float] = None
    for line in lines:
        stamp = tf._TS.search(line)  # noqa: SLF001 - та же метка времени, что у детекторов
        ts = float(stamp.group(1)) if stamp else ts
        if ts is None:
            continue
        if stamp:
            out.extend(_coded(line, ts))
        out.extend(_asked(line, ts, asked))
    return out


def _coded(line: str, ts: float) -> List[Found]:
    """Кейсы из кодов строки: тул вне среза, отказ тула, исход хода, распознавание."""
    out: List[Found] = []
    tools = _widened_tools(line)
    if tools:
        out.append(Found(CASE_UNCOVERED, f"tool_not_available:{','.join(tools)}", ts))
    refused = lr.refusal(line)
    if refused:
        out.append(Found(CASE_REFUSED, refused, ts))
    outcome = _turn_code(line)
    if outcome:
        out.append(Found(CASE_TURN, outcome, ts))
    attempt = tf._STT_ATTEMPT.search(line)  # noqa: SLF001 - тот же разбор попытки, что у детекторов
    if attempt and tf.stt_cloud_failed(attempt.group(1)):
        out.append(Found(CASE_STT_CLOUD, "no_answer", ts))
    text = _accepted_text(line)
    code = _misheard(text) if text else None
    if code is not None:
        out.append(Found(CASE_ODD, code, ts, sample=text))
    return out


def _turn_code(line: str) -> Optional[str]:
    """``failed:<причина>`` упавшего хода, ``repaired:<причина>`` — ответ модели поправил код; иначе ``None``."""
    found = _TURN_OUTCOME.search(line)
    if not found:
        return None
    status, reason = found.groups()
    if status == "failed":
        return f"failed:{reason}"
    return f"repaired:{reason}" if reason.startswith(REPAIRED_PREFIXES) else None


def _asked(line: str, ts: float, asked: Dict[str, float]) -> List[Found]:
    """Темы «не умею» из слов робота. ``asked`` — когда тема звучала последний раз: повтор за минуту не считается."""
    out: List[Found] = []
    for reply in lr.said(line):
        for topic in lr.topics(reply):
            before = asked.get(topic.text)
            asked[topic.text] = ts
            if before is None or ts - before > SAME_REQUEST_S:
                out.append(Found(CASE_CANNOT, topic.text, ts, public=topic.public))
    return out


def build_cases(lines: Iterable[str]) -> Tuple[List[Case], bool]:
    """Строки окна → кейсы по сигнатуре и признак окна харнесса."""
    kept = list(lines)
    windows = lr.harness_windows(kept)
    grouped: Dict[str, Case] = {}
    for found in [*_series_cases(tf.detect(tf.events_from_log(kept))), *_line_cases(kept)]:
        signature = _signature(found.kind, found.code, SOURCE_LOKI)
        case = grouped.setdefault(signature, Case(found.kind, found.code, SOURCE_LOKI, signature=signature))
        case.add(found, any(start <= found.ts <= end for start, end in windows))
    cases = sorted(grouped.values(), key=lambda c: (-c.count, c.kind, c.code))
    return cases, bool(windows)


def cases_summary(lines: Iterable[str], start_s: float, end_s: float, min_count: int = 1) -> Dict[str, object]:
    """Сводка кейсов: только счётчики и коды. Нет строк стека → ``status=no_events``."""
    kept = list(lines)
    cases, harness = build_cases(kept)
    shown = [c for c in cases if c.count >= min_count]
    by_kind = Counter(c.kind for c in shown)
    return {
        "schema": SCHEMA,
        "mode": "cases",
        "window": {"start_utc": _iso(start_s), "end_utc": _iso(end_s)},
        "status": "ok" if shown or _saw_stack(kept) else "no_events",
        "harness_window": harness,
        "cases": {
            "total": len(shown),
            "by_kind": dict(sorted(by_kind.items())),
            "items": [c.as_dict(False) for c in shown],
        },
    }


def render_cases(summary: Dict[str, object]) -> str:
    """Короткий текст кейсов. Пустое окно — «событий нет», а не «0 кейсов»."""
    win = summary["window"]
    head = f"Смотритель логов, кейсы, {win['start_utc']} - {win['end_utc']} UTC"
    if summary["status"] == "no_events":
        return f"{head}\nСобытий голосового стека за окно нет: кейсов не считаю."
    cases = summary["cases"]
    out = [head, f"Кейсов {cases['total']} ({_counts(cases['by_kind'])})."]
    for item in cases["items"]:
        span = f" duration_s={item['duration_s']}" if item.get("duration_s") else ""
        out.append(
            f"- {item['signature']} {item['kind']} x{item['count']} {item['code']}{span} "
            f"{item['first_utc']}..{item['last_utc']}"
        )
    if not cases["items"]:
        out.append("Кейсов по порогу нет.")
    return "\n".join(out)


def _counts(by_kind: Dict[str, int]) -> str:
    return ", ".join(f"{k}={v}" for k, v in by_kind.items()) or "нет"


def write_journal(cases: Sequence[Case], journal_dir: Path, harness: bool, private_dir: Optional[Path]) -> Path:
    """Журнал вне репо: markdown и JSON, только счётчики и коды. Фразы — в ``private_dir`` и только из окна харнесса."""
    journal_dir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now(tz=timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    payload = {"schema": SCHEMA, "written_utc": stamp, "cases": [c.as_dict(False) for c in cases]}
    path = journal_dir / f"cases-{stamp}.json"
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    lines = [f"# Кейсы смотрителя {stamp}", ""]
    for case in cases:
        lines.append(f"- `{case.signature}` {case.kind} x{case.count} `{case.code}` {_iso(case.first_ts)}")
    (journal_dir / f"cases-{stamp}.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    if private_dir is not None and harness:
        _write_private(cases, private_dir, stamp)
    return path


def _write_private(cases: Sequence[Case], private_dir: Path, stamp: str) -> None:
    private_dir.mkdir(parents=True, exist_ok=True)
    rows = [{"signature": c.signature, "samples": c.samples} for c in cases if c.samples]
    (private_dir / f"samples-{stamp}.json").write_text(
        json.dumps(rows, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
