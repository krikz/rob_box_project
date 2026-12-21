#!/usr/bin/env python3
"""Сверка пробы хода диалога по её следам: что дошло от реплики до речи (#6302).

Читает каталог, который проба наполнила (``TURN_TRIAL_OUT``): журнал штатного запуска голоса, события тем
(``turn_events.jsonl``), журнал подставных облаков, итог шагов и коды выхода соседних контейнеров. Печатает строку на
проверку (``OK``, ``ОТКАЗ`` или ``ЗАМЕЧ`` — замечание, итог не меняет) и итог: ``ПРОБА ХОДА: OK`` (код 0) или
``ПРОБА ХОДА: ОТКАЗ`` (код 1). Диалог не поднялся вовсе — код 2.

Что проверяет:

* узлы голоса: каждый стартовал один раз и ни один не упал; узел, которого launch добил SIGTERM через пять секунд
  после SIGINT, — замечание, а не отказ (на занятой машине так бывает и у здорового узла; на роботе за шесть суток
  так кончились 4 остановки из 238);
* трасс Python нет ни в журнале голоса, ни в журналах соседних контейнеров;
* каждая реплика человека из плана кончилась ходом Личности ``done / finished``;
* каждая реплика робота (``SpeechRequest``) дошла до ``finished``: синтез, очередь воспроизведения, динамик или шлем;
* каждый вызов тула получил ответ, успешных — не меньше, чем шагов плана с тулом;
* ТАРС: на каждую команду оператора пришёл ``/avatar/command_result`` с ``ok``, звук ушёл в ``/avatar/tts/audio``;
* Telegram: бот забрал оба сообщения человека и отправил на каждое ответ;
* соседние контейнеры и штатный вход голоса остановились с кодом 0.

Проверки ТАРС и Telegram идут, только если в плане были их шаги. Docker и ROS сверке не нужны.

Запуск: ``check.py <каталог следов>``
"""

from __future__ import annotations

import json
import re
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Iterable, List, Mapping, Sequence

from fake_services import JOURNAL_NAME, TELEGRAM_GO_MARK, TELEGRAM_TEXTS

TRACEBACK = "Traceback (most recent call last)"
#: ``SpeechEvent.kind``: конец жизни реплики.
KIND_FINISHED, KIND_CANCELLED, KIND_REJECTED = 4, 5, 7
STARTED = re.compile(r"\[INFO\] \[([\w.-]+?)-\d+\]: process started with pid")
CLEAN = re.compile(r"\[INFO\] \[([\w.-]+?)-\d+\]: process has finished cleanly")
DIED = re.compile(r"\[ERROR\] \[([\w.-]+?)-\d+\]: process has died \[pid \d+, exit code (-?\d+)")
#: Код выхода узла, которого launch добил SIGTERM, не дождавшись выхода по SIGINT.
SIGTERM_CODE = "-15"
ANSI = re.compile(r"\x1b\[[0-9;]*m")
#: Узлы, без которых хода нет: их отсутствие среди стартовавших — отказ.
CORE_NODES = ("dialog_node", "tts_node", "stt_node", "mcp_server")
#: Строка хода Telegram («Думаю…») идёт курсивом и ответом не считается.
PROGRESS_PREFIX = "<i>"


@dataclass(frozen=True)
class Check:
    """Строка сверки. ``note`` — замечание: печатается, но пробу не роняет."""

    name: str
    ok: bool
    detail: str
    note: bool = False


@dataclass(frozen=True)
class Traces:
    """Следы пробы: всё, что нужно сверке, уже прочитанное."""

    plan: Mapping[str, Any]
    voice_log: str
    events: Sequence[Mapping[str, Any]]
    clouds: Sequence[Mapping[str, Any]]
    summary: Mapping[str, Any]
    sides: Mapping[str, Mapping[str, Any]]
    side_logs: Mapping[str, str]


def _json_lines(path: Path) -> List[Dict[str, Any]]:
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def _json(path: Path, default: Any) -> Any:
    return json.loads(path.read_text(encoding="utf-8")) if path.exists() else default


def read_traces(out: Path) -> Traces:
    sides = _json(out / "sides.json", {})
    logs = {name: ANSI.sub("", (out / f"{name}.log").read_text(encoding="utf-8", errors="replace"))
            for name in sides if (out / f"{name}.log").exists()}
    voice_log = out / "voice.log"
    return Traces(
        plan=_json(out / "plan.json", {"steps": []}),
        voice_log=ANSI.sub("", voice_log.read_text(encoding="utf-8", errors="replace")) if voice_log.exists() else "",
        events=_json_lines(out / "turn_events.jsonl"),
        clouds=_json_lines(out / JOURNAL_NAME),
        summary=_json(out / "summary.json", {"steps": []}),
        sides=sides,
        side_logs=logs,
    )


def _of(events: Iterable[Mapping[str, Any]], topic: str) -> List[Mapping[str, Any]]:
    return [event["data"] for event in events if event["topic"] == topic]


def _driver(events: Iterable[Mapping[str, Any]], kind: str) -> List[Mapping[str, Any]]:
    return [data for data in _of(events, "driver") if data.get("event") == kind]


def _string_json(messages: Iterable[Mapping[str, Any]]) -> List[Dict[str, Any]]:
    """JSON из ``std_msgs/String``; строка, обрезанная узлом пробы (длиннее его предела), пропускается."""
    parsed = []
    for message in messages:
        try:
            parsed.append(json.loads(message["data"]))
        except ValueError:
            continue
    return parsed


def check_nodes(voice_log: str) -> List[Check]:
    started = STARTED.findall(voice_log)
    clean, died = CLEAN.findall(voice_log), DIED.findall(voice_log)
    repeated = sorted({name for name in started if started.count(name) > 1})
    missing = [name for name in CORE_NODES if name not in started]
    crashed = sorted({f"{name} (код {code})" for name, code in died if code != SIGTERM_CODE})
    terminated = sorted({name for name, code in died if code == SIGTERM_CODE})
    unfinished = sorted(set(started) - set(clean) - {name for name, _code in died})
    checks = [
        Check("узлы голоса стартовали по одному разу", bool(started) and not repeated and not missing,
              f"узлов {len(set(started))}; перезапускались: {repeated or 'нет'}; не стартовали: {missing or 'нет'}"),
        Check("узлы голоса не падали и остановились", bool(started) and not crashed and not unfinished,
              f"вышли сами {len(clean)} из {len(set(started))}; упали: {crashed or 'нет'}; "
              f"не остановились: {unfinished or 'нет'}"),
    ]
    if terminated:
        checks.append(Check("узлы, добитые SIGTERM через 5 с после SIGINT", True, f"{terminated}: на занятой машине "
                            "бывает; тот же узел при повторе на свободной — разобраться", note=True))
    return checks


def check_tracebacks(traces: Traces) -> Check:
    counts = {"voice": traces.voice_log.count(TRACEBACK)}
    counts.update({name: log.count(TRACEBACK) for name, log in traces.side_logs.items()})
    dirty = {name: count for name, count in counts.items() if count}
    return Check("трасс Python нет", not dirty, f"по журналам: {counts}")


def check_voice_turns(traces: Traces) -> Check:
    asked = sum(1 for step in traces.plan["steps"] if "say" in step)
    done = [event for event in _of(traces.events, "/dialog/turn_event")
            if event["agent"] == "personality" and event["stage"] == "done"]
    finished = [event for event in done if event["status"] == "finished"]
    return Check("реплики человека кончились ходом Личности", len(finished) >= asked and len(done) == len(finished),
                 f"реплик {asked}, ходов finished {len(finished)}, прочих исходов {len(done) - len(finished)}")


def check_speech(traces: Traces) -> Check:
    requests = {request["speech_id"]: request["text"] for request in _of(traces.events, "/voice/speech/request")
                if request.get("commit", True)}
    ends: Dict[str, int] = {}
    for event in _of(traces.events, "/voice/speech/event"):
        if event["kind"] in (KIND_FINISHED, KIND_CANCELLED, KIND_REJECTED):
            ends[event["speech_id"]] = event["kind"]
    unfinished = [text[:40] for speech_id, text in requests.items() if ends.get(speech_id) != KIND_FINISHED]
    return Check("реплики робота прозвучали до конца", bool(requests) and not unfinished,
                 f"реплик {len(requests)}, не дошли до finished: {unfinished or 'нет'}")


def check_tools(traces: Traces) -> Check:
    asked = sum(1 for step in traces.plan["steps"] if step.get("tool"))
    asked += 1 if _telegram_on(traces.plan) else 0
    calls = {call["request_id"] for call in _string_json(_of(traces.events, "/mcp/execute"))}
    results = _string_json(_of(traces.events, "/mcp/result"))
    answered = {result["request_id"] for result in results}
    succeeded = sum(1 for result in results if result["result"].get("success"))
    return Check("вызовы тулов получили ответ", calls <= answered and succeeded >= asked,
                 f"шагов с тулом {asked}, вызовов {len(calls)}, без ответа {len(calls - answered)}, "
                 f"успешных {succeeded}")


def check_tars(traces: Traces) -> List[Check]:
    asked = [step for step in traces.plan["steps"] if "tars" in step]
    if not asked:
        return []
    results = _string_json(_of(traces.events, "/avatar/command_result"))
    good = [result for result in results if result.get("ok")]
    with_tools = [result for result in good
                  if any(call.get("status") == "done" for call in result.get("tool_calls", []))]
    wanted_tools = sum(1 for step in asked if step.get("tool"))
    audio = [event for event in traces.events if event["topic"] == "/avatar/tts/audio"]
    return [
        Check("ТАРС ответил на команды оператора", len(good) >= len(asked) and len(with_tools) >= wanted_tools,
              f"команд {len(asked)}, ответов ok {len(good)}, с исполненным тулом {len(with_tools)}"),
        Check("ответ ТАРС ушёл звуком в шлем", bool(audio),
              f"сообщений /avatar/tts/audio: {'есть' if audio else 'нет'}"),
    ]


def _telegram_on(plan: Mapping[str, Any]) -> bool:
    return any(step.get("mark") == TELEGRAM_GO_MARK for step in plan["steps"])


def check_telegram(traces: Traces) -> List[Check]:
    if not _telegram_on(traces.plan):
        return []
    calls = [record for record in traces.clouds if record.get("service") == "telegram"]
    taken = {update["message"]["text"] for record in calls for update in record.get("result") or []}
    replies = [record for record in calls
               if record["path"].endswith("/sendRichMessage")
               or (record["path"].endswith("/sendMessage")
                   and not record["fields"].get("text", "").startswith(PROGRESS_PREFIX))]
    answered = taken == set(TELEGRAM_TEXTS) and len(replies) >= len(taken)
    return [Check("бот Telegram забрал сообщения и ответил", answered,
                  f"сообщений человека {len(taken)} из {len(TELEGRAM_TEXTS)}, ответов {len(replies)}")]


def check_stops(traces: Traces) -> List[Check]:
    voice = next((step for step in traces.summary["steps"] if step["step"] == "voice_stopped"), {})
    checks = [Check("штатный вход голоса вышел с кодом 0", voice.get("rc") == 0,
                    f"код {voice.get('rc')}, {voice.get('seconds')} с после SIGINT")]
    if traces.sides:
        bad = {name: side for name, side in traces.sides.items() if side.get("exit_code") != 0 or side.get("oom")}
        checks.append(Check("соседние контейнеры остановились с кодом 0", not bad,
                            f"контейнеров {len(traces.sides)}, с отказом: {bad or 'нет'}"))
    return checks


def verdict(traces: Traces) -> List[Check]:
    """Все проверки пробы по порядку хода: запуск, реплики, речь, тулы, ТАРС, Telegram, остановка."""
    return [
        *check_nodes(traces.voice_log),
        check_tracebacks(traces),
        check_voice_turns(traces),
        check_speech(traces),
        check_tools(traces),
        *check_tars(traces),
        *check_telegram(traces),
        *check_stops(traces),
    ]


def main(argv: Sequence[str]) -> int:
    traces = read_traces(Path(argv[1]))
    if not _driver(traces.events, "dialog_ready"):
        print("ПРОБА ХОДА: диалог не поднялся — dialog_node не подписался на реплики. Смотри voice.log.")
        return 2
    checks = verdict(traces)
    for check in checks:
        mark = "ЗАМЕЧ" if check.note else "OK   " if check.ok else "ОТКАЗ"
        print(f"{mark} {check.name} — {check.detail}")
    failed = [check.name for check in checks if not check.ok]
    print("ПРОБА ХОДА: OK" if not failed else f"ПРОБА ХОДА: ОТКАЗ ({len(failed)}): " + "; ".join(failed))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
