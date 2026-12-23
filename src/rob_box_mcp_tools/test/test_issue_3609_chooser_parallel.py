"""#3609, живьём 23.12 10:13Z: Jev молчал весь свой срок 0,9 с, и только потом спросили LLM (ещё 1,7 с) — 2,6 с на
выбор пьесы. Ступени спрашивают разом, а порядок ответов прежний: Jev → LLM → кубик кода.

Без сети и без гонок по часам, где можно: ступени — корутины, которые ждут события друг друга.
"""

from __future__ import annotations

import asyncio
import random
import re
import time

import pytest

from rob_box_mcp_tools.engine import chooser_model as cm
from rob_box_music.choice import Choice, ChoiceQuestion, Option

pytestmark = pytest.mark.unit

QUESTION = ChoiceQuestion("в пещере горного короля", (Option("grieg", {"title_match": 1.0}, "Григ"),
                                                      Option("king", {"title_match": 1.0}, "Кинг")))


class Log:
    def __init__(self):
        self.lines = []

    def info(self, line):
        self.lines.append(line)


class Stage:
    """Ступень с готовым сценарием: ``script`` — корутина, её ответ — id пьесы, исключение — провал ступени."""

    def __init__(self, name, script):
        self.name = name
        self._script = script

    async def ask(self, question, *, deadline_ms):
        try:
            picked = await asyncio.wait_for(self._script(), deadline_ms / 1000.0)
        except asyncio.TimeoutError:
            raise cm.ModelUnavailable(f"{self.name}_timeout") from None
        return Choice(picked, 0.9, self.name)


def choose(jev, llm, log=None, deadlines=None):
    model = cm.ChainModel([("jev", Stage("jev", jev)), ("llm", Stage("llm", llm))], lambda: log or Log(),
                          rng=random.Random(1), deadlines=deadlines or {"jev": 900, "llm": 2000})
    return model.choose(QUESTION)


async def silent():
    await asyncio.sleep(30.0)


def test_the_llm_is_asked_before_jev_answers():
    """Jev отвечает, только когда LLM уже спрошена: при опросе по очереди он дождался бы своего срока и проиграл."""
    llm_asked = []

    async def jev():
        while not llm_asked:
            await asyncio.sleep(0.005)
        return "grieg"

    async def llm():
        llm_asked.append(True)
        await asyncio.sleep(30.0)

    assert choose(jev, llm) == Choice("grieg", 0.9, "jev")


def test_jev_wins_within_its_deadline_even_when_the_llm_answered_first():
    llm_done = []

    async def jev():
        while not llm_done:
            await asyncio.sleep(0.005)
        await asyncio.sleep(0.05)
        return "grieg"

    async def llm():
        llm_done.append(True)
        return "king"

    log = Log()
    assert choose(jev, llm, log) == Choice("grieg", 0.9, "jev")
    assert "stage=jev choice=grieg" in log.lines[0] and "ms_llm" not in log.lines[0]


def test_a_silent_jev_costs_its_deadline_and_not_the_sum():
    async def llm():
        await asyncio.sleep(0.5)
        return "king"

    log = Log()
    started = time.perf_counter()
    assert choose(silent, llm, log, {"jev": 600, "llm": 2000}) == Choice("king", 0.9, "llm")
    assert time.perf_counter() - started < 1.0  # по очереди было бы 0,6 + 0,5
    line = log.lines[0]
    assert "stage=llm choice=king" in line and "reason_fallback=jev:jev_timeout" in line
    spent = {label: int(ms) for label, ms in re.findall(r"ms_(jev|llm)=(\d+)", line)}
    assert spent["llm"] < spent["jev"]  # времена - от начала выбора: ответ LLM ждал Jev, а не наоборот


def test_both_silent_cost_the_longest_deadline_and_the_code_answers():
    log = Log()
    started = time.perf_counter()
    answer = choose(silent, silent, log, {"jev": 300, "llm": 600})
    assert time.perf_counter() - started < 0.85  # по очереди было бы 0,3 + 0,6
    assert answer.provider == "code" and answer.id in QUESTION.ids()
    assert "reason_fallback=jev:jev_timeout,llm:llm_timeout" in log.lines[0]


def test_the_unneeded_llm_call_is_cancelled():
    """Ответил Jev — запрос к LLM снят, а не доживает в фоне до своего срока."""
    llm_asked, cancelled = [], []

    async def jev():
        while not llm_asked:
            await asyncio.sleep(0.005)
        return "grieg"

    async def llm():
        llm_asked.append(True)
        try:
            await asyncio.sleep(30.0)
        except asyncio.CancelledError:
            cancelled.append(True)
            raise

    started = time.perf_counter()
    assert choose(jev, llm).id == "grieg"
    assert cancelled == [True] and time.perf_counter() - started < 1.0


def test_a_crashed_stage_does_not_break_the_other():
    async def jev():
        raise RuntimeError("сломался клиент")

    async def llm():
        await asyncio.sleep(0.02)
        return "king"

    log = Log()
    assert choose(jev, llm, log).id == "king"
    assert "reason_fallback=jev:сломался клиент" in log.lines[0]
