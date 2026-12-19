"""#3609, живьём 19.12 13:19Z (выкатка №99): срок Jev 0,9 с, а выбор пьесы занял 3,7 с (``ms_jev=3714``).

Оркестратор отменил вызов вовремя (``jev: deadline 0.900s``), но ``chooser_model.run_sync`` вызывал ``asyncio.run``:
тот на выходе ждёт потоки исполнителя по умолчанию, а в них — ``getaddrinfo`` httpx, который при медленном DNS
досиживал своё. Тесты — без сети: «медленный DNS» — поток исполнителя, который спит дольше срока.
"""

from __future__ import annotations

import asyncio
import time

import pytest

from rob_box_harness.decision import Decision
from rob_box_mcp_tools.engine import chooser_model as cm
from rob_box_music.choice import ChoiceQuestion, Option

pytestmark = pytest.mark.unit

SLOW_DNS_S = 1.5


class SlowResolverProvider:
    """Провайдер, который «резолвит имя» в потоке исполнителя по умолчанию дольше срока ступени (как httpx)."""

    name = "jev"

    async def decide(self, state, questions):
        await asyncio.get_running_loop().run_in_executor(None, time.sleep, SLOW_DNS_S)
        return Decision(answers={}, provider=self.name)


def _question():
    return ChoiceQuestion("к элизе", (Option("a", {"title_match": 1.0}, "A"), Option("b", {}, "B")))


def test_run_sync_returns_at_the_deadline_not_after_the_executor_thread():
    async def slow():
        loop = asyncio.get_running_loop()
        return await asyncio.wait_for(loop.run_in_executor(None, time.sleep, SLOW_DNS_S), 0.2)

    started = time.perf_counter()
    with pytest.raises(asyncio.TimeoutError):
        cm.run_sync(slow())
    assert time.perf_counter() - started < 1.0


def test_model_chooser_keeps_its_deadline_with_a_slow_resolver():
    chooser = cm.ModelChooser(SlowResolverProvider(), deadline_ms=300)
    started = time.perf_counter()
    with pytest.raises(cm.ModelUnavailable, match="jev_timeout"):
        chooser.choose(_question(), deadline_ms=300)
    assert time.perf_counter() - started < 1.0


def test_run_sync_inside_a_running_loop_still_answers():
    async def inner():
        return cm.run_sync(asyncio.sleep(0, result=42))

    assert asyncio.run(inner()) == 42
