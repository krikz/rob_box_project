"""#6604: тик владельца речи (``tts_node``) идёт, только пока реплика играет.

``SpeechOwner.tick`` шлёт прогресс по предложениям и режет отмену на границе — оба дела есть только у играющей реплики,
а таймер (``TICK_S`` = 0,1 с) будил исполнитель ``tts_node`` 10 раз в секунду и в покое. Контракт:

  1. после ``attach`` таймер стоит; ``started`` (реплика заиграла) его запускает;
  2. реплика кончилась (финал закрыл запись) — таймер встаёт на следующем тике;
  3. прогресс по предложениям и отмена на границе — как раньше, тиками запущенного таймера;
  4. ``SpeechLedger.playing``: играющая запись или назначенная отмена на границе.
"""

from __future__ import annotations

import numpy as np
import pytest

from rob_box_voice.core.speech_owner import TICK_S, SpeechLedger, SpeechOwner

from .test_speech_owner import M, _chunk, _Clock, _events, _Node


class _Timer:
    """rclpy ``Timer``: ``cancel``/``reset``/``is_canceled``."""

    def __init__(self):
        self.canceled = False
        self.resets = 0

    def cancel(self):
        self.canceled = True

    def reset(self):
        self.canceled = False
        self.resets += 1

    def is_canceled(self):
        return self.canceled


class _TimerNode(_Node):
    def create_timer(self, period, callback):
        super().create_timer(period, callback)
        self.timer = _Timer()
        return self.timer


@pytest.fixture
def owned():
    clock = _Clock()
    node = _TimerNode()
    owner = SpeechOwner(node, output_latency_ms=120, ledger=SpeechLedger(clock=clock))
    node.owner = owner
    owner.attach()
    ((period, tick),) = node.timers
    assert period == TICK_S
    return node, owner, clock, tick


def _drive(node, clock, tick, seconds):
    """Исполнитель ноды: тик каждые ``TICK_S``, пока таймер не остановлен; возвращает число тиков."""
    ticks = 0
    for _ in range(round(seconds / TICK_S)):
        clock.t += TICK_S
        if not node.timer.is_canceled():
            tick()
            ticks += 1
    return ticks


def test_idle_owner_keeps_its_timer_stopped_and_a_playing_reply_runs_it(owned):
    node, owner, clock, tick = owned
    assert node.timer.canceled and not owner.ledger.playing()
    owner.admit(_chunk("Раз. Два. Три."), "s")
    assert node.timer.canceled, "реплика в очереди ещё не играет — тикать нечего"

    owner.started("s", np.zeros((48000, 2), dtype=np.float32), 16000)  # 3 с на 14 символов
    assert not node.timer.canceled and node.timer.resets == 1 and owner.ledger.playing()
    assert _drive(node, clock, tick, 2.5) == 25
    progress = [ev.spoken_chars for kind, ev in _events(node) if kind == "progress"]
    assert progress == [4, 9], "прогресс по предложениям — тиками запущенного таймера"

    node._publish_tts_finished("s", success=True)
    assert not owner.ledger.playing()
    assert _drive(node, clock, tick, 5.0) == 1, "реплика кончилась — таймер встал на следующем тике"
    assert node.timer.canceled


def test_sentence_boundary_cancel_still_cuts_on_the_boundary(owned):
    node, owner, clock, tick = owned
    owner.admit(_chunk(agent="personality", boundary=1), "s")
    owner.started("s", np.zeros((32000, 2), dtype=np.float32), 16000)  # 2 с на 20 символов
    clock.t += 0.2
    node.subs["/voice/speech/cancel"](M.SpeechCancel(epoch=0, agent="personality"))
    assert node.interrupts == 0
    _drive(node, clock, tick, 0.8)
    assert node.interrupts == 1, "конец первого предложения (0,8 с) — отмена на границе тиком"
    node._publish_tts_finished("s", success=False, error="stopped")
    _drive(node, clock, tick, 0.5)
    assert node.timer.canceled


def test_ledger_playing_sees_a_playing_record_or_a_scheduled_stop():
    clock = _Clock()
    ledger = SpeechLedger(clock=clock)
    from rob_box_voice.core.speech_owner import SpeechMeta

    rec = ledger.admit("s", SpeechMeta.from_chunk(_chunk(boundary=1)), "Раз два. Три.")
    assert not ledger.playing()
    ledger.mark("s", "playing", 2.0)
    assert ledger.playing()
    ledger.mark("s", "synthesized", 2.0)
    rec.stop_at = clock() + 1.0
    assert ledger.playing(), "назначенная отмена на границе — тоже дело тика"
    ledger.close("s")
    assert not ledger.playing()
