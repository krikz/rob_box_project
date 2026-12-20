"""#6604: таймер приглушения музыки тикает, только пока у него есть дело.

После переноса ``/odom`` в подачу телеметрии исполнитель ``mcp_server`` в покое просыпался 6 раз в секунду, из них
4 - таймер ``SpeechDuck.tick`` (``TICK_S`` = 0,25 с), хотя без речи робота и голоса человека тику делать нечего.
Контракт:

  1. в покое таймер остановлен (``cancel``); речь робота или всплеск VAD запускает его (``reset``);
  2. дело кончилось - таймер останавливается на следующем тике: реплика сыграла, удержание голоса отпущено, реплика
     с потерянным финалом снята по сроку, всплеск VAD без музыки отпущен;
  3. всплеск в эхо-окне после речи робота тик по-прежнему подхватывает, когда окно выходит;
  4. без таймера (подставная нода) приглушение работает, как раньше; ``mcp_server`` отдаёт приглушению свой таймер.
"""

from types import SimpleNamespace

import pytest

from rob_box_core.msg_stub import install_dialog_msgs_stub
from rob_box_dialog import knowledge as dialog_kn
from rob_box_mcp_tools.engine.speech_duck import GRACE_S, TICK_S
from rob_box_music import knowledge as kn

from .test_mcp_server import _load_mcp_server_module
from .test_speech_duck import _Node
from .test_speech_duck_voice import SPEECH_OFF, SPEECH_ON, VOICE_OFF, VOICE_ON, _vduck

pytestmark = pytest.mark.unit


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


def _drive(duck, clock, timer, seconds):
    """Исполнитель ноды: ``tick`` каждые ``TICK_S``, пока таймер не остановлен. Возвращает число тиков."""
    ticks = 0
    for _ in range(round(seconds / TICK_S)):
        clock.now += TICK_S
        if not timer.is_canceled():
            duck.tick()
            ticks += 1
    return ticks


def _timed(playing=True):
    duck, sent, clock, music = _vduck(playing)
    timer = _Timer()
    duck.idle_timer(timer)
    return duck, sent, clock, music, timer


def test_idle_duck_stops_its_timer_and_robot_speech_wakes_it_until_the_reply_ends():
    duck, sent, clock, _, timer = _timed()
    assert timer.canceled and not duck.busy
    assert _drive(duck, clock, timer, 5.0) == 0, "в покое тиков нет"

    duck.on_event("started", "s1", 1200)
    assert not timer.canceled and timer.resets == 1 and duck.busy
    assert _drive(duck, clock, timer, 1.0) == 4
    duck.on_event("finished", "s1")
    assert sent == [SPEECH_ON, SPEECH_OFF] and not duck.busy
    assert _drive(duck, clock, timer, 5.0) == 1, "дело кончилось - таймер встаёт на следующем тике"
    assert timer.canceled


def test_voice_burst_keeps_the_timer_through_the_hold_and_stops_it_after_the_release():
    duck, sent, clock, _, timer = _timed()
    duck.on_vad(True)
    assert sent == [VOICE_ON] and not timer.canceled
    clock.now += 0.4
    duck.on_vad(False)
    assert duck.busy, "удержание голоса - тоже дело"
    _drive(duck, clock, timer, kn.VOICE_DUCK_HOLD_S + 0.5)
    assert sent == [VOICE_ON, VOICE_OFF] and timer.canceled
    assert _drive(duck, clock, timer, 3.0) == 0


def test_lost_final_is_still_released_by_the_timer():
    duck, sent, clock, _, timer = _timed()
    duck.on_event("started", "s1", 1000)
    _drive(duck, clock, timer, 1.0 + GRACE_S + 0.5)
    assert sent == [SPEECH_ON, SPEECH_OFF] and timer.canceled
    assert any("финал реплики не пришёл к сроку" in line for line in duck._log.warning_messages)


def test_vad_burst_without_music_runs_the_timer_only_while_it_lasts():
    duck, sent, clock, _, timer = _timed(playing=False)
    duck.on_vad(True)
    assert sent == [] and not timer.canceled, "всплеск ждёт решения: тик спросит деку снова"
    _drive(duck, clock, timer, 1.0)
    duck.on_vad(False)
    _drive(duck, clock, timer, 0.5)
    assert sent == [] and timer.canceled


def test_burst_in_the_echo_window_is_picked_up_after_it_by_the_woken_timer():
    duck, sent, clock, _, timer = _timed()
    duck.on_event("started", "s1", 800)
    duck.on_event("finished", "s1")
    _drive(duck, clock, timer, TICK_S)
    assert timer.canceled
    clock.now += 0.1
    duck.on_vad(True)  # микрофон в эхо-окне: это ещё может быть сам робот
    assert sent == [SPEECH_ON, SPEECH_OFF] and not timer.canceled
    _drive(duck, clock, timer, dialog_kn.IDENTITY_MIC_GRACE_S + 0.5)
    assert sent == [SPEECH_ON, SPEECH_OFF, VOICE_ON], "голос, что длится после окна, подхватывает тик"


def test_without_a_timer_the_duck_works_as_before():
    duck, sent, clock, _ = _vduck()
    duck.idle_timer(None)
    duck.on_event("started", "s1", 1200)
    duck.tick()
    duck.on_event("finished", "s1")
    assert sent == [SPEECH_ON, SPEECH_OFF] and not duck.busy


class _TimerNode(_Node):
    def create_timer(self, period, callback):
        super().create_timer(period, callback)
        self.timer = _Timer()
        return self.timer


def test_mcp_server_hands_its_timer_to_the_duck(monkeypatch):
    msgs = install_dialog_msgs_stub()
    module = _load_mcp_server_module(monkeypatch)
    node = _TimerNode()
    duck = module._attach_speech_duck(node, SimpleNamespace(send_osc=lambda *a: None))
    assert node.timers == [(TICK_S, duck.tick)]
    assert node.timer.canceled, "сразу после старта дела нет - таймер стоит"
    speech_event = node.subs[0][2]
    speech_event(SimpleNamespace(kind=msgs.SpeechEvent.KIND_STARTED, speech_id="s1", duration_ms=900))
    assert not node.timer.canceled and node.timer.resets == 1
