"""Тесты BatteryStateNode (#4002): /battery_state_broadcaster/battery_state -> /battery_state.

Как и test_context_aggregator.py, ставит минимальные стабы ``rclpy`` /
``sensor_msgs`` (conftest откатывает их после сбора), поэтому гоняется обычным
``pytest`` без ROS 2. Реальный rclpy-запуск узла здесь НЕ проверяется - только
логика on_battery_state / publish_state и то, что подписка стоит за воротами (#5301).
Вход - ``battery_state_broadcaster`` (Lyrical, #6302): ``/dynamic_joint_states``
``joint_state_broadcaster`` 6.x не публикует.
"""

from __future__ import annotations

import io
import json
import math
import sys
import types as _types
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest


class _FakeNode:

    def __init__(self, name, **kwargs):
        self._params = {}
        self.publishers = {}
        self.subs = {}
        self.sub_options = {}
        self.timers = []

    def get_logger(self):
        return MagicMock()

    def declare_parameter(self, name, default=None):
        self._params.setdefault(name, default)

    def get_parameter(self, name):
        return SimpleNamespace(value=self._params.get(name))

    def create_subscription(self, msg_type, topic, callback, qos, callback_group=None):
        self.subs[topic] = callback
        self.sub_options[topic] = (qos, callback_group)

    def create_publisher(self, msg_type, topic, depth):
        pub = MagicMock()
        pub.published = []
        pub.publish = pub.published.append
        self.publishers[topic] = pub
        return pub

    def create_timer(self, period, callback):
        self.timers.append((period, callback))

    def get_clock(self):
        clock = MagicMock()
        clock.now.return_value.to_msg.return_value = 'stamp'
        return clock

    def destroy_node(self):
        pass


class _BatteryState:
    POWER_SUPPLY_STATUS_UNKNOWN = 0
    POWER_SUPPLY_HEALTH_UNKNOWN = 0
    POWER_SUPPLY_TECHNOLOGY_LION = 2

    def __init__(self):
        self.header = SimpleNamespace(stamp=None)


def _module(name, **attrs):
    mod = _types.ModuleType(name)
    mod.__dict__.update(attrs)
    sys.modules[name] = mod
    return mod


class _CallbackGroup:
    """База групп обратных вызовов rclpy: узлу от неё нужен только ``add_entity``."""

    def __init__(self):
        self.entities = set()


_noop = lambda *a, **k: None  # noqa: E731
_module('rclpy', init=_noop, shutdown=_noop, spin=_noop)
_module('rclpy.node', Node=_FakeNode)
_module('rclpy.callback_groups', CallbackGroup=_CallbackGroup)
_module('rclpy.executors', ExternalShutdownException=type('ExternalShutdownException', (Exception,), {}))
_module('sensor_msgs')
_module('sensor_msgs.msg', BatteryState=_BatteryState)

_module('std_msgs')
_module('std_msgs.msg', String=lambda data='': SimpleNamespace(data=data))

from rob_box_perception import battery_state as bsn_state  # noqa: E402
from rob_box_perception import battery_state_node as bsn  # noqa: E402


#: Вход узла: topic battery_state_broadcaster (ros2_controllers 6.11).
INPUT = '/battery_state_broadcaster/battery_state'


def _battery(volts, present=True):
    """Сообщение battery_state_broadcaster: present=True всегда, нет замера - NaN."""
    return SimpleNamespace(present=present, voltage=volts)


@pytest.fixture
def node(monkeypatch):
    clock = {'t': 1000.0}
    spoken = []
    monkeypatch.setattr(bsn.time, 'monotonic', lambda: clock['t'])
    monkeypatch.setattr(bsn.speech_client, 'prepare', lambda *args: None)
    monkeypatch.setattr(bsn.speech_client, 'say', lambda node, reply, agent: spoken.append((agent, reply.text)))
    n = bsn.BatteryStateNode()
    n.clock, n.spoken = clock, spoken
    return n


def _last(node):
    return node.publishers['/battery_state'].published[-1]


def test_wiring(node):
    assert set(node.subs) == {INPUT}
    assert '/battery_state' in node.publishers
    assert node.timers and node.timers[0][0] == pytest.approx(0.5)


def _take_one(node, msg):
    """Исполнитель rclpy: берёт сообщение, только если ворота пускают. True - узел разбудили."""
    _, gate = node.sub_options[INPUT]
    if not (gate.can_execute(None) and gate.beginning_execution(None)):
        return False
    node.on_battery_state(msg)
    gate.ending_execution(None)
    return True


def test_input_is_behind_a_gate_with_a_queue_of_one(node):
    """#5301: поток не будит узел на каждое сообщение; в очереди - только свежее."""
    depth, gate = node.sub_options[INPUT]
    assert depth == 1
    assert isinstance(gate, _CallbackGroup)
    assert gate is node._battery_gate


def test_first_sample_is_taken_without_waiting_for_a_publish(node):
    """Ворота открыты со старта: первая публикация уже с напряжением."""
    assert _take_one(node, _battery(41.0)) is True
    node.publish_state()
    assert _last(node).present is True and _last(node).voltage == 41.0


def test_one_sample_per_publish(node):
    """Между публикациями поток узел не будит; каждая публикация пускает одно сообщение."""
    stream = [_battery(40.0 + 0.01 * i) for i in range(100)]
    taken = sum(_take_one(node, msg) for msg in stream[:25])
    assert taken == 1
    node.publish_state()
    taken = sum(_take_one(node, msg) for msg in stream[25:50])
    assert taken == 1
    node.publish_state()
    assert _last(node).voltage == pytest.approx(40.25)


def test_no_messages_keeps_the_gate_open_and_ages_into_not_present(node):
    """Поток встал: ворота ждут открытыми, а замер стареет до present=False, как раньше."""
    assert _take_one(node, _battery(41.0)) is True
    for _ in range(11):
        node.clock['t'] += 0.5
        node.publish_state()
    assert _last(node).present is False
    assert _take_one(node, _battery(36.0)) is True
    node.publish_state()
    assert _last(node).present is True and _last(node).voltage == 36.0


def test_publishes_voltage_and_fraction_when_fresh(node):
    node.on_battery_state(_battery(41.0))
    node.publish_state()
    msg = _last(node)
    assert msg.present is True
    assert msg.voltage == 41.0
    assert msg.percentage == 1.0
    assert msg.power_supply_status == _BatteryState.POWER_SUPPLY_STATUS_UNKNOWN
    assert msg.power_supply_technology == _BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
    assert msg.header.stamp == 'stamp'


def test_no_data_yet_is_not_present_and_not_full(node):
    node.publish_state()
    msg = _last(node)
    assert msg.present is False
    assert math.isnan(msg.percentage)
    assert math.isnan(msg.voltage)


def test_broadcaster_message_without_measurement_publishes_no_data(node):
    """Интерфейс battery/voltage ещё NaN (VESC не прислал STATUS_5): заряд неизвестен, а не 0 %."""
    node.on_battery_state(_battery(float('nan')))
    node.publish_state()
    assert _last(node).present is False
    assert math.isnan(_last(node).percentage)


def test_stale_voltage_turns_into_not_present(node):
    node.on_battery_state(_battery(41.0))
    node.clock['t'] += 5.01
    node.publish_state()
    msg = _last(node)
    assert msg.present is False
    assert math.isnan(msg.percentage)


def test_recovers_after_fresh_sample(node):
    node.on_battery_state(_battery(41.0))
    node.clock['t'] += 10.0
    node.publish_state()
    assert _last(node).present is False
    node.on_battery_state(_battery(36.0))
    node.publish_state()
    assert _last(node).present is True
    assert _last(node).percentage == 0.0  # при 36.5 В платы гаснут


def test_zero_voltage_sample_does_not_refresh(node):
    node.on_battery_state(_battery(0.0))
    node.publish_state()
    assert _last(node).present is False


def test_sag_under_load_is_smoothed_but_raw_voltage_published(node):
    """Просадка 41 -> 37 В на 2 с: voltage сырой, percentage почти не прыгает."""
    node.on_battery_state(_battery(41.0))
    node.clock['t'] += 2.0
    node.on_battery_state(_battery(37.0))
    node.publish_state()
    msg = _last(node)
    assert msg.voltage == 37.0
    assert msg.percentage > 0.95  # сырой 37 В дал бы 0.03


def test_first_sample_is_not_delayed_and_stale_resets_smoother(node):
    node.on_battery_state(_battery(41.0))
    node.publish_state()
    assert _last(node).percentage == 1.0
    node.clock['t'] += 60.0  # данные устарели -> история забыта
    node.publish_state()
    assert _last(node).present is False
    node.on_battery_state(_battery(36.0))
    node.publish_state()
    assert _last(node).percentage == 0.0  # без остатка от 41 В


def test_smoothing_tau_zero_disables_smoothing(node):
    node._smoother.tau_s = 0.0
    node.on_battery_state(_battery(41.0))
    node.clock['t'] += 2.0
    node.on_battery_state(_battery(38.0))
    node.publish_state()
    assert _last(node).percentage == pytest.approx(16.5 / 34.0)


def test_voltage_goes_to_the_log_once_a_minute(node):
    """Ряд разряда в Loki (21.12.2026 робот погас стоя, а напряжения в журналах не было)."""
    logger = MagicMock()
    node.get_logger = lambda: logger
    for _ in range(120):  # 60 с публикаций по 0,5 с, замер к каждой
        node.on_battery_state(_battery(38.2))
        node.publish_state()
        node.clock['t'] += 0.5
    node.on_battery_state(_battery(37.0))
    node.publish_state()
    lines = [call.args[0] for call in logger.info.call_args_list]
    assert len(lines) == 1
    assert lines[0].startswith('батарея 37.00 В (сглаженное ')
    assert 'за 60 с мин 37.00, макс 38.20 В, замеров 121' in lines[0]


def test_a_warning_goes_to_the_speakers_and_to_the_owner_once(node):
    """#5396: 27.12.2026 робот погас молча. Теперь фраза уходит владельцу речи и боту - одна на порог."""
    for _ in range(3):
        node.on_battery_state(_battery(37.8))
        node.publish_state()
        node.clock['t'] += 0.5
    words = 'Батарея садится: минут через десять я выключусь. Поставьте меня на зарядку.'
    assert node.spoken == [('system', words)]
    assert [msg.data for msg in node.publishers['/battery/notice'].published] == [f'🔋 {words} Сейчас 37,8 В.']


def test_a_charged_or_silent_battery_says_nothing(node):
    node.on_battery_state(_battery(41.0))
    node.publish_state()
    node.clock['t'] += 60.0  # VESC замолчал
    node.publish_state()
    assert node.spoken == [] and node.publishers['/battery/notice'].published == []


def _empty_battery(node, seconds):
    """Батарея пуста ``seconds`` секунд: замер и публикация раз в полсекунды."""
    for _ in range(int(seconds * 2)):
        node.on_battery_state(_battery(37.0))
        node.publish_state()
        node.clock['t'] += 0.5


def test_an_empty_battery_switches_the_boards_off_once(node, monkeypatch):
    """Слова, полминуты - и одна просьба агенту здоровья своей платы: он гасит все три."""
    asked = []

    class _Reply(io.BytesIO):
        pass

    def urlopen(url, data, timeout):
        asked.append((url, json.loads(data)))
        return _Reply(b'{"off": ["main", "sound", "vision"], "silent": []}')

    monkeypatch.setattr(bsn.urllib.request, 'urlopen', urlopen)
    _empty_battery(node, 44)
    assert [words for _, words in node.spoken] == [bsn_state.EMPTY_WORDS] and asked == []
    _empty_battery(node, 60)
    assert asked == [('http://127.0.0.1:9108/power_off', {'reason': 'батарея кончилась, 37.0 В', 'after_s': 1.0})]
    assert len(node.spoken) == 1


def test_boards_that_do_not_go_off_are_named_in_the_log(node, monkeypatch):
    """Агента нет или он отказал (идёт стенд): узел живёт дальше, причина - в журнале."""
    logger = MagicMock()
    node.get_logger = lambda: logger

    def urlopen(url, data, timeout):
        raise OSError('Connection refused')

    monkeypatch.setattr(bsn.urllib.request, 'urlopen', urlopen)
    _empty_battery(node, 60)
    logger.error.assert_called_once()
    assert 'чисто не погаснут: Connection refused' in logger.error.call_args.args[0]
    assert _last(node).present is True
