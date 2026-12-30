#!/usr/bin/env python3
"""
test_perception_bridge.py — Integration tests for PerceptionBridge.

Мост платы датчиков: поток двоичных кадров с последовательного порта →
``/sensors/data`` и ``/perception/health``. Плату изображает ``FakeHub`` (собирает
кадры так же, как прошивка), порт — ``_FakePort``; настоящего железа и сети нет.

Что проверяется:

1. снимок показаний в ``/sensors/data`` на каждое сообщение Status платы;
2. здоровье моста в ``/perception/health``;
3. что мост сам отправляет плате: «представься», «я жив», просьбу об имитации;
4. битые данные, чужая версия протокола, пропавший и вернувшийся порт, ожидание платы;
5. заглушка без порта, таймеры, темы, завершение;
6. дальномеры у пола (``TOF_SENSORS``): кадры платы → облака ``/tof/*``, молчащие датчики, отказ платы;
7. плата питания: просьба снять питание (``POWER_CUT_PORT``) доходит до платы датчиков, грибок - в журнал.

The file installs its own minimal ``rclpy`` / ``std_msgs`` shim when the
ROS2 runtime is absent, mirroring the pattern used by
``src/rob_box_voice/test/test_dialogue_shell.py``. This keeps the suite
runnable with plain ``pytest`` on developer laptops and in CI containers
that may or may not have ROS2 installed.
"""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
from pathlib import Path
import sys
import types as _types
from typing import Any, Callable, Dict, List, Sequence
import unittest
from unittest.mock import MagicMock, patch
from urllib.request import Request, urlopen


# ── rclpy / std_msgs shim ────────────────────────────────────────────────
# Always install a minimal rclpy stub so this test file is runnable
# without a ROS2 install. The bridge only exercises Node.__init__,
# create_publisher, create_timer, declare_parameter/get_parameter,
# get_logger, and get_name — all of which are faked here. We don't need
# rclpy.init() / spin / shutdown in tests because we drive the timer
# callbacks manually.


class _FakeParameter:

    def __init__(self, value: Any) -> None:
        self.value = value


class _FakeNode:
    """Minimal stand-in for ``rclpy.node.Node`` used by PerceptionBridge."""

    def __init__(self, name: str, **kwargs: Any) -> None:
        self._name = name
        self._logger = MagicMock()
        self._logger.info = MagicMock()
        self._logger.warning = MagicMock()
        self._logger.error = MagicMock()
        self._logger.debug = MagicMock()
        self._publishers: Dict[str, MagicMock] = {}
        self._params: Dict[str, Any] = {}
        self._timers: List[Any] = []

    def get_logger(self) -> MagicMock:
        # rclpy Humble exposes `.warn` (legacy alias) and `.warning`; Lyrical has only `.warning`
        # (#6302), so the bridge code calls `.warning(...)`. The MagicMock auto-creates any
        # attribute, so we just return it.
        return self._logger

    def declare_parameter(self, name: str, default: Any = None) -> MagicMock:
        self._params.setdefault(name, default)
        return MagicMock()

    def get_parameter(self, name: str) -> _FakeParameter:
        return _FakeParameter(self._params.get(name))

    def has_parameter(self, name: str) -> bool:
        # Used indirectly via get_parameter in some tests; be lenient.
        return name in self._params

    def create_publisher(self, msg_type: Any, topic: str, depth: int,
                         **kwargs: Any) -> MagicMock:
        pub = MagicMock()
        pub.topic = topic
        pub.msg_type = msg_type
        pub.published: List[Any] = []
        original_publish = pub.publish

        def _capture(msg: Any) -> Any:
            pub.published.append(msg)
            return original_publish(msg)

        pub.publish = _capture
        self._publishers[topic] = pub
        return pub

    def create_timer(self, period: float, callback: Callable[[], None],
                     callback_group: Any = None) -> MagicMock:
        timer = MagicMock()
        timer.period = period
        timer.callback = callback
        self._timers.append(timer)
        return timer

    def get_clock(self) -> _types.SimpleNamespace:
        stamp = _types.SimpleNamespace(to_msg=lambda: 'stamp', nanoseconds=5_000_000_000)
        return _types.SimpleNamespace(now=lambda: stamp)

    def get_name(self) -> str:
        return self._name

    def destroy_node(self) -> None:
        # No-op stub. Cancellation of timers lives on the timer mocks.
        return None


_mock_rclpy = _types.ModuleType('rclpy')
_mock_rclpy.init = lambda *a, **kw: None
_mock_rclpy.shutdown = lambda *a, **kw: None
_mock_rclpy.ok = lambda: True
sys.modules['rclpy'] = _mock_rclpy

_mock_rclpy_node = _types.ModuleType('rclpy.node')
_mock_rclpy_node.Node = _FakeNode
sys.modules['rclpy.node'] = _mock_rclpy_node

_executors_mod = _types.ModuleType('rclpy.executors')
_executors_mod.ExternalShutdownException = type('ExternalShutdownException', (Exception,), {})
sys.modules['rclpy.executors'] = _executors_mod

_cb_mod = _types.ModuleType('rclpy.callback_groups')
_cb_mod.ReentrantCallbackGroup = type('ReentrantCallbackGroup', (), {})
sys.modules['rclpy.callback_groups'] = _cb_mod

_qos_mod = _types.ModuleType('rclpy.qos')
_qos_mod.HistoryPolicy = _types.SimpleNamespace(KEEP_LAST='KEEP_LAST')
_qos_mod.ReliabilityPolicy = _types.SimpleNamespace(RELIABLE='RELIABLE')
_qos_mod.QoSProfile = lambda *a, **kw: MagicMock()
sys.modules['rclpy.qos'] = _qos_mod

_std_msgs = _types.ModuleType('std_msgs')
_std_msgs_msg = _types.ModuleType('std_msgs.msg')


class _String:

    def __init__(self, data: str = '') -> None:
        self.data = data


class _Bool:

    def __init__(self, data: bool = False) -> None:
        self.data = data


class _Header(_types.SimpleNamespace):
    """Заголовок сообщения: поля - какие передали."""


class _PointCloud2(_types.SimpleNamespace):
    """Облако точек: поля - какие передали."""


class _PointField(_types.SimpleNamespace):
    """Описание поля точки."""

    FLOAT32 = 7


_std_msgs_msg.String = _String
_std_msgs_msg.Bool = _Bool
_std_msgs_msg.Header = _Header
_sensor_msgs = _types.ModuleType('sensor_msgs')
_sensor_msgs_msg = _types.ModuleType('sensor_msgs.msg')
_sensor_msgs_msg.PointCloud2 = _PointCloud2
_sensor_msgs_msg.PointField = _PointField
_MESSAGE_STUBS = {
    'std_msgs': _std_msgs,
    'std_msgs.msg': _std_msgs_msg,
    'sensor_msgs': _sensor_msgs,
    'sensor_msgs.msg': _sensor_msgs_msg,
}
sys.modules.update(_MESSAGE_STUBS)


# Import the SUT after the shim is registered so the module's
# ``import rclpy`` / ``from rclpy.node import Node`` resolve to our fakes.
from rob_box_nav_common import tof_zones  # noqa: E402
from rob_box_perception import perception_bridge as bridge_module  # noqa: E402
# Мост берёт этот модуль по требованию: импорт здесь привязывает его к заглушкам сообщений.
from rob_box_perception import tof_clouds  # noqa: E402
from rob_box_perception.perception_bridge import (  # noqa: E402
    DATA_TIMEOUT,
    HEALTH_PERIOD,
    MAX_PORT_FAILURES,
    PerceptionBridge,
    SENSOR_READ_PERIOD,
    STATUS_DEGRADED,
    STATUS_HEALTHY,
    STATUS_UNKNOWN,
)
from rob_box_perception.sensor_hub import messages as m  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from unit.sensor_hub.fake_hub import command_types, commands_in, FakeHub  # noqa: E402

CAPTURE = json.loads(
    (Path(__file__).parent / 'unit' / 'sensor_hub' / 'firmware_stream_3_0_0.json').read_text(
        encoding='utf-8'
    )
)


# ── Fakes ────────────────────────────────────────────────────────────────


class _FakePort:
    """Порт понарошку: отдаёт подложенные байты и запоминает, что в него писали."""

    def __init__(self) -> None:
        self.incoming = bytearray()
        self.written = bytearray()
        self.closed = False

    def push(self, data: bytes) -> None:
        self.incoming += data

    def read(self, size: int) -> bytes:
        data = bytes(self.incoming[:size])
        del self.incoming[:size]
        return data

    def write(self, data: bytes) -> int:
        self.written += data
        return len(data)

    def take_written(self) -> bytes:
        data = bytes(self.written)
        self.written.clear()
        return data

    def close(self) -> None:
        self.closed = True


class _BrokenPort:
    """Порт, который пропал: любое чтение падает."""

    def __init__(self) -> None:
        self.closed = False

    def read(self, size: int) -> bytes:
        raise OSError('device reports readiness to read but returned no data')

    def write(self, data: bytes) -> int:
        raise OSError('write failed')

    def close(self) -> None:
        self.closed = True


class _Clock:
    """Часы обмена, которые переводит проверка."""

    def __init__(self) -> None:
        self.now = 100.0

    def __call__(self) -> float:
        return self.now


class _BridgeCase(unittest.TestCase):
    """
    Мост целиком, без железа.

    Узел создаётся поверх заглушки rclpy; проверка подкладывает порт и сама
    вызывает обработчики таймеров. Опубликованное читается из списка
    ``.published`` у поддельного издателя.
    """

    #: Сколько дальномеров стоит (``TOF_SENSORS``); ``None`` - переменной нет.
    tof_sensors = None

    def setUp(self) -> None:
        for name in (
            'SENSOR_UART_PORT', 'SENSOR_UART_BAUD', 'SENSOR_HUB_SIMULATE', 'TOF_SENSORS', 'POWER_CUT_PORT',
        ):
            os.environ.pop(name, None)
        if self.tof_sensors is not None:
            os.environ['TOF_SENSORS'] = self.tof_sensors
            self.addCleanup(os.environ.pop, 'TOF_SENSORS', None)
        self.clock = _Clock()
        self._clock_patch = patch.object(bridge_module.time, 'monotonic', self.clock)
        self._clock_patch.start()
        self.speech = patch.object(bridge_module, 'speech_client').start()
        self.addCleanup(patch.stopall)
        self.node = PerceptionBridge()
        self.port = _FakePort()
        self.node._uart = self.port
        self.hub = FakeHub()
        self.sensor_pub = self.node._sensor_pub
        self.health_pub = self.node._health_pub
        self.health_pub.published.clear()

    def tearDown(self) -> None:
        self.node.destroy_node()
        self._clock_patch.stop()

    def _tick(self, *frames: bytes, advance: float = 0.1) -> None:
        """Плата прислала кадры, прошёл один такт чтения."""
        self.port.push(b''.join(frames))
        self.clock.now += advance
        self.node._read_sensors()

    def _published(self) -> List[Dict[str, Any]]:
        return [json.loads(msg.data) for msg in self.sensor_pub.published]

    def _health(self) -> Dict[str, Any]:
        self.node._publish_health()
        return json.loads(self.health_pub.published[-1].data)

    def _logged(self, level: str) -> List[str]:
        return [call.args[0] for call in getattr(self.node.get_logger(), level).call_args_list]

    def _tof_requests(self) -> List[bytes]:
        """Данные команд SET_TOF, которые мост успел отправить."""
        sent = commands_in(self.port.take_written())
        return [frame.payload for frame in sent if frame.type == m.Cmd.SET_TOF]


# ── TestPerceptionBridge ─────────────────────────────────────────────────


class TestPerceptionBridge(_BridgeCase):
    """Снимок, здоровье, обмен с платой и сбои порта."""

    # ------------------------------------------------------------ снимок
    def test_status_frame_publishes_one_snapshot(self) -> None:
        self._tick(
            self.hub.info(),
            self.hub.temps([25.5, None, None, None, None, None, None, 40.0]),
            self.hub.fans(),
            self.hub.power(battery_v=38.5, soc=60),
            self.hub.load(grams=123.4),
        )
        self.assertEqual(self._published(), [], 'снимок уходит только по сообщению Status')

        self._tick(self.hub.status(uptime_ms=7000))
        published = self._published()
        self.assertEqual(len(published), 1)
        snapshot = published[0]
        self.assertIsInstance(self.sensor_pub.published[0], String)
        self.assertEqual(snapshot['seq'], 1)
        self.assertEqual(snapshot['fw'], '3.0.0')
        self.assertEqual(snapshot['uptime_s'], 7.0)
        self.assertEqual(snapshot['temps_c'][0], 25.5)
        self.assertIsNone(snapshot['temps_c'][1])
        self.assertEqual(snapshot['battery_v'], 38.5)
        self.assertEqual(snapshot['battery_pct'], 60)
        self.assertEqual(snapshot['load_g'], 123.4)
        self.assertEqual(snapshot['fans'][0]['rpm'], 1200)
        self.assertIs(snapshot['simulated'], False)

    def test_each_status_gives_next_snapshot_number(self) -> None:
        self._tick(self.hub.info(), self.hub.status(uptime_ms=1000))
        self._tick(self.hub.status(uptime_ms=2000))
        self._tick(self.hub.status(uptime_ms=3000))
        self.assertEqual([snapshot['seq'] for snapshot in self._published()], [1, 2, 3])

    def test_simulated_data_is_marked_and_logged_once(self) -> None:
        self._tick(self.hub.info(), self.hub.status(flags=m.FLAG_SIMULATION))
        self._tick(self.hub.status(uptime_ms=6000, flags=m.FLAG_SIMULATION))
        self.assertTrue(all(snapshot['simulated'] for snapshot in self._published()))
        warnings = [call.args[0] for call in self.node.get_logger().warning.call_args_list]
        self.assertEqual(len([text for text in warnings if 'SIMULATION' in text]), 1)

    def test_real_firmware_stream_goes_through_the_bridge(self) -> None:
        self._tick(bytes.fromhex(CAPTURE['stream_hex']))
        statuses = [message for message in CAPTURE['messages'] if message['kind'] == 'Status']
        published = self._published()
        self.assertEqual(len(published), len(statuses))
        self.assertEqual(published[-1]['fw'], '3.0.0')
        self.assertIs(published[-1]['simulated'], True)
        health = self._health()
        self.assertEqual(health['status'], STATUS_HEALTHY)
        self.assertEqual(health['bad_reads'], 0)
        self.assertEqual(health['frames_lost'], 0)

    # ------------------------------------------------- что мост шлёт плате
    def test_bridge_asks_for_info_then_sends_heartbeat(self) -> None:
        self._tick()
        self.assertEqual(command_types(self.port.take_written()), [m.Cmd.GET_INFO])
        self._tick(self.hub.info(), advance=0.5)
        self.assertEqual(self.port.take_written(), b'')
        self._tick(advance=0.6)
        self.assertEqual(command_types(self.port.take_written()), [m.Cmd.HEARTBEAT])

    def test_simulation_parameter_is_passed_to_the_board(self) -> None:
        self.node._params['simulation'] = 'on'
        self.node._publish_health()   # параметр перечитывается раз в секунду
        self._tick(self.hub.info(), self.hub.status(flags=0))
        sent = [frame for frame in commands_in(self.port.take_written())
                if frame.type == m.Cmd.SET_SIM]
        self.assertEqual([frame.payload for frame in sent], [bytes([1, 0])])

        self._tick(self.hub.status(uptime_ms=6000, flags=m.FLAG_SIMULATION), advance=3.0)
        self.assertNotIn(m.Cmd.SET_SIM, command_types(self.port.take_written()))

        self.node._params['simulation'] = 'off'
        self.node._publish_health()
        self._tick(advance=3.0)
        sent = [frame for frame in commands_in(self.port.take_written())
                if frame.type == m.Cmd.SET_SIM]
        self.assertEqual([frame.payload for frame in sent], [bytes([0, 0])])

    def test_simulation_is_not_touched_by_default(self) -> None:
        self._tick(self.hub.info(), self.hub.status(flags=m.FLAG_SIMULATION))
        self._tick(advance=3.0)
        self.assertNotIn(m.Cmd.SET_SIM, command_types(self.port.take_written()))

    def test_env_sets_initial_simulation_mode(self) -> None:
        for value, expected in (('1', True), ('on', True), ('0', False), ('', None)):
            with patch.dict(os.environ, {'SENSOR_HUB_SIMULATE': value}):
                node = PerceptionBridge()
                try:
                    self.assertIs(node._session.desired_simulation, expected, value)
                finally:
                    node.destroy_node()

    def test_wrong_simulation_parameter_is_reported_and_ignored(self) -> None:
        self.node._params['simulation'] = 'maybe'
        self.node._publish_health()
        self.node._publish_health()
        self.assertIsNone(self.node._session.desired_simulation)
        warnings = [call.args[0] for call in self.node.get_logger().warning.call_args_list]
        self.assertEqual(len([text for text in warnings if 'simulation parameter' in text]), 1)

    # ------------------------------------------------------------- сбои
    def test_garbage_is_skipped_and_counted(self) -> None:
        corrupted = bytearray(self.hub.status())
        corrupted[4] ^= 0x10
        self._tick(b'\xAA\xBB\x00', bytes(corrupted), self.hub.info(), self.hub.status())
        self.assertEqual(len(self._published()), 1)
        health = self._health()
        self.assertEqual(health['bad_reads'], 2)
        self.assertEqual(health['ok_reads'], 2)

    def test_other_protocol_version_blocks_data(self) -> None:
        self._tick(self.hub.info(protocol=2), self.hub.status())
        self.assertEqual(self._published(), [])
        health = self._health()
        self.assertEqual(health['status'], STATUS_DEGRADED)
        self.assertIs(health['protocol_ok'], False)
        errors = [call.args[0] for call in self.node.get_logger().error.call_args_list]
        self.assertTrue(any('protocol 2' in text for text in errors))

    def test_lost_frames_show_up_in_health(self) -> None:
        self._tick(self.hub.info(), self.hub.status(uptime_ms=1000))
        self.hub.skip(4)
        self._tick(self.hub.status(uptime_ms=2000))
        self.assertEqual(self._health()['frames_lost'], 4)

    def test_device_errors_degrade_health_and_are_logged_on_change(self) -> None:
        self._tick(self.hub.info(), self.hub.status(errors=m.ERR_TEMP_MUX))
        self._tick(self.hub.status(uptime_ms=6000, errors=m.ERR_TEMP_MUX))
        health = self._health()
        self.assertEqual(health['status'], STATUS_DEGRADED)
        self.assertEqual(health['device_errors'], ['temp_mux'])
        warnings = [call.args[0] for call in self.node.get_logger().warning.call_args_list]
        self.assertEqual(len([text for text in warnings if 'temp_mux' in text]), 1)

        self._tick(self.hub.status(uptime_ms=7000, errors=0))
        self.assertEqual(self._health()['status'], STATUS_HEALTHY)

    def test_adc_without_reference_is_reported_with_what_to_do(self) -> None:
        # Модуль YD-RP2040 без перемычки VREF (прошивка 3.1): напряжений нет, плата говорит почему.
        self._tick(self.hub.info(version=(3, 1, 0)), self.hub.status(errors=m.ERR_ADC_REFERENCE))
        health = self._health()
        self.assertEqual(health['status'], STATUS_DEGRADED)
        self.assertEqual(health['device_errors'], ['adc_reference'])
        self.assertEqual(self._published()[-1]['errors'], ['adc_reference'])
        warnings = [call.args[0] for call in self.node.get_logger().warning.call_args_list]
        self.assertTrue(any('adc_reference' in text and 'VREF jumper' in text for text in warnings))

    def test_error_bit_newer_than_this_bridge_is_not_lost(self) -> None:
        self._tick(self.hub.info(), self.hub.status(errors=1 << 15))
        health = self._health()
        self.assertEqual(health['status'], STATUS_DEGRADED)
        self.assertEqual(health['device_errors'], ['bit15'])

    def test_link_noise_alone_keeps_health_green(self) -> None:
        self._tick(self.hub.info(), self.hub.status(errors=m.ERR_RX_ERRORS | m.ERR_TX_DROPPED))
        self.assertEqual(self._health()['status'], STATUS_HEALTHY)

    def test_health_unknown_then_healthy_then_stale(self) -> None:
        self.assertEqual(self._health()['status'], STATUS_UNKNOWN)
        self._tick(self.hub.info(), self.hub.status())
        health = self._health()
        self.assertEqual(health['status'], STATUS_HEALTHY)
        self.assertEqual(health['published'], 1)
        self.assertIs(health['stub_mode'], True)   # узел создан без порта, порт подложен
        self.assertIs(health['port_open'], True)
        self.assertLess(health['data_age_s'], 1.0)

        self.clock.now += DATA_TIMEOUT + 0.5
        health = self._health()
        self.assertEqual(health['status'], STATUS_DEGRADED)
        self.assertGreater(health['data_age_s'], DATA_TIMEOUT)

    def test_device_logs_reach_the_node_log(self) -> None:
        self._tick(
            b'robot_sensor_hub 3.0.0, protocol 1.\r\n\x00',
            self.hub.log(2, 'host silent: fans back to automatic'),
            self.hub.log(1, 'simulation OFF'),
            self.hub.ack(m.Cmd.SET_TOF, 3, m.AckStatus.UNAVAILABLE),
        )
        warnings = [call.args[0] for call in self.node.get_logger().warning.call_args_list]
        infos = [call.args[0] for call in self.node.get_logger().info.call_args_list]
        self.assertTrue(any('fans back to automatic' in text for text in warnings))
        self.assertTrue(any('rejected command 0x87' in text for text in warnings))
        self.assertTrue(any('simulation OFF' in text for text in infos))
        self.assertTrue(any('robot_sensor_hub 3.0.0' in text for text in infos))
        self.assertEqual(self.node._session.pending_logs, [])

    def test_lost_port_is_closed_and_the_bridge_waits_for_the_board(self) -> None:
        self._tick(self.hub.info(), self.hub.status())
        broken = _BrokenPort()
        self.node._uart = broken
        for _ in range(MAX_PORT_FAILURES - 1):
            self.node._read_sensors()
        self.assertIs(self.node._uart, broken, 'до порога порт ещё держим: сбой мог быть разовым')
        self.node._read_sensors()   # порог: узел не завершается, а закрывает порт и ждёт плату
        self.assertIsNone(self.node._uart)
        self.assertTrue(broken.closed)
        errors = [call.args[0] for call in self.node.get_logger().error.call_args_list]
        self.assertEqual(len([text for text in errors if 'is gone' in text]), 1)

        with patch.object(bridge_module, '_open_uart', return_value=None):   # платы всё ещё нет
            health = self._health()
        self.assertEqual(health['status'], STATUS_DEGRADED)
        self.assertIs(health['port_open'], False)
        self.node._read_sensors()   # без порта такт чтения ничего не делает
        self.assertEqual(len(self._published()), 1)

    def test_board_that_comes_back_is_picked_up_with_a_fresh_exchange(self) -> None:
        self._tick(self.hub.info(), self.hub.status())
        self.node._uart = _BrokenPort()
        for _ in range(MAX_PORT_FAILURES):
            self.node._read_sensors()

        returned = _FakePort()
        with patch.object(bridge_module, '_open_uart', return_value=returned) as opener:
            health = self._health()   # порт открывается заново на такте здоровья
        opener.assert_called_once_with('/dev/ttyAMA0', 115200)
        self.assertIs(self.node._uart, returned)
        self.assertIs(health['port_open'], True)
        self.assertEqual(health['status'], STATUS_UNKNOWN, 'новая плата ещё ничего не прислала')
        self.assertIsNone(health['fw'])

        self.port = returned
        self._tick()
        self.assertEqual(
            command_types(returned.take_written()), [m.Cmd.GET_INFO],
            'обмен начат заново: мост снова просит плату представиться',
        )
        board = FakeHub()
        self._tick(board.info(), board.status())
        self.assertEqual([snapshot['seq'] for snapshot in self._published()], [1, 2])
        self.assertEqual(self._health()['status'], STATUS_HEALTHY)

    # ------------------------------------------- плата называет себя в журнале
    def _identity_lines(self) -> List[str]:
        infos = [call.args[0] for call in self.node.get_logger().info.call_args_list]
        return [text for text in infos if text.startswith('sensor hub: firmware')]

    def test_board_identity_is_logged_once_not_on_every_info(self) -> None:
        # Плата повторяет Info раз в 10 с. Робот, 13.12.2026: одна и та же строка 6 раз в минуту, 8600 в сутки.
        for _ in range(3):
            self._tick(self.hub.info(version=(3, 1, 0)), self.hub.status())
        self.assertEqual(len(self._identity_lines()), 1)
        self.assertIn('firmware 3.1.0', self._identity_lines()[0])

        self._tick(self.hub.info(version=(3, 2, 0)))   # прошивку сменили, порт не терялся
        self._tick(self.hub.info(version=(3, 2, 0)))
        self.assertEqual(len(self._identity_lines()), 2)
        self.assertIn('firmware 3.2.0', self._identity_lines()[1])

    def test_board_identity_is_logged_again_after_the_port_comes_back(self) -> None:
        self._tick(self.hub.info(), self.hub.status())
        self.node._uart = _BrokenPort()
        for _ in range(MAX_PORT_FAILURES):
            self.node._read_sensors()
        returned = _FakePort()
        with patch.object(bridge_module, '_open_uart', return_value=returned):
            self._health()
        self.port = returned
        board = FakeHub()
        self._tick(board.info(), board.status())
        self.assertEqual(
            len(self._identity_lines()), 2, 'та же плата после возврата порта называет себя заново',
        )

    def test_wrong_protocol_is_reported_once_not_on_every_info(self) -> None:
        for _ in range(3):
            self._tick(self.hub.info(protocol=m.PROTOCOL_VERSION + 1), self.hub.status())
        errors = [call.args[0] for call in self.node.get_logger().error.call_args_list]
        self.assertEqual(len([text for text in errors if 'speaks protocol' in text]), 1)
        self.assertEqual(self._published(), [], 'данные чужого протокола по-прежнему не публикуются')

    def test_named_port_without_a_board_makes_the_bridge_wait_not_stub(self) -> None:
        with patch.dict(os.environ, {'SENSOR_UART_PORT': '/dev/sensor_hub'}), \
                patch.object(bridge_module, '_open_uart', return_value=None):
            node = PerceptionBridge()
        try:
            self.assertFalse(node._stub_mode)
            self.assertIsNone(node._uart)
            self.assertEqual(
                sorted(timer.period for timer in node._timers),
                sorted([SENSOR_READ_PERIOD, HEALTH_PERIOD]),
            )
            with patch.object(bridge_module, '_open_uart', return_value=None) as opener:
                node._publish_health()
                node._publish_health()
            self.assertEqual(opener.call_count, 2, 'порт пробуют открыть на каждом такте здоровья')
            waiting = json.loads(node._health_pub.published[-1].data)
            self.assertEqual(waiting['status'], STATUS_UNKNOWN)
            self.assertIs(waiting['stub_mode'], False)
            self.assertIs(waiting['port_open'], False)

            port = _FakePort()
            with patch.object(bridge_module, '_open_uart', return_value=port):
                node._publish_health()
            self.assertIs(node._uart, port)
            board = FakeHub()
            port.push(board.info() + board.status())
            node._read_sensors()
            self.assertEqual(len(node._sensor_pub.published), 1)
            infos = [call.args[0] for call in node.get_logger().info.call_args_list]
            self.assertTrue(any('/dev/sensor_hub opened' in text for text in infos))
        finally:
            node.destroy_node()
        self.assertTrue(port.closed)

    def test_single_port_failure_is_forgiven(self) -> None:
        self.node._uart = _BrokenPort()
        self.node._read_sensors()
        self.node._uart = self.port
        self._tick(self.hub.info(), self.hub.status())
        self.assertEqual(self.node._port_failures, 0)
        self.assertEqual(len(self._published()), 1)

    # ---------------------------------------------- заглушка и обвязка
    def test_stub_mode_when_uart_missing(self) -> None:
        node = PerceptionBridge()
        try:
            self.assertTrue(node._stub_mode)
            self.assertIsNone(node._uart)
            node._read_sensors()   # без порта чтение ничего не делает
            self.assertEqual(node._sensor_pub.published, [])
        finally:
            node.destroy_node()

    def test_stub_mode_registers_no_timers_and_publishes_one_health_snapshot(self) -> None:
        node = PerceptionBridge()
        try:
            self.assertEqual(node._timers, [])
            self.assertEqual(len(node._health_pub.published), 1)
            health = json.loads(node._health_pub.published[0].data)
            self.assertEqual(health['status'], STATUS_UNKNOWN)
            self.assertIs(health['stub_mode'], True)
            self.assertIs(health['port_open'], False)
            with patch.object(bridge_module, '_open_uart') as opener:
                node._publish_health()
            opener.assert_not_called()   # порт не назван: заглушка плату не ищет
        finally:
            node.destroy_node()

    def test_hardware_mode_registers_both_timers(self) -> None:
        port = _FakePort()
        with patch.object(bridge_module, '_open_uart', return_value=port):
            node = PerceptionBridge()
        try:
            self.assertFalse(node._stub_mode)
            self.assertEqual(
                sorted(timer.period for timer in node._timers),
                sorted([SENSOR_READ_PERIOD, HEALTH_PERIOD]),
            )
            callbacks = {timer.period: timer.callback for timer in node._timers}
            self.assertEqual(callbacks[SENSOR_READ_PERIOD], node._read_sensors)
            self.assertEqual(callbacks[HEALTH_PERIOD], node._publish_health)
        finally:
            node.destroy_node()
        self.assertTrue(port.closed)

    def test_publishers_wired_to_correct_topics(self) -> None:
        self.assertEqual(self.node._sensor_pub.topic, '/sensors/data')
        self.assertEqual(self.node._health_pub.topic, '/perception/health')

    def test_env_overrides_uart_path(self) -> None:
        opened = {}

        def fake_open(port: str, baud: int) -> None:
            opened['port'] = port
            opened['baud'] = baud
            return None

        environment = {'SENSOR_UART_PORT': '/dev/sensor_hub', 'SENSOR_UART_BAUD': '57600'}
        with patch.dict(os.environ, environment), \
                patch.object(bridge_module, '_open_uart', side_effect=fake_open):
            node = PerceptionBridge()
        node.destroy_node()
        self.assertEqual(opened, {'port': '/dev/sensor_hub', 'baud': 57600})

    # --------------------------------------------- дальномеры выключены
    def test_floor_rangefinders_are_off_by_default_and_the_log_says_so(self) -> None:
        self.assertTrue(any('floor rangefinders are off' in text for text in self._logged('info')))
        self.assertEqual([topic for topic in self.node._publishers if topic.startswith('/tof')], [])
        self._tick(self.hub.info(), self.hub.status(), self.hub.tof(0, [700] * 64, simulated=False))
        self._tick(self.hub.status(uptime_ms=9000), advance=30.0)
        self.assertEqual(self._tof_requests(), [])
        health = self._health()
        self.assertIsNone(health['tof_silent'])
        self.assertEqual(health['status'], STATUS_HEALTHY)

    def test_unknown_number_of_rangefinders_is_an_error_and_the_bridge_works_on(self) -> None:
        with patch.dict(os.environ, {'TOF_SENSORS': '3'}):
            self.node = PerceptionBridge()
        self.assertTrue(any('TOF_SENSORS=3' in text for text in self._logged('error')))
        self.node._uart = self.port
        self.sensor_pub = self.node._sensor_pub
        self._tick(self.hub.info(), self.hub.status())
        self.assertEqual(len(self._published()), 1)
        self.assertEqual(self._tof_requests(), [])


# ── TestFloorRangefinders ────────────────────────────────────────────────

NOTHING = m.TOF_NO_TARGET


class _CameraTilt:
    """Наклон корпуса понарошку: ``lean`` - уклон вниз во все стороны, рад; ``None`` - IMU молчит."""

    lean = None

    def __init__(self, node: Any) -> None:
        self.node = node

    def towards(self, azimuths: Any, since: float) -> Any:
        return None if self.lean is None else 0.0 * azimuths + self.lean


class TestFloorRangefinders(_BridgeCase):
    """
    Четыре дальномера у пола: два спереди и два сзади.

    Порядок зон в кадре платы - как у модуля VL53L5CX, который стоит штырьками вниз: первая зона - правый
    нижний угол того, что видно с робота, дальше влево, потом вверх.
    """

    tof_sensors = '4'

    def setUp(self) -> None:
        # облако собирается уже во время проверки, а подписки на IMU мосту нужны только настоящему
        tilt_module = _types.ModuleType('rob_box_perception.camera_tilt')
        tilt_module.CameraTilt = type('CameraTilt', (_CameraTilt,), {})
        stubs = patch.dict(sys.modules, {**_MESSAGE_STUBS, tilt_module.__name__: tilt_module})
        stubs.start()
        self.addCleanup(stubs.stop)
        self.tilt = tilt_module.CameraTilt
        super().setUp()
        self.obstacles = self.node._publishers[tof_zones.POINTS_TOPIC].published
        self.clear = self.node._publishers[tof_zones.CLEAR_TOPIC].published

    def _frames(self, *sensors: int) -> List[bytes]:
        """Кадры датчиков, перед которыми пусто."""
        return [self.hub.tof(sensor, [NOTHING] * 64, simulated=False) for sensor in sensors]

    def _see(self, distances: Sequence[int], sensor: int = 0) -> tuple:
        """Плата прислала кадр дважды: одиночной зоне верят со второго; вернуть точки обоих облаков."""
        for _ in range(2):
            self._tick(self.hub.tof(sensor, distances, simulated=False))
        return tof_zones.read_points(self.obstacles[-1]), tof_zones.read_points(self.clear[-1])

    # ------------------------------------------------------------ просьба
    def test_board_is_asked_for_four_sensors_until_it_confirms(self) -> None:
        self._tick(self.hub.info(), self.hub.status(tof_mask=0))
        self.assertEqual(self._tof_requests(), [bytes([0x0F, 8, tof_clouds.RATE_HZ])])
        self._tick(self.hub.status(uptime_ms=8000, tof_mask=0x0F), advance=3.0)
        self._tick(advance=10.0)
        self.assertEqual(self._tof_requests(), [])
        names = ', '.join(tof_zones.SENSORS[:4])
        self.assertIn(f'floor rangefinders are on: {names}', self._logged('info'))

    def test_board_that_cannot_measure_now_is_named_once_and_asked_again(self) -> None:
        self._tick(self.hub.info(), self.hub.status())
        for uptime_ms in (9000, 14000, 19000):
            self.assertEqual(len(self._tof_requests()), 1)
            self._tick(self.hub.ack(m.Cmd.SET_TOF, 1, m.AckStatus.UNAVAILABLE))
            self._tick(self.hub.status(uptime_ms=uptime_ms), advance=5.0)
        refusals = [text for text in self._logged('warning') if 'rejected command 0x87' in text]
        self.assertEqual(len(refusals), 1)
        self.assertIn('multiplexer of the floor rangefinders does not answer', refusals[0])

    def test_returned_board_is_asked_again(self) -> None:
        self._tick(self.hub.info(), self.hub.status(tof_mask=0x0F))
        self.node._uart = _BrokenPort()
        for _ in range(MAX_PORT_FAILURES):
            self.node._read_sensors()
        self.port = _FakePort()
        with patch.object(bridge_module, '_open_uart', return_value=self.port):
            self._health()
        board = FakeHub()
        self._tick(board.info(), board.status(tof_mask=0))
        self.assertEqual(self._tof_requests(), [bytes([0x0F, 8, tof_clouds.RATE_HZ])])

    # ------------------------------------------------------------- облака
    def test_zone_becomes_a_point_on_its_ray(self) -> None:
        distances = [NOTHING] * 64
        distances[56] = 500      # первая в верхней строке: вправо и вверх
        obstacles, clear = self._see(distances, sensor=2)
        self.assertEqual(self.obstacles[-1].header.frame_id, 'tof_rear_left')
        self.assertEqual(self.clear[-1].header.frame_id, 'tof_rear_left')
        self.assertEqual(self.clear[-1].header.stamp, 'stamp')
        self.assertEqual(obstacles.shape, (1, 3))
        forward, left, up = obstacles[0]
        self.assertAlmostEqual(float((obstacles[0] ** 2).sum()) ** 0.5, 0.5, places=4)
        self.assertGreater(forward, 0.4)
        self.assertLess(left, 0.0, 'строка начинается справа, если смотреть с робота')
        self.assertGreater(up, 0.0, 'последняя строка верхняя')
        self.assertEqual(clear.shape, (64, 3))
        reach = (clear ** 2).sum(axis=1) ** 0.5
        self.assertEqual(int((reach > 1.299).sum()), 63, 'где цели нет, луч чист до предела дальности')

    def test_zones_go_left_then_up(self) -> None:
        distances = [NOTHING] * 64
        distances[63] = 500      # последняя в верхней строке: влево и вверх
        obstacles, _ = self._see(distances)
        self.assertGreater(obstacles[0][1], 0.0)
        self.assertGreater(obstacles[0][2], 0.0)
        distances = [NOTHING] * 64
        distances[0] = 200       # первая зона: вправо и вниз, ближе пола
        obstacles, _ = self._see(distances)
        self.assertLess(obstacles[0][1], 0.0)
        self.assertLess(obstacles[0][2], 0.0)

    def test_lopsided_view_keeps_its_left_and_its_top(self) -> None:
        # Слева повыше один предмет, справа пониже два: зеркальный или повёрнутый порядок зон так не ляжет.
        distances = [NOTHING] * 64
        distances[8 * 7 + 6] = 500                          # верхняя строка, вторая зона слева
        distances[8 * 5 + 1] = distances[8 * 5 + 2] = 700   # третья строка сверху, вторая и третья справа
        obstacles, _ = self._see(distances)
        angles = sorted(
            (round(math.degrees(math.atan2(left, forward))), round(math.degrees(math.asin(up / reach))))
            for (forward, left, up), reach in zip(obstacles, (obstacles ** 2).sum(axis=1) ** 0.5)
        )
        self.assertEqual(angles, [(-14, 8), (-8, 8), (14, 20)])

    def test_floor_is_not_an_obstacle_but_clears_the_way(self) -> None:
        near_floor = [330] * 8 + [NOTHING] * 56     # нижняя строка достаёт до пола в 33 см
        obstacles, clear = self._see(near_floor)
        self.assertEqual(len(obstacles), 0)
        self.assertEqual(len(clear), 64)
        obstacles, _ = self._see([NOTHING] * 56 + [330] * 8)   # то же расстояние вверху - предмет
        self.assertEqual(len(obstacles), 8)

    def test_lone_zone_is_believed_from_the_second_frame(self) -> None:
        for expected in (0, 1):
            self._tick(self.hub.tof(0, [NOTHING] * 63 + [500], simulated=False))
            self.assertEqual(len(tof_zones.read_points(self.obstacles[-1])), expected)

    def test_floor_ahead_of_a_door_sill_is_not_an_obstacle_when_the_lean_is_known(self) -> None:
        # Задние колёса на пороге 20 мм: корпус клюнул на 4 градуса, третья снизу строка видит пол в 34 см.
        distances = [NOTHING] * 16 + [340] * 8 + [NOTHING] * 40
        obstacles, _ = self._see(distances)
        self.assertEqual(len(obstacles), 8)
        self.tilt.lean = 0.07
        obstacles, clear = self._see(distances)
        self.assertEqual((len(obstacles), len(clear)), (0, 64))

    def test_silent_camera_imu_is_named_once_and_so_is_its_return(self) -> None:
        def told(level: str) -> List[str]:
            return [text for text in self._logged(level) if 'hull tilt' in text]

        self._tick(*self._frames(0))
        self.assertEqual(told('warning'), [], 'первые секунды IMU ещё может прийти')
        for _ in range(2):
            self._tick(*self._frames(0), advance=tof_clouds.TILT_SILENT_AFTER + 1.0)
        self.assertEqual(len(told('warning')), 1)
        self.tilt.lean = 0.0
        for _ in range(2):
            self._tick(*self._frames(0))
        self.assertEqual(told('info'), ['floor rangefinders: hull tilt is known again'])

    def test_zone_without_data_says_nothing(self) -> None:
        obstacles, clear = self._see([m.TOF_NO_DATA] * 8 + [NOTHING] * 56)
        self.assertEqual((len(obstacles), len(clear)), (0, 56), 'по зоне без данных стирать нельзя')

    def test_frame_without_data_is_not_an_empty_view(self) -> None:
        self._tick(self.hub.tof(0, [m.TOF_NO_DATA] * 64, simulated=False))
        self.assertEqual((self.obstacles, self.clear), ([], []))
        obstacles, clear = self._see([m.TOF_NO_DATA] * 63 + [700])
        self.assertEqual((len(obstacles), len(clear)), (1, 1), 'одной измеренной зоны хватает')

    def test_only_real_frames_of_expected_sensors_become_clouds(self) -> None:
        self._tick(
            self.hub.tof(0, [700] * 64, simulated=True),
            self.hub.tof(4, [700] * 64, simulated=False),   # такого порта в TOF_SENSORS=4 нет
            self.hub.tof(0, [700] * 16, simulated=False),
        )
        self.assertEqual((self.obstacles, self.clear), ([], []))
        self._tick(self.hub.info(protocol=m.PROTOCOL_VERSION + 1), *self._frames(0))
        self.assertEqual((self.obstacles, self.clear), ([], []), 'раскладка чужого протокола неизвестна')
        self._tick(self.hub.info(), *self._frames(0))
        self.assertEqual((len(self.obstacles), len(self.clear)), (1, 1))

    # ----------------------------------------------------------- молчание
    def test_silent_sensor_degrades_health_and_is_named_once(self) -> None:
        self._tick(self.hub.info(), self.hub.status(tof_mask=0x0F), *self._frames(0, 1, 2, 3))
        health = self._health()
        self.assertEqual((health['status'], health['tof_silent']), (STATUS_HEALTHY, []))

        self._tick(
            self.hub.status(uptime_ms=9000, tof_mask=0x0F),
            *self._frames(0, 1, 3),
            advance=self.node._rangefinders.silent_after + 1.0,
        )
        for _ in range(2):
            health = self._health()
        self.assertEqual((health['status'], health['tof_silent']), (STATUS_DEGRADED, ['rear_left']))
        warnings = [text for text in self._logged('warning') if 'rangefinders are silent' in text]
        self.assertEqual(len(warnings), 1)
        self.assertIn('rear_left', warnings[0])

        self._tick(self.hub.status(uptime_ms=9500, tof_mask=0x0F), *self._frames(2))
        health = self._health()
        self.assertEqual((health['status'], health['tof_silent']), (STATUS_HEALTHY, []))
        self.assertIn('floor rangefinders are all sending again', self._logged('info'))

    def test_sensor_that_measures_nothing_is_silent(self) -> None:
        blind = self.hub.tof(1, [m.TOF_NO_DATA] * 64, simulated=False)
        self._tick(self.hub.info(), self.hub.status(tof_mask=0x0F), *self._frames(0, 1, 2, 3))
        self._tick(self.hub.status(uptime_ms=9000, tof_mask=0x0F), *self._frames(0, 2, 3), blind,
                   advance=self.node._rangefinders.silent_after + 1.0)
        health = self._health()
        self.assertEqual((health['status'], health['tof_silent']), (STATUS_DEGRADED, ['front_right']))

    def test_sensors_have_time_to_start(self) -> None:
        limit = self.node._rangefinders.silent_after
        self._tick(self.hub.info(), self.hub.status(), advance=limit - 1.0)
        self.assertEqual(self._health()['tof_silent'], [])
        self._tick(self.hub.status(uptime_ms=9000), advance=2.0)
        self.assertEqual(self._health()['tof_silent'], list(tof_zones.SENSORS[:4]))

    def test_the_board_starts_sensors_one_by_one(self) -> None:
        # Когда приходит первый кадр последнего датчика: замер прошивки 3.3.0 в эмуляторе.
        for setting, last_started in (('2', 8.1), ('4', 17.1), ('8', 39.6)):
            names = tof_zones.sensors_of(setting)
            waiting = tof_clouds.FloorRangefinders(self.node, names, 0.0)
            self.assertEqual(waiting.silent(last_started), [], f'датчиков {setting}: ещё запускаются')


# ── Плата питания ────────────────────────────────────────────────────────


class TestHazards(_BridgeCase):
    """Вода, газ, жар и вставший кулер: сказать вслух и написать хозяину (``hazard_watch``)."""

    def _notices(self) -> List[str]:
        return [msg.data for msg in self.node._notice_pub.published]

    def _spoken(self) -> List[str]:
        return [call.args[1].text for call in self.speech.say.call_args_list]

    def test_water_is_spoken_and_written(self) -> None:
        self._tick(self.hub.info(version=(3, 5, 0)), self.hub.hazard(), self.hub.status())
        self.assertEqual((self._spoken(), self._notices()), ([], []))
        self._tick(self.hub.hazard(water=(True, False)), self.hub.status(uptime_ms=6000, flags=m.FLAG_WATER))
        self.assertIn('вода', self._spoken()[0])
        self.assertEqual(len(self._notices()), 1)
        self.assertEqual(self.speech.say.call_args.kwargs['agent'], self.speech.SYSTEM_AGENT)
        self.assertEqual(self._published()[-1]['water'], [True, False])
        self.assertEqual(self._published()[-1]['gas_raw'], 30000)

    def test_stalled_fan_is_told(self) -> None:
        self._tick(self.hub.info(), self.hub.fans(stalled=(False, True)), self.hub.status())
        self.assertIn('правый кулер', self._spoken()[0])

    def test_simulated_trouble_scares_nobody(self) -> None:
        flags = m.FLAG_SIMULATION
        self._tick(self.hub.info(), self.hub.hazard(water=(True, True)), self.hub.status(flags=flags))
        self.assertEqual((self._spoken(), self._notices()), ([], []))

    def test_board_with_old_firmware_shows_no_water(self) -> None:
        self._tick(self.hub.info(), self.hub.status())
        self.assertIsNone(self._published()[-1]['water'])
        self.assertIsNone(self._published()[-1]['gas_raw'])


class TestPowerBoard(_BridgeCase):
    """Просьба снять питание со всего робота и аварийный грибок."""

    def _ask(self, seconds: int, status: int) -> Dict[str, Any]:
        """Попросить мост снять питание; ``status`` - чем ответит плата датчиков."""
        with ThreadPoolExecutor(max_workers=1) as asker:
            answer = asker.submit(self.node._power_cut.ask, seconds, 5.0)
            while not answer.done():
                self._tick()
                for frame in commands_in(self.port.take_written()):
                    if frame.type == m.Cmd.POWER_OFF:
                        self.assertEqual(frame.payload, m.cmd_power_off(seconds)[1])
                        self._tick(self.hub.ack(frame.type, frame.seq, status))
            return answer.result()

    def test_request_to_cut_the_power_reaches_the_board(self) -> None:
        self._tick(self.hub.info(version=(3, 4, 0)), self.hub.status())
        self.assertEqual(self._ask(76, m.AckStatus.OK), {'cut': True})
        self.assertFalse([text for text in self._logged('warning') if 'rejected' in text])

    def test_refusal_of_the_board_is_answered_and_explained_in_the_log(self) -> None:
        self._tick(self.hub.info(), self.hub.status())
        for status, why, words in (
            (m.AckStatus.UNKNOWN_COMMAND, 'old_firmware', 'firmware before 3.4'),
            (m.AckStatus.UNAVAILABLE, 'no_power_board', 'does not see the power board'),
        ):
            self.assertEqual(self._ask(76, status), {'cut': False, 'why': why})
            self.assertIn(words, self._logged('warning')[-1])

    def test_board_of_another_protocol_is_not_asked(self) -> None:
        self._tick(self.hub.info(protocol=2))
        self.assertEqual(self._ask(76, m.AckStatus.OK), {'cut': False, 'why': 'no_hub'})

    def test_service_works_while_the_bridge_waits_for_the_board(self) -> None:
        with patch.dict(os.environ, {'SENSOR_UART_PORT': '/nowhere/sensor_hub', 'POWER_CUT_PORT': '0'}):
            node = PerceptionBridge()
        try:
            host, port = node._power_cut.server.server_address
            self.assertEqual(host, '127.0.0.1')
            request = Request(f'http://{host}:{port}/power_cut', data=b'{"after_s": 76}')
            with ThreadPoolExecutor(max_workers=1) as asker:
                reply = asker.submit(lambda: json.loads(urlopen(request, timeout=5).read()))
                while not reply.done():
                    node._read_sensors()
            self.assertEqual(reply.result(), {'cut': False, 'why': 'no_hub'})
        finally:
            node.destroy_node()

    def test_service_is_off_by_default_and_a_bad_port_does_not_stop_the_bridge(self) -> None:
        for port in ('', 'power'):
            with patch.dict(os.environ, {'SENSOR_UART_PORT': '/nowhere/sensor_hub', 'POWER_CUT_PORT': port}):
                node = PerceptionBridge()
            self.assertIsNone(node._power_cut.server)
            self.assertEqual(node.get_logger().error.called, bool(port))
            node.destroy_node()

    def test_emergency_stop_is_logged_on_change(self) -> None:
        released, pressed = m.FLAG_POWER_BOARD, m.FLAG_POWER_BOARD | m.FLAG_ESTOP
        for second, flags in enumerate((0, released, pressed, pressed, released), 1):
            self._tick(self.hub.status(uptime_ms=second * 1000, flags=flags))
        self.assertEqual([snapshot['estop'] for snapshot in self._published()], [None, False, True, True, False])
        self.assertEqual(len([text for text in self._logged('warning') if 'button is pressed' in text]), 1)
        self.assertEqual(len([text for text in self._logged('info') if 'button is released' in text]), 2)

    def test_power_that_was_not_cut_does_not_spoil_the_data(self) -> None:
        self._tick(self.hub.info(), self.hub.status(errors=m.ERR_POWER_OFF))
        self.assertEqual(self._health()['status'], STATUS_HEALTHY)
        self.assertIn('12 V of the power board is still here', self._logged('warning')[-1])


if __name__ == '__main__':
    unittest.main()
