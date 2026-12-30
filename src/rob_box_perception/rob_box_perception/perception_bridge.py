#!/usr/bin/env python3
"""
perception_bridge.py - мост платы датчиков робота в ROS 2.

Читает с последовательного порта поток двоичных кадров платы датчиков (протокол версии 1,
пакет ``sensor_hub``; прошивка - https://github.com/krikz/robot_sensor_hub) и публикует:

* ``/sensors/data`` - снимок показаний платы, JSON, на каждое сообщение Status (раз в секунду);
* ``/perception/health`` - здоровье самого моста, JSON;
* ``/tof/points`` и ``/tof/clear`` - облака дальномеров у пола (``tof_clouds``), если они есть: их читают
  карты Nav2 и сторож близости.

Дальномеры включает переменная ``TOF_SENSORS`` (``0`` | ``2`` | ``4`` | ``8`` - сколько их стоит): мост просит
плату их опрашивать. По умолчанию выключены.

Переменная ``POWER_CUT_PORT`` включает приём просьбы «снять питание со всего робота» (``power_cut``): так робот,
которому сказали «выключайся», обесточивает себя, когда его компьютеры погасли.

Порт задают переменные ``SENSOR_UART_PORT`` и ``SENSOR_UART_BAUD``. Порт назван, а платы нет -
мост ждёт её: раз в секунду пробует открыть порт и начинает обмен, когда плата появилась. Так же
он переживает перетыкание: пропавший порт закрывает и ждёт снова. Порт не назван и порта по
умолчанию нет (узел запущен там, где платы не бывает) - мост работает заглушкой: ничего не читает
и таймеров не заводит.

Параметр ``simulation`` (``keep`` | ``on`` | ``off``; начальное значение - из переменной
``SENSOR_HUB_SIMULATE``) просит плату включить или выключить имитацию датчиков. Его можно
менять на ходу: ``ros2 param set /perception_bridge simulation on``.
"""

import json
import os
import time
from typing import Any, Dict, List, Optional

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rob_box_perception.sensor_hub import messages as hub
from rob_box_perception.power_cut import PowerCut, serve as serve_power_cut
from rob_box_perception.ros_exit import shutdown_rclpy
from rob_box_perception.sensor_hub.session import HubSession
from rob_box_perception.sensor_hub.snapshot import build_snapshot
from std_msgs.msg import String


DEFAULT_UART_PORT = '/dev/ttyAMA0'
DEFAULT_UART_BAUD = 115200
SENSOR_READ_PERIOD = 0.1   # 10 Hz
HEALTH_PERIOD = 1.0        # 1 Hz
DATA_TIMEOUT = 3.0         # столько секунд без кадров - данные устарели
READ_CHUNK = 4096
#: Столько сбоев порта подряд - и мост считает, что плата пропала: закрывает порт и ждёт её снова.
#: Порт открывается заново по имени (``/dev/sensor_hub``), так что новый номер устройства после
#: перетыкания не мешает.
MAX_PORT_FAILURES = 20
STATUS_HEALTHY = 'HEALTHY'
STATUS_DEGRADED = 'DEGRADED'
STATUS_UNKNOWN = 'UNKNOWN'
SIMULATION_MODES = {'keep': None, 'on': True, 'off': False}
#: Ошибки платы, которые не делают данные негодными: потери на линии, память о прошлом сбое, неснятое питание.
SOFT_DEVICE_ERRORS = frozenset({'tx_dropped', 'rx_errors', 'watchdog_reset', 'power_off'})
#: Что делать с ошибкой платы, когда по одному имени этого не понять.
DEVICE_ERROR_HINTS = {
    'adc_reference': (
        'the ADC has no reference voltage, voltages and chip temperature are not measured: '
        'solder the VREF jumper on the YD-RP2040 module'
    ),
    'power_off': 'asked to cut the power, but the 12 V of the power board is still here',
}
#: То же про отказ на команду: ключ - команда и причина отказа.
REJECTION_HINTS = {
    (hub.Cmd.SET_TOF, hub.AckStatus.UNAVAILABLE): (
        'the I2C multiplexer of the floor rangefinders does not answer; asking again. '
        'Board v1.0 and firmware before 3.3 have no rangefinders: see TOF_SENSORS'
    ),
    (hub.Cmd.POWER_OFF, hub.AckStatus.UNAVAILABLE): 'it does not see the power board, the power stays on',
    (hub.Cmd.POWER_OFF, hub.AckStatus.UNKNOWN_COMMAND): 'firmware before 3.4 cannot cut the power',
}
LOG_LEVEL_WARNING = 2


def _open_uart(port: str, baud: int) -> Optional[Any]:
    """Open the UART port. Returns None when hardware is absent (dev hosts)."""
    try:
        import serial  # type: ignore
    except ImportError:
        return None
    if not os.path.exists(port):
        return None
    try:
        # timeout=0: чтение отдаёт то, что уже пришло, и не ждёт.
        return serial.Serial(port, baud, timeout=0, write_timeout=0.2)
    except Exception:
        return None


def _simulation_mode_from_env() -> str:
    """Перевести ``SENSOR_HUB_SIMULATE`` в режим: ``on``, ``off`` или ``keep`` (не трогать)."""
    value = os.getenv('SENSOR_HUB_SIMULATE', '').strip().lower()
    if value in ('1', 'true', 'on', 'yes'):
        return 'on'
    if value in ('0', 'false', 'off', 'no'):
        return 'off'
    return 'keep'


class PerceptionBridge(Node):
    """Читает поток платы датчиков и публикует его снимком в ``/sensors/data``."""

    def __init__(self) -> None:
        """Инициализировать perception bridge."""
        super().__init__('perception_bridge')

        # ---- Parameters (overridable from launch) -------------------------
        self.declare_parameter('sensor_read_period', SENSOR_READ_PERIOD)
        self.declare_parameter('health_period', HEALTH_PERIOD)
        self.declare_parameter('simulation', _simulation_mode_from_env())
        self._sensor_period = float(
            self.get_parameter('sensor_read_period').value
        )
        self._health_period = float(self.get_parameter('health_period').value)

        # ---- UART ---------------------------------------------------------
        named_port = os.getenv('SENSOR_UART_PORT')
        port = named_port or DEFAULT_UART_PORT
        baud = int(os.getenv('SENSOR_UART_BAUD', str(DEFAULT_UART_BAUD)))
        self._port = port
        self._baud = baud
        self._uart = _open_uart(port, baud)
        # Порт назван явно - плату ждут: мост работает и без неё и подхватит её, когда появится.
        self._wait_for_device = self._uart is not None or bool(named_port)
        self._stub_mode = not self._wait_for_device
        self._device_lost = False
        if self._stub_mode:
            self.get_logger().warning(
                f'Sensor UART {port} not available; reads will no-op until '
                f'hardware is attached.'
            )
        elif self._uart is None:
            self.get_logger().warning(
                f'Sensor UART {port} is not there yet; waiting for the sensor hub'
            )

        # ---- Обмен с платой -----------------------------------------------
        self._published = 0
        self._port_failures = 0
        self._status = STATUS_UNKNOWN
        self._reported_bad_mode: Optional[str] = None
        self._reported_silent: List[str] = []
        self._rangefinders = self._create_rangefinders()
        self._reported_estop: Optional[bool] = None
        self._power_cut = PowerCut()
        self._power_cut_server = self._create_power_cut_server()
        self._start_session()

        # ---- Publishers ---------------------------------------------------
        self._sensor_pub = self.create_publisher(
            String, '/sensors/data', 10
        )
        self._health_pub = self.create_publisher(
            String, '/perception/health', 10
        )

        # ---- Timers -------------------------------------------------------
        # A missing UART is an intentional development stub.  Avoid creating
        # periodic callbacks in that mode: _read_sensors would be a no-op and
        # repeated UNKNOWN health snapshots only add CPU/DDS overhead.
        self._sensor_timer = None
        self._health_timer = None
        if self._stub_mode:
            self._publish_health()
        else:
            self._sensor_timer = self.create_timer(
                self._sensor_period, self._read_sensors
            )
            self._health_timer = self.create_timer(
                self._health_period, self._publish_health
            )

        self.get_logger().info(
            f'perception_bridge up (port={port} baud={baud} '
            f'stub={self._stub_mode} period={self._sensor_period}s)'
        )

    def _create_rangefinders(self) -> Optional[Any]:
        """Завести облака дальномеров у пола, если ``TOF_SENSORS`` говорит, что они стоят."""
        setting = os.getenv('TOF_SENSORS', '')
        if setting.strip() in ('', '0'):
            self.get_logger().info('floor rangefinders are off (TOF_SENSORS=0)')
            return None
        # numpy и облака нужны только дальномерам: без них мост их не загружает.
        from rob_box_nav_common.tof_zones import sensors_of
        try:
            names = sensors_of(setting)
        except ValueError as exc:
            self.get_logger().error(f'floor rangefinders are off: {exc}')
            return None
        from rob_box_perception.camera_tilt import CameraTilt
        from rob_box_perception.tof_clouds import FloorRangefinders
        self.get_logger().info(f'floor rangefinders are on: {", ".join(names)}')
        return FloorRangefinders(self, names, time.monotonic(), CameraTilt(self))

    def _create_power_cut_server(self) -> Optional[Any]:
        """Принимать просьбу снять питание, если ``POWER_CUT_PORT`` назвал порт."""
        port = os.getenv('POWER_CUT_PORT', '').strip()
        if not port or self._stub_mode:
            return None
        try:
            return serve_power_cut(self._power_cut, int(port))
        except (OSError, ValueError) as exc:
            self.get_logger().error(f'the robot cannot cut its own power: POWER_CUT_PORT={port}: {exc}')
            return None

    def _start_session(self) -> None:
        """Начать обмен с чистого листа: плата новая, вернулась или могла перезагрузиться."""
        self._session = HubSession()
        self._reported_errors: tuple = ()
        self._reported_simulation: Optional[bool] = None
        self._reported_info: Optional[tuple] = None
        self._apply_simulation_parameter()
        if self._rangefinders is not None:
            self._session.desired_tof = self._rangefinders.request

    # -----------------------------------------------------------------------
    # Sensor loop
    # -----------------------------------------------------------------------

    def _read_sensors(self) -> None:
        if self._uart is None:
            self._power_cut.pass_on(None)
            return
        now = time.monotonic()
        try:
            data = self._uart.read(READ_CHUNK)
        except Exception as exc:
            self._port_failed('read', exc)
            return

        for message in self._session.feed(data or b'', now):
            self._handle(message, now)
        self._forward_device_notes()
        self._power_cut.pass_on(self._session if self._session.compatible else None)

        try:
            outgoing = self._session.output(now)
            if outgoing:
                self._uart.write(outgoing)
        except Exception as exc:
            self._port_failed('write', exc)
            return
        self._port_failures = 0

    def _handle(self, message: Any, now: float) -> None:
        if isinstance(message, hub.Info):
            self._report_info(message)
        elif isinstance(message, hub.Status):
            self._report_status(message)
            self._publish_snapshot(now)
        elif isinstance(message, hub.Tof) and self._rangefinders is not None:
            if self._session.compatible is not False:
                self._rangefinders.publish(message, now)
        elif isinstance(message, hub.Ack) and message.command == hub.Cmd.POWER_OFF:
            self._power_cut.answered(message)

    def _publish_snapshot(self, now: float) -> None:
        if self._session.compatible is False:
            return   # чужая версия протокола: раскладка полей неизвестна, данные не выдаём
        snapshot = build_snapshot(self._session, self._published + 1, time.time(), now)
        msg = String()
        msg.data = json.dumps(snapshot, separators=(',', ':'))
        self._sensor_pub.publish(msg)
        self._published += 1

    def _port_failed(self, action: str, exc: Exception) -> None:
        self._port_failures += 1
        if self._port_failures == 1 or self._port_failures % 10 == 0:
            self.get_logger().warning(
                f'UART {action} failed ({self._port_failures} in a row): {exc}'
            )
        if self._port_failures >= MAX_PORT_FAILURES:
            self._drop_port()

    def _drop_port(self) -> None:
        """Плата пропала: закрыть порт и ждать, когда она появится снова."""
        self.get_logger().error(
            f'Sensor UART {self._port} is gone; waiting for the sensor hub to come back'
        )
        try:
            if self._uart is not None:
                self._uart.close()
        except Exception:
            pass
        self._uart = None
        self._port_failures = 0
        self._device_lost = True
        self._wait_for_device = True

    def _ensure_port(self) -> None:
        """Пока платы нет - раз в такт здоровья пробовать открыть порт заново."""
        if self._uart is not None or not self._wait_for_device:
            return
        uart = _open_uart(self._port, self._baud)
        if uart is None:
            return
        self._uart = uart
        self._port_failures = 0
        self._device_lost = False
        self._start_session()
        self.get_logger().info(f'Sensor UART {self._port} opened; talking to the sensor hub')

    # -----------------------------------------------------------------------
    # Что плата рассказала о себе
    # -----------------------------------------------------------------------

    def _report_info(self, info: Any) -> None:
        # Плата повторяет Info раз в 10 с: в журнал идут первый ответ и перемены, а не каждая копия (#5611).
        identity = (info.version_text, info.protocol, info.board, info.reset_reason, info.uid)
        if identity == self._reported_info:
            return
        self._reported_info = identity
        self.get_logger().info(
            f'sensor hub: firmware {info.version_text}, protocol {info.protocol}, '
            f'board {info.board}, reset reason {info.reset_reason}, uid {info.uid}'
        )
        if info.protocol != hub.PROTOCOL_VERSION:
            self.get_logger().error(
                f'sensor hub speaks protocol {info.protocol}, this bridge understands '
                f'{hub.PROTOCOL_VERSION}: data is not published'
            )

    def _report_status(self, status: Any) -> None:
        errors = tuple(hub.error_names(status.errors))
        if errors != self._reported_errors:
            self._reported_errors = errors
            if errors:
                names = ', '.join(errors)
                hints = ''.join(
                    f' ({DEVICE_ERROR_HINTS[name]})' for name in errors if name in DEVICE_ERROR_HINTS
                )
                self.get_logger().warning(f'sensor hub errors: {names}{hints}')
            else:
                self.get_logger().info('sensor hub errors cleared')
        if status.simulation != self._reported_simulation:
            self._reported_simulation = status.simulation
            if status.simulation:
                self.get_logger().warning(
                    'sensor hub is in SIMULATION mode: /sensors/data carries synthetic values'
                )
            else:
                self.get_logger().info('sensor hub reports real sensors')
        if status.estop != self._reported_estop:
            self._reported_estop = status.estop
            if status.estop:
                self.get_logger().warning('emergency stop button is pressed: the motors have no power')
            elif status.estop is not None:
                self.get_logger().info('emergency stop button is released')

    def _forward_device_notes(self) -> None:
        """Передать в журнал узла то, что плата сказала словами, и отказы на команды."""
        session = self._session
        for log in session.pending_logs:
            if log.level >= LOG_LEVEL_WARNING:
                self.get_logger().warning(f'sensor hub: {log.text}')
            else:
                self.get_logger().info(f'sensor hub: {log.text}')
        for text in session.pending_texts:
            self.get_logger().info(f'sensor hub says: {text}')
        for ack in session.rejected:
            hint = REJECTION_HINTS.get((ack.command, ack.status))
            self.get_logger().warning(
                f'sensor hub rejected command 0x{ack.command:02X} (status {ack.status})'
                + (f': {hint}' if hint else '')
            )
        session.pending_logs.clear()
        session.pending_texts.clear()
        session.rejected.clear()

    def _apply_simulation_parameter(self) -> None:
        mode = str(self.get_parameter('simulation').value)
        if mode in SIMULATION_MODES:
            self._session.desired_simulation = SIMULATION_MODES[mode]
        elif mode != self._reported_bad_mode:
            self._reported_bad_mode = mode
            self.get_logger().warning(
                f'simulation parameter must be keep, on or off; got {mode!r}'
            )

    # -----------------------------------------------------------------------
    # Health loop
    # -----------------------------------------------------------------------

    def _silent_rangefinders(self, now: float) -> Optional[List[str]]:
        """Дальномеры, которые молчат (``None`` - выключены); перемены - в журнал."""
        if self._rangefinders is None:
            return None
        silent = self._rangefinders.silent(now)
        if silent != self._reported_silent:
            self._reported_silent = silent
            if silent:
                self.get_logger().warning(
                    f'floor rangefinders are silent: {", ".join(silent)}; '
                    f'low obstacles on that side are not seen'
                )
            else:
                self.get_logger().info('floor rangefinders are all sending again')
        return silent

    def _health_status(self, age: Optional[float], silent: Optional[List[str]]) -> str:
        session = self._session
        if self._device_lost:
            return STATUS_DEGRADED   # плата была и пропала
        bad = session.crc_errors + session.undecodable
        if session.frames == 0 and bad == 0:
            return STATUS_UNKNOWN
        hard_errors = set(self._reported_errors) - SOFT_DEVICE_ERRORS
        stale = age is None or age > DATA_TIMEOUT
        reasons = [
            session.compatible is False, bad > session.frames, stale, bool(hard_errors), bool(silent)
        ]
        return STATUS_DEGRADED if any(reasons) else STATUS_HEALTHY

    def _publish_health(self) -> None:
        self._ensure_port()
        self._apply_simulation_parameter()
        session = self._session
        now = time.monotonic()
        if session.last_frame_time is None:
            age = None
        else:
            age = now - session.last_frame_time

        silent = self._silent_rangefinders(now)
        self._status = self._health_status(age, silent)
        snapshot: Dict[str, Any] = {
            'status': self._status,
            'ok_reads': session.frames,
            'bad_reads': session.crc_errors + session.undecodable,
            'frames_lost': session.lost,
            'published': self._published,
            'stub_mode': self._stub_mode,
            'port_open': self._uart is not None,
            'data_age_s': age,
            'fw': None if session.info is None else session.info.version_text,
            'protocol_ok': session.compatible,
            'simulated': self._reported_simulation,
            'device_errors': list(self._reported_errors),
            'device_restarts': session.restarts,
            'tof_silent': silent,
            'ts': time.time(),
        }
        msg = String()
        msg.data = json.dumps(snapshot, separators=(',', ':'))
        self._health_pub.publish(msg)

    # -----------------------------------------------------------------------
    # Lifecycle
    # -----------------------------------------------------------------------

    def destroy_node(self) -> None:
        """Остановить таймеры, закрыть UART и уничтожить ноду."""
        try:
            if self._sensor_timer is not None:
                self._sensor_timer.cancel()
            if self._health_timer is not None:
                self._health_timer.cancel()
        except Exception:
            pass
        if self._power_cut_server is not None:
            self._power_cut_server.shutdown()
            self._power_cut_server.server_close()
        try:
            if self._uart is not None and not self._stub_mode:
                self._uart.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None) -> None:
    """Запустить ноду perception bridge."""
    rclpy.init(args=args)
    node = PerceptionBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        shutdown_rclpy(rclpy)


if __name__ == '__main__':
    main()
