#!/usr/bin/env python3
"""
Публикатор ``/battery_state`` (sensor_msgs/BatteryState) из ros2_control (#4002).

Напряжение батареи ``vesc_nexus`` отдаёт в ros2_control интерфейсом ``battery/voltage``.
На Lyrical его публикует ``battery_state_broadcaster`` (ros2_controllers 6.11,
5 Гц, ``docker/main/config/controllers/controller_manager.yaml``) в
``/battery_state_broadcaster/battery_state``. На Humble узел брал его из
``/dynamic_joint_states``, но ``joint_state_broadcaster`` 6.x этот топик больше не
публикует (ros2_controllers #2187, #6302) - без смены входа заряд был бы «неизвестен».

Процент у broadcaster-а линейный и в 0..100, поэтому ``/battery_state`` для потребителей
(``GetRobotStatusTool``, ``face_node``, ``context_aggregator``) по-прежнему строит этот
узел: доля времени до отключения плат (``rob_box_core.battery``), сглаживание просадок под
нагрузкой, «устарело» - ``present=False``.

Подписка стоит за воротами (``rob_box_core.message_gate``, #5301): исполнитель берёт из неё
одно самое свежее сообщение на каждую публикацию.

Подписывается на:
- /battery_state_broadcaster/battery_state (sensor_msgs/BatteryState), одно сообщение
  на публикацию

Публикует:
- /battery_state (sensor_msgs/BatteryState): voltage, percentage 0..1
  (от напряжения, сглаженного EMA), present. Нет свежего напряжения -
  present=False и NaN (не «полная»).
- /battery/notice (std_msgs/String): «батарея садится» хозяину в чат, шлёт бот
  (telegram_node). То же самое - вслух, просьбой владельцу речи (#5396).

Батарея кончилась - узел просит агента здоровья своей платы погасить все три платы чисто
(``POST /power_off``, ``docker/common/scripts/health/board_power.py``).

Раз в ``log_period`` секунд (60) пишет в журнал строку «батарея ... В»: последнее, сглаженное,
процент, мин/макс за период - ряд разряда в Loki.

Вся логика разбора и шкалы - в ``battery_state.py`` (чистые функции).
"""

import json
import time
import urllib.request

import rclpy
from rclpy.callback_groups import CallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from rob_box_core import speech_client
from rob_box_core.message_gate import gated_callback_group
from rob_box_core.utterance import Utterance
from rob_box_perception.ros_exit import shutdown_rclpy
from rob_box_perception.battery_state import (
    battery_fields,
    DEFAULT_LOG_PERIOD_S,
    DEFAULT_SMOOTHING_TAU_S,
    DEFAULT_STALE_S,
    DrainWatch,
    voltage_from_battery_state,
    VoltageLog,
    VoltageSmoother,
)

from sensor_msgs.msg import BatteryState
from std_msgs.msg import String


#: Агент здоровья этой платы: он гасит робота целиком (сеть у контейнера и агента - хоста).
POWER_OFF_URL = 'http://127.0.0.1:9108/power_off'
#: Слова уже сказаны, ждать нечего. Молчащую плату агент ждёт секунды - отсюда срок ответа.
POWER_OFF_AFTER_S = 1.0
POWER_OFF_TIMEOUT_S = 10.0


class BatteryStateNode(Node):
    """``/battery_state_broadcaster/battery_state`` (напряжение) -> ``/battery_state``."""

    def __init__(self):
        """Создать подписку и таймер публикации."""
        super().__init__('battery_state_publisher')
        self.declare_parameter('publish_rate', 2.0)
        self.declare_parameter('stale_timeout', DEFAULT_STALE_S)
        # Постоянная времени EMA напряжения, с (0 - без сглаживания): процент
        # не должен прыгать от просадок под нагрузкой во время езды.
        self.declare_parameter('smoothing_tau', DEFAULT_SMOOTHING_TAU_S)
        # Раз в столько секунд - строка «батарея ... В» в журнал (0 - не писать): ряд в Loki.
        self.declare_parameter('log_period', DEFAULT_LOG_PERIOD_S)

        self._stale_s = float(self.get_parameter('stale_timeout').value)
        self._smoother = VoltageSmoother(float(self.get_parameter('smoothing_tau').value))
        self._voltage_log = VoltageLog(float(self.get_parameter('log_period').value))
        self._drain = DrainWatch()
        self._voltage = None
        self._voltage_at = None  # time.monotonic() последнего валидного замера

        # Топики литералами: AST-гард seam_without_consumer не видит параметры.
        # Ворота и глубина очереди 1 (#5301): исполнитель берёт самое свежее сообщение,
        # когда ворота открыты, остальные узел не будят. Открыты со старта, чтобы первая
        # публикация не ушла пустой; дальше их открывает каждая публикация.
        self._battery_gate = gated_callback_group(CallbackGroup)
        self._battery_gate.open()
        self.create_subscription(
            BatteryState, '/battery_state_broadcaster/battery_state', self.on_battery_state, 1,
            callback_group=self._battery_gate)
        self._pub = self.create_publisher(BatteryState, '/battery_state', 10)
        self._notice_pub = self.create_publisher(String, '/battery/notice', 10)
        speech_client.prepare(self, 'request')
        rate = float(self.get_parameter('publish_rate').value)
        self.create_timer(1.0 / rate, self.publish_state)

    def on_battery_state(self, msg: BatteryState):
        """Запомнить последнее валидное напряжение батареи (NaN, ноль - не замер)."""
        volts = voltage_from_battery_state(msg.present, msg.voltage)
        if volts is not None:
            now = time.monotonic()
            self._voltage = volts
            self._voltage_at = now
            self._smoother.update(volts, now)
            self._voltage_log.add(volts, now)

    def publish_state(self):
        """Опубликовать BatteryState (present=False, если данных нет)."""
        age = None
        if self._voltage_at is not None:
            age = time.monotonic() - self._voltage_at
        fields = battery_fields(self._voltage, age, self._stale_s, self._smoother.value)
        line = self._voltage_log.take(time.monotonic(), self._smoother.value, fields.percentage)
        if line is not None:
            self.get_logger().info(line)
        if fields.present:
            advice = self._drain.step(self._voltage, self._smoother.value, time.monotonic())
            if advice.words is not None:
                self._tell(advice.words)
            if advice.power_off:
                self._power_off()
        else:
            self._smoother.reset()  # данные устарели: следующая выборка - без задержки
        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.voltage = fields.voltage
        msg.percentage = fields.percentage
        msg.present = fields.present
        # Датчиков тока/заряда/температуры нет - честно NaN, не нули.
        nan = float('nan')
        msg.current = nan
        msg.charge = nan
        msg.capacity = nan
        msg.design_capacity = nan
        msg.temperature = nan
        msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_UNKNOWN
        msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_UNKNOWN
        msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
        msg.location = '10S4P Li-ion (2x smartONE 10S2P)'
        self._pub.publish(msg)
        # Следующий замер - к следующей публикации: stale_timeout (5 с) с запасом
        # покрывает его возраст (период публикации, 0.5 с).
        self._battery_gate.open()

    def _tell(self, words: str):
        """Сказать вслух и написать хозяину."""
        volts = f'{self._voltage:.1f}'.replace('.', ',')
        self.get_logger().info(f'о батарее вслух и в чат: {words} ({volts} В)')
        self._notice_pub.publish(String(data=f'🔋 {words} Сейчас {volts} В.'))
        speech_client.say(self, Utterance(text=words), agent=speech_client.SYSTEM_AGENT)

    def _power_off(self):
        """Попросить погасить платы. Отказ - только в журнал: через минуту питание пропадёт само."""
        ask = {'reason': f'батарея кончилась, {self._voltage:.1f} В', 'after_s': POWER_OFF_AFTER_S}
        try:
            with urllib.request.urlopen(
                    POWER_OFF_URL, data=json.dumps(ask).encode('utf-8'), timeout=POWER_OFF_TIMEOUT_S) as reply:
                self.get_logger().info(f"батарея кончилась, платы гаснут: {reply.read().decode('utf-8')}")
        except OSError as error:
            self.get_logger().error(f'батарея кончилась, а платы чисто не погаснут: {error}')


def main(args=None):
    """Точка входа."""
    rclpy.init(args=args)
    node = BatteryStateNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        shutdown_rclpy(rclpy)


if __name__ == '__main__':
    main()
