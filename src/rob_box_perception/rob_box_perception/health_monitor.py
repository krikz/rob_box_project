#!/usr/bin/env python3
"""
health_monitor.py - Простой мониторинг здоровья ROS2 системы.

Утилита для проверки активных нод, топиков и логов.
Может использоваться для диагностики проблем.

Usage:
    ros2 run rob_box_perception health_monitor
"""

import time

from rcl_interfaces.msg import Log
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rob_box_perception.ros_exit import shutdown_rclpy
from std_msgs.msg import String


class HealthMonitor(Node):
    """Простой монитор здоровья системы."""

    def __init__(self):
        """Инициализировать монитор здоровья системы."""
        super().__init__('health_monitor')

        # Параметры
        self.declare_parameter('enable_sounds', True)
        self.enable_sounds = self.get_parameter('enable_sounds').value

        self.errors = []
        self.warnings = []
        self.last_status = None  # Для отслеживания изменений статуса
        self._start_time = time.time()  # Для startup grace period
        self._startup_grace_sec = 90  # Первые 90с — не DEGRADED от icp-шума

        # Известные шумные паттерны при старте (не реальные краши)
        self._noise_patterns = [
            'guess_from_tf',  # icp_odometry до инициализации TF
        ]

        # Подписка на логи
        self.rosout_sub = self.create_subscription(
            Log,
            '/rosout',
            self.on_log,
            100
        )

        # Publisher для звуков
        self.sound_pub = self.create_publisher(
            String, '/voice/sound/trigger', 10
        )

        # Таймер отчётов: статус и звуки — каждые 5 с, а печать — только при изменении и пульсом.
        # Полная сводка каждые 5 с давала ~14 400 строк в час — около 70 % журнала робота в Loki,
        # и старые ошибки перепечатывались тысячи раз (разбор 21.12).
        self.declare_parameter('report_heartbeat_sec', 600.0)
        self.report_heartbeat_sec = float(
            self.get_parameter('report_heartbeat_sec').value
        )
        self._printed = None  # что напечатано последним: статус и хвосты ошибок/предупреждений
        self._printed_at = 0.0
        self.report_timer = self.create_timer(5.0, self.print_report)

        self.get_logger().info('🏥 Health Monitor запущен')
        self.get_logger().info('   Слушаем /rosout...')

    def _is_noise(self, msg_text: str) -> bool:
        """Проверяет, является ли сообщение известным стартап-шумом."""
        return any(pattern in msg_text for pattern in self._noise_patterns)

    def on_log(self, msg: Log):
        """Получен лог."""
        # Log levels: DEBUG=10, INFO=20, WARN=30, ERROR=40, FATAL=50
        if msg.level >= 40:  # ERROR or FATAL
            # Пропускаем известный стартап-шум
            if self._is_noise(msg.msg):
                return
            self.errors.append({
                'node': msg.name,
                'level': 'ERROR' if msg.level == 40 else 'FATAL',
                'msg': msg.msg,
                'time': time.time()
            })
            # Оставляем только последние 20 ошибок
            if len(self.errors) > 20:
                self.errors = self.errors[-20:]

        elif msg.level == 30:  # WARN
            self.warnings.append({
                'node': msg.name,
                'msg': msg.msg,
                'time': time.time()
            })
            # Оставляем только последние 10 предупреждений
            if len(self.warnings) > 10:
                self.warnings = self.warnings[-10:]

    def print_report(self):
        """Оценить здоровье системы; напечатать отчёт, если что-то изменилось или пора пульсу."""
        now = time.time()
        status, recent_errors = self._evaluate(now)
        if self._should_print(status, now):
            self._print_report_text(status, recent_errors, now)

    def _evaluate(self, now: float):
        """Статус системы и звук при его смене; вернуть (статус, ошибок за последнюю минуту)."""
        in_grace = (now - self._start_time) < self._startup_grace_sec
        critical = sum(1 for e in self.errors if e['level'] == 'FATAL')
        recent_errors = sum(1 for e in self.errors if now - e['time'] < 60)

        if critical > 0:
            status = '🚨 CRITICAL'
        elif recent_errors >= 5 and not in_grace:
            status = '⚠️  DEGRADED'
        else:
            status = '✅ HEALTHY'

        # Звуковой сигнал при изменении статуса
        if self.enable_sounds and status != self.last_status:
            if status == '🚨 CRITICAL':
                self._play_sound('error')
            elif status == '⚠️  DEGRADED':
                self._play_sound('confused')
            elif status == '✅ HEALTHY' and self.last_status is not None:
                # Восстановление
                self._play_sound('cute')

            self.last_status = status
        return status, recent_errors

    def _print_report_text(self, status: str, recent_errors: int, now: float):
        """Напечатать отчёт: статус, счётчики, последние ошибки и предупреждения."""
        print('\n' + '=' * 70)
        print('🏥 HEALTH REPORT')
        print('=' * 70)
        print(f'Status: {status}')
        print(
            f'Total Errors: {len(self.errors)} '
            f'(последние {recent_errors} за минуту)'
        )
        print(f'Total Warnings: {len(self.warnings)}')

        # Последние ошибки
        if self.errors:
            print('\n--- Recent Errors ---')
            for e in self.errors[-5:]:
                age = int(now - e['time'])
                print(
                    f"  [{e['level']}] {e['node']} ({age}s ago): "
                    f"{e['msg'][:60]}"
                )

        # Последние предупреждения
        if self.warnings:
            print('\n--- Recent Warnings ---')
            for w in self.warnings[-3:]:
                age = int(now - w['time'])
                print(f"  [WARN] {w['node']} ({age}s ago): {w['msg'][:60]}")

        print('=' * 70)

    def _should_print(self, status: str, now: float) -> bool:
        """Печатать при смене статуса, новой ошибке или предупреждении и раз в пульс."""
        key = (
            status,
            len(self.errors),
            self.errors[-1]['time'] if self.errors else None,
            len(self.warnings),
            self.warnings[-1]['time'] if self.warnings else None,
        )
        if key == self._printed and now - self._printed_at < self.report_heartbeat_sec:
            return False
        self._printed = key
        self._printed_at = now
        return True

    def _play_sound(self, sound_name: str):
        """Проиграть звуковой эффект."""
        try:
            msg = String()
            msg.data = sound_name
            self.sound_pub.publish(msg)
            self.get_logger().info(f'🎵 Health звук: {sound_name}')
        except Exception as e:
            self.get_logger().warning(f'⚠️  Ошибка триггера звука: {e}')


def main(args=None):
    """Запустить ноду монитора здоровья."""
    rclpy.init(args=args)
    node = HealthMonitor()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        shutdown_rclpy(rclpy)


if __name__ == '__main__':
    main()
