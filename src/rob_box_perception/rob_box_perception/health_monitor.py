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
        self._seen = 0  # сколько ошибок и предупреждений пришло всего
        self._printed = None  # что напечатано последним: статус и счётчик пришедшего
        self._printed_at = 0.0
        self.report_timer = self.create_timer(5.0, self.print_report)

        # Сводка помнит ошибку memory_sec и забывает: прошлое лежит в журналах самих узлов.
        # Без срока «Нода упала: /audio_node» печаталась при живом узле четыре часа подряд
        # (ночь 23.12, «16269s ago»), а один FATAL держал CRITICAL, пока его не вытеснят
        # 20 новых ошибок, — всё это время следующая беда не меняла статус и не звучала.
        self.declare_parameter('memory_sec', 600.0)
        self.memory_sec = float(self.get_parameter('memory_sec').value)

        # Звук смены статуса — не на каждое мигание. Разбор Зуба 21.12: 168 звуков за 57 ч,
        # 78 промежутков короче минуты — на пачках ошибок статус прыгал через порог
        # «5 ERROR за минуту» туда и обратно. Тревога DEGRADED звучит не чаще раза
        # в sound_pause_sec, CRITICAL — всегда.
        self.declare_parameter('sound_pause_sec', 300.0)
        self.sound_pause_sec = float(self.get_parameter('sound_pause_sec').value)
        self._alarm_at = None  # когда последний раз прозвучала тревога DEGRADED
        # Прозвучала ли тревога этого случая: без неё нет и звука возврата.
        self._alarm_sounded = False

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
            self._seen += 1
            # Оставляем только последние 20 ошибок
            if len(self.errors) > 20:
                self.errors = self.errors[-20:]

        elif msg.level == 30:  # WARN
            self.warnings.append({
                'node': msg.name,
                'msg': msg.msg,
                'time': time.time()
            })
            self._seen += 1
            # Оставляем только последние 10 предупреждений
            if len(self.warnings) > 10:
                self.warnings = self.warnings[-10:]

    def print_report(self):
        """Оценить здоровье системы; напечатать отчёт, если что-то изменилось или пора пульсу."""
        now = time.time()
        self._forget_old(now)
        status, recent_errors = self._evaluate(now)
        if self._should_print(status, now):
            self._print_report_text(status, recent_errors, now)

    def _forget_old(self, now: float):
        """Забыть ошибки и предупреждения старше memory_sec."""
        self.errors = [e for e in self.errors if now - e['time'] < self.memory_sec]
        self.warnings = [w for w in self.warnings if now - w['time'] < self.memory_sec]

    def _evaluate(self, now: float):
        """Статус системы и звук при его смене; вернуть (статус, ошибок за последнюю минуту)."""
        recent_errors = sum(1 for e in self.errors if now - e['time'] < 60)
        status = self._status(now, recent_errors)
        if status != self.last_status:
            if self.enable_sounds:
                self._announce(status, now)
            self.last_status = status
        return status, recent_errors

    def _status(self, now: float, recent_errors: int) -> str:
        """Статус: CRITICAL — FATAL в памяти; DEGRADED — от 5 ERROR за минуту и до минуты без ERROR."""
        in_grace = (now - self._start_time) < self._startup_grace_sec
        if any(e['level'] == 'FATAL' for e in self.errors):
            return '🚨 CRITICAL'
        if recent_errors >= 5 and not in_grace:
            return '⚠️  DEGRADED'
        if self.last_status == '⚠️  DEGRADED' and recent_errors > 0:
            # Гистерезис: назад в HEALTHY — после минуты без новых ERROR,
            # а не когда их стало 4 из 5.
            return '⚠️  DEGRADED'
        return '✅ HEALTHY'

    def _announce(self, status: str, now: float):
        """Звук смены статуса: error — всегда, confused — не чаще паузы, cute — после тревоги."""
        if status == '🚨 CRITICAL':
            self._play_sound('error')
            self._alarm_sounded = True
        elif status == '⚠️  DEGRADED':
            # В паузе флаг не трогаем: после error (CRITICAL → DEGRADED) о случае уже сказали.
            # Из HEALTHY сюда приходят с флагом False — тихий случай остаётся тихим.
            paused = self._alarm_at is not None and now - self._alarm_at < self.sound_pause_sec
            if not paused:
                self._play_sound('confused')
                self._alarm_at = now
                self._alarm_sounded = True
        else:
            # Возврат: звук, только если о случае сказали; первый HEALTHY после старта — молча.
            if self.last_status is not None and self._alarm_sounded:
                self._play_sound('cute')
            self._alarm_sounded = False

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
        # Счётчик пришедшего, а не длина списков: забытая ошибка — не повод печатать.
        key = (status, self._seen)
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
