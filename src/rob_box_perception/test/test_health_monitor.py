#!/usr/bin/env python3
"""
test_health_monitor.py - Unit тесты для HealthMonitor.

Тестирует:
- Обработку логов ERROR/WARN
- Фильтрацию и ограничение истории
- Публикацию звуковых уведомлений
- Отчёты о здоровье системы
"""

import time
import unittest
from unittest.mock import MagicMock, patch

from rcl_interfaces.msg import Log
import rclpy

from rob_box_perception.health_monitor import HealthMonitor


class TestHealthMonitor(unittest.TestCase):
    """Тесты для HealthMonitor."""

    @classmethod
    def setUpClass(cls):
        """Инициализация ROS2 один раз для всех тестов."""
        if not rclpy.ok():
            rclpy.init()

    @classmethod
    def tearDownClass(cls):
        """Завершение ROS2."""
        if rclpy.ok():
            rclpy.shutdown()

    def setUp(self):
        """Подготовка перед каждым тестом."""
        self.node = HealthMonitor()
        # Startup grace period (90s) is a production feature — tests
        # simulate a node that has been running long enough for status
        # transitions to apply.
        self.node._startup_grace_sec = 0

    def tearDown(self):
        """Очистка после каждого теста."""
        self.node.destroy_node()

    def test_node_initialization(self):
        """Тест: Нода инициализируется корректно."""
        self.assertEqual(self.node.get_name(), 'health_monitor')
        self.assertIsNotNone(self.node.rosout_sub)
        self.assertIsNotNone(self.node.sound_pub)
        self.assertEqual(len(self.node.errors), 0)
        self.assertEqual(len(self.node.warnings), 0)

    def test_error_log_handling(self):
        """Тест: Обработка ERROR логов."""
        # Создаём ERROR лог
        log_msg = Log()
        log_msg.level = 40  # ERROR
        log_msg.name = 'test_node'
        log_msg.msg = 'Test error message'
        log_msg.stamp = self.node.get_clock().now().to_msg()

        # Отправляем лог
        self.node.on_log(log_msg)

        # Проверяем что ошибка сохранена
        self.assertEqual(len(self.node.errors), 1)
        self.assertEqual(self.node.errors[0]['node'], 'test_node')
        self.assertEqual(self.node.errors[0]['level'], 'ERROR')
        self.assertEqual(self.node.errors[0]['msg'], 'Test error message')

    def test_fatal_log_handling(self):
        """Тест: Обработка FATAL логов."""
        log_msg = Log()
        log_msg.level = 50  # FATAL
        log_msg.name = 'critical_node'
        log_msg.msg = 'Fatal error!'
        log_msg.stamp = self.node.get_clock().now().to_msg()

        self.node.on_log(log_msg)

        self.assertEqual(len(self.node.errors), 1)
        self.assertEqual(self.node.errors[0]['level'], 'FATAL')

    def test_warning_log_handling(self):
        """Тест: Обработка WARN логов."""
        log_msg = Log()
        log_msg.level = 30  # WARN
        log_msg.name = 'test_node'
        log_msg.msg = 'Warning message'
        log_msg.stamp = self.node.get_clock().now().to_msg()

        self.node.on_log(log_msg)

        self.assertEqual(len(self.node.warnings), 1)
        self.assertEqual(self.node.warnings[0]['node'], 'test_node')

    def test_info_log_ignored(self):
        """Тест: INFO логи игнорируются."""
        log_msg = Log()
        log_msg.level = 20  # INFO
        log_msg.name = 'test_node'
        log_msg.msg = 'Info message'
        log_msg.stamp = self.node.get_clock().now().to_msg()

        self.node.on_log(log_msg)

        # INFO не должны попадать в errors или warnings
        self.assertEqual(len(self.node.errors), 0)
        self.assertEqual(len(self.node.warnings), 0)

    def test_error_history_limit(self):
        """Тест: Ограничение истории ошибок (макс 20)."""
        # Генерируем 25 ошибок
        for i in range(25):
            log_msg = Log()
            log_msg.level = 40
            log_msg.name = f'node_{i}'
            log_msg.msg = f'Error {i}'
            log_msg.stamp = self.node.get_clock().now().to_msg()
            self.node.on_log(log_msg)

        # Должно остаться только 20 последних
        self.assertEqual(len(self.node.errors), 20)
        # Проверяем что это последние (с индексами 5-24)
        self.assertEqual(self.node.errors[0]['node'], 'node_5')
        self.assertEqual(self.node.errors[-1]['node'], 'node_24')

    def test_warning_history_limit(self):
        """Тест: Ограничение истории предупреждений (макс 10)."""
        # Генерируем 15 предупреждений
        for i in range(15):
            log_msg = Log()
            log_msg.level = 30
            log_msg.name = f'node_{i}'
            log_msg.msg = f'Warning {i}'
            log_msg.stamp = self.node.get_clock().now().to_msg()
            self.node.on_log(log_msg)

        # Должно остаться только 10 последних
        self.assertEqual(len(self.node.warnings), 10)
        self.assertEqual(self.node.warnings[0]['node'], 'node_5')
        self.assertEqual(self.node.warnings[-1]['node'], 'node_14')

    def test_multiple_log_types(self):
        """Тест: Обработка смешанных типов логов."""
        logs = [
            (20, 'INFO'),    # Игнорируется
            (30, 'WARN'),    # В warnings
            (40, 'ERROR'),   # В errors
            (20, 'INFO'),    # Игнорируется
            (50, 'FATAL'),   # В errors
            (30, 'WARN'),    # В warnings
        ]

        for level, level_name in logs:
            log_msg = Log()
            log_msg.level = level
            log_msg.name = 'test_node'
            log_msg.msg = f'{level_name} message'
            log_msg.stamp = self.node.get_clock().now().to_msg()
            self.node.on_log(log_msg)

        # 2 ошибки (ERROR + FATAL)
        self.assertEqual(len(self.node.errors), 2)
        # 2 предупреждения
        self.assertEqual(len(self.node.warnings), 2)

    @patch('builtins.print')
    def test_print_report(self, mock_print):
        """Тест: Печать отчёта."""
        # Добавляем несколько ошибок
        for i in range(3):
            log_msg = Log()
            log_msg.level = 40
            log_msg.name = f'node_{i}'
            log_msg.msg = f'Error {i}'
            log_msg.stamp = self.node.get_clock().now().to_msg()
            self.node.on_log(log_msg)

        # Вызываем отчёт
        self.node.print_report()

        # Проверяем что print был вызван (отчёт напечатан)
        self.assertTrue(mock_print.called)
        # Проверяем что в выводе есть заголовок отчёта
        calls = [str(call) for call in mock_print.call_args_list]
        self.assertTrue(any('HEALTH REPORT' in str(call) for call in calls))

    def test_parameters(self):
        """Тест: Параметры ноды."""
        # Проверяем что параметр enable_sounds существует
        self.assertTrue(self.node.has_parameter('enable_sounds'))
        # По умолчанию должен быть True
        self.assertTrue(self.node.enable_sounds)

    @patch('builtins.print')
    def test_status_healthy(self, mock_print):
        """Тест: Статус HEALTHY (нет критичных ошибок, <5 за минуту)."""
        # Добавляем 2 некритичных ошибки
        for i in range(2):
            log_msg = Log()
            log_msg.level = 40  # ERROR (не FATAL)
            log_msg.name = f'node_{i}'
            log_msg.msg = f'Error {i}'
            log_msg.stamp = self.node.get_clock().now().to_msg()
            self.node.on_log(log_msg)

        # Вызываем отчёт
        self.node.print_report()

        # Проверяем что статус HEALTHY
        calls = ' '.join([str(call) for call in mock_print.call_args_list])
        self.assertIn('HEALTHY', calls)

    @patch('builtins.print')
    def test_status_degraded(self, mock_print):
        """Тест: Статус DEGRADED (5+ ошибок за последнюю минуту)."""
        # Добавляем 6 ошибок с текущим временем
        current_time = time.time()
        for i in range(6):
            log_msg = Log()
            log_msg.level = 40  # ERROR
            log_msg.name = f'node_{i}'
            log_msg.msg = f'Recent error {i}'
            log_msg.stamp = self.node.get_clock().now().to_msg()
            self.node.on_log(log_msg)
            # Убеждаемся что время меньше 60 сек назад
            self.node.errors[-1]['time'] = current_time

        # Вызываем отчёт
        self.node.print_report()

        # Проверяем статус DEGRADED
        calls = ' '.join([str(call) for call in mock_print.call_args_list])
        self.assertIn('DEGRADED', calls)

    @patch('builtins.print')
    def test_status_critical(self, mock_print):
        """Тест: Статус CRITICAL (есть FATAL ошибка)."""
        # Добавляем FATAL ошибку
        log_msg = Log()
        log_msg.level = 50  # FATAL
        log_msg.name = 'critical_node'
        log_msg.msg = 'Fatal crash!'
        log_msg.stamp = self.node.get_clock().now().to_msg()
        self.node.on_log(log_msg)

        # Вызываем отчёт
        self.node.print_report()

        # Проверяем статус CRITICAL
        calls = ' '.join([str(call) for call in mock_print.call_args_list])
        self.assertIn('CRITICAL', calls)

    @patch('builtins.print')
    def test_sound_trigger_on_status_change_to_critical(self, mock_print):
        """Тест: Звуковой сигнал при переходе в CRITICAL."""
        # Mock sound publisher
        self.node.sound_pub.publish = MagicMock()

        # Сначала здоровая система
        self.node.print_report()
        self.assertEqual(self.node.last_status, '✅ HEALTHY')

        # Теперь добавляем FATAL ошибку
        log_msg = Log()
        log_msg.level = 50
        log_msg.name = 'crash_node'
        log_msg.msg = 'System crash'
        log_msg.stamp = self.node.get_clock().now().to_msg()
        self.node.on_log(log_msg)

        # Триггерим новый отчёт
        self.node.print_report()

        # Проверяем что статус изменился
        self.assertEqual(self.node.last_status, '🚨 CRITICAL')

        # Проверяем что был вызван звук 'error'
        self.assertTrue(self.node.sound_pub.publish.called)
        published_msg = self.node.sound_pub.publish.call_args[0][0]
        self.assertEqual(published_msg.data, 'error')

    @patch('builtins.print')
    def test_sound_trigger_on_status_change_to_degraded(self, mock_print):
        """Тест: Звуковой сигнал при переходе в DEGRADED."""
        self.node.sound_pub.publish = MagicMock()

        # Сначала здоровая система
        self.node.print_report()

        # Добавляем 5+ ошибок за последнюю минуту
        current_time = time.time()
        for i in range(6):
            log_msg = Log()
            log_msg.level = 40
            log_msg.name = f'node_{i}'
            log_msg.msg = f'Error {i}'
            log_msg.stamp = self.node.get_clock().now().to_msg()
            self.node.on_log(log_msg)
            self.node.errors[-1]['time'] = current_time

        # Триггерим отчёт
        self.node.print_report()

        # Проверяем звук 'confused'
        self.assertEqual(self.node.last_status, '⚠️  DEGRADED')
        published_msg = self.node.sound_pub.publish.call_args[0][0]
        self.assertEqual(published_msg.data, 'confused')

    @patch('builtins.print')
    def test_sound_trigger_on_recovery(self, mock_print):
        """Тест: Звуковой сигнал при восстановлении (DEGRADED → HEALTHY)."""
        self.node.sound_pub.publish = MagicMock()

        # Сначала добавляем 5+ ошибок (DEGRADED)
        current_time = time.time()
        for i in range(6):
            log_msg = Log()
            log_msg.level = 40
            log_msg.name = f'node_{i}'
            log_msg.msg = f'Error {i}'
            log_msg.stamp = self.node.get_clock().now().to_msg()
            self.node.on_log(log_msg)
            self.node.errors[-1]['time'] = current_time

        self.node.print_report()  # Устанавливаем DEGRADED
        self.assertEqual(self.node.last_status, '⚠️  DEGRADED')

        # Теперь "стареем" ошибки (делаем их старше 60 сек)
        old_time = current_time - 120  # 2 минуты назад
        for error in self.node.errors:
            error['time'] = old_time

        # Сбрасываем mock
        self.node.sound_pub.publish.reset_mock()

        # Триггерим новый отчёт - должен показать HEALTHY
        self.node.print_report()

        # Проверяем восстановление и звук 'cute'
        self.assertEqual(self.node.last_status, '✅ HEALTHY')
        self.assertTrue(self.node.sound_pub.publish.called)
        published_msg = self.node.sound_pub.publish.call_args[0][0]
        self.assertEqual(published_msg.data, 'cute')

    def test_sound_disabled(self):
        """Тест: Звуки не проигрываются когда enable_sounds=False."""
        # Создаём ноду с отключенными звуками
        self.node.destroy_node()
        self.node = HealthMonitor()
        self.node.enable_sounds = False
        self.node.sound_pub.publish = MagicMock()

        # Добавляем FATAL ошибку
        log_msg = Log()
        log_msg.level = 50
        log_msg.name = 'crash_node'
        log_msg.msg = 'Fatal error'
        log_msg.stamp = self.node.get_clock().now().to_msg()
        self.node.on_log(log_msg)

        # Триггерим отчёт
        with patch('builtins.print'):
            self.node.print_report()

        # Звук НЕ должен быть вызван
        self.assertFalse(self.node.sound_pub.publish.called)

    def test_play_sound_exception_handling(self):
        """Тест: Обработка ошибок в _play_sound()."""
        # Мокаем publisher чтобы выбросить исключение
        self.node.sound_pub.publish = MagicMock(
            side_effect=Exception('Publish failed')
        )

        # Вызываем _play_sound - не должен упасть
        try:
            self.node._play_sound('test_sound')
        except Exception:
            self.fail('_play_sound() should not raise exception')

    @patch('builtins.print')
    def test_recent_errors_calculation(self, mock_print):
        """Тест: Подсчёт ошибок за последние 60 секунд."""
        current_time = time.time()

        # Добавляем 3 свежих ошибки (меньше минуты назад)
        for i in range(3):
            log_msg = Log()
            log_msg.level = 40
            log_msg.name = f'recent_node_{i}'
            log_msg.msg = f'Recent error {i}'
            log_msg.stamp = self.node.get_clock().now().to_msg()
            self.node.on_log(log_msg)
            self.node.errors[-1]['time'] = current_time - 30  # 30 сек назад

        # Добавляем 2 старые ошибки (больше минуты назад)
        for i in range(2):
            log_msg = Log()
            log_msg.level = 40
            log_msg.name = f'old_node_{i}'
            log_msg.msg = f'Old error {i}'
            log_msg.stamp = self.node.get_clock().now().to_msg()
            self.node.on_log(log_msg)
            self.node.errors[-1]['time'] = current_time - 120  # 2 минуты назад

        # Вызываем отчёт
        self.node.print_report()

        # Проверяем что в выводе указано только 3 свежих ошибки
        calls = ' '.join([str(call) for call in mock_print.call_args_list])
        # Должно быть: "Total Errors: 5 (последние 3 за минуту)"
        self.assertIn('3', calls)  # 3 свежих ошибки

    def _error(self, text):
        log_msg = Log()
        log_msg.level = 40
        log_msg.name = 'test_node'
        log_msg.msg = text
        log_msg.stamp = self.node.get_clock().now().to_msg()
        self.node.on_log(log_msg)

    @patch('builtins.print')
    def test_report_is_not_reprinted_without_changes(self, mock_print):
        """Тест: без изменений сводка не печатается заново (разбор 21.12: 70 % журнала робота)."""
        self._error('Error once')
        self.node.print_report()
        printed = mock_print.call_count
        self.assertGreater(printed, 0)
        self.node.print_report()
        self.node.print_report()
        self.assertEqual(mock_print.call_count, printed)

    @patch('builtins.print')
    def test_new_error_prints_the_report_again(self, mock_print):
        """Тест: новая ошибка печатает сводку заново."""
        self.node.print_report()
        printed = mock_print.call_count
        self._error('Fresh error')
        self.node.print_report()
        self.assertGreater(mock_print.call_count, printed)
        calls = ' '.join(str(call) for call in mock_print.call_args_list[printed:])
        self.assertIn('Fresh error', calls)

    @patch('builtins.print')
    def test_heartbeat_prints_the_report_again(self, mock_print):
        """Тест: раз в report_heartbeat_sec сводка печатается и без изменений."""
        self.assertEqual(self.node.report_heartbeat_sec, 600.0)
        self.node.print_report()
        printed = mock_print.call_count
        self.node._printed_at -= self.node.report_heartbeat_sec + 1
        self.node.print_report()
        self.assertGreater(mock_print.call_count, printed)

    def _age_everything(self, seconds):
        for record in self.node.errors + self.node.warnings:
            record['time'] = time.time() - seconds

    def _log(self, level, text):
        log_msg = Log()
        log_msg.level = level
        log_msg.name = 'test_node'
        log_msg.msg = text
        log_msg.stamp = self.node.get_clock().now().to_msg()
        self.node.on_log(log_msg)

    @patch('builtins.print')
    def test_old_errors_and_warnings_leave_the_report(self, mock_print):
        """Тест: ошибка старше memory_sec в пульсе уже не печатается (23.12: «16269s ago»)."""
        self.assertEqual(self.node.memory_sec, 600.0)
        self._log(40, 'Нода упала: /audio_node')
        self._log(30, 'Батарея ниже порога')
        self.node.print_report()
        self._age_everything(599)
        self.node._printed_at -= self.node.report_heartbeat_sec + 1
        mock_print.reset_mock()
        self.node.print_report()  # пульс: память ещё держит
        printed = ' '.join(str(call) for call in mock_print.call_args_list)
        self.assertIn('Нода упала: /audio_node', printed)
        self.assertIn('Батарея ниже порога', printed)
        self._age_everything(601)
        self.node._printed_at -= self.node.report_heartbeat_sec + 1
        mock_print.reset_mock()
        self.node.print_report()  # пульс: память кончилась
        printed = ' '.join(str(call) for call in mock_print.call_args_list)
        self.assertIn('Total Errors: 0', printed)
        self.assertIn('Total Warnings: 0', printed)
        self.assertNotIn('/audio_node', printed)
        self.assertNotIn('Батарея', printed)

    @patch('builtins.print')
    def test_forgetting_an_error_does_not_print_the_report(self, mock_print):
        """Тест: забытая ошибка — не новость, сводка из-за неё не печатается."""
        self._log(40, 'Error once')
        self._log(30, 'Warning once')
        self.node.print_report()
        mock_print.reset_mock()
        self._age_everything(601)
        self.node.print_report()
        self.assertEqual(self.node.errors, [])
        self.assertFalse(mock_print.called)

    @patch('builtins.print')
    def test_new_error_in_a_full_history_prints_the_report(self, mock_print):
        """Тест: список ошибок полон (20) — новая всё равно печатает сводку."""
        for i in range(20):
            self._log(40, f'Error {i}')
        self.node.print_report()
        mock_print.reset_mock()
        self._log(40, 'Error over the limit')
        self.node.print_report()
        printed = ' '.join(str(call) for call in mock_print.call_args_list)
        self.assertIn('Error over the limit', printed)

    @patch('builtins.print')
    def test_fatal_does_not_hold_critical_forever(self, mock_print):
        """Тест: один FATAL держит CRITICAL не дольше memory_sec, и следующая беда снова слышна."""
        self.node.sound_pub.publish = MagicMock()
        self._log(50, 'System crash')
        self.node.print_report()
        self._age_everything(599)
        self.node.print_report()
        self.assertEqual(self.node.last_status, '🚨 CRITICAL')
        self._age_everything(601)
        self.node.print_report()
        self.assertEqual(self.node.last_status, '✅ HEALTHY')
        self._errors_at(6, time.time())
        self.node.print_report()
        self.assertEqual(self.node.last_status, '⚠️  DEGRADED')
        self.assertEqual(self._sounds(), ['error', 'cute', 'confused'])

    @patch('builtins.print')
    def test_status_and_sounds_are_checked_even_when_quiet(self, mock_print):
        """Тест: тишина в журнале не отключает звук при смене статуса."""
        self.node.sound_pub.publish = MagicMock()
        self.node.print_report()
        self.node.print_report()
        log_msg = Log()
        log_msg.level = 50
        log_msg.name = 'crash_node'
        log_msg.msg = 'System crash'
        log_msg.stamp = self.node.get_clock().now().to_msg()
        self.node.on_log(log_msg)
        self.node.print_report()
        self.assertEqual(self.node.last_status, '🚨 CRITICAL')
        self.assertEqual(self.node.sound_pub.publish.call_args[0][0].data, 'error')

    def _errors_at(self, count, moment):
        """Добавить count ошибок ERROR с отметкой времени moment."""
        for i in range(count):
            self._error(f'Error {i}')
            self.node.errors[-1]['time'] = moment

    def _age_all_errors(self, seconds):
        for error in self.node.errors:
            error['time'] = time.time() - seconds

    def _sounds(self):
        return [call[0][0].data for call in self.node.sound_pub.publish.call_args_list]

    def test_sound_pause_parameter(self):
        """Тест: пауза тревоги — параметр, по умолчанию 5 минут."""
        self.assertTrue(self.node.has_parameter('sound_pause_sec'))
        self.assertEqual(self.node.sound_pause_sec, 300.0)

    @patch('builtins.print')
    def test_degraded_holds_until_a_minute_without_errors(self, mock_print):
        """Тест: из DEGRADED в HEALTHY — только после минуты без ERROR (гистерезис)."""
        self.node.sound_pub.publish = MagicMock()
        now = time.time()
        self._errors_at(6, now)
        self.node.print_report()
        self.assertEqual(self.node.last_status, '⚠️  DEGRADED')
        # Четыре ошибки постарели, две свежие: ниже порога, но минуты тишины ещё не было.
        for error in self.node.errors[:4]:
            error['time'] = now - 120
        self.node.print_report()
        self.assertEqual(self.node.last_status, '⚠️  DEGRADED')
        self.assertEqual(self._sounds(), ['confused'])
        self._age_all_errors(120)
        self.node.print_report()
        self.assertEqual(self.node.last_status, '✅ HEALTHY')
        self.assertEqual(self._sounds(), ['confused', 'cute'])

    @patch('builtins.print')
    def test_degraded_alarm_not_more_often_than_the_pause(self, mock_print):
        """Тест: тревога DEGRADED — не чаще sound_pause_sec; без неё нет и звука возврата."""
        self.node.sound_pub.publish = MagicMock()
        for _ in range(2):
            self._errors_at(6, time.time())
            self.node.print_report()  # DEGRADED
            self._age_all_errors(120)
            self.node.print_report()  # HEALTHY
        # Второй случай пришёл сразу за первым — молча, и возврат из него тоже молча.
        self.assertEqual(self._sounds(), ['confused', 'cute'])
        self.assertEqual(self.node.last_status, '✅ HEALTHY')
        # Пауза прошла — следующий случай снова слышно.
        self.node._alarm_at -= self.node.sound_pause_sec + 1
        self._errors_at(6, time.time())
        self.node.print_report()
        self.assertEqual(self._sounds(), ['confused', 'cute', 'confused'])

    @patch('builtins.print')
    def test_critical_sounds_even_inside_the_pause(self, mock_print):
        """Тест: CRITICAL звучит всегда — пауза тревоги DEGRADED его не глушит."""
        self.node.sound_pub.publish = MagicMock()
        self._errors_at(6, time.time())
        self.node.print_report()
        log_msg = Log()
        log_msg.level = 50
        log_msg.name = 'crash_node'
        log_msg.msg = 'System crash'
        log_msg.stamp = self.node.get_clock().now().to_msg()
        self.node.on_log(log_msg)
        self.node.print_report()
        self.assertEqual(self.node.last_status, '🚨 CRITICAL')
        self.assertEqual(self._sounds(), ['confused', 'error'])

    @patch('builtins.print')
    def test_recovery_after_critical_inside_the_pause_is_heard(self, mock_print):
        """Тест: CRITICAL → DEGRADED в паузе → HEALTHY — возврат слышно: о случае сказал error."""
        self.node.sound_pub.publish = MagicMock()
        self._errors_at(6, time.time())
        self.node.print_report()  # DEGRADED: confused, пауза пошла
        log_msg = Log()
        log_msg.level = 50
        log_msg.name = 'crash_node'
        log_msg.msg = 'System crash'
        log_msg.stamp = self.node.get_clock().now().to_msg()
        self.node.on_log(log_msg)
        self.node.print_report()  # CRITICAL: error
        # FATAL ушёл из истории, свежих ERROR ≥ 5 — DEGRADED внутри паузы, молча.
        self.node.errors = [e for e in self.node.errors if e['level'] != 'FATAL']
        self.node.print_report()
        self.assertEqual(self.node.last_status, '⚠️  DEGRADED')
        self.assertEqual(self._sounds(), ['confused', 'error'])
        self._age_all_errors(120)
        self.node.print_report()
        self.assertEqual(self.node.last_status, '✅ HEALTHY')
        self.assertEqual(self._sounds(), ['confused', 'error', 'cute'])

    @patch('builtins.print')
    def test_status_is_tracked_with_sounds_off(self, mock_print):
        """Тест: без звуков статус всё равно ведётся — гистерезис работает и молча."""
        self.node.enable_sounds = False
        self.node.sound_pub.publish = MagicMock()
        self._errors_at(6, time.time())
        self.node.print_report()
        self.assertEqual(self.node.last_status, '⚠️  DEGRADED')
        self.assertFalse(self.node.sound_pub.publish.called)


if __name__ == '__main__':
    unittest.main()
