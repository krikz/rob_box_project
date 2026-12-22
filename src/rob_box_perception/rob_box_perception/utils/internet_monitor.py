#!/usr/bin/env python3
"""
internet_monitor.py - Internet Connectivity Monitor.

Мониторинг доступности интернета: запрос HTTP к надёжным сайтам раз в 30 секунд.

Проверка идёт в своём потоке. Исполнитель ``context_aggregator`` однопоточный, и запрос прямо в колбэке таймера
останавливал весь узел до ответа: при ответах по 5 с - на 6,3 с каждые 30 с (замер под ROS, #7010).
Медленный ответ - это работающий интернет: в приступы на роутере площадки он шёл 3,5-8 с (#7011).
"""

import subprocess
import threading
import time
from typing import Dict, Optional, TYPE_CHECKING

if TYPE_CHECKING:  # rclpy нужен только для аннотаций: монитор тестируется без ROS
    from rclpy.node import Node

#: Сколько ждать ответа одного хоста, с. Дольше самого медленного ответа приступа (8 с).
REPLY_TIMEOUT_S = 10.0
#: Ответ дольше этого - интернет есть, но медленный, с.
SLOW_REPLY_S = 3.0


def reply_seconds(host: str) -> Optional[float]:
    """
    За сколько секунд хост ответил на запрос HTTP; ``None`` - ответа нет.

    curl, а не ping: ping в контейнере недоступен. Код 0 curl возвращает при любом ответе HTTP.
    """
    started = time.monotonic()
    try:
        result = subprocess.run(
            ['curl', '-s', '-I', '--max-time', str(REPLY_TIMEOUT_S), f'http://{host}'],
            capture_output=True,
            timeout=REPLY_TIMEOUT_S + 1.0,  # curl сам выходит по --max-time; это страховка
        )
    except (OSError, subprocess.SubprocessError):
        return None
    return time.monotonic() - started if result.returncode == 0 else None


class InternetConnectivityMonitor:
    """
    Мониторинг доступности интернета.

    Attributes
    ----------
    node : Node
        ROS2 нода для логирования
    is_online : Optional[bool]
        Текущий статус подключения; ``None`` - первая проверка ещё идёт
    is_slow : bool
        Последний ответ шёл дольше :data:`SLOW_REPLY_S`
    last_check_time : Optional[float]
        Время последней проверки
    test_hosts : List[str]
        Хосты проверки: достаточно ответа одного

    """

    def __init__(self, node: 'Node', check_interval: float = 30.0):
        """
        Инициализация монитора.

        Parameters
        ----------
        node : Node
            ROS2 нода для логирования
        check_interval : float
            Интервал проверки в секундах

        """
        self.node = node
        self.is_online: Optional[bool] = None
        self.is_slow = False
        self.last_check_time: Optional[float] = None
        self.check_interval = check_interval
        self._check: Optional[threading.Thread] = None

        # Список серверов для проверки (веб-сайты, а не DNS)
        self.test_hosts = [
            'google.com',       # Google (надёжный)
            'cloudflare.com',   # Cloudflare (надёжный)
        ]

        # Таймер проверки
        self.check_timer = self.node.create_timer(self.check_interval, self.start_check)

        # Первая проверка сразу
        self.start_check()

        self.node.get_logger().info(
            f'🌐 Internet Monitor: проверка каждые {check_interval}s'
        )

    def start_check(self) -> None:
        """Начать проверку в своём потоке. Прежняя ещё ждёт ответа - вторая рядом не нужна."""
        if self._check is not None and self._check.is_alive():
            return
        self._check = threading.Thread(target=self.check_connectivity, name='internet_check', daemon=True)
        self._check.start()

    def check_connectivity(self) -> bool:
        """
        Проверить доступность интернета. Вызов ждёт ответа хостов: из колбэков - только :meth:`start_check`.

        Returns
        -------
        bool
            True если интернет доступен, False иначе

        """
        for host in self.test_hosts:
            seconds = reply_seconds(host)
            if seconds is not None:
                self._reply_came(host, seconds)
                break
        else:
            if self.is_online is not False:
                self.node.get_logger().warning('⚠️ Интернет недоступен')
            self.is_online = False

        self.last_check_time = time.time()
        return self.is_online

    def _reply_came(self, host: str, seconds: float) -> None:
        """Записать ответ хоста; в журнал - только перемены."""
        if self.is_online is False:
            self.node.get_logger().info('✅ Интернет восстановлен')
        self.is_online = True

        was_slow, self.is_slow = self.is_slow, seconds > SLOW_REPLY_S
        if self.is_slow and not was_slow:
            self.node.get_logger().info(f'🐢 Интернет медленный: {host} ответил за {seconds:.1f} с')
        elif was_slow and not self.is_slow:
            self.node.get_logger().info(f'🌐 Интернет снова быстрый: {host} ответил за {seconds:.1f} с')

    def get_status(self) -> Dict:
        """
        Получить статус подключения.

        Returns
        -------
        Dict
            Словарь со статусом подключения

        """
        return {
            'is_online': (
                self.is_online if self.is_online is not None else False
            ),
            'last_check': self.last_check_time,
            'check_interval': self.check_interval,
        }
