"""``InternetConnectivityMonitor`` не держит исполнитель ноды и не путает медленный интернет с пропавшим.

До правки ``curl`` запускался прямо в колбэке таймера: однопоточный ``context_aggregator`` стоял до ответа
(6,3 с каждые 30 с), а срок в 3 с объявлял ответ за 3,5-8 с пропажей интернета (#7010).

Без ROS: ``rclpy`` монитору нужен только для аннотаций.

Запуск:
    python -m pytest src/rob_box_perception/test/unit/test_internet_monitor.py -v -o addopts=""
"""

from __future__ import annotations

import importlib
import subprocess
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

_PKG_ROOT = Path(__file__).resolve().parents[2]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

internet_monitor = importlib.import_module('rob_box_perception.utils.internet_monitor')


class _Internet:
    """Ответы хостов: сколько секунд шёл ответ, ``None`` - хост молчит."""

    def __init__(self, **replies):
        self.replies = replies
        self.asked = []

    def __call__(self, host):
        self.asked.append(host)
        return self.replies[host.partition('.')[0]]


@pytest.fixture
def internet(monkeypatch):
    replies = _Internet(google=0.1, cloudflare=0.1)
    monkeypatch.setattr(internet_monitor, 'reply_seconds', replies)
    return replies


def _monitor():
    monitor = internet_monitor.InternetConnectivityMonitor(MagicMock())
    monitor._check.join(5.0)
    return monitor


def _journal(monitor, level):
    logger = monitor.node.get_logger.return_value
    return [call.args[0] for call in getattr(logger, level).call_args_list]


def test_waiting_for_a_host_does_not_hold_the_executor(monkeypatch):
    """Хост молчит: конструктор и колбэк таймера возвращаются сразу, вторая проверка рядом не стартует."""
    answered = threading.Event()
    asked = []

    def silent_host(host):
        asked.append(host)
        return 0.1 if answered.wait(10.0) else None

    monkeypatch.setattr(internet_monitor, 'reply_seconds', silent_host)
    started = time.monotonic()

    monitor = internet_monitor.InternetConnectivityMonitor(MagicMock())
    _period, timer_callback = monitor.node.create_timer.call_args.args
    timer_callback()

    assert time.monotonic() - started < 5.0
    assert monitor.is_online is None
    assert asked == ['google.com']

    answered.set()
    monitor._check.join(5.0)
    assert monitor.get_status()['is_online'] is True

    timer_callback()
    monitor._check.join(5.0)
    assert asked == ['google.com', 'google.com'], 'после ответа таймер снова начинает проверку'


def test_slow_reply_is_still_internet(internet):
    monitor = _monitor()

    internet.replies['google'] = 7.9
    assert monitor.check_connectivity() is True
    assert monitor.check_connectivity() is True

    assert monitor.get_status()['is_online'] is True
    assert _journal(monitor, 'warning') == []
    assert [line for line in _journal(monitor, 'info') if 'медленный' in line] == [
        '🐢 Интернет медленный: google.com ответил за 7.9 с'
    ]

    internet.replies['google'] = 0.2
    assert monitor.check_connectivity() is True
    assert _journal(monitor, 'info')[-1] == '🌐 Интернет снова быстрый: google.com ответил за 0.2 с'


def test_one_answering_host_is_enough(internet):
    internet.replies['google'] = None

    monitor = _monitor()

    assert internet.asked == ['google.com', 'cloudflare.com']
    assert monitor.get_status()['is_online'] is True
    assert _journal(monitor, 'warning') == []


def test_silence_of_every_host_is_reported_once_and_so_is_the_return(internet):
    internet.replies.update(google=None, cloudflare=None)

    monitor = _monitor()
    assert monitor.check_connectivity() is False

    assert monitor.get_status()['is_online'] is False
    assert _journal(monitor, 'warning') == ['⚠️ Интернет недоступен']

    internet.replies['cloudflare'] = 0.3
    assert monitor.check_connectivity() is True
    assert monitor.check_connectivity() is True
    assert _journal(monitor, 'info').count('✅ Интернет восстановлен') == 1


def _curl(monkeypatch, outcome):
    """Подменить запуск curl; вернуть список его командных строк."""
    commands = []

    def run(command, **kwargs):
        commands.append((command, kwargs))
        if isinstance(outcome, Exception):
            raise outcome
        return SimpleNamespace(returncode=outcome)

    monkeypatch.setattr(internet_monitor.subprocess, 'run', run)
    return commands


def test_curl_waits_the_whole_reply_time(monkeypatch):
    """Срок один - на весь ответ: ``--connect-timeout`` включал DNS, а он в приступ отвечал 2,4-3,9 с."""
    commands = _curl(monkeypatch, 0)

    assert internet_monitor.reply_seconds('google.com') is not None

    (command, kwargs), = commands
    assert command[0] == 'curl' and command[-1] == 'http://google.com'
    assert '--connect-timeout' not in command
    assert float(command[command.index('--max-time') + 1]) == internet_monitor.REPLY_TIMEOUT_S >= 10.0
    assert kwargs['timeout'] > internet_monitor.REPLY_TIMEOUT_S


@pytest.mark.parametrize(
    'outcome',
    [28, subprocess.TimeoutExpired('curl', 11.0), FileNotFoundError('curl')],
    ids=['срок вышел', 'curl завис', 'curl нет в образе'],
)
def test_no_answer_is_none(monkeypatch, outcome):
    _curl(monkeypatch, outcome)

    assert internet_monitor.reply_seconds('google.com') is None
