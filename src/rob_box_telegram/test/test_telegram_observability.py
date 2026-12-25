"""test_telegram_observability.py — Unit tests for telegram-bot metrics (issue #1160).

Контракт: лёгкий автономный модуль ``rob_box_telegram.observability`` —
no-op без ``prometheus_client``, idempotent server start, counter
``telegram_message_total``; INFO модулей бота доходит до журнала контейнера.

Pure Python — no ROS, no rclpy, no python-telegram-bot.
"""

from __future__ import annotations

import ast
import io
import logging
from pathlib import Path

import pytest

import rob_box_telegram
from rob_box_telegram.observability import (
    JOURNAL_HANDLER,
    PACKAGE_LOGGER,
    is_metrics_enabled,
    journal_package_lines,
    record_telegram_message,
    start_metrics_server,
)


class TestNoopBehaviour:

    def test_start_server_disabled_returns_false(self):
        if is_metrics_enabled():
            pytest.skip('prometheus_client installed — no-op path not exercised')
        assert start_metrics_server(19998) is False

    def test_record_noop(self):
        if is_metrics_enabled():
            pytest.skip('prometheus_client installed — no-op path not exercised')
        record_telegram_message('in', message_type='text')
        record_telegram_message('out', message_type='voice')


@pytest.mark.skipif(
    not is_metrics_enabled(),
    reason='prometheus_client not installed — metric tests skipped',
)
class TestMetricsWithPrometheusClient:

    def test_record_increments(self):
        from prometheus_client import REGISTRY

        def value(direction: str, mtype: str) -> int:
            for metric in REGISTRY.collect():
                for sample in metric.samples:
                    if (
                        sample.name == 'telegram_message_total'
                        and sample.labels.get('direction') == direction
                        and sample.labels.get('type') == mtype
                    ):
                        return int(sample.value)
            return 0

        b_in = value('in', 'voice')
        record_telegram_message('in', message_type='voice')
        a_in = value('in', 'voice')
        assert a_in == b_in + 1


@pytest.fixture
def package_logger():
    """Логгер пакета в исходном виде - и возврат к нему после теста."""
    logger = logging.getLogger(PACKAGE_LOGGER)
    saved = (logger.level, logger.propagate, list(logger.handlers))
    yield logger
    for handler in list(logger.handlers):
        if handler not in saved[2]:
            logger.removeHandler(handler)
    logger.setLevel(saved[0])
    logger.propagate = saved[1]


class TestJournal:
    """Строки модулей бота доходят до ``docker logs`` (#5542)."""

    def test_info_of_the_bot_reaches_the_journal_once(self, package_logger):
        stream = io.StringIO()

        journal_package_lines(stream)
        journal_package_lines(stream)
        logging.getLogger('rob_box_telegram.chat_sender').info('песня отправлена chat=%s', 7)
        logging.getLogger('rob_box_telegram.chat_sender').debug('мелочь')

        assert stream.getvalue() == '[INFO] [rob_box_telegram.chat_sender]: песня отправлена chat=7\n'
        assert [handler.get_name() for handler in package_logger.handlers].count(JOURNAL_HANDLER) == 1

    def test_httpx_stays_silent_because_its_lines_carry_the_token(self, package_logger):
        def state(logger):
            return (logger.level, logger.propagate, list(logger.handlers))

        root = logging.getLogger()
        library = logging.getLogger('httpx')
        before = (state(root), state(library))
        stream = io.StringIO()

        journal_package_lines(stream)
        library.info('HTTP Request: POST https://api.telegram.org/bot<TOKEN>/sendMessage')

        assert stream.getvalue() == ''
        assert (state(root), state(library)) == before

    def test_the_node_opens_the_journal_before_ros(self):
        """Исходник разбираем, а не импортируем: узлу нужен ROS."""
        source = (Path(rob_box_telegram.__file__).parent / 'telegram_node.py').read_text(encoding='utf-8')
        main = next(
            node for node in ast.parse(source).body if isinstance(node, ast.FunctionDef) and node.name == 'main'
        )
        calls = [
            ast.unparse(statement.value.func)
            for statement in main.body
            if isinstance(statement, ast.Expr) and isinstance(statement.value, ast.Call)
        ]

        assert calls.index('journal_package_lines') < calls.index('rclpy.init')
