"""Строки ``logging`` пакета доходят до журнала контейнера (issue #5579).

Сервер консоли пишет через стандартный ``logging``. Пока его никто не
настроил, INFO не выводится вовсе: в журнале робота не было ни входа оператора,
ни закрытия сеанса. Точка входа узла настраивает логгер пакета — проверяем и
настройку, и то, что точка входа её действительно зовёт.
"""

import ast
import io
import logging
from pathlib import Path

import pytest

import rob_box_quest
from rob_box_quest.log_setup import (
    HANDLER_NAME,
    PACKAGE_LOGGER,
    configure_package_logging,
)


@pytest.fixture
def package_logger():
    """Логгер пакета в исходном виде — и возврат к нему после теста."""
    logger = logging.getLogger(PACKAGE_LOGGER)
    saved = (logger.level, logger.propagate, list(logger.handlers))
    yield logger
    for handler in list(logger.handlers):
        if handler not in saved[2]:
            logger.removeHandler(handler)
    logger.setLevel(saved[0])
    logger.propagate = saved[1]


def test_info_of_package_modules_reaches_the_stream(package_logger):
    stream = io.StringIO()

    configure_package_logging(stream=stream)
    logging.getLogger("rob_box_quest.server.ws_server").info("quest: WELCOME session_id=%s", "abc")

    assert stream.getvalue() == "[INFO] [rob_box_quest.server.ws_server]: quest: WELCOME session_id=abc\n"


def test_warning_keeps_level_and_source(package_logger):
    stream = io.StringIO()

    configure_package_logging(stream=stream)
    logging.getLogger("rob_box_quest.server.ws_server").warning("quest: watchdog trip session=%s", "abc")

    assert stream.getvalue() == "[WARNING] [rob_box_quest.server.ws_server]: quest: watchdog trip session=abc\n"


def test_debug_stays_out_of_the_journal(package_logger):
    stream = io.StringIO()

    configure_package_logging(stream=stream)
    logging.getLogger("rob_box_quest.streams.provider").debug("кадр %d", 1)

    assert stream.getvalue() == ""


def test_second_call_does_not_duplicate_lines(package_logger):
    stream = io.StringIO()

    configure_package_logging(stream=stream)
    configure_package_logging(stream=stream)
    logging.getLogger("rob_box_quest.nav2_goal").info("quest nav: cancel seq=%d", 7)

    assert stream.getvalue().count("quest nav: cancel seq=7") == 1
    assert [h.get_name() for h in package_logger.handlers].count(HANDLER_NAME) == 1


def test_lines_do_not_travel_to_the_root_logger(package_logger):
    """Иначе строка печаталась бы дважды, если корневой логгер кто-то настроит."""
    root_stream = io.StringIO()
    root_handler = logging.StreamHandler(root_stream)
    logging.getLogger().addHandler(root_handler)
    try:
        configure_package_logging(stream=io.StringIO())
        logging.getLogger("rob_box_quest.server.ws_server").warning("только в журнал пакета")
    finally:
        logging.getLogger().removeHandler(root_handler)

    assert root_stream.getvalue() == ""


def test_root_and_other_packages_are_left_alone(package_logger):
    def state(logger):
        return (logger.level, logger.propagate, list(logger.handlers))

    root = logging.getLogger()
    foreign = logging.getLogger("rob_box_supervisor.core.state")
    before = (state(root), state(foreign))

    configure_package_logging(stream=io.StringIO())

    assert (state(root), state(foreign)) == before


def test_node_entry_point_configures_logging_before_rclpy_starts():
    """``quest_node.main`` зовёт настройку журнала первой, до ``rclpy.init``.

    Разбираем исходник, а не импортируем узел: ему нужен ROS.
    """
    source = (Path(rob_box_quest.__file__).parent / "quest_node.py").read_text(encoding="utf-8")
    tree = ast.parse(source)
    main = next(node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "main")
    calls = [
        ast.unparse(statement.value.func)
        for statement in main.body
        if isinstance(statement, ast.Expr) and isinstance(statement.value, ast.Call)
    ]

    assert "configure_package_logging" in calls
    assert calls.index("configure_package_logging") < calls.index("rclpy.init")
