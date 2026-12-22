"""``utils.log_by_level``: важность — аргумент, а место вызова у каждой своё (#6978)."""

import sys

import pytest

from rob_box_perception.utils.log_by_level import log_by_level


class RclpyLikeLogger:
    """Как в rclpy: важность держится за строкой вызова, другая с той же строки — ``ValueError``."""

    def __init__(self):
        self.places = {}
        self.told = []

    def _log(self, severity, line):
        caller = sys._getframe(2)
        place = (caller.f_code.co_filename, caller.f_lineno)
        if self.places.setdefault(place, severity) != severity:
            raise ValueError("Logger severity cannot be changed between calls.")
        self.told.append((severity, line))

    def info(self, line):
        self._log("info", line)

    def warning(self, line):
        self._log("warning", line)

    def error(self, line):
        self._log("error", line)


def test_every_severity_goes_through_one_log_function():
    logger = RclpyLikeLogger()
    log = log_by_level(logger)
    lines = [("info", "а"), ("warning", "б"), ("error", "в"), ("info", "г"), ("warning", "д")]
    for level, line in lines:
        log(level, line)
    assert logger.told == lines


def test_the_fake_logger_fails_the_way_rclpy_does():
    fake = RclpyLikeLogger()
    with pytest.raises(ValueError, match="severity"):
        for level in ("info", "warning"):
            getattr(fake, level)("строка")
