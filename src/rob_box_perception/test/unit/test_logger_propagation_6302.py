"""Логгеры rob_box_perception в тестовой сессии доходят до корневого логгера (#6302).

``import launch`` при коллекции (``test_launch_factory.py``) ставит
``logging.setLoggerClass(LaunchLogger)``, а в Lyrical ``LaunchLogger``
рождается с ``propagate = False``. Логгеры модулей, импортированных после
этого, теряли записи для ``caplog`` (pytest до 9.2): красными были
``test_face_misses_4469::test_journal_write_failure_does_not_break_the_merge``
и ``test_face_store::TestEmbeddingVersion::test_stale_version_drops_gallery_keeps_identity``.
Класс логгеров после коллекции каждого модуля откатывает ``test/conftest.py``.

Проверяем само свойство (``propagate``), а не версии pytest или launch:
pytest 9.2+ цепляет перехватчик и к непропагирующим логгерам и прятал бы
поломку в тех двух тестах.
"""

from __future__ import annotations

import logging
import sys
from pathlib import Path

_PKG_ROOT = Path(__file__).resolve().parents[2]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from rob_box_perception import face_misses, face_store  # noqa: E402,F401


def _package_loggers() -> dict[str, logging.Logger]:
    return {
        name: logger
        for name, logger in logging.Logger.manager.loggerDict.items()
        if name.split('.')[0] == 'rob_box_perception' and isinstance(logger, logging.Logger)
    }


def test_face_loggers_exist_in_this_session():
    loggers = _package_loggers()
    assert 'rob_box_perception.face_store' in loggers
    assert 'rob_box_perception.face_misses' in loggers


def test_package_loggers_propagate_to_root():
    silent = sorted(name for name, logger in _package_loggers().items() if not logger.propagate)
    assert silent == [], (
        f'логгеры пакета не доходят до корневого (caplog их не видит): {silent}; '
        'класс логгеров после коллекции: '
        f'{logging.getLoggerClass().__module__}.{logging.getLoggerClass().__qualname__}'
    )
