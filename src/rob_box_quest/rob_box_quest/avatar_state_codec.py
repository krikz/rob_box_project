"""Разбор ``/avatar/state`` для консоли Quest (#5559).

Кодек состояния аватара в проекте один — ``rob_box_supervisor.core.state`` (AV-14): арбитр им упаковывает,
потребители им же разбирают. Своего разбора консоль не держит.

Пакет ``rob_box_supervisor`` — не часть ``rob_box_quest``. В образе ``quest`` его не было: импорт стоял внутри
``try/except`` с журналом уровня DEBUG, каждое сообщение молча отбрасывалось, и шлем не получал ни режима, ни
владельцев руля и голоса — панель режимов оставалась «без данных», кнопки «руль» и «голос» были заблокированы.

Поэтому отсутствие кодека здесь — ошибка в журнале (одна строка, а не строка на сообщение), и узел сообщает о ней
на старте. Наличие пакета в образе держит ``tests/unit/docker/test_quest_image_has_its_imports.py``.

Модуль без ROS: тестируется на любой машине.
"""

from __future__ import annotations

import logging
from typing import Any, Callable, Optional

log = logging.getLogger(__name__)

_NOT_LOADED = object()
_decoder: Any = _NOT_LOADED


def avatar_state_decoder() -> Optional[Callable[[bytes], Any]]:
    """Функция разбора байтов ``/avatar/state`` или ``None``, если кодека в окружении нет."""
    global _decoder
    if _decoder is _NOT_LOADED:
        try:
            from rob_box_supervisor.core.state import unpack  # noqa: PLC0415, WPS433
        except ImportError as exc:
            log.error(
                "нет пакета rob_box_supervisor (%s): /avatar/state не разобрать — режим и владельцы "
                "руля и голоса до шлема не дойдут. Пакет должен быть в образе quest (docker/sound/quest/Dockerfile)",
                exc,
            )
            _decoder = None
        else:
            _decoder = unpack
    return _decoder


def decode_avatar_state(raw_bytes: bytes) -> Optional[Any]:
    """Состояние аватара из байтов темы. ``None`` — разобрать нечем или сообщение не разбирается."""
    decoder = avatar_state_decoder()
    if decoder is None:
        return None
    try:
        return decoder(raw_bytes)
    except Exception as exc:  # noqa: BLE001 — другая версия схемы или мусор: сообщение пропускаем, узел живёт
        log.debug("avatar/state decode skipped: %s", exc)
        return None


def report_missing_avatar_state_decoder(logger: Any) -> None:
    """На старте узла: если кодека нет, сказать об этом в журнале узла (rclpy), а не только в журнале модуля."""
    if avatar_state_decoder() is None:
        logger.error(
            "quest_node: /avatar/state приходит, но разобрать его нечем — панель режимов в шлеме будет без данных"
        )
