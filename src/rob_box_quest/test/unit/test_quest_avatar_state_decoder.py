"""Разбор ``/avatar/state`` в консоли Quest (#5559).

``quest_node`` разбирает состояние аватара кодеком супервизора (``rob_box_supervisor.core.state.unpack``, AV-14).
В образе ``quest`` пакета ``rob_box_supervisor`` не было: импорт стоял внутри ``try/except`` с журналом уровня
DEBUG, состояние молча отбрасывалось, и шлем не получал ни режима, ни владельцев руля и голоса.

Здесь проверяется сторона узла: разборщик — именно кодек супервизора, а его отсутствие пишется ошибкой.
Наличие пакета в образе держит ``tests/unit/docker/test_quest_image_has_its_imports.py``.
"""

from __future__ import annotations

import logging
import sys
from pathlib import Path
from unittest.mock import MagicMock

import pytest

# Кодек лежит в соседнем пакете: на dev-машине без colcon кладём его на путь так же, как conftest кладёт rob_box_core.
_SUPERVISOR_SRC = Path(__file__).resolve().parents[4] / "src" / "rob_box_supervisor"
if (_SUPERVISOR_SRC / "rob_box_supervisor" / "__init__.py").is_file() and str(_SUPERVISOR_SRC) not in sys.path:
    sys.path.insert(0, str(_SUPERVISOR_SRC))

from rob_box_quest import avatar_state_codec  # noqa: E402


@pytest.fixture()
def codec():
    """Модуль с несчитанным разборщиком; после теста — снова несчитанный."""
    avatar_state_codec._decoder = avatar_state_codec._NOT_LOADED
    yield avatar_state_codec
    avatar_state_codec._decoder = avatar_state_codec._NOT_LOADED


@pytest.fixture()
def without_supervisor_package(monkeypatch):
    """Окружение, как в образе без пакета: ``import rob_box_supervisor`` поднимает ImportError."""
    monkeypatch.setitem(sys.modules, "rob_box_supervisor", None)
    monkeypatch.delitem(sys.modules, "rob_box_supervisor.core", raising=False)
    monkeypatch.delitem(sys.modules, "rob_box_supervisor.core.state", raising=False)


def _published_state(state_module, mode: str = "avatar_present"):
    return state_module.AvatarState(
        mode=mode,
        teleop_floor=state_module.FloorState(
            client_id="quest:abc", since_ms=1_700_000_000_000, last_heartbeat_ms=1_700_000_000_500
        ),
        voice_floor=None,
        last_event=None,
        since_ms=1_700_000_000_000,
    )


def test_decoder_is_the_supervisor_codec(codec) -> None:
    """Разборщик один на проект — кодек супервизора; то, что упаковал арбитр, консоль читает."""
    state = pytest.importorskip("rob_box_supervisor.core.state")
    assert codec.avatar_state_decoder() is state.unpack

    decoded = codec.decode_avatar_state(state.pack(_published_state(state)))
    assert decoded.mode == "avatar_present"
    assert decoded.teleop_floor.client_id == "quest:abc"
    assert decoded.voice_floor is None


def test_garbage_is_skipped_without_an_error(codec, caplog) -> None:
    """Мусор или чужая версия схемы — сообщение пропускается, узел живёт; это не ошибка окружения."""
    pytest.importorskip("rob_box_supervisor.core.state")
    with caplog.at_level(logging.DEBUG, logger=codec.log.name):
        assert codec.decode_avatar_state(b"\xcd\x30\x00") is None
    assert not [record for record in caplog.records if record.levelno >= logging.ERROR]


def test_missing_package_is_one_error_in_the_log(codec, without_supervisor_package, caplog) -> None:
    """Пакета нет — разбора нет, и об этом одна строка уровня ERROR, а не DEBUG на каждое сообщение."""
    with caplog.at_level(logging.DEBUG, logger=codec.log.name):
        assert codec.avatar_state_decoder() is None
        for _ in range(5):
            assert codec.decode_avatar_state(b"anything") is None

    errors = [record for record in caplog.records if record.levelno >= logging.ERROR]
    assert len(errors) == 1, [record.getMessage() for record in caplog.records]
    assert "rob_box_supervisor" in errors[0].getMessage()
    assert "/avatar/state" in errors[0].getMessage()


def test_node_reports_the_missing_codec_at_startup(codec, without_supervisor_package) -> None:
    node_logger = MagicMock()
    codec.report_missing_avatar_state_decoder(node_logger)
    node_logger.error.assert_called_once()
    assert "панель режимов" in node_logger.error.call_args.args[0]


def test_node_is_silent_at_startup_when_the_codec_is_there(codec) -> None:
    pytest.importorskip("rob_box_supervisor.core.state")
    node_logger = MagicMock()
    codec.report_missing_avatar_state_decoder(node_logger)
    node_logger.error.assert_not_called()
