"""Приём ``/avatar/state`` в консоли Quest (#5559).

``quest_node`` читает строку темы кодеком супервизора (``rob_box_supervisor.core.state``, AV-14). У цепочки было два
молчаливых отказа с одним симптомом в шлеме (режим «?», панель режимов «нет данных»):

* в образе ``quest`` не было пакета ``rob_box_supervisor`` — импорт стоял в ``try/except`` с журналом DEBUG;
* строка темы приходила обрезанной по первому нулевому байту (msgpack как latin-1 в ``std_msgs/String``), узел
  переводил её в байты сам, разбор падал — и тоже на уровне DEBUG.

Здесь проверяется сторона узла: строку читает именно кодек супервизора, то, что опубликовал арбитр, доходит до
кэша моста тем же msgpack-кадром, а отказы пишутся в журнал. Наличие пакета в образе держит
``tests/unit/docker/test_quest_image_has_its_imports.py``.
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
    """Модуль с несчитанным кодеком; после теста — снова несчитанный."""
    avatar_state_codec._codec = avatar_state_codec._NOT_LOADED
    yield avatar_state_codec
    avatar_state_codec._codec = avatar_state_codec._NOT_LOADED


@pytest.fixture()
def without_supervisor_package(monkeypatch):
    """Окружение, как в образе без пакета: ``import rob_box_supervisor`` поднимает ImportError."""
    monkeypatch.setitem(sys.modules, "rob_box_supervisor", None)
    monkeypatch.delitem(sys.modules, "rob_box_supervisor.core", raising=False)
    monkeypatch.delitem(sys.modules, "rob_box_supervisor.core.state", raising=False)


def _published_state(state_module, mode: str = "avatar_present"):
    """Состояние, как его собирает арбитр: времена — эпоха в мс, в msgpack это кадр с нулевыми байтами."""
    return state_module.AvatarState(
        mode=mode,
        teleop_floor=state_module.FloorState(
            client_id="quest:abc", since_ms=1_797_087_408_741, last_heartbeat_ms=1_797_087_408_741
        ),
        voice_floor=None,
        last_event=None,
        since_ms=1_797_087_408_741,
    )


def _as_received(state_module, wire: str) -> str:
    """Строка такой, какой её отдаст подписчику rclpy: до первого нулевого байта."""
    return state_module.ros_string_as_delivered(wire)


def test_what_the_arbiter_published_reaches_the_console(codec) -> None:
    """Кодек один на проект: строка арбитра читается, кадр для шлема — тот же msgpack."""
    state = pytest.importorskip("rob_box_supervisor.core.state")
    assert codec.avatar_state_codec() == (state.payload_from_ros_string, state.unpack)

    published = _published_state(state)
    warn = MagicMock()
    intake = codec.AvatarStateIntake(warn=warn)
    accepted = intake.accept(_as_received(state, state.encode_for_ros_string(published)))

    assert accepted is not None
    frame, decoded = accepted
    assert frame == state.pack(published)
    assert decoded == published
    warn.assert_not_called()


def test_frame_of_the_old_publisher_is_refused_with_a_warning(codec) -> None:
    """Старый издатель (msgpack как latin-1): кадр обрезан по дороге — отказ виден в журнале, а не на уровне DEBUG."""
    state = pytest.importorskip("rob_box_supervisor.core.state")
    legacy_wire = state.pack(_published_state(state)).decode("latin-1")
    received = _as_received(state, legacy_wire)
    assert len(received) < len(legacy_wire), "в кадре есть нулевой байт — по дороге он обрезается"

    warn = MagicMock()
    intake = codec.AvatarStateIntake(warn=warn)
    assert intake.accept(received) is None

    warn.assert_called_once()
    message = warn.call_args.args[0]
    assert "/avatar/state не разобран" in message
    assert "без метки" in message
    assert "отброшено сообщений: 1" in message


def test_refusals_are_reported_once_a_minute_with_a_count(codec) -> None:
    """Тема идёт раз в секунду: строка на каждое сообщение забила бы журнал."""
    pytest.importorskip("rob_box_supervisor.core.state")
    now = [100.0]
    warn = MagicMock()
    intake = codec.AvatarStateIntake(warn=warn, period_s=60.0, clock=lambda: now[0])

    for second in range(60):
        now[0] = 100.0 + second
        assert intake.accept("мусор") is None
    assert warn.call_count == 1

    now[0] = 160.0
    assert intake.accept("мусор") is None
    assert warn.call_count == 2
    assert "отброшено сообщений: 60" in warn.call_args.args[0]


@pytest.mark.parametrize("payload", [None, "", b"b64:AAAA", 42])
def test_empty_or_non_string_payload_is_refused_not_raised(codec, payload) -> None:
    pytest.importorskip("rob_box_supervisor.core.state")
    warn = MagicMock()
    assert codec.AvatarStateIntake(warn=warn).accept(payload) is None
    warn.assert_called_once()


def test_future_schema_version_is_refused_not_raised(codec) -> None:
    """Чужая версия схемы — сообщение пропускается, узел живёт."""
    state = pytest.importorskip("rob_box_supervisor.core.state")
    import base64

    import msgpack

    future = msgpack.packb({"mode": "off", "since_ms": 1, "version": state.SCHEMA_VERSION + 1}, use_bin_type=True)
    warn = MagicMock()
    assert codec.AvatarStateIntake(warn=warn).accept(state.WIRE_PREFIX + base64.b64encode(future).decode()) is None
    assert "StateVersionError" in warn.call_args.args[0]


def test_missing_package_is_one_error_in_the_log(codec, without_supervisor_package, caplog) -> None:
    """Пакета нет — разбора нет, и об этом одна строка уровня ERROR, а не строка на каждое сообщение."""
    warn = MagicMock()
    intake = codec.AvatarStateIntake(warn=warn)
    with caplog.at_level(logging.DEBUG, logger=codec.log.name):
        assert codec.avatar_state_codec() is None
        for _ in range(5):
            assert intake.accept("b64:AAAA") is None

    errors = [record for record in caplog.records if record.levelno >= logging.ERROR]
    assert len(errors) == 1, [record.getMessage() for record in caplog.records]
    assert "rob_box_supervisor" in errors[0].getMessage()
    assert "/avatar/state" in errors[0].getMessage()
    warn.assert_not_called()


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


def test_warnings_go_to_the_node_log_and_to_the_module_log_without_a_node(codec, caplog) -> None:
    node = MagicMock()
    codec.node_warning(node)("строка")
    node.get_logger.return_value.warning.assert_called_once_with("строка")

    with caplog.at_level(logging.WARNING, logger=codec.log.name):
        codec.node_warning(None)("без узла")
    assert [record.getMessage() for record in caplog.records] == ["без узла"]


# --- От арбитра до кэша моста: настоящий std_msgs/String (нужен ROS: образ CI и образ quest) ------------------


class _Node:
    """Узел для QuestBridge: журнал предупреждений."""

    def __init__(self) -> None:
        self.warnings: list[str] = []

    def get_logger(self):
        return self

    def warning(self, message: str) -> None:
        self.warnings.append(message)

    def info(self, message: str) -> None:
        pass


def _bridge_with_real_ros():
    """QuestBridge и перевод строки настоящим rclpy; без ROS (dev-машина) тест пропускается."""
    pytest.importorskip("geometry_msgs", reason="QuestBridge требует rclpy/geometry_msgs (образ с ROS)")
    serialization = pytest.importorskip("rclpy.serialization")
    std_msgs = pytest.importorskip("std_msgs.msg")
    from rob_box_quest.quest_node import QuestBridge

    def through_ros_string(text: str):
        outgoing = std_msgs.String()
        outgoing.data = text
        return serialization.deserialize_message(serialization.serialize_message(outgoing), std_msgs.String)

    node = _Node()
    bridge = QuestBridge(node=node, cmd_vel_quest_pub=MagicMock(), cmd_vel_emergency_pub=MagicMock())
    return bridge, node, through_ros_string


def test_avatar_state_from_the_arbiter_reaches_the_bridge_cache(codec) -> None:
    """Строка арбитра проходит std_msgs/String целиком, и мост кладёт в кэш тот же msgpack-кадр.

    До #5559 кадр шёл как latin-1 и обрывался на первом нулевом байте: кэш оставался пустым, шлем не получал
    STATE_UPDATE — режим «?», панель режимов «нет данных».
    """
    state = pytest.importorskip("rob_box_supervisor.core.state")
    bridge, node, through_ros_string = _bridge_with_real_ros()
    published = _published_state(state)

    assert bridge.supervisor_state() is None
    bridge.on_avatar_state(through_ros_string(state.encode_for_ros_string(published)))

    assert bridge.supervisor_state() == state.pack(published)
    assert node.warnings == []


def test_avatar_state_of_the_old_publisher_is_refused_with_a_node_warning(codec) -> None:
    """Кадр старого издателя (msgpack как latin-1) приходит обрезанным: кэш пуст, в журнале узла — причина."""
    state = pytest.importorskip("rob_box_supervisor.core.state")
    bridge, node, through_ros_string = _bridge_with_real_ros()
    legacy_wire = state.pack(_published_state(state)).decode("latin-1")

    received = through_ros_string(legacy_wire)
    assert len(received.data) < len(legacy_wire), "std_msgs/String обрезает строку по первому нулевому байту"
    assert received.data == state.ros_string_as_delivered(legacy_wire), "модель пути ROS в кодеке совпадает с rclpy"

    bridge.on_avatar_state(received)
    bridge.on_avatar_state(received)

    assert bridge.supervisor_state() is None
    assert len(node.warnings) == 1, "отказ пишется не чаще раза в минуту"
    assert "/avatar/state не разобран" in node.warnings[0]
