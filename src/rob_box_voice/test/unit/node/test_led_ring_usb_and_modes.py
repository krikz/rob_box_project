"""LEDNode и PixelRingLite: команды USB кольца ReSpeaker и то, что узел делает с кольцом вне стадий хода.

Заменяет ``test/test_led_node.py`` (опись уборки Lyrical, §4.4): тот требовал настоящий ``rclpy`` и лежал в корне
``test/``, где сбор был выключен, — CI его не запускал, и два теста сгнили (ждали ``off()`` на старте узла, а узел
с ADR-0150 начинает с ``trace()``). Здесь те же проверки на общих заглушках ROS, с точными командами вместо
«что-то отправлено».

Стадии хода и тишина — в ``test_issue_3107_led_node_state_topic.py`` и ``unit/core/test_ring_reflex.py``.
"""

import sys
import types
from unittest.mock import MagicMock, call

import pytest

_usb = types.ModuleType("usb")
_usb.core = MagicMock()
_usb.util = MagicMock()
_usb.core.find.return_value = None  # кольца на машине теста нет
sys.modules.setdefault("usb", _usb)
sys.modules.setdefault("usb.core", _usb.core)
sys.modules.setdefault("usb.util", _usb.util)

from rob_box_voice import led_node  # noqa: E402
from rob_box_voice.led_node import PixelRingLite  # noqa: E402

# Вендорный запрос «от хоста к устройству» по USB 2.0: направление OUT (0x00), тип vendor (0x40),
# получатель device (0x00).
VENDOR_OUT_TO_DEVICE = 0x40
RING_INDEX = 0x1C
ZEROS = bytes(4)


class FakeRing:
    """Устройство USB: помнит вендорные запросы или отказывает, как отвалившийся ReSpeaker."""

    def __init__(self, broken: bool = False):
        self.broken = broken
        self.transfers: list[tuple] = []

    def ctrl_transfer(self, *args):
        if self.broken:
            raise OSError("USB error")
        self.transfers.append(args)


@pytest.fixture()
def usb(monkeypatch):
    """``usb`` из ``led_node`` (pyusb или заглушка) с настоящими константами запроса и управляемым ``find``."""
    monkeypatch.setattr(led_node.usb.util, "CTRL_OUT", 0x00, raising=False)
    monkeypatch.setattr(led_node.usb.util, "CTRL_TYPE_VENDOR", 0x40, raising=False)
    monkeypatch.setattr(led_node.usb.util, "CTRL_RECIPIENT_DEVICE", 0x00, raising=False)
    found = types.SimpleNamespace(device=FakeRing(), calls=[])

    def find(**kwargs):
        found.calls.append(kwargs)
        if isinstance(found.device, Exception):
            raise found.device
        return found.device

    monkeypatch.setattr(led_node.usb.core, "find", find, raising=False)
    return found


def _connected(usb) -> tuple[PixelRingLite, FakeRing]:
    ring = PixelRingLite()
    assert ring.connect() is True
    return ring, usb.device


# --- PixelRingLite: протокол кольца -------------------------------------------------------------------------------


def test_ring_ids_and_command_codes_are_those_of_respeaker_firmware():
    assert (PixelRingLite.VENDOR_ID, PixelRingLite.PRODUCT_ID) == (0x2886, 0x0018)
    assert (
        PixelRingLite.CMD_TRACE, PixelRingLite.CMD_MONO, PixelRingLite.CMD_LISTEN, PixelRingLite.CMD_SPEAK,
        PixelRingLite.CMD_THINK, PixelRingLite.CMD_SPIN,
    ) == (0, 1, 2, 3, 4, 5)
    assert (
        PixelRingLite.CMD_BRIGHTNESS, PixelRingLite.CMD_COLOR_PALETTE, PixelRingLite.CMD_VAD_LED,
        PixelRingLite.CMD_VOLUME,
    ) == (0x20, 0x21, 0x22, 0x23)


def test_connect_looks_for_the_respeaker_by_its_usb_ids(usb):
    ring = PixelRingLite()
    assert ring.connect() is True
    assert ring.dev is usb.device
    assert usb.calls == [{"idVendor": 0x2886, "idProduct": 0x0018}]


def test_connect_without_the_ring_reports_false(usb):
    usb.device = None
    ring = PixelRingLite()
    assert ring.connect() is False
    assert ring.dev is None


def test_connect_survives_a_usb_error(usb, capsys):
    usb.device = OSError("Access denied")
    ring = PixelRingLite()
    assert ring.connect() is False
    assert ring.dev is None
    assert "Ошибка подключения: Access denied" in capsys.readouterr().out


def test_command_is_a_vendor_request_to_the_device_with_the_ring_index(usb):
    ring, device = _connected(usb)
    assert ring._send_command(PixelRingLite.CMD_LISTEN) is True
    assert device.transfers == [(VENDOR_OUT_TO_DEVICE, 0, PixelRingLite.CMD_LISTEN, RING_INDEX, ZEROS, 1000)]


@pytest.mark.parametrize(
    ("method", "arguments", "command", "data"),
    [
        ("off", (), PixelRingLite.CMD_MONO, ZEROS),
        ("mono", (255, 128, 64), PixelRingLite.CMD_MONO, bytes([255, 128, 64, 0])),
        ("trace", (), PixelRingLite.CMD_TRACE, ZEROS),
        ("listen", (), PixelRingLite.CMD_LISTEN, ZEROS),
        ("think", (), PixelRingLite.CMD_THINK, ZEROS),
        ("speak", (), PixelRingLite.CMD_SPEAK, ZEROS),
        ("spin", (), PixelRingLite.CMD_SPIN, ZEROS),
    ],
)
def test_mode_sends_its_command_and_says_whether_the_ring_took_it(usb, method, arguments, command, data):
    ring, device = _connected(usb)
    assert getattr(ring, method)(*arguments) is True
    assert [(sent[2], sent[4]) for sent in device.transfers] == [(command, data)]

    device.broken = True  # кольцо отвалилось: RingReflex по этому ответу решает, ушёл ли кадр (#3984)
    assert getattr(ring, method)(*arguments) is False


@pytest.mark.parametrize(("asked", "sent"), [(20, 20), (0, 0), (31, 31), (100, 31), (-10, 0)])
def test_brightness_is_kept_within_0_31(usb, asked, sent):
    ring, device = _connected(usb)
    ring.set_brightness(asked)
    assert ring._brightness == sent
    assert [(transfer[2], transfer[4]) for transfer in device.transfers] == [
        (PixelRingLite.CMD_BRIGHTNESS, bytes([sent, 0, 0, 0]))
    ]


def test_brightness_before_any_command_is_the_firmware_middle():
    assert PixelRingLite()._brightness == 16


def test_palette_carries_both_colours_in_one_request(usb):
    ring, device = _connected(usb)
    ring.set_color_palette((255, 0, 0), (0, 255, 0))
    assert [(transfer[2], transfer[4]) for transfer in device.transfers] == [
        (PixelRingLite.CMD_COLOR_PALETTE, bytes([255, 0, 0, 0, 0, 255, 0, 0]))
    ]


@pytest.mark.parametrize(("asked", "sent"), [(8, 8), (40, 12), (-1, 0)])
def test_volume_is_kept_within_0_12(usb, asked, sent):
    ring, device = _connected(usb)
    ring.set_volume(asked)
    assert [(transfer[2], transfer[4]) for transfer in device.transfers] == [
        (PixelRingLite.CMD_VOLUME, bytes([sent, 0, 0, 0]))
    ]


def test_command_without_a_connected_ring_is_refused():
    assert PixelRingLite()._send_command(PixelRingLite.CMD_MONO) is False


def test_usb_error_on_a_command_is_reported_not_raised(usb, capsys):
    ring, device = _connected(usb)
    device.broken = True
    assert ring._send_command(PixelRingLite.CMD_MONO) is False
    assert "Ошибка отправки команды 1: USB error" in capsys.readouterr().out


# --- LEDNode: старт, сервис, ручные режимы ------------------------------------------------------------------------


def _node(monkeypatch, *, ring_found: bool = True):
    """Узел с подменным кольцом; ``services`` — что узел отдал в ``create_service``."""
    ring = MagicMock()
    ring.connect.return_value = ring_found
    services: list[tuple] = []
    monkeypatch.setattr(led_node, "PixelRingLite", lambda: ring)
    monkeypatch.setattr(
        led_node.LEDNode, "create_service", lambda self, *args, **kwargs: services.append(args) or MagicMock(),
        raising=False,
    )
    node = led_node.LEDNode()
    node.services = services
    return node, ring


def _logged(node, level="info"):
    return [record.args[0] for record in getattr(node.get_logger(), level).call_args_list]


def test_node_declares_its_parameters_with_the_defaults_of_the_ring(monkeypatch):
    node, _ = _node(monkeypatch)
    assert node.get_name() == "led_node"
    assert {name: node.get_parameter(name).value for name in node._declared} == {
        "brightness": 16,
        "auto_mode": True,
        "colors.idle": [0, 0, 0],
        "colors.listening": [0, 255, 0],
        "colors.thinking": [0, 0, 255],
        "colors.speaking": [0, 255, 255],
        "colors.error": [255, 0, 0],
    }
    assert node.colors == {
        "idle": [0, 0, 0],
        "listening": [0, 255, 0],
        "thinking": [0, 0, 255],
        "speaking": [0, 255, 255],
        "error": [255, 0, 0],
    }
    assert (node.brightness, node.auto_mode) == (16, True)


def test_start_with_the_ring_sets_brightness_palette_and_leaves_it_tracing(monkeypatch):
    """Старт — ``trace`` (кольцо само следит за направлением звука), не ``off``: так с ADR-0150."""
    node, ring = _node(monkeypatch)
    assert ring.mock_calls == [
        call.connect(),
        call.set_brightness(16),
        call.set_color_palette((0, 0, 255), (0, 255, 255)),  # палитра режимов think и speak
        call.trace(),
    ]
    assert "✓ ReSpeaker LED подключен" in _logged(node)
    assert not node.get_logger().error.called


def test_start_without_the_ring_says_so_and_sends_nothing(monkeypatch):
    node, ring = _node(monkeypatch, ring_found=False)
    assert ring.mock_calls == [call.connect()]
    assert _logged(node, "error") == ["❌ ReSpeaker LED не найден"]


def test_node_listens_to_direction_and_offers_the_auto_mode_service(monkeypatch):
    node, _ = _node(monkeypatch)
    direction = [fake for topic, fake in node._subscribers if topic == "/audio/direction"]
    assert len(direction) == 1 and direction[0].callback == node.direction_callback
    assert [topic for topic, _ in node._publishers] == ["/voice/expression/event"]
    assert [(args[1], args[2]) for args in node.services] == [("/voice/set_auto_led", node.set_auto_led_callback)]


def test_session_snapshot_is_read_latched_so_silence_survives_a_node_restart(monkeypatch):
    """Сцена Silence приходит снимком: узел, поднявшийся позже, обязан получить последний (#3911)."""
    node, _ = _node(monkeypatch)
    arguments = [args for args, _ in node._subscriptions if args[1] == "/dialog/session"]
    assert len(arguments) == 1
    qos = arguments[0][3]
    assert (qos.depth, qos.reliability, qos.durability) == (1, "reliable", "transient_local")


def test_direction_is_remembered_and_the_ring_is_left_alone(monkeypatch):
    node, ring = _node(monkeypatch)
    ring.reset_mock()
    node.direction_callback(types.SimpleNamespace(data=180))
    assert node.current_direction == 180
    assert ring.mock_calls == []  # в режиме trace направление показывает сама прошивка кольца


def test_auto_mode_service_switches_off_and_returns_the_ring_to_tracing(monkeypatch):
    node, ring = _node(monkeypatch)
    ring.reset_mock()
    response = node.set_auto_led_callback(types.SimpleNamespace(data=False), types.SimpleNamespace())
    assert (node.auto_mode, response.success, response.message) == (False, True, "Auto LED mode: OFF")
    assert ring.mock_calls == [call.trace()]


def test_auto_mode_service_switches_on_without_touching_the_ring(monkeypatch):
    node, ring = _node(monkeypatch)
    node.auto_mode = False
    ring.reset_mock()
    response = node.set_auto_led_callback(types.SimpleNamespace(data=True), types.SimpleNamespace())
    assert (node.auto_mode, response.success, response.message) == (True, True, "Auto LED mode: ON")
    assert ring.mock_calls == []


@pytest.mark.parametrize("mode", ["off", "trace", "listen", "think", "speak", "spin"])
def test_manual_mode_calls_exactly_that_mode_of_the_ring(monkeypatch, mode):
    node, ring = _node(monkeypatch)
    ring.reset_mock()
    node.set_mode_manual(mode)
    assert ring.mock_calls == [getattr(call, mode)()]


def test_unknown_manual_mode_does_nothing(monkeypatch):
    node, ring = _node(monkeypatch)
    ring.reset_mock()
    node.set_mode_manual("disco")
    assert ring.mock_calls == []


def test_shutdown_puts_the_ring_out(monkeypatch):
    node, ring = _node(monkeypatch)
    ring.reset_mock()
    node.shutdown()
    assert ring.mock_calls == [call.off()]


def test_call_later_fires_once_and_cancels_its_timer(monkeypatch):
    """Таймер ROS периодический; ``RingReflex`` ждёт одноразовый (вспышка, страховка от зависшего режима)."""
    node, _ = _node(monkeypatch)
    fired = []
    timer = node._call_later(0.4, lambda: fired.append("done"))
    assert timer.period == 0.4 and fired == []
    timer.callback()
    assert fired == ["done"]
    timer.cancel.assert_called_once_with()


@pytest.mark.parametrize(("started", "kind_name"), [(True, "KIND_STARTED"), (False, "KIND_SKIPPED")])
def test_ring_answers_every_reflex_with_an_expression_event(monkeypatch, started, kind_name):
    node, _ = _node(monkeypatch)
    node._answer("turn-7", started, "ring_absent")
    ((event,), _kwargs) = node._event_pub.publish.call_args
    assert (event.executor, event.turn_id, event.reason) == ("ring", "turn-7", "ring_absent")
    assert event.kind == getattr(led_node.ExpressionEvent, kind_name)
