"""End-to-end wire-contract test for ``/avatar/state`` (AV-14, issue #1906).

This is the regression test that **should have caught the bug** before it
shipped: the publisher wrote msgpack-as-latin-1 string, the consumer
attempted ``json.loads``, ``except`` silently swallowed the
``JSONDecodeError`` and the bot never saw any state. We pin the contract
here so that the encoder and the decoder are forced to be the *same
code path* on both sides.

What we exercise:

1. **Round-trip the way rclpy delivers a ``std_msgs/String``.** A publisher
   writes ``msg.data = payload_str`` (str); rclpy turns it into UTF-8 and
   from there treats it as a C string, so everything after the first NUL
   byte is lost. We simulate that with
   :func:`rob_box_supervisor.core.state.ros_string_as_delivered`.

   Until issue #5559 this test simulated the path with
   ``s.encode("utf-8").decode("utf-8")``, which keeps NUL bytes — and the
   codec (msgpack as latin-1) passed here while every frame on the robot
   arrived cut at the first NUL: ``since_ms`` is epoch milliseconds, msgpack
   writes it as ``cf 00 00 01 …``. Checked in the ``quest`` image:
   ``serialize_message`` → ``deserialize_message`` returns ``"ab"`` for
   ``"ab\x00cd"``.

2. **Cyrillic / multi-byte UTF-8 in client_id and last_event.** A
   previous incarnation of the consumer treated the bytes as ASCII
   and crashed on non-ASCII holders. The contract here forces every
   byte (0x00..0xFF) to round-trip losslessly.

3. **One codec on both sides.** We import
   :func:`rob_box_supervisor.core.state.encode_for_ros_string` and
   :func:`decode_from_ros_string` and prove they are inverses for a
   realistic AvatarState (both floors taken, last_event set, every
   integer populated).

Читатель сейчас один — консоль шлема; что она делает с целым, битым и обрезанным кадром, проверяет
``test_quest_avatar_state_decoder.py``. Бот Telegram состояние не читает с 27.12.2026: ему хватает замков руля.
"""

from __future__ import annotations

import sys

import pytest

# rob_box_supervisor imports this; the test itself does not need rclpy.
# We shim it so the test runs in a pure-Python CI env as well.
if "rclpy" not in sys.modules:  # pragma: no cover - CI env shim
    sys.modules["rclpy"] = None  # type: ignore[assignment]

import base64  # noqa: E402

from rob_box_supervisor.core.state import (  # noqa: E402
    SCHEMA_VERSION,
    WIRE_PREFIX,
    AvatarEvent,
    AvatarState,
    FloorState,
    StateTransportError,
    StateVersionError,
    decode_from_ros_string,
    encode_for_ros_string,
    is_ros_string_safe,
    pack,
    payload_from_ros_string,
    ros_string_as_delivered,
)


def _full_state() -> AvatarState:
    """A maximally-diverse AvatarState exercising every byte lane.

    - cyrillic in client_id (multi-byte UTF-8 inside the msgpack frame)
    - 0xC3 bytes in args (lone high-byte, would break naive ASCII
      codecs)
    - both floors set with distinct since_ms / last_heartbeat_ms
    - last_event with structured args dict (forces msgpack map-of-mix)
    """
    return AvatarState(
        mode="mixed",
        teleop_floor=FloorState(
            client_id="квест-1",  # cyrillic, multi-byte UTF-8
            since_ms=1_700_000_000_100,
            last_heartbeat_ms=1_700_000_000_900,
        ),
        voice_floor=FloorState(
            client_id="telegram-bot",
            since_ms=1_700_000_000_200,
            last_heartbeat_ms=1_700_000_000_800,
        ),
        last_event=AvatarEvent(
            timestamp_ms=1_700_000_000_900,
            client_id="телеграм",  # cyrillic
            kind="dead_man_trip",
            args={"trip_count": 3, "raw_byte": b"\xc3\x28"},  # 0xC3 byte
        ),
        since_ms=1_700_000_000_000,
        version=SCHEMA_VERSION,
    )


class TestStateWireContract:
    """Single source of truth for the ``/avatar/state`` on-wire format."""

    def test_round_trip_as_rclpy_delivers_preserves_cyrillic_and_high_bytes(self) -> None:
        """The path a ``std_msgs/String`` takes through rclpy: UTF-8, cut at the first NUL."""
        state = _full_state()
        wire = encode_for_ros_string(state)
        assert isinstance(wire, str)
        delivered = ros_string_as_delivered(wire)
        assert delivered == wire, "строка не должна меняться по дороге"
        assert decode_from_ros_string(delivered) == state

    def test_wire_is_ascii_without_nul_bytes(self) -> None:
        """Вид в строке: метка ``b64:`` и base64 — ASCII, нулевых байтов нет (issue #5559)."""
        wire = encode_for_ros_string(_full_state())
        assert wire.startswith(WIRE_PREFIX)
        assert wire.isascii()
        assert "\x00" not in wire
        assert is_ros_string_safe(_full_state())

    def test_ros_string_as_delivered_cuts_at_first_nul(self) -> None:
        """Модель пути rclpy: в образе quest ``"ab\x00cd"`` возвращается как ``"ab"``."""
        assert ros_string_as_delivered("ab\x00cd") == "ab"
        assert ros_string_as_delivered("квест") == "квест"

    def test_legacy_latin1_frame_is_cut_on_the_way_and_rejected_loudly(self) -> None:
        """Старый вид (msgpack как latin-1) до потребителя не доходит: это и был баг #5559.

        ``since_ms`` — время эпохи в мс, в msgpack это ``cf 00 00 01 …``: кадр
        обрезается на первом нулевом байте. Новый разбор про такой кадр
        говорит прямо, а не молчит.
        """
        idle = AvatarState(
            mode="off",
            teleop_floor=None,
            voice_floor=None,
            last_event=None,
            since_ms=1_797_087_408_741,
        )
        legacy_wire = pack(idle).decode("latin-1")
        delivered = ros_string_as_delivered(legacy_wire)
        assert len(legacy_wire) == 76
        assert len(delivered) == 59, "кадр обрезан по первому нулевому байту"
        with pytest.raises(StateTransportError, match="без метки"):
            decode_from_ros_string(delivered)
        # А новый вид того же состояния доходит целиком.
        assert decode_from_ros_string(ros_string_as_delivered(encode_for_ros_string(idle))) == idle

    def test_payload_from_ros_string_returns_the_msgpack_frame(self) -> None:
        """Консоль Quest пересылает кадр в шлем как есть — он должен быть тем же msgpack."""
        state = _full_state()
        assert payload_from_ros_string(encode_for_ros_string(state)) == pack(state)

    def test_broken_base64_raises_state_transport_error(self) -> None:
        with pytest.raises(StateTransportError, match="base64"):
            decode_from_ros_string(WIRE_PREFIX + "это не base64!")

    def test_base64_of_non_msgpack_raises_state_transport_error(self) -> None:
        wire = WIRE_PREFIX + base64.b64encode(b"\xc1\xc1\xc1").decode("ascii")
        with pytest.raises(StateTransportError):
            decode_from_ros_string(wire)

    def test_round_trip_off_mode_idle_under_budget(self) -> None:
        """The off-mode idle frame must fit in 200 bytes (per state.py
        module docstring) — this is the intropection budget ADR."""
        idle = AvatarState(
            mode="off",
            teleop_floor=None,
            voice_floor=None,
            last_event=None,
            since_ms=1_700_000_000_000,
        )
        wire = encode_for_ros_string(idle)
        # base64: 4 символа на 3 байта msgpack плюс метка — 108 символов на кадр покоя.
        assert len(wire.encode("utf-8")) <= 200, f"off-mode idle frame too large: {len(wire.encode('utf-8'))} bytes"

    def test_empty_string_raises_state_transport_error(self) -> None:
        """Empty payload is a contract violation, not a silent default."""
        with pytest.raises(StateTransportError):
            decode_from_ros_string("")

    def test_non_str_raises_state_transport_error(self) -> None:
        """Defence in depth: the codec only accepts ``str``."""
        with pytest.raises(StateTransportError):
            decode_from_ros_string(b"abc")  # type: ignore[arg-type]

    def test_garbage_string_raises_state_transport_or_unpack(self) -> None:
        """Non-msgpack text must raise, never silently default.

        msgpack raises ``UnpackException`` (which we don't re-export);
        the consumer catches it under ``Exception`` and bumps the error
        counter. Here we just prove the codec is loud.
        """
        with pytest.raises(Exception):  # noqa: BLE001 — broad on purpose
            decode_from_ros_string("это не msgpack — это просто строка")

    def test_forward_version_raises_state_version_error(self) -> None:
        """Future-version payloads must NOT be silently accepted."""
        # Build a payload with version=99, bypassing our pack() helper.
        import msgpack

        future_bytes = msgpack.packb(
            {
                "mode": "off",
                "teleop_floor": None,
                "voice_floor": None,
                "last_event": None,
                "since_ms": 0,
                "version": 99,
            },
            use_bin_type=True,
        )
        future_wire = WIRE_PREFIX + base64.b64encode(future_bytes).decode("ascii")
        with pytest.raises(StateVersionError):
            decode_from_ros_string(future_wire)

    def test_high_byte_0xc3_in_args_survives_the_trip(self) -> None:
        """0xC3 is a 2-byte UTF-8 prefix; it must NOT be re-interpreted
        as UTF-8 anywhere on the path."""
        state = AvatarState(
            mode="off",
            teleop_floor=None,
            voice_floor=None,
            last_event=AvatarEvent(
                timestamp_ms=0,
                client_id="x",
                kind="probe",
                args={"raw": b"\xc3\x28"},
            ),
            since_ms=0,
        )
        wire = encode_for_ros_string(state)
        decoded = decode_from_ros_string(ros_string_as_delivered(wire))
        assert decoded == state
        assert decoded.last_event is not None
        assert decoded.last_event.args["raw"] == b"\xc3\x28"
