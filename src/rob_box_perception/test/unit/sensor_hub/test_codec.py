"""Кадрирование платы датчиков: CRC, COBS, сборка и разбор потока."""

import binascii
import random

import pytest

from rob_box_perception.sensor_hub.codec import (
    cobs_decode,
    cobs_encode,
    crc16_ccitt,
    encode_frame,
    Frame,
    FrameParser,
    MAX_CHUNK,
    MAX_PAYLOAD,
)


def test_crc_matches_reference_value():
    assert crc16_ccitt(b'123456789') == 0x29B1
    assert crc16_ccitt(b'') == 0xFFFF


def test_crc_matches_independent_implementation():
    generator = random.Random(1)
    for length in (1, 2, 7, 64, 244):
        data = bytes(generator.randrange(256) for _ in range(length))
        assert crc16_ccitt(data) == binascii.crc_hqx(data, 0xFFFF)


@pytest.mark.parametrize(
    ('raw', 'encoded'),
    [
        (b'', b'\x01'),
        (b'\x00', b'\x01\x01'),
        (b'\x00\x00', b'\x01\x01\x01'),
        (b'\x11\x22\x00\x33', b'\x03\x11\x22\x02\x33'),
        (b'\x11\x22\x33\x44', b'\x05\x11\x22\x33\x44'),
        (b'\x11\x00\x00\x00', b'\x02\x11\x01\x01\x01'),
    ],
)
def test_cobs_known_vectors(raw, encoded):
    assert cobs_encode(raw) == encoded
    assert cobs_decode(encoded) == raw


def test_cobs_round_trip_never_contains_zero():
    generator = random.Random(2)
    for length in list(range(0, 40)) + [253, 254, 255, 256, 300, 600]:
        for zero_share in (0.0, 0.1, 0.9):
            raw = bytes(
                0 if generator.random() < zero_share else generator.randrange(1, 256)
                for _ in range(length)
            )
            encoded = cobs_encode(raw)
            assert 0 not in encoded
            assert cobs_decode(encoded) == raw


@pytest.mark.parametrize('broken', [b'\x00', b'\x05\x11\x22', b'\x03\x11\x00\x02\x33'])
def test_cobs_decode_rejects_broken_blocks(broken):
    with pytest.raises(ValueError):
        cobs_decode(broken)


def test_frame_layout():
    frame = encode_frame(0x80, 7, b'')
    assert frame.endswith(b'\x00') and frame.count(b'\x00') == 1
    raw = cobs_decode(frame[:-1])
    assert raw[:2] == bytes([0x80, 7])
    assert raw[2] | (raw[3] << 8) == binascii.crc_hqx(bytes([0x80, 7]), 0xFFFF)


def test_frame_round_trip_through_parser():
    parser = FrameParser()
    payload = bytes(range(0, 200))
    stream = encode_frame(0x03, 1, payload) + encode_frame(0x0F, 2, b'\x00\x00\x00')
    assert parser.feed(stream) == [Frame(0x03, 1, payload), Frame(0x0F, 2, b'\x00\x00\x00')]
    assert parser.errors == 0


def test_parser_accepts_any_split_of_the_stream():
    stream = b''.join(encode_frame(0x02, seq, bytes([seq]) * seq) for seq in range(20))
    for step in (1, 2, 3, 7, 64):
        parser = FrameParser()
        found = []
        for start in range(0, len(stream), step):
            end = start + step
            found.extend(parser.feed(stream[start:end]))
        assert [frame.seq for frame in found] == list(range(20))
        assert parser.errors == 0


def test_parser_counts_corrupted_frame_and_recovers():
    good = encode_frame(0x02, 1, b'abc')
    corrupted = bytearray(encode_frame(0x02, 2, b'abc'))
    corrupted[3] ^= 0x40
    parser = FrameParser()
    found = parser.feed(bytes(corrupted) + good)
    assert found == [Frame(0x02, 1, b'abc')]
    assert parser.errors == 1


def test_parser_resynchronises_from_the_middle_of_a_frame():
    stream = encode_frame(0x04, 9, b'\x01\x02\x03\x04') + encode_frame(0x05, 10, b'\x05')
    parser = FrameParser()
    found = parser.feed(stream[3:])
    assert found == [Frame(0x05, 10, b'\x05')]
    assert parser.errors == 1


def test_text_lines_between_frames_are_returned_as_text():
    parser = FrameParser()
    banner = b'robot_sensor_hub 3.0.0\r\n\x00'
    stream = b''.join([encode_frame(0x02, 1, b'x'), banner, encode_frame(0x02, 2, b'y')])
    assert parser.feed(stream) == [
        Frame(0x02, 1, b'x'),
        'robot_sensor_hub 3.0.0',
        Frame(0x02, 2, b'y'),
    ]
    assert parser.errors == 0


def test_too_short_frame_is_an_error():
    parser = FrameParser()
    assert parser.feed(cobs_encode(b'\x02\x01\x00') + b'\x00') == []
    assert parser.errors == 1


def test_endless_garbage_does_not_grow_the_buffer():
    parser = FrameParser()
    assert parser.feed(b'\xAA' * (MAX_CHUNK + 1)) == []
    assert parser.errors == 1
    assert parser.feed(encode_frame(0x02, 3, b'ok')) == [Frame(0x02, 3, b'ok')]


def test_payload_limit():
    encode_frame(0x07, 0, bytes(MAX_PAYLOAD))
    with pytest.raises(ValueError):
        encode_frame(0x07, 0, bytes(MAX_PAYLOAD + 1))
