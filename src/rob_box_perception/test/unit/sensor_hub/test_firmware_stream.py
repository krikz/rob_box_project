"""Разбор потока, снятого с настоящей прошивки платы датчиков.

``firmware_stream_3_0_0.json`` - байты, которые выдала собранная прошивка robot_sensor_hub 3.0.0
в эмуляторе RP2040, и то, как их разобрал эталонный пакет ``host/rsh`` из репозитория прошивки.
Копия протокола в этом пакете обязана разобрать те же байты в те же сообщения.
"""

import dataclasses
import json
from pathlib import Path

from rob_box_perception.sensor_hub import messages as m
from rob_box_perception.sensor_hub.codec import FrameParser

CAPTURE = json.loads(
    (Path(__file__).parent / 'firmware_stream_3_0_0.json').read_text(encoding='utf-8')
)


def _plain(value):
    """Привести кортежи к спискам: так значения выглядят после JSON."""
    if isinstance(value, (list, tuple)):
        return [_plain(item) for item in value]
    if isinstance(value, dict):
        return {key: _plain(item) for key, item in value.items()}
    return value


def _decode(stream: bytes):
    parser = FrameParser()
    found = []
    for item in parser.feed(stream):
        if isinstance(item, str):
            found.append({'kind': 'text', 'text': item})
            continue
        message = m.parse(item)
        found.append(
            {
                'kind': type(message).__name__,
                'seq': item.seq,
                'fields': _plain(dataclasses.asdict(message)),
            }
        )
    return found, parser.errors


def test_real_firmware_stream_is_decoded_like_the_reference():
    found, errors = _decode(bytes.fromhex(CAPTURE['stream_hex']))
    assert errors == 0
    assert found == CAPTURE['messages']


def test_capture_covers_every_message_type():
    kinds = {message['kind'] for message in CAPTURE['messages']}
    assert kinds == {
        'text',
        'Ack',
        'Fans',
        'Info',
        'Load',
        'Log',
        'Power',
        'Status',
        'Temps',
        'Tof',
    }


def test_stream_survives_byte_by_byte_feeding():
    stream = bytes.fromhex(CAPTURE['stream_hex'])
    parser = FrameParser()
    count = 0
    for index in range(len(stream)):
        count += len(parser.feed(bytes([stream[index]])))
    assert count == len(CAPTURE['messages'])
    assert parser.errors == 0


def test_info_in_capture_matches_protocol_version():
    info = next(message for message in CAPTURE['messages'] if message['kind'] == 'Info')
    assert info['fields']['protocol'] == m.PROTOCOL_VERSION
    assert info['fields']['version'] == [3, 0, 0]
