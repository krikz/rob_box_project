"""Диалог с платой датчиков: что хост отправляет, что запоминает и что считает потерянным."""

import json
from pathlib import Path

from rob_box_perception.sensor_hub import messages as m
from rob_box_perception.sensor_hub.session import HubSession
from rob_box_perception.sensor_hub.snapshot import build_snapshot

from .fake_hub import command_types, commands_in, FakeHub

CAPTURE = json.loads(
    (Path(__file__).parent / 'firmware_stream_3_0_0.json').read_text(encoding='utf-8')
)


def test_host_introduces_itself_then_keeps_heartbeat():
    session = HubSession()
    assert command_types(session.output(0.0)) == [m.Cmd.GET_INFO]
    assert session.output(0.5) == b''
    assert command_types(session.output(1.0)) == [m.Cmd.HEARTBEAT]
    # Плата всё ещё не представилась: через две секунды спрашиваем снова.
    assert command_types(session.output(2.0)) == [m.Cmd.GET_INFO]

    session.feed(FakeHub().info(), 2.1)
    assert command_types(session.output(3.0)) == [m.Cmd.HEARTBEAT]
    assert command_types(session.output(4.0)) == [m.Cmd.HEARTBEAT]


def test_outgoing_frames_are_numbered_in_a_row():
    session = HubSession()
    sent = session.output(0.0) + session.output(1.0) + session.output(2.0) + session.output(3.0)
    assert [frame.seq for frame in commands_in(sent)] == [0, 1, 2, 3]


def test_messages_are_stored_by_kind():
    hub = FakeHub()
    session = HubSession()
    stream = b''.join(
        [
            hub.info(),
            hub.temps([25.5, None, None, None, None, None, None, 40.0]),
            hub.fans(),
            hub.power(),
            hub.load(),
            hub.tof(3, [900] * 16),
            hub.status(),
        ]
    )
    received = session.feed(stream, 10.0)
    assert [type(message).__name__ for message in received] == [
        'Info',
        'Temps',
        'Fans',
        'Power',
        'Load',
        'Tof',
        'Status',
    ]
    assert session.compatible is True
    assert session.temps.temps_c[0] == 25.5 and session.temps.temps_c[1] is None
    assert session.power.battery_v == 38.5
    assert session.tof[3].distances_mm[0] == 900
    assert (session.frames, session.lost, session.crc_errors) == (7, 0, 0)
    assert session.last_frame_time == 10.0


def test_lost_frames_are_counted_by_sequence_gap():
    hub = FakeHub()
    session = HubSession()
    session.feed(hub.status(uptime_ms=1000), 1.0)
    hub.skip(3)
    session.feed(hub.status(uptime_ms=2000), 2.0)
    assert (session.frames, session.lost) == (2, 3)


def test_board_restart_is_not_counted_as_loss_and_info_is_asked_again():
    hub = FakeHub()
    session = HubSession()
    session.output(0.0)
    session.feed(hub.info() + hub.status(uptime_ms=600000), 1.0)
    for _ in range(150):
        hub.frame(m.Msg.FANS, b'')  # номера кадров ушли далеко вперёд
    session.feed(hub.status(uptime_ms=601000), 2.0)
    lost_before = session.lost

    restarted = FakeHub()  # после перезапуска счёт кадров и время работы с нуля
    session.feed(restarted.status(uptime_ms=1000), 3.0)
    assert session.restarts == 1
    assert session.lost == lost_before, 'перезапуск платы посчитан как потеря кадров'
    assert session.info is None
    assert m.Cmd.GET_INFO in command_types(session.output(3.1))


def test_garbage_is_counted_and_does_not_stop_the_stream():
    hub = FakeHub()
    session = HubSession()
    good = hub.status()
    corrupted = bytearray(hub.status())
    corrupted[4] ^= 0x10
    received = session.feed(b'\x07\x08\x09\x00' + bytes(corrupted) + good, 1.0)
    assert len(received) == 1
    assert session.crc_errors == 2
    assert session.frames == 1


def test_frame_with_valid_checksum_but_wrong_length_is_counted():
    hub = FakeHub()
    session = HubSession()
    assert session.feed(hub.frame(m.Msg.POWER, b'\x01\x02'), 1.0) == []
    assert (session.frames, session.undecodable) == (1, 1)


def test_simulation_is_requested_until_the_board_confirms():
    hub = FakeHub()
    session = HubSession()
    session.desired_simulation = True
    session.simulation_speed = 10
    session.output(0.0)
    session.feed(hub.info() + hub.status(flags=0), 0.1)

    sent = commands_in(session.output(0.2))
    assert [frame.type for frame in sent] == [m.Cmd.SET_SIM]
    assert sent[0].payload == bytes([1, 10])
    assert m.Cmd.SET_SIM not in command_types(session.output(1.0)), 'просьба повторяется раз в 2 с'
    assert m.Cmd.SET_SIM in command_types(session.output(2.3))

    session.feed(hub.status(flags=m.FLAG_SIMULATION), 2.4)
    assert m.Cmd.SET_SIM not in command_types(session.output(5.0))

    session.desired_simulation = False
    sent = commands_in(session.output(6.0))
    assert [frame.payload for frame in sent if frame.type == m.Cmd.SET_SIM] == [bytes([0, 10])]


def test_simulation_is_left_alone_by_default():
    hub = FakeHub()
    session = HubSession()
    session.output(0.0)
    session.feed(hub.info() + hub.status(flags=m.FLAG_SIMULATION), 0.1)
    assert m.Cmd.SET_SIM not in command_types(session.output(3.0))


FOUR_SENSORS = (0x0F, 8, 5)


def _tof_requests(session, now):
    """Данные команд SET_TOF среди того, что пора отправить."""
    return [
        frame.payload for frame in commands_in(session.output(now)) if frame.type == m.Cmd.SET_TOF
    ]


def test_rangefinders_are_requested_until_the_board_confirms():
    hub = FakeHub()
    session = HubSession()
    session.desired_tof = FOUR_SENSORS
    assert _tof_requests(session, 0.0) == [], 'плата ещё не сказала, что включено'

    session.feed(hub.info() + hub.status(tof_mask=0), 0.1)
    assert _tof_requests(session, 0.2) == [bytes([0x0F, 8, 5])]
    assert _tof_requests(session, 1.0) == [], 'просьба повторяется раз в 2 с'
    assert _tof_requests(session, 2.3) == [bytes([0x0F, 8, 5])]

    session.feed(hub.status(uptime_ms=8000, tof_mask=0x0F), 2.4)
    assert _tof_requests(session, 60.0) == []

    session.feed(hub.status(uptime_ms=9000, tof_mask=0x03), 60.1)
    assert _tof_requests(session, 62.2) == [bytes([0x0F, 8, 5])], 'маску на плате сменили'


def test_rangefinder_grid_is_requested_even_when_the_mask_already_matches():
    # Плата осталась включённой с прошлого запуска моста: в Status есть маска, а сетки и частоты нет.
    hub = FakeHub()
    session = HubSession()
    session.desired_tof = FOUR_SENSORS
    session.feed(hub.info() + hub.status(tof_mask=0x0F), 0.1)
    assert _tof_requests(session, 0.2) == [bytes([0x0F, 8, 5])]
    assert _tof_requests(session, 10.0) == []

    # Перезапустилась - сетка на ней снова неизвестна, что бы ни говорила маска.
    session.feed(FakeHub().status(uptime_ms=1000, tof_mask=0x0F), 10.1)
    assert _tof_requests(session, 10.2) == [bytes([0x0F, 8, 5])]


def test_board_that_cannot_run_rangefinders_is_not_asked_again_until_it_restarts():
    hub = FakeHub()
    session = HubSession()
    session.desired_tof = FOUR_SENSORS
    session.feed(hub.info() + hub.status(uptime_ms=5000), 0.1)
    assert len(_tof_requests(session, 0.2)) == 1
    session.feed(hub.ack(m.Cmd.SET_TOF, 1, m.AckStatus.BAD_VALUE), 0.3)
    session.feed(hub.status(uptime_ms=6000), 1.0)
    assert _tof_requests(session, 30.0) == []

    # Плату перепрошили, она перезапустилась: теперь дальномеры у неё могут быть.
    session.feed(FakeHub().status(uptime_ms=1000), 31.0)
    assert _tof_requests(session, 31.1) == [bytes([0x0F, 8, 5])]


def test_unavailable_rangefinders_are_requested_until_they_answer():
    # Мультиплексор дальномеров не ответил как раз к запуску моста, а маска осталась с прошлого запуска.
    hub = FakeHub()
    session = HubSession()
    session.desired_tof = FOUR_SENSORS
    session.feed(hub.info() + hub.status(uptime_ms=5000, tof_mask=0x0F), 0.1)
    for number, now in enumerate((0.2, 2.2, 4.2)):
        assert len(_tof_requests(session, now)) == 1
        session.feed(hub.ack(m.Cmd.SET_TOF, number, m.AckStatus.UNAVAILABLE), now + 0.1)
    assert len(session.rejected) == 1, 'один и тот же отказ - одна строка журнала'

    assert len(_tof_requests(session, 6.2)) == 1
    session.feed(hub.ack(m.Cmd.SET_TOF, 3, m.AckStatus.OK), 6.3)
    assert _tof_requests(session, 30.0) == []
    session.feed(hub.ack(m.Cmd.SET_TOF, 4, m.AckStatus.UNAVAILABLE), 30.1)
    assert len(session.rejected) == 2, 'новая беда - новая строка'


def test_other_rejections_do_not_stop_the_rangefinder_request():
    hub = FakeHub()
    session = HubSession()
    session.desired_tof = FOUR_SENSORS
    session.feed(hub.info() + hub.ack(m.Cmd.TARE, 1, m.AckStatus.UNAVAILABLE), 0.1)
    session.feed(hub.status(), 0.2)
    assert len(_tof_requests(session, 0.3)) == 1


def test_rangefinders_are_left_alone_by_default():
    hub = FakeHub()
    session = HubSession()
    session.feed(hub.info() + hub.status(tof_mask=0x05), 0.1)
    assert _tof_requests(session, 3.0) == []


def test_queued_commands_are_sent_once():
    session = HubSession()
    session.request(m.cmd_tare())
    session.request(m.cmd_set_fan(m.ALL_FANS, None))
    first = command_types(session.output(0.0))
    assert first[-2:] == [m.Cmd.TARE, m.Cmd.SET_FAN]
    assert m.Cmd.TARE not in command_types(session.output(1.0))


def test_logs_texts_and_rejections_wait_for_the_bridge():
    hub = FakeHub()
    session = HubSession()
    stream = b''.join(
        [
            b'robot_sensor_hub 3.0.0, protocol 1.\r\n\x00',
            hub.log(2, 'host silent: fans back to automatic'),
            hub.ack(m.Cmd.SET_TOF, 7, m.AckStatus.UNAVAILABLE),
            hub.ack(m.Cmd.GET_INFO, 0, m.AckStatus.OK),
        ]
    )
    session.feed(stream, 1.0)
    assert session.pending_texts == ['robot_sensor_hub 3.0.0, protocol 1.']
    assert [log.text for log in session.pending_logs] == ['host silent: fans back to automatic']
    assert [(ack.command, ack.status) for ack in session.rejected] == [
        (m.Cmd.SET_TOF, m.AckStatus.UNAVAILABLE)
    ]


def test_snapshot_from_full_state():
    hub = FakeHub()
    session = HubSession()
    stream = b''.join(
        [
            hub.info(),
            hub.temps([25.5, None, None, None, None, None, None, 40.0]),
            hub.fans(rpm=(1200, 0), duty=(128, 64)),
            hub.power(
                battery_v=38.5, dock_v=42.0, current_a=2.0, soc=60, docked=True, charging=True
            ),
            hub.load(grams=123.4),
            hub.hazard(water=(False, True), gas=29500),
            hub.tof(3, [900, 0, 850] + [1200] * 13),
            hub.status(uptime_ms=5000, flags=m.FLAG_SIMULATION, errors=m.ERR_FAN1_STALLED),
        ]
    )
    session.feed(stream, 10.0)
    snapshot = build_snapshot(session, seq=4, wall_time=1765590000.5, now=10.5)
    assert snapshot == {
        'seq': 4,
        'ts': 1765590000.5,
        'source': 'robot_sensor_hub',
        'fw': '3.0.0',
        'protocol': 1,
        'uptime_s': 5.0,
        'simulated': True,
        'hub_present': False,
        'estop': None,
        'errors': ['fan1_stalled'],
        'chip_temp_c': 31.2,
        'temps_c': [25.5, None, None, None, None, None, None, 40.0],
        'humidity_pct': [40.0, None, None, None, None, None, None, 40.0],
        'fans': [
            {'rpm': 1200, 'duty_pct': 50.2, 'auto': True, 'stalled': False, 'failsafe': False},
            {'rpm': 0, 'duty_pct': 25.1, 'auto': True, 'stalled': False, 'failsafe': False},
        ],
        'water': [False, True],
        'gas_raw': 29500,
        'load_present': True,
        'load_g': 123.4,
        'tof_nearest_mm': [None, None, None, 850, None, None, None, None],
        'power_valid': True,
        'battery_v': 38.5,
        'battery_pct': 60,
        'dock_v': 42.0,
        'current_a': 2.0,
        'v12': 12.05,
        'docked': True,
        'charging': True,
    }
    json.dumps(snapshot)


def test_emergency_stop_is_known_only_while_the_power_board_is_seen():
    hub = FakeHub()
    session = HubSession()
    seen = []
    for flags in (0, m.FLAG_ESTOP, m.FLAG_POWER_BOARD, m.FLAG_POWER_BOARD | m.FLAG_ESTOP):
        session.feed(hub.status(flags=flags), 1.0)
        seen.append(build_snapshot(session, seq=1, wall_time=0.0, now=1.0)['estop'])
    assert seen == [None, None, False, True]


def test_nearest_distance_skips_zones_without_one():
    hub = FakeHub()
    session = HubSession()
    zones = [m.TOF_NO_TARGET, m.TOF_NO_DATA, 850] + [1200] * 13
    session.feed(hub.tof(0, zones) + hub.tof(1, [m.TOF_NO_TARGET] * 16), 1.0)
    snapshot = build_snapshot(session, seq=1, wall_time=0.0, now=1.0)
    assert snapshot['tof_nearest_mm'][:2] == [850, None]


def test_snapshot_does_not_invent_values():
    hub = FakeHub()
    session = HubSession()
    session.feed(hub.power(valid=False) + hub.load(present=False) + hub.status(), 1.0)
    snapshot = build_snapshot(session, seq=1, wall_time=0.0, now=1.0)
    assert snapshot['fw'] is None and snapshot['protocol'] is None
    assert snapshot['temps_c'] is None and snapshot['fans'] is None
    assert snapshot['power_valid'] is False
    assert snapshot['battery_v'] is None and snapshot['battery_pct'] is None
    assert snapshot['docked'] is None and snapshot['charging'] is None
    assert snapshot['load_present'] is False and snapshot['load_g'] is None
    assert snapshot['tof_nearest_mm'] == [None] * 8
    assert snapshot['simulated'] is False


def test_stale_rangefinder_frames_leave_the_snapshot():
    hub = FakeHub()
    session = HubSession()
    session.feed(hub.tof(0, [500] * 16) + hub.status(), 1.0)
    assert build_snapshot(session, 1, 0.0, now=2.5)['tof_nearest_mm'][0] == 500
    assert build_snapshot(session, 2, 0.0, now=3.5)['tof_nearest_mm'][0] is None


def test_real_firmware_stream_gives_sane_snapshots():
    session = HubSession()
    received = session.feed(bytes.fromhex(CAPTURE['stream_hex']), 1.0)
    assert len(received) == sum(1 for message in CAPTURE['messages'] if message['kind'] != 'text')
    assert (session.lost, session.crc_errors, session.undecodable) == (0, 0, 0)
    snapshot = build_snapshot(session, 1, 0.0, now=1.0)
    assert snapshot['fw'] == '3.0.0' and snapshot['simulated'] is True
    assert all(20.0 < value < 60.0 for value in snapshot['temps_c'])
    assert 30.0 < snapshot['battery_v'] < 42.5 and 0 <= snapshot['battery_pct'] <= 100
    assert snapshot['fans'][1]['auto'] is False
    assert [value is not None for value in snapshot['tof_nearest_mm']] == [
        True,
        False,
        True,
        False,
        False,
        False,
        False,
        False,
    ]
    assert session.pending_texts and 'robot_sensor_hub' in session.pending_texts[0]
