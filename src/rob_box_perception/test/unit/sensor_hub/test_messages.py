"""Разбор сообщений платы и сборка команд."""

import struct

import pytest

from rob_box_perception.sensor_hub import messages as m
from rob_box_perception.sensor_hub.codec import Frame


def frame(msg_type, payload):
    return Frame(int(msg_type), 0, payload)


def test_info():
    payload = struct.pack('<BBBBBBH8sI', 1, 1, 3, 0, 0, 4, 0x6F, bytes(range(8)), 0x22F81F4B)
    info = m.parse(frame(m.Msg.INFO, payload))
    assert info.protocol == m.PROTOCOL_VERSION
    assert info.version_text == '3.0.0'
    assert info.reset_reason == m.ResetReason.WATCHDOG
    assert info.capabilities & m.CAP_SIMULATION and not info.capabilities & m.CAP_TOF
    assert info.uid == '0001020304050607'
    assert info.build_id == 0x22F81F4B


def test_status():
    flags = m.FLAG_SIMULATION | m.FLAG_DOCKED
    errors = m.ERR_FAN1_STALLED | m.ERR_RX_ERRORS
    payload = struct.pack('<IHHhHHHBB', 123456, flags, errors, 3125, 12, 3, 4, 0xFF, 10)
    status = m.parse(frame(m.Msg.STATUS, payload))
    assert status.uptime_ms == 123456
    assert status.simulation and not status.hub_present
    assert m.error_names(status.errors) == ['fan1_stalled', 'rx_errors']
    assert status.chip_temp_c == pytest.approx(31.25)
    assert status.loop_max_ms == pytest.approx(1.2)
    assert (status.tx_dropped, status.rx_errors, status.tof_mask, status.sim_speed) == (
        3,
        4,
        0xFF,
        10,
    )


def test_status_of_the_power_board():
    flags = m.FLAG_POWER_BOARD | m.FLAG_ESTOP | m.FLAG_POWER_OFF
    payload = struct.pack('<IHHhHHHBB', 1, flags, m.ERR_POWER_OFF, 3125, 0, 0, 0, 0, 0)
    status = m.parse(frame(m.Msg.STATUS, payload))
    assert status.estop is True and status.power_off_pending
    assert m.error_names(status.errors) == ['power_off']


def test_hazard():
    dry = m.parse(frame(m.Msg.HAZARD, struct.pack('<BHH', 0, 30123, 90)))
    assert dry == m.Hazard(water=(False, False), gas_raw=30123, gas_heated_s=90)
    wet = m.parse(frame(m.Msg.HAZARD, struct.pack('<BHH', 0b10, m.GAS_NONE, 0)))
    assert wet.water == (False, True) and wet.gas_raw is None
    payload = struct.pack('<IHHhHHHBB', 1, m.FLAG_WATER, m.ERR_GAS_SENSOR, 0, 0, 0, 0, 0, 0)
    status = m.parse(frame(m.Msg.STATUS, payload))
    assert status.water and m.error_names(status.errors) == ['gas_sensor']


def test_error_names_keep_bits_this_host_does_not_know():
    assert m.error_names(m.ERR_ADC_REFERENCE | m.ERR_TOF_SENSOR) == ['adc_reference', 'tof_sensor']
    assert m.error_names(m.ERR_TEMP_MUX | (1 << 15)) == ['temp_mux', 'bit15']
    assert m.error_names(0) == []


def test_status_without_chip_temperature():
    payload = struct.pack('<IHHhHHHBB', 1, 0, 0, m.TEMP_INVALID, 0, 0, 0, 0, 0)
    assert m.parse(frame(m.Msg.STATUS, payload)).chip_temp_c is None


def test_temps_only_present_channels_have_values():
    temps = [2500, -1050, m.TEMP_INVALID, 4000, 0, 0, 0, 0]
    humidity = [80, 200, m.HUMIDITY_INVALID, m.HUMIDITY_INVALID, 0, 0, 0, 0]
    payload = struct.pack('<B8h8B', 0b00001011, *temps, *humidity)
    parsed = m.parse(frame(m.Msg.TEMPS, payload))
    assert parsed.temps_c == (25.0, -10.5, None, 40.0, None, None, None, None)
    assert parsed.humidity_pct == (40.0, 100.0, None, None, None, None, None, None)


def test_fans():
    payload = struct.pack('<HBBHBB', 1500, 128, 0b001, 0, 255, 0b110)
    fans = m.parse(frame(m.Msg.FANS, payload)).fans
    assert fans[0] == m.Fan(rpm=1500, duty=128, automatic=True, stalled=False, failsafe=False)
    assert fans[1] == m.Fan(rpm=0, duty=255, automatic=False, stalled=True, failsafe=True)
    assert fans[0].duty_pct == pytest.approx(50.2, abs=0.05)


def test_power():
    payload = struct.pack('<HHHhBB', 12050, 42000, 38520, -1250, 62, 0b11101)
    power = m.parse(frame(m.Msg.POWER, payload))
    assert (power.v12_v, power.dock_v, power.battery_v) == (12.05, 42.0, 38.52)
    assert power.current_a == -1.25 and power.soc_pct == 62
    assert power.docked and not power.charging and power.v12_ok and power.valid


def test_power_without_sensors():
    payload = struct.pack('<HHHhBB', 0, 0, 0, 0, m.SOC_UNKNOWN, 0)
    power = m.parse(frame(m.Msg.POWER, payload))
    assert power.current_a is None and power.soc_pct is None and not power.valid


def test_load():
    load = m.parse(frame(m.Msg.LOAD, struct.pack('<iiB', -84000, -1234, 0b11)))
    assert load == m.Load(raw=-84000, grams=-123.4, present=True, tared=True)


def test_tof_grid():
    distances = tuple(range(100, 116))
    payload = struct.pack('<BBBB16H', 5, 4, 4, 1, *distances)
    tof = m.parse(frame(m.Msg.TOF, payload))
    assert (tof.sensor, tof.cols, tof.rows, tof.simulated) == (5, 4, 4, True)
    assert tof.distances_mm == distances


def test_tof_grid_of_a_real_sensor_keeps_the_codes():
    # Коды «данных нет» и «цели нет» до разбора облаков доходят как есть: смысл у них разный.
    distances = (m.TOF_NO_DATA, m.TOF_NO_TARGET) + tuple(range(100, 162))
    payload = struct.pack('<BBBB64H', 2, 8, 8, 0, *distances)
    tof = m.parse(frame(m.Msg.TOF, payload))
    assert (tof.sensor, tof.cols, tof.rows, tof.simulated) == (2, 8, 8, False)
    assert tof.distances_mm == distances


@pytest.mark.parametrize(
    'payload', [b'', b'\x00\x04\x04', struct.pack('<BBBB3H', 0, 4, 4, 0, 1, 2, 3), bytes(4)]
)
def test_tof_rejects_wrong_size(payload):
    with pytest.raises(m.ProtocolError):
        m.parse(frame(m.Msg.TOF, payload))


def test_log_and_ack():
    assert m.parse(frame(m.Msg.LOG, b'\x02fans back to automatic')) == m.Log(
        2, 'fans back to automatic'
    )
    ack = m.parse(frame(m.Msg.ACK, bytes([m.Cmd.SET_FAN, 9, m.AckStatus.BAD_VALUE])))
    assert (ack.command, ack.seq, ack.ok) == (m.Cmd.SET_FAN, 9, False)


@pytest.mark.parametrize(
    'msg_type',
    [m.Msg.INFO, m.Msg.STATUS, m.Msg.TEMPS, m.Msg.FANS, m.Msg.POWER, m.Msg.LOAD, m.Msg.ACK],
)
def test_wrong_length_is_a_protocol_error(msg_type):
    with pytest.raises(m.ProtocolError):
        m.parse(frame(msg_type, b'\x01\x02\x03\x04\x05'))


def test_unknown_type_is_a_protocol_error():
    with pytest.raises(m.ProtocolError):
        m.parse(frame(0x55, b''))


def test_every_command_has_the_high_bit():
    assert all(command >= 0x80 for command in m.Cmd)
    # Типы сообщений платы - управляющие коды ASCII, кроме тех, что встречаются в тексте.
    assert all(message < 0x20 and message not in (0x09, 0x0A, 0x0D) for message in m.Msg)


def test_command_payloads():
    assert m.cmd_get_info() == (m.Cmd.GET_INFO, b'')
    assert m.cmd_heartbeat() == (m.Cmd.HEARTBEAT, b'')
    assert m.cmd_set_fan(1, 128) == (m.Cmd.SET_FAN, bytes([1, 1, 128]))
    assert m.cmd_set_fan(m.ALL_FANS, None) == (m.Cmd.SET_FAN, bytes([0xFF, 0, 0]))
    assert m.cmd_set_fan(0, 999) == (m.Cmd.SET_FAN, bytes([0, 1, 255]))
    assert m.cmd_set_fan_curve(0, 30.0, 50.0, 64, 255, 0x0F) == (
        m.Cmd.SET_FAN_CURVE,
        struct.pack('<BhhBBB', 0, 3000, 5000, 64, 255, 0x0F),
    )
    assert m.cmd_set_period(m.Msg.TEMPS, 2000) == (m.Cmd.SET_PERIOD, bytes([3, 0xD0, 0x07]))
    assert m.cmd_tare() == (m.Cmd.TARE, b'')
    assert m.cmd_set_scale(-420000) == (m.Cmd.SET_SCALE, struct.pack('<i', -420000))
    assert m.cmd_set_tof(0x0F, 8, 15) == (m.Cmd.SET_TOF, bytes([0x0F, 8, 15]))
    assert m.cmd_set_sim(True, 10) == (m.Cmd.SET_SIM, bytes([1, 10]))
    assert m.cmd_set_led(1, 2, 3) == (m.Cmd.SET_LED, bytes([1, 1, 2, 3]))
    assert m.cmd_reboot(True) == (m.Cmd.REBOOT, bytes([1, 0x07, 0xB0]))
    assert m.cmd_power_off(76) == (m.Cmd.POWER_OFF, bytes([76, 0xF0, 0x0F]))
    assert m.cmd_cancel_power_off() == (m.Cmd.POWER_OFF, bytes([0, 0xF0, 0x0F]))


@pytest.mark.parametrize('seconds', [0, -1, 256])
def test_power_off_term_is_checked(seconds):
    with pytest.raises(ValueError):
        m.cmd_power_off(seconds)
