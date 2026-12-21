"""Unit-тесты topic registry + payload-кодеков rob_box_quest.

Источник истины: docs/architecture/meta-quest-api.md §4 (BINARY_FRAME topic_id map).
"""

import struct

import msgpack
import pytest

from rob_box_quest.protocol.topics import (
    TOPIC_IDS,
    encode_lidar_2d,
    encode_person_detections,
    encode_robot_status,
    encode_voice_state,
)


class TestTopicRegistry:
    """Топики строго по meta-quest-api.md §4."""

    def test_camera_rear_topic_id(self):
        assert TOPIC_IDS["camera_rear"] == 0x1001

    def test_lidar_2d_topic_id(self):
        assert TOPIC_IDS["lidar_2d"] == 0x1101

    def test_robot_status_topic_id(self):
        assert TOPIC_IDS["robot_status"] == 0x1201

    def test_voice_state_topic_id(self):
        assert TOPIC_IDS["voice_state"] == 0x1202

    def test_person_detections_topic_id(self):
        assert TOPIC_IDS["person_detections"] == 0x1301


class TestLidar2DPayload:
    """lidar_2d: header (8 × float32) + ranges + intensities, все little-endian."""

    def test_payload_size(self):
        n = 360
        payload = encode_lidar_2d(
            angle_min=-3.14159,
            angle_max=3.14159,
            angle_increment=0.01745,
            range_min=0.05,
            range_max=30.0,
            time_increment=0.0,
            scan_time=0.1,
            ranges=[1.0] * n,
            intensities=[0.5] * n,
        )
        # 8 floats header (32 bytes) + n*2 floats (4*2=8 байт на точку)
        assert len(payload) == 8 * 4 + n * 4 * 2

    def test_roundtrip_header(self):
        """Парсинг первых 32 байт: header поля в правильном порядке."""
        payload = encode_lidar_2d(
            angle_min=-1.0,
            angle_max=1.0,
            angle_increment=0.01,
            range_min=0.1,
            range_max=10.0,
            time_increment=0.0,
            scan_time=0.05,
            ranges=[1.5, 2.5],
            intensities=[0.8, 0.9],
        )
        header = struct.unpack_from("<ffffffff", payload, 0)
        assert header == pytest.approx((-1.0, 1.0, 0.01, 0.1, 10.0, 0.0, 0.05, 2), rel=1e-5)


class TestRobotStatusPayload:
    """robot_status: msgpack-dict с фиксированным набором ключей."""

    def test_required_keys(self):
        payload = encode_robot_status(
            battery_pct=85,
            wifi_rssi=-60,
            mode="teleop_active",
            vel_linear=0.5,
            vel_angular=0.1,
            ts_ms=1234567890,
        )
        decoded = msgpack.unpackb(payload, raw=False)
        assert decoded["battery_pct"] == 85
        assert decoded["wifi_rssi"] == -60
        assert decoded["mode"] == "teleop_active"
        assert decoded["vel_linear"] == 0.5
        assert decoded["vel_angular"] == 0.1
        assert decoded["ts_ms"] == 1234567890

    def test_robot_age_is_unknown_unless_given(self):
        """``robot_age_ms`` — аддитивное поле (#5768): без значения в payload стоит -1, «робота ещё не слышали»."""
        payload = encode_robot_status(
            battery_pct=85, wifi_rssi=0, mode="idle", vel_linear=0.0, vel_angular=0.0, ts_ms=1
        )
        assert msgpack.unpackb(payload, raw=False)["robot_age_ms"] == -1

    def test_robot_age_goes_out_as_whole_milliseconds(self):
        payload = encode_robot_status(
            battery_pct=85, wifi_rssi=0, mode="idle", vel_linear=0.0, vel_angular=0.0, ts_ms=1, robot_age_ms=2400
        )
        decoded = msgpack.unpackb(payload, raw=False)
        assert decoded["robot_age_ms"] == 2400
        assert isinstance(decoded["robot_age_ms"], int)

    def test_supervisor_service_is_unknown_unless_given(self):
        """``supervisor_service`` — аддитивное поле (#5817): без значения — «unknown», узел ещё не проверял."""
        payload = encode_robot_status(
            battery_pct=85, wifi_rssi=0, mode="idle", vel_linear=0.0, vel_angular=0.0, ts_ms=1
        )
        assert msgpack.unpackb(payload, raw=False)["supervisor_service"] == "unknown"

    def test_supervisor_service_goes_out_as_given(self):
        for state in ("ok", "missing", "unknown"):
            payload = encode_robot_status(
                battery_pct=85,
                wifi_rssi=0,
                mode="idle",
                vel_linear=0.0,
                vel_angular=0.0,
                ts_ms=1,
                supervisor_service=state,
            )
            assert msgpack.unpackb(payload, raw=False)["supervisor_service"] == state

    def test_type_mismatch_count_is_zero_unless_given(self):
        """``type_mismatch_count`` — аддитивное поле (#6302): без значения — 0, расхождений версий сообщений нет."""
        payload = encode_robot_status(
            battery_pct=85, wifi_rssi=0, mode="idle", vel_linear=0.0, vel_angular=0.0, ts_ms=1
        )
        assert msgpack.unpackb(payload, raw=False)["type_mismatch_count"] == 0

    @pytest.mark.parametrize(("given", "sent"), [(0, 0), (1, 1), (7, 7), (-3, 0)])
    def test_type_mismatch_count_goes_out_as_a_whole_number_not_below_zero(self, given, sent):
        payload = encode_robot_status(
            battery_pct=85,
            wifi_rssi=0,
            mode="idle",
            vel_linear=0.0,
            vel_angular=0.0,
            ts_ms=1,
            type_mismatch_count=given,
        )
        decoded = msgpack.unpackb(payload, raw=False)
        assert decoded["type_mismatch_count"] == sent
        assert isinstance(decoded["type_mismatch_count"], int)

    def test_dock_service_is_unknown_unless_given(self):
        """``dock_service`` — аддитивное поле (#6302): без значения — «неизвестно», плитка «СТАНЦИЯ» не гасит кнопки."""
        payload = encode_robot_status(
            battery_pct=85, wifi_rssi=0, mode="idle", vel_linear=0.0, vel_angular=0.0, ts_ms=1
        )
        assert msgpack.unpackb(payload, raw=False)["dock_service"] == "unknown"

    def test_dock_service_goes_out_as_given(self):
        for state in ("ok", "missing", "unknown"):
            payload = encode_robot_status(
                battery_pct=85,
                wifi_rssi=0,
                mode="idle",
                vel_linear=0.0,
                vel_angular=0.0,
                ts_ms=1,
                dock_service=state,
            )
            assert msgpack.unpackb(payload, raw=False)["dock_service"] == state


class TestPersonDetectionsPayload:
    """person_detections: msgpack, контракт задаём в Phase 1 для Phase 2."""

    def test_payload_has_detections_key(self):
        payload = encode_person_detections(
            ts_ms=1234567890,
            detections=[
                {"id": 1, "cls": "person", "x": 0.5, "y": 0.0, "z": 1.7, "conf": 0.95},
            ],
        )
        decoded = msgpack.unpackb(payload, raw=False)
        assert "detections" in decoded
        assert isinstance(decoded["detections"], list)
        assert len(decoded["detections"]) == 1
        assert decoded["detections"][0]["cls"] == "person"


class TestVoiceStatePayload:
    """voice_state (0x1202): msgpack-dict по meta-quest-api.md §4.

    Контракт: ``{state, ts_ms, detail?}`` где ``state`` —
    одна из ``idle/listening/thinking/speaking``.
    """

    def test_required_keys_no_detail(self):
        payload = encode_voice_state(state="listening", ts_ms=1234567890)
        decoded = msgpack.unpackb(payload, raw=False)
        assert decoded["state"] == "listening"
        assert decoded["ts_ms"] == 1234567890
        # detail не кладём, если None/пусто — обратная совместимость с клиентом.
        assert "detail" not in decoded

    def test_detail_omitted_when_empty_string(self):
        payload = encode_voice_state(state="idle", ts_ms=1, detail="")
        decoded = msgpack.unpackb(payload, raw=False)
        assert "detail" not in decoded

    def test_detail_included_when_provided(self):
        payload = encode_voice_state(
            state="idle", ts_ms=1, detail="silenced"
        )
        decoded = msgpack.unpackb(payload, raw=False)
        assert decoded["state"] == "idle"
        assert decoded["detail"] == "silenced"
        assert decoded["ts_ms"] == 1

    @pytest.mark.parametrize(
        "state",
        ["idle", "listening", "thinking", "speaking"],
    )
    def test_all_bridge_states_serialize(self, state: str):
        payload = encode_voice_state(state=state, ts_ms=42)
        decoded = msgpack.unpackb(payload, raw=False)
        assert decoded["state"] == state
        assert decoded["ts_ms"] == 42

    def test_ts_ms_int_required(self):
        """ts_ms — int (не float, не str). Клиент делает на нём дедуп."""
        payload = encode_voice_state(state="idle", ts_ms=1234567890)
        decoded = msgpack.unpackb(payload, raw=False)
        assert isinstance(decoded["ts_ms"], int)

    def test_topic_id_is_0x1202(self):
        """``voice_state`` зарегистрирован под 0x1202 — guard от регрессии."""
        assert TOPIC_IDS["voice_state"] == 0x1202
