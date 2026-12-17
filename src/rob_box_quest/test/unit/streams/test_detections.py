"""Рамки детекций (#6037): события детектора → кадры person_detections без ROS."""

from __future__ import annotations

from types import SimpleNamespace

import msgpack

from rob_box_quest.streams import detections as det


def event(sec=1, nanosec=0, cls="person", event_type="object", w=0.2, h=0.4, conf=0.87, distance=2.4, name="", pid=""):
    return SimpleNamespace(
        stamp=SimpleNamespace(sec=sec, nanosec=nanosec),
        event_type=event_type,
        class_name=cls,
        confidence=conf,
        bbox_cx=0.5,
        bbox_cy=0.6,
        bbox_w=w,
        bbox_h=h,
        distance_m=distance,
        display_name=name,
        embedding_id=pid,
    )


class Clock:
    def __init__(self) -> None:
        self.now = 100.0

    def __call__(self) -> float:
        return self.now


def make():
    sent = []
    clock = Clock()
    frames = det.DetectionFrames(lambda payload: sent.append(msgpack.unpackb(payload, raw=False)), clock=clock, wall_ms=lambda: 7)
    return frames, sent, clock


def test_frame_goes_out_when_the_next_stamp_arrives() -> None:
    frames, sent, clock = make()
    frames.on_event(event(sec=1, cls="person"))
    frames.on_event(event(sec=1, cls="cup", distance=float("nan")))
    assert sent == []
    clock.now += 0.3
    frames.on_event(event(sec=2))
    assert len(sent) == 1
    frame = sent[0]
    assert frame["ts_ms"] == 7
    assert [d["cls"] for d in frame["detections"]] == ["person", "cup"]
    assert frame["detections"][0] == {"id": 0, "cls": "person", "x": 0.5, "y": 0.6, "z": 2.4, "w": 0.2, "h": 0.4, "conf": 0.87}
    assert frame["detections"][1]["z"] == -1.0


def test_last_frame_goes_out_by_timer_and_silence_clears_once() -> None:
    frames, sent, clock = make()
    frames.on_event(event(sec=1))
    clock.now += det.FRAME_LINGER_S
    frames.tick()
    assert len(sent) == 1 and len(sent[0]["detections"]) == 1
    clock.now += det.SILENCE_S
    frames.tick()
    frames.tick()
    assert len(sent) == 2 and sent[1]["detections"] == []


def test_rate_is_limited_to_five_hertz() -> None:
    frames, sent, clock = make()
    for second in range(1, 12):
        frames.on_event(event(sec=second))
        clock.now += 0.05
    assert 1 <= len(sent) <= 3


def test_stub_scene_and_boxless_events_are_not_drawn_faces_keep_their_name() -> None:
    assert det.detection_of(event(event_type="stub"), 0) is None
    assert det.detection_of(event(event_type="scene"), 0) is None
    assert det.detection_of(event(w=-1.0), 0) is None
    face = det.detection_of(event(event_type="face", cls="", name="Вася"), 3)
    assert face["cls"] == "face" and face["name"] == "Вася" and face["id"] == 3


def test_empty_frames_are_not_sent_while_nothing_is_shown() -> None:
    frames, sent, clock = make()
    frames.on_event(event(sec=1, event_type="stub"))
    clock.now += 0.3
    frames.on_event(event(sec=2, event_type="stub"))
    clock.now += det.SILENCE_S
    frames.tick()
    assert sent == []


def test_subscription_names_the_topic_for_the_gateway_whitelist() -> None:
    import inspect

    assert '"/vision/hailo/events"' in inspect.getsource(det.subscribe_vision_events)


def test_frame_clear_switches_boxes_off_at_once() -> None:
    frames, sent, clock = make()
    frames.on_event(event(sec=1))
    clock.now += det.FRAME_LINGER_S
    frames.tick()
    assert len(sent[-1]["detections"]) == 1
    clock.now += 0.05
    frames.on_clear()
    assert sent[-1]["detections"] == []
    frames.on_clear()
    assert len(sent) == 2, "повтор «никого» без рамок на экране — без кадра"


def test_frame_clear_demand_follows_the_boxes_stream() -> None:
    asked = []
    demand = det.detections_demand(lambda name: asked.append(name) or name == "person_detections")
    assert demand(det.FRAME_CLEAR_DEMAND) is True
    assert demand("nav_path") is False
    assert asked == ["person_detections", "nav_path"]


def test_recognized_face_carries_the_person_id_for_the_card() -> None:
    """#5767: у узнанного лица в кадре — id человека в базе лиц; у остального и у пустого id поля нет."""
    face = det.detection_of(event(event_type="face", cls="", name="Вася", pid="a659ddab"), 0)
    assert face["pid"] == "a659ddab" and face["name"] == "Вася"
    assert "pid" not in det.detection_of(event(event_type="face", cls=""), 0)
    assert "pid" not in det.detection_of(event(cls="person", pid="a659ddab"), 0), "id человека — только у лица"
    long_id = "f" * 100
    assert det.detection_of(event(event_type="face", cls="", pid=long_id), 0)["pid"] == "f" * det.PERSON_ID_MAX
