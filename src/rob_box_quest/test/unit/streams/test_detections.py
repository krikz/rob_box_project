"""Рамки детекций (#6037): события детектора → кадры person_detections без ROS."""

from __future__ import annotations

import json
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


def face(sec=1, **fields):
    return event(sec=sec, cls="face", event_type="face", w=0.1, h=0.1, **fields)


def portrait(sec=1, **fields):
    """Лицо, которое не шелохнётся (``portrait_watch``): тот же детектор лиц, тот же кадр, имя другое."""
    return event(sec=sec, cls="portrait", event_type="portrait", w=0.1, h=0.1, **fields)


def clear(absent, sec=1, nanosec=0):
    """``/vision/frame_clear`` детектора: ``absent`` — кого он не нашёл в кадре ``stamp``."""
    return SimpleNamespace(data=json.dumps({"absent": absent, "stamp": {"sec": sec, "nanosec": nanosec}}))


def classes(frame):
    return [detection["cls"] for detection in frame["detections"]]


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


def show(frames, clock, *events):
    """Показать кадр: события пришли, продолжения нет, срок отправки прошёл."""
    for message in events:
        frames.on_event(message)
    clock.now += det.MIN_PERIOD_S
    frames.tick()


def test_faces_and_people_come_from_two_detectors_and_are_shown_together() -> None:
    """#6955: у ``vision_hailo`` и ``vision_face`` свои кадры и свои ``stamp`` — экран у них один."""
    frames, sent, clock = make()
    show(frames, clock, event(sec=1, nanosec=100), face(sec=1, nanosec=700, name="Вася"))
    assert classes(sent[-1]) == ["face", "person"]
    assert [detection["id"] for detection in sent[-1]["detections"]] == [0, 1]
    show(frames, clock, event(sec=2, nanosec=100), event(sec=2, nanosec=100, cls="cup"))
    assert classes(sent[-1]) == ["face", "person", "cup"], "новый кадр людей не стирает лица"


def test_no_faces_in_the_frame_does_not_blink_the_person() -> None:
    """#6955: человек стоит спиной — ``vision_face`` на каждом кадре говорит «лиц нет», рамка человека горит."""
    frames, sent, clock = make()
    show(frames, clock, event(sec=1), face(sec=1))
    before = len(sent)
    frames.on_clear(clear("face", sec=2))
    assert classes(sent[-1]) == ["person"] and len(sent) == before + 1, "лицо гаснет сразу"
    for second in range(3, 9):
        frames.on_event(event(sec=second))
        frames.on_clear(clear("face", sec=second))
        clock.now += 0.25
        frames.tick()
        assert classes(sent[-1]) == ["person"]


def test_a_portrait_on_the_wall_does_not_blink_with_the_things() -> None:
    """#7610: чехол с лицом у двери. Портрет находит ``vision_face``, предметы — ``vision_hailo``, кадры у них свои: в одной корзине они
    вытесняли бы друг друга. «Лиц нет» детектор говорит на каждом таком кадре — портрет от этого не гаснет."""
    frames, sent, clock = make()
    show(frames, clock, event(sec=1, cls="chair"), portrait(sec=1, nanosec=500))
    for second in range(2, 8):
        frames.on_event(event(sec=second, cls="chair"))
        frames.on_event(portrait(sec=second, nanosec=500))
        show(frames, clock)
        frames.on_clear(clear("face", sec=second, nanosec=500))
        assert classes(sent[-1]) == ["portrait", "chair"]


def test_no_people_in_the_frame_leaves_things_and_faces() -> None:
    frames, sent, clock = make()
    show(frames, clock, event(sec=1), event(sec=1, cls="cup"), face(sec=1))
    before = len(sent)
    frames.on_clear(clear("person", sec=2))
    assert len(sent) == before + 1 and classes(sent[-1]) == ["face", "cup"], "человек ушёл — гаснет сразу, мимо 5 Гц"
    show(frames, clock, event(sec=2, cls="cup"))
    assert classes(sent[-1]) == ["face", "cup"], "предметы того же кадра не пропадают"


def test_clear_that_arrived_after_the_first_boxes_of_its_frame_keeps_them() -> None:
    """Темы разные, порядок не обещан: «людей нет» может прийти между предметами своего же кадра."""
    frames, sent, clock = make()
    frames.on_event(event(sec=1, cls="cup"))
    frames.on_clear(clear("person", sec=1))
    show(frames, clock, event(sec=1, cls="bottle"))
    assert classes(sent[-1]) == ["cup", "bottle"]


def test_late_clear_of_the_previous_frame_is_ignored() -> None:
    frames, sent, clock = make()
    show(frames, clock, event(sec=2))
    frames.on_clear(clear("person", sec=1))
    clock.now += det.MIN_PERIOD_S
    frames.tick()
    assert classes(sent[-1]) == ["person"]


def test_frame_finished_too_early_waits_for_its_turn() -> None:
    """Раньше кадр, собранный раньше 0,2 с после прошлого, терялся: лицо и человек вытесняли друг друга."""
    frames, sent, clock = make()
    show(frames, clock, event(sec=1))
    frames.on_event(event(sec=2, cls="cup"))
    frames.on_event(event(sec=3, cls="cup"))
    assert len(sent) == 1, "0,2 с ещё не прошло"
    clock.now += det.MIN_PERIOD_S
    frames.on_event(face(sec=3))
    assert len(sent) == 2 and classes(sent[-1]) == ["cup"]


def test_event_of_an_already_sent_frame_is_added_to_it() -> None:
    frames, sent, clock = make()
    show(frames, clock, event(sec=1))
    show(frames, clock, event(sec=1, cls="cup"))
    assert classes(sent[-1]) == ["person", "cup"]


def test_silent_detector_loses_only_its_own_boxes() -> None:
    frames, sent, clock = make()
    show(frames, clock, event(sec=1), face(sec=1))
    for second in range(2, 8):
        show(frames, clock, event(sec=second))
    assert classes(sent[-1]) == ["person"], "vision_face молчит дольше секунды — лица гаснут, люди остаются"


def test_face_marker_without_a_box_does_not_erase_the_faces_of_its_frame() -> None:
    """Маркер реплики (``face_look.remark_events``) идёт с кадром лиц, но без рамки."""
    frames, sent, clock = make()
    show(frames, clock, face(sec=1, name="Вася"), event(sec=1, cls="face", event_type="face", w=-1.0, h=-1.0))
    assert classes(sent[-1]) == ["face"]


def test_unreadable_clear_switches_everything_off() -> None:
    """Vision до #6955 полей ``absent`` и ``stamp`` не шлёт: гаснет всё, как раньше."""
    for body in ('{"event_type": "empty_frame"}', "не JSON", "[]", "null"):
        frames, sent, clock = make()
        show(frames, clock, event(sec=1), face(sec=1))
        frames.on_clear(SimpleNamespace(data=body))
        assert sent[-1]["detections"] == [], body


def test_no_more_than_max_detections_reach_the_headset() -> None:
    frames, sent, clock = make()
    show(frames, clock, *[event(sec=1) for _ in range(det.MAX_DETECTIONS + 5)], face(sec=1))
    assert len(sent[-1]["detections"]) == det.MAX_DETECTIONS
    assert classes(sent[-1])[0] == "face", "лица первыми: их срез не выбрасывает"
