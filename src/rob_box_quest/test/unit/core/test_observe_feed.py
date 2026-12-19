"""Панель «НАБЛЮДЕНИЕ»: итог «понаблюдай» и мозаика → события observe_result / observe_mosaic / observe_snapshot (#6158)."""

from __future__ import annotations

import base64
import json
from types import SimpleNamespace

from rob_box_quest.core import observe_feed as of

RESULT = {
    "request_id": "r-1",
    "ok": True,
    "reason": "",
    "question": "Курит ли человек?",
    "answer": "yes",
    "at_s": 22.04,
    "evidence": "Виден дым у лица человека.",
    "frames": 17,
    "batches": 2,
    "kinds": ["crop"],
    "decisive_batch": 1,
    "id": "20261217T211300Z_scene",
    "mosaic": "/data/observations/20261217T211300Z_scene/mosaic_1.jpg",
    "video": "/data/observations/20261217T211300Z_scene/video.mp4",
    "dir": "/data/observations/20261217T211300Z_scene",
    "best_jpeg": "/data/observations/20261217T211300Z_scene/best.jpg",
}
JPEG = b"\xff\xd8\xff\xe0" + b"\x00" * 64 + b"\xff\xd9"


def _string(payload) -> SimpleNamespace:
    return SimpleNamespace(data=payload if isinstance(payload, str) else json.dumps(payload, ensure_ascii=False))


def _mosaic(observation_id: str, data: bytes = JPEG) -> SimpleNamespace:
    return SimpleNamespace(header=SimpleNamespace(frame_id=observation_id), format="jpeg", data=data)


def test_result_keeps_only_whitelisted_fields_no_robot_paths() -> None:
    event, note = of.parse_observe_result(json.dumps(RESULT), now=100.0)
    assert note is None
    assert event == {
        "type": "observe_result",
        "id": "20261217T211300Z_scene",
        "ok": True,
        "reason": "",
        "question": "Курит ли человек?",
        "answer": "yes",
        "at_s": 22.0,
        "evidence": "Виден дым у лица человека.",
        "frames": 17,
        "batches": 2,
        "video": True,
        "ts_ms": 100_000,
    }
    assert "/data/" not in json.dumps(event, ensure_ascii=False)


def test_refusal_without_archive_and_garbage() -> None:
    event, note = of.parse_observe_result(json.dumps({"request_id": "r-2", "ok": False, "reason": "busy"}), now=1.0)
    assert note is None
    assert event["ok"] is False and event["reason"] == "busy" and event["id"] is None and event["answer"] is None
    assert event["video"] is False and event["frames"] == 0
    # Код причины и id — только похожие на код и имя папки; текст — с обрезкой.
    strange = {**RESULT, "reason": "Traceback: /etc", "id": "../../etc", "question": "q" * 500, "at_s": float("nan")}
    event, _ = of.parse_observe_result(json.dumps(strange), now=1.0)
    assert event["reason"] == "" and event["id"] is None and event["at_s"] is None
    assert len(event["question"]) == of.QUESTION_MAX and event["question"].endswith("…")
    assert of.parse_observe_result("не json", now=1.0) == (None, "итог не JSON-объект")
    event, note = of.parse_observe_result(json.dumps({**RESULT, "answer": "maybe"}), now=1.0)
    assert event is None and "answer" in note


def test_mosaic_event_base64_and_limits() -> None:
    event, note = of.observe_mosaic_event(_mosaic("20261217T211300Z_scene"), now=2.0)
    assert note is None
    assert event["type"] == "observe_mosaic" and event["id"] == "20261217T211300Z_scene"
    assert base64.b64decode(event["jpeg_b64"]) == JPEG
    assert of.observe_mosaic_event(_mosaic(""), now=2.0)[0] is None
    assert of.observe_mosaic_event(_mosaic("20261217T211300Z_scene", b"PNG"), now=2.0)[0] is None
    big = JPEG + b"\x00" * of.MOSAIC_MAX_BYTES
    event, note = of.observe_mosaic_event(_mosaic("20261217T211300Z_scene", big), now=2.0)
    assert event is None and "КБ" in note


class _Box:
    def __init__(self) -> None:
        self.sent: list[dict] = []
        self.warnings: list[str] = []
        self.sessions: list[str] = []
        self.clock = 50.0
        self.relay = of.ObserveRelay(
            self.sent.append, lambda: self.sessions, self.warnings.append, now=lambda: self.clock
        )


def test_result_and_mosaic_go_to_clients_and_late_joiner_gets_snapshot() -> None:
    box = _Box()
    box.relay.on_timer()
    assert box.sent == []  # наблюдений не было — снимка нет
    box.relay.on_result(_string(RESULT))
    box.relay.on_mosaic(_mosaic("20261217T211300Z_scene"))
    assert [event["type"] for event in box.sent] == ["observe_result", "observe_mosaic"]
    box.sessions = ["a"]
    box.relay.on_timer()
    snapshot = box.sent[-1]
    assert snapshot["type"] == "observe_snapshot"
    assert [result["id"] for result in snapshot["results"]] == ["20261217T211300Z_scene"]
    assert snapshot["mosaic"] == {"id": "20261217T211300Z_scene", "jpeg_b64": box.sent[1]["jpeg_b64"]}
    count = len(box.sent)
    box.relay.on_timer()  # тот же набор сеансов — снимок второй раз не уходит
    assert len(box.sent) == count


def test_keeps_last_five_results_and_notes_once() -> None:
    box = _Box()
    for n in range(7):
        box.relay.on_result(_string({**RESULT, "id": f"20261217T2113{n:02d}Z_scene"}))
    box.relay.on_result(_string("мусор"))
    box.relay.on_result(_string("мусор"))
    assert len(box.relay.snapshot()["results"]) == of.KEEP_RESULTS
    assert box.relay.snapshot()["results"][0]["id"] == "20261217T211302Z_scene"
    assert box.warnings == ["👁 [#6158] НАБЛЮДЕНИЕ: итог не JSON-объект"]


def test_broadcast_failure_does_not_raise() -> None:
    def fail(_event: dict) -> None:
        raise RuntimeError("сервер не поднят")

    warnings: list[str] = []
    relay = of.ObserveRelay(fail, lambda: [], warnings.append, now=lambda: 1.0)
    relay.on_result(_string(RESULT))
    assert warnings and "не разослан" in warnings[0]
