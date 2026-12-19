"""Слоты аудио-канала шлема: зависшие и вытесненные (server/audio_slots.py)."""

from rob_box_quest.server.audio_slots import prune_audio_slots


def test_stale_slots_are_removed_and_fresh_ones_kept() -> None:
    helmet = object()
    slots = {"old": (helmet, 0.0), "fresh": (helmet, 50.0)}
    assert prune_audio_slots(slots, now=70.0, stale_s=60.0) == ["old"]
    assert list(slots) == ["fresh"]


def test_slots_of_the_superseding_ws_are_removed_other_helmets_kept() -> None:
    helmet = object()
    other_helmet = object()
    slots = {"a": (helmet, 10.0), "b": (other_helmet, 11.0), "c": (helmet, 12.0)}
    assert prune_audio_slots(slots, now=13.0, stale_s=60.0, superseded_by=helmet) == ["a", "c"]
    assert list(slots) == ["b"]


def test_without_superseding_ws_fresh_slots_of_one_ws_stay() -> None:
    helmet = object()
    slots = {"p1": (helmet, 1.0), "p2": (helmet, 2.0)}
    assert prune_audio_slots(slots, now=3.0, stale_s=60.0) == []
    assert list(slots) == ["p1", "p2"]
