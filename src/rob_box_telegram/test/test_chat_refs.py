"""#4243: ссылка на сообщение чата — что бот кладёт в ``Utterance.utterance_id`` и читает из ``DialogOutput``."""

from __future__ import annotations

from rob_box_telegram import chat_refs


def test_ref_roundtrip():
    ref = chat_refs.message_ref(495039871, 700)
    assert ref == "tg:495039871:700"
    assert chat_refs.parse_ref(ref) == (495039871, 700)
    assert chat_refs.parse_ref(chat_refs.message_ref(-100123, 5)) == (-100123, 5)


def test_anything_else_is_not_a_ref():
    for value in (
        "",
        None,
        700,
        "3f2a9c0e5b7d4a1f",
        "tg:",
        "tg:42",
        "tg:42:",
        "tg:x:7",
        "tg:42:0",
        "tg:42:-3",
        "telegram:42",
    ):
        assert chat_refs.parse_ref(value) is None, value
        assert chat_refs.ref_of(value) == ""


def test_ref_of_keeps_only_message_refs():
    assert chat_refs.ref_of("tg:42:7") == "tg:42:7"
    assert chat_refs.ref_of("0b5c1f3e9a7d4c2b8e6f0a1d3c5b7e9f") == ""
