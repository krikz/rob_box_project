"""#4243: договор «чат Telegram ↔ хост диалога» о ссылке на сообщение, конце хода и кнопке «стоп».

Образы бота и голоса собираются из разных пакетов, общего модуля у них нет: значения записаны дважды —
``rob_box_telegram/chat_refs.py`` и ``rob_box_voice/core/chat_reply.py``. Разойдутся — бот перестанет узнавать
ссылки и конец хода молча, без единой ошибки. Тест грузит оба файла как есть, без пакетов и без ROS.
"""

from __future__ import annotations

import importlib.util
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]


def _load(name: str, relative: str):
    spec = importlib.util.spec_from_file_location(name, REPO / relative)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


BOT = _load("chat_refs_contract", "src/rob_box_telegram/rob_box_telegram/chat_refs.py")
HOST = _load("chat_reply_contract", "src/rob_box_voice/rob_box_voice/core/chat_reply.py")


def test_both_sides_use_the_same_values():
    for name in ("REF_PREFIX", "TURN_END_KIND", "STOPPED_KIND", "STOP_TOPIC"):
        assert getattr(BOT, name) == getattr(HOST, name), name


def test_host_recognises_the_ref_the_bot_makes():
    ref = BOT.message_ref(495039871, 700)
    assert HOST.is_ref(ref)
    assert BOT.ref_of(ref) == ref
    # id реплики, который хост кладёт вне хода, бот ссылкой не считает.
    assert not HOST.is_ref("0b5c1f3e9a7d4c2b8e6f0a1d3c5b7e9f")
    assert BOT.ref_of("0b5c1f3e9a7d4c2b8e6f0a1d3c5b7e9f") == ""


def test_host_puts_the_ref_into_outputs_only_inside_a_turn():
    assert HOST.output_id("uuid-1") == "uuid-1"
    token = HOST.REPLY_REF.set(BOT.message_ref(42, 7))
    try:
        assert HOST.output_id("uuid-1") == "tg:42:7"
    finally:
        HOST.REPLY_REF.reset(token)
    # Ход без ссылки (кнопка меню, старый бот): вывод идёт с прежним id.
    token = HOST.REPLY_REF.set("")
    try:
        assert HOST.output_id("uuid-2") == "uuid-2"
    finally:
        HOST.REPLY_REF.reset(token)


def test_new_kinds_do_not_collide_with_the_kinds_the_core_sends():
    # Ядро шлёт "", "progress" и "photo" (rob_box_dialog.chats); новые виды с ними не совпадают.
    assert {HOST.TURN_END_KIND, HOST.STOPPED_KIND}.isdisjoint({"", "progress", "photo"})
    assert HOST.STOP_TOPIC.startswith("/dialog/")
