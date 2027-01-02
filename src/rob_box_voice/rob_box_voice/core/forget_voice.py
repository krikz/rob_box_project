"""«Забудь меня»: профиль голоса стирает его владелец (ADR-0123 §11, #7152).

Тул ``memory_forget`` (``mcp_server``) просит темой :data:`FORGET_TOPIC` - JSON ``{request_id, speaker_id}``; ответ -
:data:`FORGOTTEN_TOPIC`, ``{request_id, speaker_id, ok}``: ``ok`` - профиль был и стёрт. Вместе со строкой уходят имя,
кличка, описание персонажа и эмбеддинги (``SpeakerDatabase.delete_speaker``), а за ними - счётчик встреч этого голоса.
Следующая фраза этого голоса - фраза незнакомца. Стереть не вышло - ответа нет: тул дождётся срока и скажет об этом.
"""

from __future__ import annotations

import asyncio
import json
import sqlite3
from typing import Any

from rob_box_voice.core import unnamed_voice

FORGET_TOPIC = "/voice/speaker/forget"
FORGOTTEN_TOPIC = "/voice/speaker/forgotten"


def attach(node: Any) -> None:
    """Подписать ``speaker_id_node`` на просьбу стереть профиль."""
    from std_msgs.msg import String

    answers = node.create_publisher(String, FORGOTTEN_TOPIC, 10)

    def on_request(message: Any) -> None:
        answer = forget(node, message.data)
        if answer is not None:
            reply = String()
            reply.data = json.dumps(answer)
            answers.publish(reply)

    node.create_subscription(String, FORGET_TOPIC, on_request, 10)


def forget(node: Any, request: str) -> "dict | None":
    """Стереть профиль по просьбе ``request``; ответ тулу или ``None`` - просьба битая."""
    try:
        asked = json.loads(request)
        request_id, speaker_id = str(asked["request_id"]), str(asked["speaker_id"]).strip()
    except (ValueError, KeyError, TypeError):
        node.get_logger().warning("⚠️ [forget] просьба забыть голос не разобрана")
        return None
    try:
        ok = bool(speaker_id) and node._db.delete_speaker(speaker_id)
    except sqlite3.Error as exc:
        node.get_logger().error(f"❌ [forget] профиль голоса id={speaker_id[:8]} не стёрт: {exc}")
        return None
    if ok:
        unnamed_voice.forget(node, speaker_id)  # рост галереи шёл в этот профиль - больше некуда
        _forget_visits(node, speaker_id)
    node.get_logger().info(f"🧽 [forget] профиль голоса id={speaker_id[:8]}: {'стёрт' if ok else 'такого нет'}")
    return {"request_id": request_id, "speaker_id": speaker_id, "ok": ok}


def _forget_visits(node: Any, speaker_id: str) -> None:
    """Когда и сколько раз робот говорил с этим голосом (``harness_voice.db``, ведёт диалог): профиля нет - счётчик
    ничей. Не вышло - голос уже стёрт, а в счётчике имени нет."""
    from rob_box_harness.memory import SQLiteVoiceMemory, speaker_scope

    async def clear() -> None:
        store = SQLiteVoiceMemory(db_path=str(node.get_parameter("memory_db_path").value or "/data/harness_voice.db"))
        try:
            await store.init()
            await store.clear_facts(speaker_scope(speaker_id))
        finally:
            await store.teardown()

    try:
        asyncio.run(clear())
    except Exception as exc:  # noqa: BLE001 - узел не роняем
        node.get_logger().warning(f"⚠️ [forget] счётчик встреч id={speaker_id[:8]} не стёрт: {exc}")


__all__ = ["FORGET_TOPIC", "FORGOTTEN_TOPIC", "attach", "forget"]
