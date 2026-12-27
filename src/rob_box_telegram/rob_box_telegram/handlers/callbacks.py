#!/usr/bin/env python3
"""
handlers/callbacks.py — Inline keyboard callback handlers (movement, quick actions, volume).

After Phase 6 v2 / W7 the Telegram node is a thin transport: every
callback intent that needs to invoke a tool (status / pose / waypoints /
stop / volume) is forwarded as plain text to ``/voice/stt/utterance`` so
the unified dialogue pipeline can run it. It carries the chat id, like the
slash command of the same name: without it the reply is spoken in the room
instead of being written to the chat. The stop button sends words the
dialogue recognises without the model (#7002), and so do the buttons under
a route question (:mod:`..route_ask`). Movement and camera callback
actions stay here because they talk directly to ROS topics.
"""

import asyncio
import logging

from geometry_msgs.msg import Twist
from telegram import Update
from telegram.ext import ContextTypes

from .. import route_ask
from ..auth import is_authorized
from ..chat_refs import STOP_MOTION_WORDS
from ..chat_sender import STOP_CALLBACK
from ..keyboard_layouts import AVATAR_KEYBOARD, MOVE_ARROWS, MOVE_VELOCITIES, MOVEMENT_KEYBOARD
from ..wheel import look_at_wheel

logger = logging.getLogger(__name__)


def _node(context: ContextTypes.DEFAULT_TYPE):
    """Shortcut to get TelegramNode from bot_data."""
    return context.bot_data["node"]


async def callback_handler(update: Update, context: ContextTypes.DEFAULT_TYPE) -> None:
    """Route inline keyboard callbacks to appropriate handlers."""
    query = update.callback_query
    chat_id = query.message.chat_id
    if not is_authorized(chat_id):
        await query.answer()
        await query.edit_message_text("⛔ Access denied.")
        return

    data = query.data
    # На одно нажатие Telegram принимает один ответ: кнопки /avatar и вопроса о маршруте отвечают сами, с текстом.
    if data == "avatar:refresh" or data.startswith("floor:"):
        await _handle_avatar_refresh(query, context)
        return
    if data in route_ask.CALLBACKS:
        await route_ask.on_button(query, _node(context))
        return

    await query.answer()
    if data == STOP_CALLBACK:
        # #4243: «стоп» под индикатором хода (группа или отвергнутый черновик). Индикатор снимает отправщик,
        # ход останавливает хост диалога; фразу «остановил» присылает он же.
        _node(context).request_chat_stop(chat_id)
    elif data.startswith("move:"):
        await _handle_move(query, context, data.split(":", 1)[1])
    elif data.startswith("quick:"):
        await _handle_quick(query, context, data.split(":", 1)[1])
    elif data.startswith("vol:"):
        await _handle_volume(query, context, data.split(":", 1)[1])
    else:
        logger.warning("Unknown callback_data: %s", data)


def _limited(speed: float, limit: float) -> float:
    """Скорость в пределах ±``limit``. Отрицательный предел — ноль: иначе он сдвинул бы с места и «стоп»."""
    limit = max(0.0, limit)
    return min(limit, max(-limit, speed))


async def _handle_move(query, context, direction: str) -> None:
    """Publish velocity command for movement button press.

    Руль занят (:mod:`..wheel`) — робот на кнопку не поедет, и бот говорит, кто рулит, а не «поехал».
    """
    node = _node(context)
    if direction == "stop":
        node.cmd_vel_pub.publish(Twist())  # ноль уходит сразу: ответа замков «стоп» не ждёт
    wheel = await look_at_wheel(node)
    if wheel.who:
        await _safe_edit(query, f"🚫 Сейчас {wheel.who}. Кнопки заработают, когда руль отпустят.", MOVEMENT_KEYBOARD)
        return
    if direction == "stop":
        await _safe_edit(query, "⏹ Остановлен", MOVEMENT_KEYBOARD)
        return

    linear, angular = MOVE_VELOCITIES.get(direction, (0.0, 0.0))
    # Пределы — параметры узла (telegram_bot.yaml). Запасных чисел здесь нет намеренно: за ними пять месяцев
    # не было видно, что узел своих пределов не объявляет.
    twist = Twist()
    twist.linear.x = _limited(linear, node.max_linear_speed)
    twist.angular.z = _limited(angular, node.max_angular_speed)
    node.cmd_vel_pub.publish(twist)
    # Одно нажатие — один рывок: через move_duration сам шлём ноль.
    asyncio.get_event_loop().call_later(node.move_duration, lambda: node.cmd_vel_pub.publish(Twist()))
    # В ответе — скорость, которая ушла роботу, а не та, что просила кнопка.
    await _safe_edit(
        query,
        f"{MOVE_ARROWS.get(direction, '🔄')} {direction} (lin={twist.linear.x}, ang={twist.angular.z})",
        MOVEMENT_KEYBOARD,
    )


async def _handle_quick(query, context, action: str) -> None:
    """Handle quick action buttons (photo, status, etc.).

    Photo / map actions read straight from the cached frames (no tool
    bridge). Status / pose / waypoints forward the slash command to the
    unified dialogue pipeline, stop_nav forwards stop words (#7002).
    """
    node = _node(context)
    import io

    if action == "photo":
        jpeg_data = await node.fetch_camera_frame(node.camera_topic)
        if jpeg_data:
            await query.message.reply_photo(photo=io.BytesIO(jpeg_data), caption="📸 Фронтальная камера")
        else:
            await query.message.reply_text("⚠️ Нет кадров с камеры")

    elif action == "photo_up":
        jpeg_data = await node.fetch_camera_frame(node.camera_up_topic)
        if jpeg_data:
            await query.message.reply_photo(photo=io.BytesIO(jpeg_data), caption="📸 Потолочная камера")
        else:
            await query.message.reply_text("⚠️ Нет кадров с потолочной камеры")

    elif action == "photo_depth":
        from .commands import _depth_compressed_to_jpeg

        raw = await node.fetch_camera_frame(node.camera_depth_topic)
        if raw:
            try:
                jpeg = _depth_compressed_to_jpeg(raw)
                await query.message.reply_photo(photo=io.BytesIO(jpeg), caption="🔵 Глубина")
            except Exception as e:
                await query.message.reply_text(f"⚠️ Ошибка: {e}")
        else:
            await query.message.reply_text("⚠️ Нет кадров глубины")

    elif action == "photo_map":
        from .commands import _occupancy_grid_to_png

        grid = getattr(node, "latest_map_grid", None)
        if grid:
            try:
                png = _occupancy_grid_to_png(grid)
                res = grid.info.resolution
                size_m = f"{grid.info.width * res:.1f}×{grid.info.height * res:.1f}"
                await query.message.reply_photo(
                    photo=io.BytesIO(png),
                    caption=f"🗺 Карта ({grid.info.width}×{grid.info.height} пикс, {size_m}м)",
                )
            except Exception as e:
                await query.message.reply_text(f"⚠️ Ошибка рендеринга: {e}")
        else:
            await query.message.reply_text("⚠️ Карта ещё не построена")

    elif action == "status":
        node.forward_to_stt("/status", chat_id=query.message.chat_id)
        await query.message.reply_text("📤 Запрос статуса отправлен...")

    elif action == "pose":
        node.forward_to_stt("/pose", chat_id=query.message.chat_id)
        await query.message.reply_text("📤 Запрос позиции отправлен...")

    elif action == "waypoints":
        node.forward_to_stt("/waypoints", chat_id=query.message.chat_id)
        await query.message.reply_text("📤 Запрос списка вейпоинтов отправлен...")

    elif action == "control":
        await query.message.reply_text("🎮 Пульт управления:", reply_markup=MOVEMENT_KEYBOARD)

    elif action == "stop_nav":
        node.forward_to_stt(STOP_MOTION_WORDS, chat_id=query.message.chat_id)
        await query.message.reply_text("⏹ Команда остановки отправлена...")


async def _handle_volume(query, context, direction: str) -> None:
    """Handle volume up/down buttons — forward the intent to the dialogue pipeline."""
    node = _node(context)
    node.forward_to_stt(f"/volume {direction}", chat_id=query.message.chat_id)
    # На сколько изменить громкость, решает диалог (шаг тула — в дБ), поэтому числа в ответе нет.
    await query.message.reply_text("🔊 Запрошено: громче" if direction == "up" else "🔉 Запрошено: тише")


async def _handle_avatar_refresh(query, context) -> None:
    """«Обновить» под ответом ``/avatar``. Кнопок «Взять руль» у бота больше нет, а в старых чатах они остались:
    нажатие превращает прежнюю карточку в нынешнюю."""
    wheel = await look_at_wheel(_node(context))
    await query.answer("Обновлено")
    await _safe_edit(query, wheel.text(), AVATAR_KEYBOARD)


async def _safe_edit(query, text: str, reply_markup) -> None:
    """edit_message_text, игнорирующий ``message is not modified``."""
    try:
        await query.edit_message_text(text=text, reply_markup=reply_markup)
    except Exception as exc:  # noqa: BLE001
        name = type(exc).__name__
        msg = str(exc).lower()
        if name == "BadRequest" and "not modified" in msg:
            return
        logger.warning("Button edit failed: %r", exc)
