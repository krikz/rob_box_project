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
from ..keyboard_layouts import MOVE_ARROWS, MOVE_VELOCITIES, MOVEMENT_KEYBOARD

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
    # На одно нажатие Telegram принимает один ответ: кнопки карточки /avatar и вопроса о маршруте отвечают
    # сами, с текстом.
    if data.startswith("floor:"):
        await _handle_floor(query, context, data)
        return
    if data == "avatar:refresh":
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

    AV-10 (ADR-0028 §4.4): телеграм больше не публикует ``cmd_vel``
    напрямую. Перед каждой командой движения бот просит у
    ``avatar_supervisor`` floor ``teleop``. Если супервизор
    отказывает (например, Quest уже держит ``teleop_floor``) —
    кнопки гасятся и оператор видит «удерживается другим
    оператором» (UX из ADR-0028 §6 Q3).

    Дополнительно (UX ADR-0028 §6 Q3): если ``/avatar/state``
    сообщает, что ``teleop_floor != "telegram"``, кнопки блокируются
    сразу, без попытки acquire.
    """
    node = _node(context)
    linear, angular = MOVE_VELOCITIES.get(direction, (0.0, 0.0))

    # Пределы — параметры узла (telegram_bot.yaml). Запасных чисел здесь нет намеренно: за ними пять месяцев
    # не было видно, что узел своих пределов не объявляет.
    twist = Twist()
    twist.linear.x = _limited(linear, node.max_linear_speed)
    twist.angular.z = _limited(angular, node.max_angular_speed)

    # AV-10 — UI gate: если по данным супервизора floor сейчас не у
    # нас, даже не пытаемся acquire (экономим service-call и даём
    # мгновенный UX-фидбек).
    current_state = node.supervisor.state
    teleop_floor = current_state.teleop_floor
    if teleop_floor is not None and teleop_floor != "telegram":
        await _safe_edit(
            query,
            f"🚫 Управление удерживает {teleop_floor}. "
            "Дождитесь, пока оператор в очках отпустит руль, "
            "или используйте текстовые команды.",
            MOVEMENT_KEYBOARD,
        )
        return

    # AV-10 — acquire teleop_floor через супервизор.
    result = node.publish_move_with_floor(twist)
    if not result.granted:
        held = result.held_by or "другим оператором"
        await _safe_edit(
            query,
            f"🚫 Управление удерживает {held}. "
            "Дождитесь, пока оператор в очках отпустит руль, "
            "или используйте текстовые команды.",
            MOVEMENT_KEYBOARD,
        )
        return

    if direction == "stop":
        await _safe_edit(query, "⏹ Остановлен", MOVEMENT_KEYBOARD)
    else:
        # Schedule stop after move_duration (только если floor всё ещё
        # у нас — иначе _publish_stop тоже пройдёт через супервизор).
        asyncio.get_event_loop().call_later(
            node.move_duration,
            lambda: _publish_stop(node),
        )
        # В ответе — скорость, которая ушла роботу, а не та, что просила кнопка.
        await _safe_edit(
            query,
            f"{MOVE_ARROWS.get(direction, '🔄')} {direction} (lin={twist.linear.x}, ang={twist.angular.z})",
            MOVEMENT_KEYBOARD,
        )


def _publish_stop(node) -> None:
    """Publish zero velocity (called after move_duration timeout).

    AV-10: через ``publish_move_with_floor`` — если floor уже не у
    нас, останавливаться не нужно (другой клиент рулит).

    AV-24: результат проверяем — если floor у другого клиента,
    логируем (этот случай уже отфильтрован UI-gate'ом выше, но
    race между gate'ом и таймером возможен).
    """
    twist = Twist()
    result = node.publish_move_with_floor(twist)
    if not result.granted:
        # Это нормальный race: пока таймер ждал, Quest забрал floor.
        # Ничего не делаем — другой клиент уже рулит.
        logger.info(
            "_publish_stop: floor удерживает %s (race с другим клиентом), " "stop не публикуем",
            result.held_by or "unknown",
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


# ─── AV-24: floor-кнопки из /avatar ────────────────────────────────────────


async def _handle_floor(query, context, data: str) -> None:
    """Обработать нажатие ``floor:take:teleop|voice`` / ``floor:release:*``.

    callback_data формат: ``floor:{take|release}:{teleop|voice}``.

    На отказ показываем «кто держит» (held_by из ``AcquireResult``).
    На успех — обновляем карточку с новым состоянием.
    """
    from ..avatar_card import build_floor_keyboard, format_avatar_card
    from ..supervisor_client import Floor

    node = _node(context)
    bot_data = context.application.bot_data if hasattr(context, "application") else context.bot_data
    store = bot_data.get("avatar_card_store")

    _, _, action = data.partition(":")
    op, _, floor_name = action.partition(":")
    if op not in ("take", "release") or floor_name not in ("teleop", "voice"):
        logger.warning("Unknown floor op: %s", data)
        await query.answer()
        return

    floor = Floor.TELEOP if floor_name == "teleop" else Floor.VOICE

    denied = None  # ответ супервизора, если он не дал floor
    if op == "take":
        result = node.supervisor.acquire_floor(floor)
        denied = None if result.granted else result
    else:
        node.supervisor.release_floor(floor)

    state = node.supervisor.state
    text = format_avatar_card(state, now_s=store.now() if store else 0.0)
    keyboard_rows = build_floor_keyboard(state.teleop_floor, state.voice_floor, client_id=node.supervisor.client_id)[
        "rows"
    ]
    markup_rows = [[_button(btn["text"], btn["callback_data"]) for btn in row] for row in keyboard_rows]
    from telegram import InlineKeyboardMarkup

    reply_markup = InlineKeyboardMarkup(markup_rows)

    if denied is not None:
        held = denied.held_by or "другим оператором"
        # Сначала отвечаем на callback (иначе крутилка в Telegram).
        await query.answer(f"🚫 Руль/голос удерживает {held}", show_alert=False)
        # Показываем «отказ» в самой карточке: пишем объяснение вверху.
        denied_text = f"🚫 Не удалось взять {floor_name}: удерживает {held}.\n\n" + text
        await _safe_edit(query, denied_text, reply_markup)
        return

    if op == "release":
        await query.answer(f"✅ {floor_name} отдан", show_alert=False)
    else:
        await query.answer(f"✅ {floor_name} взят", show_alert=False)

    await _safe_edit(query, text, reply_markup)

    if store is not None:
        store.register(query.message.chat_id, query.message.message_id, text, state)


async def _handle_avatar_refresh(query, context) -> None:
    """«Обновить» — форсированно перерисовать карточку из текущего state.

    Полезно, когда ``AvatarCardStore`` подавил edit из-за throttling'а или
    одинакового текста.
    """
    from ..avatar_card import build_floor_keyboard, format_avatar_card
    from telegram import InlineKeyboardMarkup

    node = _node(context)
    bot_data = context.application.bot_data if hasattr(context, "application") else context.bot_data
    store = bot_data.get("avatar_card_store")

    state = node.supervisor.state
    text = format_avatar_card(state, now_s=store.now() if store else 0.0)
    keyboard_rows = build_floor_keyboard(state.teleop_floor, state.voice_floor, client_id=node.supervisor.client_id)[
        "rows"
    ]
    markup_rows = [[_button(btn["text"], btn["callback_data"]) for btn in row] for row in keyboard_rows]
    await query.answer("🔄 Обновлено")
    await _safe_edit(query, text, InlineKeyboardMarkup(markup_rows))

    if store is not None:
        store.register(query.message.chat_id, query.message.message_id, text, state)


def _button(text: str, callback_data: str):
    """Ленивая обёртка — python-telegram-bot импортируется в handler'е."""
    from telegram import InlineKeyboardButton

    return InlineKeyboardButton(text=text, callback_data=callback_data)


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
