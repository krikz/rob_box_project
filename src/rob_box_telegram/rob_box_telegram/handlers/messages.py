#!/usr/bin/env python3
"""
handlers/messages.py — Handlers for text messages and voice messages.

After Phase 6 v2 / W7 this module is a *thin transport*: every text and
voice message is forwarded to ``/voice/stt/utterance`` so the unified
AgentCore/harness pipeline (in ``dialog_node``) can decide what to
do with it. There is no LLM call here.

Features:
- reaction on message receive: 👀 — the robot takes it, 👨‍💻 — a coordinator session does (``session_talk``)
- Message debouncing: split messages are merged before forwarding
"""

import asyncio
import logging

from telegram import Update
from telegram.error import TimedOut, NetworkError
from telegram.ext import ContextTypes

from rob_box_dialog.address import is_coordinator_call

from .. import big_files
from ..auth import authorized, is_authorized
from ..inbox import (
    SAVE_ATTACHMENTS_FOR,
    attachment_error,
    download_file,
    log_incoming,
    quote_of,
    save_attachment,
    stash_attachment,
    stash_secret,
)
from ..radio import get_radio_mode
from ..session_talk import SessionTalk
from ..voice_processor import transcribe_voice

logger = logging.getLogger(__name__)

# Delay (seconds) to wait for additional message parts before processing
_DEBOUNCE_DELAY = 2.0


def _node(context: ContextTypes.DEFAULT_TYPE):
    """Shortcut to get TelegramNode from bot_data."""
    return context.bot_data["node"]


def _talk(context: ContextTypes.DEFAULT_TYPE) -> SessionTalk:
    """С кем владелец говорит: с сессиями координатора или с роботом. Один на бота: текст, голосовые, вложения и правки."""
    return context.bot_data.setdefault("session_talk", SessionTalk())


def _not_for_dialog(session: bool, text: str) -> bool:
    """Сообщение ждёт сессию координатора, а имени «Клод» в нём нет (ответ на её сообщение, поручение на её доску,
    продолжение разговора с ней): диалог ответил бы сам. «Клод …» уходит диалогу как раньше — его он узнаёт и пропускает
    (``rob_box_dialog.address``)."""
    return session and not is_coordinator_call(text)


#: Чем бот отмечает сообщение: кто его возьмёт — робот или сессия координатора. Робот промолчит, и по знаку видно почему.
ROBOT_REACTION, SESSION_REACTION = "👀", "👨‍💻"


async def _react(update: Update, session: bool = False) -> None:
    """Reaction to the message: who takes it (best-effort, ignore failures)."""
    try:
        await update.message.set_reaction(SESSION_REACTION if session else ROBOT_REACTION)
    except Exception as e:
        logger.debug("set_reaction not available or failed: %s", type(e).__name__)


# ─── Каждое обновление: номер входящего сообщения и «стоп» на черновике (#4243) ─


def stopped_chat_id(update) -> int:
    """Чат, в котором человек нажал «стоп» на черновике ответа, или 0.

    Обновление ``stopped_message_generation`` (Bot API 10.3) библиотека ещё не знает: оно приходит сырым словарём в
    ``api_kwargs``. В нём чат и номер черновика; черновик у бота один на чат, поэтому хватает чата.
    """
    stopped = (getattr(update, "api_kwargs", None) or {}).get("stopped_message_generation")
    chat_id = (stopped.get("chat") or {}).get("id") if isinstance(stopped, dict) else None
    return chat_id if isinstance(chat_id, int) and not isinstance(chat_id, bool) else 0


async def every_update_handler(update: Update, context: ContextTypes.DEFAULT_TYPE) -> None:
    """Стоит в группе -1: видит каждое обновление до остальных обработчиков и ничего у них не отнимает.

    * Запоминает номер входящего сообщения чата: по нему отправщик решает, нужна ли ответу цитата (ответ сразу под
      вопросом понятен и так; цитата нужна, когда человек успел написать что-то ещё).
    * Ловит нажатие «стоп» на черновике и просит ноду остановить ход. Чужому чату — молча ничего.
    """
    node = _node(context)
    message = getattr(update, "message", None)
    chat = getattr(update, "effective_chat", None)
    if message is not None and chat is not None:
        node.incoming.note(chat.id, message.message_id)
    chat_id = stopped_chat_id(update)
    if chat_id and is_authorized(chat_id):
        node.request_chat_stop(chat_id)


# ─── Правка уже отправленного сообщения → строка [tg-in] с edited=true (#5603) ──


async def edited_message_handler(update: Update, context: ContextTypes.DEFAULT_TYPE) -> None:
    """Человек поправил уже отправленное сообщение: новый текст (или подпись) идёт в канал координатора строкой
    ``[tg-in]`` с ``edited=true``.

    Роботу правка не передаётся и команду не исполняет: первый вариант он уже получил, второй раз та же реплика
    повторила бы действие. Чужому чату — молча ничего: отказ в ответ на правку был бы вторым отказом на одно сообщение.
    """
    message = getattr(update, "edited_message", None)
    chat = getattr(update, "effective_chat", None)
    if message is None or chat is None or not is_authorized(chat.id):
        return
    body = (getattr(message, "text", None) or getattr(message, "caption", None) or "").strip()
    if not body:
        return
    file = stash_secret(body, message.message_id, chat.id)
    log_incoming(_node(context), chat.id, body, reply_to=quote_of(message), file=file, edited=True,
                 session=_talk(context).takes(chat.id, body, message))


# ─── Photos / videos / documents → строка [tg-in] с файлом для координатора ─────


@authorized
async def attachment_message_handler(update: Update, context: ContextTypes.DEFAULT_TYPE) -> None:
    """Фото, видео и документы: файл владельца сохраняется в контейнере, в лог идёт строка ``[tg-in]`` с ``file=`` и
    цитатой реплая. Видео больше 20 МБ Bot API боту не отдаёт: строка идёт без файла, с подписью, а если владелец дал числа
    приложения (``big_files``) — файл докачивается в фоне и приходит второй строкой. Диалогу робота вложение не уходит
    (картинок он не читает): это канал координатора. Поэтому и слова владельца следом за снимком — сессиям: «что тут не так?»."""
    chat_id = update.effective_chat.id
    big = big_files.wanted(update.message, chat_id)
    file = "" if big else await stash_attachment(context.bot, update.message, chat_id)
    caption = (update.message.caption or "").strip()
    talk = _talk(context)
    session = talk.takes(chat_id, caption, update.message) or chat_id in SAVE_ATTACHMENTS_FOR and talk.begin(chat_id)
    size = f"[вложение, {big_files.size_mb(update.message)} МБ, качаю]" if big else "[вложение]"
    log_incoming(_node(context), chat_id, caption or size, reply_to=quote_of(update.message), file=file,
                 session=session)
    if big:  # минуты, а не секунды: остальные сообщения идут своим чередом
        context.application.create_task(_big_attachment(update, context, caption, session))
        return
    # Подтверждаем именно сохранение: если дошла лишь подпись, у владельца не должно быть ложной квитанции.
    if file:
        await _react(update, session)
        return
    reason = attachment_error(update.message, chat_id)
    if reason:
        await _say(update, reason)


async def _big_attachment(update: Update, context: ContextTypes.DEFAULT_TYPE, caption: str, session: bool) -> None:
    """Докачать большое вложение и дать ту же строку ``[tg-in]`` ещё раз — уже с файлом."""
    await _say(update, f"Качаю, {big_files.size_mb(update.message)} МБ. Будет на месте — отмечу сообщение.")
    file = await big_files.stash(context.bot.token, update.message)
    if not file:
        await _say(update, "Не докачал: связь подвела. Пришлите его ещё раз, пожалуйста.")
        return
    log_incoming(_node(context), update.effective_chat.id, caption or "[вложение]", reply_to=quote_of(update.message),
                 file=file, session=session)
    await _react(update, session)


async def _say(update: Update, words: str) -> None:
    try:
        await update.message.reply_text(words)
    except Exception as exc:  # noqa: BLE001 - подпись уже в журнале, текст ошибки может содержать токен
        logger.warning("не удалось ответить о вложении: %s", type(exc).__name__)


# ─── Text messages → forward to /voice/stt/utterance ─────────────────────────


@authorized
async def text_message_handler(update: Update, context: ContextTypes.DEFAULT_TYPE) -> None:
    """Handle plain text messages — forward to the unified dialogue pipeline.

    Implements message debouncing: if user sends multiple messages quickly
    (e.g. Telegram splits a long message), they are merged before
    forwarding. The dialog_node (downstream) decides what to do with
    the text — chat with LLM, run a tool, or ignore.

    AV-22 (Issue #1914) — ГЕЙТ ``/operator``:
      * Если в этом чате включён «режим оператора»
        (``context.user_data["operator_mode"]`` is True), свободный текст
        идёт в ``/avatar/command`` (а не в личность). Это «консоль
        оператора» — оператор сознательно перевёл чат в режим, в котором
        все сообщения идут супервизор-агенту.
      * Если НЕ включён (default) — стандартное поведение: текст
        уходит в ``forward_to_stt`` → личность (как было до AV-22).
    """
    chat_id = update.effective_chat.id
    user_text = update.message.text.strip()

    if not user_text:
        return

    # PR-12a (#3706): каждое сообщение — строкой [tg-in] в лог (канал координатора «Клод …»).
    file = stash_secret(user_text, update.message.message_id, chat_id)
    operator = context.user_data.get("operator_mode") is True
    session = _talk(context).takes(chat_id, user_text, update.message, operator=operator)
    log_incoming(_node(context), chat_id, user_text, reply_to=quote_of(update.message), file=file, session=session)

    # Сообщение получено; по знаку видно, кто его возьмёт
    await _react(update, session)

    if _not_for_dialog(session, user_text):
        return

    # ── AV-22: гейт «режим оператора» ──────────────────────────────────
    # По умолчанию off (worker-brief §4 — все новые гейты по умолчанию
    # выключены, чтобы не сломать существующий UX бота).
    if operator:
        node = _node(context)
        # Прямая публикация в /avatar/command, минуя forward_to_stt,
        # чтобы личность НЕ получила этот текст. Гейт «личность молчит»
        # именно здесь — не через voice_input_mode=off.
        request_id = node.publish_avatar_command(text=user_text, chat_id=chat_id)
        if request_id:
            logger.info(
                "AV-22 operator-mode → /avatar/command request_id=%s chat_id=%s",
                request_id, chat_id,
            )
        # Дальше debounce НЕ делаем: в режиме оператора каждое сообщение
        # — отдельная команда. Если оператор шлёт абзац — пусть шлёт
        # одним сообщением (или использует /cmd).
        return

    # ── Debounce: buffer split messages ──
    # 🔴 FIX (issue #1195): раньше таймер создавался через
    # ``loop.call_later`` и хранился в buf["task"] — это
    # ``asyncio.TimerHandle``, у которого НЕТ ``.done()``. При 2+
    # сообщениях подряд ``buf["task"].done()`` падал с AttributeError
    # (traceback в логах telegram-bot). Теперь используем
    # ``asyncio.create_task`` — Task имеет ``.done()``/``.cancel()``.
    async def _flush_after_delay(chat_id: int, context: ContextTypes.DEFAULT_TYPE) -> None:
        await asyncio.sleep(_DEBOUNCE_DELAY)
        await _flush_buffer(chat_id, context)

    buf = context.user_data.get("msg_buffer")
    if buf is not None:
        # Already buffering — append text and reset timer
        buf["texts"].append(user_text)
        buf.setdefault("message_ids", []).append(update.message.message_id)
        # Cancel previous scheduled task
        if buf.get("task") and not buf["task"].done():
            buf["task"].cancel()
        # Schedule forward after delay
        buf["task"] = asyncio.create_task(_flush_after_delay(chat_id, context))
        logger.debug("Buffered message part %d for chat %d", len(buf["texts"]), chat_id)
        return

    # First message — start buffering
    new_buf = {
        "texts": [user_text],
        # #4243: номера склеиваемых сообщений; ответ привязывается к первому — с него начинается вопрос.
        "message_ids": [update.message.message_id],
        "task": None,
    }
    context.user_data["msg_buffer"] = new_buf
    new_buf["task"] = asyncio.create_task(_flush_after_delay(chat_id, context))
    logger.debug("Started message buffer for chat %d", chat_id)


async def _flush_buffer(chat_id: int, context: ContextTypes.DEFAULT_TYPE) -> None:
    """Forward buffered messages to the dialogue pipeline after debounce."""
    buf = context.user_data.pop("msg_buffer", None)
    if not buf or not buf["texts"]:
        return

    node = _node(context)
    combined_text = "\n".join(buf["texts"])

    if len(buf["texts"]) > 1:
        logger.info("Merged %d message parts for chat %d", len(buf["texts"]), chat_id)

    # Forward to the unified dialogue pipeline with the source marker
    # (issue #1195): source=telegram + chat_id lets dialog_node skip the wake-word
    # gate (chat messages are explicit address) and route the LLM reply
    # back into this chat.
    message_ids = buf.get("message_ids") or [None]
    node.forward_to_stt(combined_text, chat_id=chat_id, message_id=message_ids[0])


# ─── Команда, которой у бота нет (#7034) ─────────────────────────────────────


@authorized
async def unknown_command_handler(update: Update, context: ContextTypes.DEFAULT_TYPE) -> None:
    """Опечатка или убранная команда: сказать, что такой нет, а не промолчать.

    Диалогу она не уходит: для него это непонятная строка с косой чертой. В ``[tg-in]`` остаётся — иначе сообщения
    владельца не видно нигде.
    """
    message = update.message
    file = stash_secret(message.text, message.message_id, update.effective_chat.id)
    log_incoming(_node(context), update.effective_chat.id, message.text, reply_to=quote_of(message), file=file)
    name = message.text[: message.entities[0].length]
    await message.reply_text(f"Команды {name} нет. Список — /help")


# ─── Voice messages ──────────────────────────────────────────────────────


@authorized
async def voice_message_handler(update: Update, context: ContextTypes.DEFAULT_TYPE) -> None:
    """Handle voice messages — transcribe and forward, or radio passthrough.

    Three modes (AV-23 / issue #1915, P8):
      1. ``/radio on`` (per-chat sticky) — OGG → PCM → ``/avatar/voice_in``
         (рация, STT НЕ запускается).
      2. ``/playvoice`` (one-shot) — STT → TTS (робот произносит
         распознанный текст).
      3. default — STT → forward to ``/voice/stt/utterance`` (как раньше).

    Разделение ``playvoice`` vs ``radio`` см. в ``commands.playvoice_handler``
    (ADR-0021 говорит не плодить механизмы, но это РАЗНЫЕ задачи: STT→TTS
    echo vs raw passthrough).
    """
    node = _node(context)
    voice = update.message.voice
    chat_id = update.effective_chat.id

    if not voice:
        return

    # Issue #1160 — Prometheus metrics: входящее голосовое сообщение.
    from ..observability import is_metrics_enabled, record_telegram_message

    if is_metrics_enabled():
        record_telegram_message("in", message_type="voice")

    # React with 👀 to indicate we received the message
    await _react(update)

    # Show typing indicator (best-effort — ignore network errors)
    try:
        await update.message.chat.send_action("typing")
    except (TimedOut, NetworkError) as e:
        logger.warning("send_action typing failed (ignored): %s", e)

    # Download voice file
    try:
        ogg_bytes = await download_file(context.bot, voice.file_id)
    except Exception as e:
        logger.error("Failed to download voice message: %s", e)
        await update.message.reply_text("⚠️ Не удалось загрузить голосовое сообщение.")
        return

    # ─── Mode 1: /radio on — рация (AV-23) ────────────────────────────────
    # Per-chat sticky state; не ломаем playvoice/STT-пути.
    if get_radio_mode(context.user_data or {}):
        result = await node.radio.publish_radio(chat_id, ogg_bytes)
        await _reply_radio_result(update, chat_id, result)
        return

    # ─── Mode 2/3: STT → playvoice / dialogue forward ─────────────────────
    # Transcribe
    text = await transcribe_voice(
        ogg_bytes,
        method=node.voice_stt_method,
        language=node.voice_stt_language,
    )

    if not text:
        await update.message.reply_text("⚠️ Не удалось распознать голосовое сообщение.")
        return

    # Check if playvoice mode is active
    playvoice_mode = context.user_data.pop("playvoice_mode", False)

    if playvoice_mode:
        # Mode B: Robot speaks the transcribed text.
        node.say_aloud(text)
        await update.message.reply_text(
            f"🎤 Распознано: _{text}_\n\n🗣 Робот произносит текст.",
            parse_mode="Markdown",
        )
    else:
        # Mode A: Forward to the unified dialogue pipeline with the
        # source marker (issue #1195) — same as text messages, so the
        # LLM reply is routed back into this chat.
        await update.message.reply_text(f"🎤 Распознано: _{text}_", parse_mode="Markdown")
        saved = save_attachment(ogg_bytes, update.message.message_id, "ogg") if chat_id in SAVE_ATTACHMENTS_FOR else ""
        session = _talk(context).takes(chat_id, text, update.message)
        log_incoming(node, chat_id, text, reply_to=quote_of(update.message), file=saved or "", session=session)
        if session:
            await _react(update, session)  # чьё оно, стало ясно только из слов
        if not _not_for_dialog(session, text):
            node.forward_to_stt(text, chat_id=chat_id, message_id=update.message.message_id)


async def _reply_radio_result(update: Update, chat_id: int, result) -> None:
    """Сформировать ответ оператору по результату рации (AV-23)."""
    from ..radio import RadioResult

    if result.ok:
        # Успех: короткий ACK с числом чанков, чтобы оператор видел,
        # что голос дошёл.
        await update.message.reply_text(
            f"📻 Рация: {result.chunks} чанков ({result.duration_ms} мс).",
        )
        return

    reason = result.reason
    if reason == RadioResult.REASON_TOO_BIG:
        text = f"📻 Слишком большой файл ({result.bytes_ // 1024} КБ)."
    elif reason == RadioResult.REASON_TOO_LONG:
        text = f"📻 Слишком длинное сообщение ({result.duration_ms / 1000:.1f} с). " "Укоротите запись."
    elif reason == RadioResult.REASON_TRANSCODE:
        text = "⚠️ Не удалось декодировать голосовое (битый файл?)."
    else:
        text = f"⚠️ Рация не сработала: {reason}"
    await update.message.reply_text(text)
