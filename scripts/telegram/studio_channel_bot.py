#!/usr/bin/env python3
"""Боты каналов студии (#6310): у канала свой бот и свои хозяева, студия — одна.

Как устроено:
  * у канала в реестре ``docker/studio/channels.json`` — ``bot_token_env``: имя переменной в секретах хоста
    (``docker/studio/.env.secrets``) с токеном его бота. Токена нет — канал работает через бота студии, как раньше;
  * хозяева канала — в ``<media>/owners.json`` на хосте (не в git: это люди). Пока файла нет, хозяин один — Шифу;
  * черновик выпуска (``studio_channel_issue``) уходит всем хозяевам ботом канала; кнопки «Опубликовать» и
    «Не выпускать» под ним обрабатывает этот же бот, он же публикует в канал;
  * всё, что хозяин присылает боту канала, — материал этого канала: видео и фото — в ``incoming/``, музыка —
    в ``music/``; «Подпись: …» станет подписью клипа на экране, другие слова — заметкой к файлу;
    текст без файла — просьба: записывается в ``requests.jsonl`` канала, разбирает её модель студии
    (``studio_channel_agent``: ответ здесь и, если нужен ролик, черновик); агент выключен — бот честно говорит,
    что просьбу разберёт Визуал;
  * незнакомому человеку бот вежливо отвечает, а хозяевам приходит вопрос с кнопками «Сделать хозяином» и «Нет»
    (о каждом человеке — не чаще раза в сутки). Новый хозяин сразу получает черновики, которые ждут решения.
    Бот не может написать первым тому, кто его не открывал: пока ни один хозяин не нажал «Старт» в боте канала,
    о новом человеке Шифу узнаёт через бота студии, а вопрос с кнопками приходит, как только хозяин нажмёт «Старт».

    python3 scripts/telegram/studio_channel_bot.py check     # каналы, токен (есть/нет), имя бота, хозяева, просьбы
    python3 scripts/telegram/studio_channel_bot.py watch     # постоянный опрос ботов каналов (сервис)
"""

from __future__ import annotations

import argparse
import json
import os
import re
import sys
import threading
import time
from pathlib import Path
from typing import Optional

sys.path.insert(0, str(Path(__file__).resolve().parent))

import studio_channels as channels  # noqa: E402
import studio_inbox as inbox  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
STUDIO_STATE = REPO / "docker" / "studio" / "state.json"
OWNERS_NAME = "owners.json"
BOT_STATE_NAME = "bot-state.json"
CALLBACK_RE = re.compile(r"^studio:(issue|owner):([A-Za-z0-9_-]{1,32}):([a-z]{2,10})$")
CAPTION_RE = re.compile(r"\s*подпись\s*[:—–-]\s*(.+)", re.IGNORECASE | re.DOTALL)
ASK_AGAIN = 24 * 3600  # с: незнакомый человек пишет снова — хозяев спрашиваем о нём не чаще раза в сутки
RETRY_START = 600  # с: getMe не ответил (сеть, неверный токен) — следующая попытка через 10 минут
IDLE_PAUSE = 5  # с: getUpdates вернулся сразу и пустым (Telegram отказал) — пауза, чтобы не долбить его
USERNAMES: dict = {}  # канал → имя его бота (getMe при старте опроса): для сообщения Шифу через бота студии


def shifu_id() -> int:
    import channel_studio as cs

    return cs.SHIFU_CHAT_ID


def token_of(channel: dict) -> str:
    name = str(channel.get("bot_token_env") or "")
    return os.environ.get(name, "").strip() if name else ""


def owners_path(channel: dict) -> Path:
    return channel["media"] / OWNERS_NAME


def load_owners(channel: dict) -> list:
    """Хозяева канала: [{"id", "name"}]. Нет файла — один хозяин, Шифу: канал не остаётся без кнопок."""
    try:
        data = json.loads(owners_path(channel).read_text(encoding="utf-8"))
        owners = [item for item in data.get("owners", []) if isinstance(item, dict) and isinstance(item.get("id"), int)]
    except (OSError, ValueError, AttributeError):
        owners = []
    return owners or [{"id": shifu_id(), "name": "Шифу"}]


def owner_ids(channel: dict) -> list:
    return [item["id"] for item in load_owners(channel)]


def save_owners(channel: dict, owners: list) -> None:
    path = owners_path(channel)
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(json.dumps({"owners": owners}, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    temporary.replace(path)


def delivery(channel: dict, make_bot=None) -> tuple:
    """(бот канала, чаты хозяев) или (None, []), если своего бота у канала нет — тогда черновик шлёт бот студии."""
    token = token_of(channel)
    if not token:
        return None, []
    if make_bot is None:
        import channel_studio as cs

        make_bot = cs.StudioBot
    return make_bot(token=token), owner_ids(channel)


def bot_state_path(channel: dict) -> Path:
    return channel["media"] / BOT_STATE_NAME


def explicit_caption(text: str) -> str:
    """Подпись клипа на экране — только явная: «Подпись: …». Остальные слова к файлу — заметка."""
    match = CAPTION_RE.fullmatch(text or "")
    return " ".join(match.group(1).split())[:320] if match else ""


def _agent_on() -> bool:
    import studio_channel_agent as agent

    return agent.enabled()


def _editors(bot) -> dict:
    """Боты для правки заменённого черновика: свой и бот студии (до своего бота черновики канала слал он)."""
    import channel_studio as cs
    import studio_channel_issue as issue

    editors = {"channel": bot}
    studio = issue._studio_bot(cs)
    if studio is not None:
        editors["studio"] = studio
    return editors


def help_text(channel: dict) -> str:
    wishes = (
        "• Пожелания и вопросы пишите обычным сообщением — студия разберёт их сама: ответит здесь, а если нужен ролик — "
        "соберёт новый черновик.\n\n"
        if _agent_on()
        else "• Пожелания пишите обычным сообщением — их разберёт Визуал и пришлёт новый вариант.\n\n"
    )
    return (
        f"Это бот студии канала {channel['title']}.\n\n"
        "• Видео и фото для канала присылайте сюда — они лягут в медиатеку канала. Чтобы под клипом на ролике была "
        "подпись, начните её словом «Подпись:», например «Подпись: первый спуск без палок».\n"
        "• Музыку для роликов — тоже сюда.\n"
        "• Готовые черновики роликов приходят сюда с кнопками «Опубликовать» и «Не выпускать»; в канал ролик уходит "
        "только по кнопке.\n"
        + wishes
        + f"Файлы больше {inbox.mb(inbox.BOT_FILE_LIMIT)} бот принять не может (ограничение Telegram для ботов) — "
        "пришлите покороче."
    )


def display_name(user: dict) -> str:
    name = " ".join(part for part in (user.get("first_name"), user.get("last_name")) if part).strip() or "без имени"
    return f"{name} (@{user['username']})" if user.get("username") else name


def tell_shifu(text: str) -> bool:
    """Сообщение Шифу ботом студии: бот канала не может написать тому, кто его ещё не открывал."""
    import channel_studio as cs

    try:
        reply = cs.StudioBot().send_message(cs.SHIFU_CHAT_ID, text, parse_mode=None)
    except RuntimeError:
        return False
    return bool(reply.get("ok"))


def ask_owners(bot, channel: dict, user_id: int, name: str, out=print, notify=None) -> bool:
    """Вопрос хозяевам о новом человеке с кнопками. Ни один хозяин не открывал бота — Шифу узнаёт через бота студии."""
    import studio_state as st

    keys = {"inline_keyboard": [[
        {"text": "Сделать хозяином", "callback_data": f"studio:owner:{user_id}:add"},
        {"text": "Нет", "callback_data": f"studio:owner:{user_id}:deny"},
    ]]}  # fmt: skip
    question = (
        f"Боту канала {channel['title']} пишет {name}. Сделать хозяином канала? Тогда черновики роликов будут "
        "приходить и ему, а кнопки «Опубликовать» и «Не выпускать» заработают."
    )
    delivered = sum(bool(bot.send_message(owner, question, keyboard=keys, parse_mode=None).get("ok")) for owner in owner_ids(channel))
    with st.state_transaction(bot_state_path(channel)) as state:
        candidate = (state.get("pending_owners") or {}).get(str(user_id))
        if isinstance(candidate, dict):
            candidate["delivered"] = bool(delivered)
    if delivered:
        out(f"[studio-bot] {channel['id']}: хозяев спросили о новом человеке {user_id}")
        return True
    username = USERNAMES.get(channel["id"], "")
    (notify or tell_shifu)(
        f"Боту канала {channel['title']}{f' (@{username})' if username else ''} пишет {name} и просит доступ. "
        "Бот канала не может написать вам первым: откройте его и нажмите «Старт» — вопрос с кнопками "
        "«Сделать хозяином» и «Нет» придёт туда."
    )
    out(f"[studio-bot] {channel['id']}: о новом человеке {user_id} хозяевам не дописаться — сказал Шифу ботом студии")
    return False


def ask_pending(bot, channel: dict, out=print, notify=None) -> int:
    """Вопросы о людях, которые раньше не дошли до хозяев: хозяин только что открыл бота канала."""
    import studio_state as st

    path = bot_state_path(channel)
    pending = (st.load_state(path).get("pending_owners") or {}) if path.exists() else {}
    asked = 0
    for user_id, candidate in pending.items():
        if isinstance(candidate, dict) and not candidate.get("delivered") and str(user_id).isdigit():
            asked += ask_owners(bot, channel, int(user_id), str(candidate.get("name") or user_id), out, notify)
    return asked


def handle_stranger(bot, channel: dict, message: dict, out=print, now: Optional[float] = None, notify=None) -> str:
    """Незнакомый человек пишет боту канала: ему — вежливый ответ, хозяевам — вопрос с кнопками (раз в сутки)."""
    import studio_state as st

    now = time.time() if now is None else now
    user = message.get("from") or {}
    user_id = user.get("id")
    chat_id = (message.get("chat") or {}).get("id")
    if not isinstance(user_id, int):
        return "skip"
    with st.state_transaction(bot_state_path(channel)) as state:
        pending = state.setdefault("pending_owners", {})
        previous = pending.get(str(user_id)) or {}
        ask = now - float(previous.get("asked_at") or 0) > ASK_AGAIN
        pending[str(user_id)] = dict(previous, name=display_name(user), asked_at=now if ask else previous.get("asked_at"))
    bot.send_message(
        chat_id,
        f"Здравствуйте! Это бот студии канала {channel['title']}. Черновики роликов и кнопки публикации здесь — "
        "для хозяев канала. Я спросил хозяина, можно ли добавить вас; как только он ответит, напишу.",
        parse_mode=None,
    )
    if ask:
        ask_owners(bot, channel, user_id, display_name(user), out, notify)
    return "stranger"


def handle_owner_button(bot, channel: dict, callback: dict, user_id: int, action: str,
                        studio_state: Path = STUDIO_STATE, out=print) -> str:  # fmt: skip
    """Ответ хозяина на вопрос о новом человеке: добавить в хозяева (и прислать ждущие черновики) или нет."""
    import studio_channel_issue as issue
    import studio_state as st

    message = callback.get("message") or {}
    chat_id = (message.get("chat") or {}).get("id")
    with st.state_transaction(bot_state_path(channel)) as state:
        candidate = (state.get("pending_owners") or {}).pop(str(user_id), None)
    owners = load_owners(channel)
    name = (candidate or {}).get("name") or str(user_id)
    if any(item["id"] == user_id for item in owners):
        bot.edit_message_text(chat_id, message.get("message_id"), f"{name} уже хозяин канала.", parse_mode=None)
        return "owner-known"
    if action != "add":
        bot.edit_message_text(chat_id, message.get("message_id"), f"Хорошо, {name} не добавляю.", parse_mode=None)
        bot.send_message(user_id, f"Хозяин канала {channel['title']} пока не добавил вас в студию канала.", parse_mode=None)
        out(f"[studio-bot] {channel['id']}: {user_id} не добавлен")
        return "owner-denied"
    save_owners(channel, owners + [{"id": user_id, "name": name, "added_by": (callback.get("from") or {}).get("id")}])
    bot.edit_message_text(chat_id, message.get("message_id"), f"Готово: {name} — хозяин канала {channel['title']}.",
                          parse_mode=None)  # fmt: skip
    bot.send_message(user_id, "Готово: теперь вы хозяин канала в студии.\n\n" + help_text(channel), parse_mode=None)
    out(f"[studio-bot] {channel['id']}: новый хозяин {user_id}")
    issue.share(bot, studio_state, channel, user_id, out=out)
    return "owner-added"


def take_file(bot, channel: dict, message: dict, media: dict, text: str, out=print, now: Optional[float] = None) -> str:
    """Файл хозяина — в медиатеку канала; одно сообщение-счётчик на серию файлов, у каждого хозяина своё."""
    import studio_state as st

    chat_id = message["chat"]["id"]
    if inbox.too_big(media):
        bot.send_message(
            chat_id,
            f"Файл {inbox.mb(media.get('size') or 0)}, а бот может скачать только до {inbox.mb(inbox.BOT_FILE_LIMIT)} "
            "(ограничение Telegram для ботов). Пришлите покороче или сожмите видео.",
            parse_mode=None,
            reply_to=message.get("message_id"),
        )
        return "too-big"
    now = time.time() if now is None else now
    key = f"intake:{chat_id}"
    with st.state_transaction(bot_state_path(channel)) as state:
        target = state.get(key) if isinstance(state.get(key), dict) else None
        if target and now - float(target.get("at") or 0) > channels.TARGET_TTL:
            state.pop(key)  # перерыв дольше получаса — новая серия, новый счётчик
        elif target:
            target["at"] = now
    caption = explicit_caption(text)
    channels.job(
        bot, bot_state_path(channel), chat_id, channel["id"], media, caption, message.get("message_id"), out,
        remark="" if caption else " ".join(text.split())[:320],
        stem=f"telegram-{chat_id}-{message.get('message_id')}",  # номера сообщений свои в каждом чате с ботом
        state_key=key, own_bot=True,
    )  # fmt: skip
    return "file"


def _issue_of_channel(studio_state: Path, issue_id: str, channel: dict) -> bool:
    import studio_state as st

    record = (st.load_state(studio_state).get("issues") or {}).get(issue_id) if studio_state.exists() else None
    return isinstance(record, dict) and record.get("channel") == channel["id"]


def handle(bot, channel: dict, update: dict, studio_state: Path = STUDIO_STATE, out=print, now: Optional[float] = None,
           notify=None) -> str:  # fmt: skip
    """Один апдейт бота канала. Возвращает, что с ним сделано (для журнала и тестов)."""
    import studio_channel_issue as issue

    owners = owner_ids(channel)
    callback = update.get("callback_query")
    if callback:
        sender = (callback.get("from") or {}).get("id")
        message = callback.get("message") or {}
        chat_id = (message.get("chat") or {}).get("id")
        match = CALLBACK_RE.match(callback.get("data") or "")
        if not match or sender not in owners or chat_id != sender:
            bot.answer_callback(callback.get("id", ""), "Эта кнопка не для вас.")
            return "skip"
        kind, item, action = match.groups()
        if kind == "owner" and item.isdigit() and action in ("add", "deny"):
            bot.answer_callback(callback.get("id", ""), "Записываю…")
            return handle_owner_button(bot, channel, callback, int(item), action, studio_state, out)
        if kind == "issue" and action in issue.ACTIONS and _issue_of_channel(studio_state, item, channel):
            bot.answer_callback(callback.get("id", ""), "Публикую…" if action == "publish" else "Снимаю выпуск…")
            issue.button_job(bot, studio_state, item, action, chat_id, message.get("message_id"), out=out,
                             by=display_name(callback.get("from") or {}))  # fmt: skip
            return "issue"
        bot.answer_callback(callback.get("id", ""), "Непонятная кнопка.")
        return "skip"
    message = update.get("message") or {}
    if (message.get("chat") or {}).get("type") != "private":
        return "skip"
    if (message.get("from") or {}).get("id") not in owners:
        return handle_stranger(bot, channel, message, out, now, notify)
    chat_id = message["chat"]["id"]
    text = (message.get("caption") or message.get("text") or "").strip()
    media = inbox.media_of(message)
    if media is not None:
        return take_file(bot, channel, message, media, text, out, now)
    if text.split(maxsplit=1)[:1] in (["/start"], ["/help"]):
        bot.send_message(chat_id, help_text(channel), parse_mode=None)
        ask_pending(bot, channel, out, notify)  # хозяин открыл бота: вопросы, которые раньше до него не дошли
        return "help"
    if text:
        studio = _agent_on()
        channels.request_job(bot, chat_id, channel["id"], text, message.get("message_id"), out, studio=studio)
        if studio:
            import studio_channel_agent as agent

            agent.start(bot, channel, chat_id, text, message.get("message_id"), studio_state, out, editors=_editors(bot))
            return "request-studio"
        return "request"
    what = inbox.unsupported_kind(message) or "такое сообщение"
    bot.send_message(chat_id, f"Получил {what}, но такое пока не принимаю. Присылайте видео, фото, музыку или текст.",
                     parse_mode=None)  # fmt: skip
    return "unsupported"


def poll_once(bot, channel: dict, studio_state: Path = STUDIO_STATE, timeout: int = 50, out=print) -> int:
    """Один проход getUpdates бота канала; смещение — в <media>/bot-state.json, сдвигается до обработки."""
    import studio_state as st

    path = bot_state_path(channel)
    offset = st.load_state(path).get("offset", 0) if path.exists() else 0
    handled = 0
    for update in bot.get_updates(offset, timeout=timeout):
        update_id = int(update.get("update_id", 0))
        with st.state_transaction(path) as state:
            state["offset"] = max(int(state.get("offset", 0)), update_id + 1)
        try:
            result = handle(bot, channel, update, studio_state, out)
        except Exception as exc:  # noqa: BLE001 — один апдейт не роняет бота канала; причина в журнал
            out(f"[studio-bot] {channel['id']}: апдейт {update_id} не обработан: {type(exc).__name__}: {exc}")
            continue
        handled += 1
        out(f"[studio-bot] {channel['id']}: апдейт {update_id} — {result}")
    return handled


def _single_instance(channel: dict):
    import fcntl

    handle = open(channel["media"] / ".bot.lock", "a+")
    try:
        fcntl.flock(handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        handle.close()
        return None
    return handle


def watch_channel(channel: dict, studio_state: Path = STUDIO_STATE, timeout: int = 50, out=print, stop=None,
                  make_bot=None) -> None:  # fmt: skip
    """Опрос бота одного канала, пока не попросят остановиться (stop — threading.Event; без него — вечно)."""

    def stopped() -> bool:
        return stop is not None and stop.is_set()

    def pause(seconds: float) -> None:
        if stop is not None:
            stop.wait(seconds)
        else:
            time.sleep(seconds)

    bot, _owners = delivery(channel, make_bot)
    if bot is None:
        out(f"[studio-bot] {channel['id']}: нет токена в {channel.get('bot_token_env') or 'bot_token_env'} — бот не запущен")
        return
    lock = _single_instance(channel)
    if lock is None:
        out(f"[studio-bot] {channel['id']}: другой опрос уже держит бота — выхожу")
        return
    try:
        while not stopped():
            me = bot.get_me()
            if me.get("ok"):
                USERNAMES[channel["id"]] = (me.get("result") or {}).get("username") or ""
                break
            out(f"[studio-bot] {channel['id']}: getMe не прошёл ({me.get('description') or 'нет ответа'}) — "
                f"новая попытка через {RETRY_START // 60} мин")  # fmt: skip
            pause(RETRY_START)
        if stopped():
            return
        out(f"[studio-bot] {channel['id']}: слушаю @{USERNAMES[channel['id']]}, хозяев {len(owner_ids(channel))}")
        while not stopped():
            started = time.monotonic()
            try:
                handled = poll_once(bot, channel, studio_state, timeout, out)
            except Exception as exc:  # noqa: BLE001 — сеть мигнула: пауза и новый проход
                out(f"[studio-bot] {channel['id']}: проход упал: {type(exc).__name__}: {exc}")
                pause(IDLE_PAUSE)
                continue
            if not handled and time.monotonic() - started < 1:
                pause(IDLE_PAUSE)
    finally:
        lock.close()


def _requests(channel: dict) -> int:
    try:
        return sum(1 for line in (channel["media"] / "requests.jsonl").read_text(encoding="utf-8").splitlines() if line.strip())
    except OSError:
        return 0


def check(out=print, make_bot=None) -> int:
    """Что настроено: каналы реестра, токены (только есть/нет), имена ботов, хозяева, записанные просьбы."""
    found = channels.load()
    if not found:
        out("[studio-bot] в реестре нет каналов")
    failed = 0
    for channel in found:
        owners = ", ".join(str(item.get("name") or item["id"]) for item in load_owners(channel))
        tail = f"хозяева: {owners}; просьб в requests.jsonl: {_requests(channel)}"
        if not token_of(channel):
            out(f"{channel['id']}: своего бота нет ({channel.get('bot_token_env') or 'bot_token_env не задан'} пуст) — "
                f"черновики шлёт бот студии; {tail}")  # fmt: skip
            continue
        bot, _ = delivery(channel, make_bot)
        me = bot.get_me()
        if me.get("ok"):
            out(f"{channel['id']}: бот @{(me.get('result') or {}).get('username') or '?'} отвечает; {tail}")
        else:
            failed += 1
            out(f"{channel['id']}: бот НЕ отвечает на getMe ({me.get('description') or 'нет ответа'}); {tail}")
    return 1 if failed else 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("command", choices=["check", "watch"])
    ap.add_argument("--channel", default="", help="только этот канал")
    ap.add_argument("--state", type=Path, default=STUDIO_STATE, help="состояние студии (выпуски каналов)")
    ap.add_argument("--timeout", type=int, default=50)
    args = ap.parse_args(argv)
    if args.command == "check":
        return check()
    selected = [item for item in channels.load() if not args.channel or item["id"] == args.channel]
    for item in selected:
        if not token_of(item):
            print(f"[studio-bot] {item['id']}: нет токена в {item.get('bot_token_env') or 'bot_token_env'} — бот не запущен")
    threads = [
        threading.Thread(target=watch_channel, args=(item, args.state, args.timeout), name=f"bot-{item['id']}", daemon=True)
        for item in selected
        if token_of(item)
    ]
    if not threads:
        # сервис не падает, иначе systemd перезапускал бы его каждые несколько секунд; токен появится —
        # studio-sync или установка перезапустят сервис
        print("[studio-bot] ни у одного канала нет своего бота — жду")
        while True:
            time.sleep(3600)
    for thread in threads:
        thread.start()
    while any(thread.is_alive() for thread in threads):
        time.sleep(30)
    return 1


if __name__ == "__main__":
    sys.exit(main())
