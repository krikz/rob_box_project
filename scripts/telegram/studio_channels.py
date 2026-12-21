"""Материал для других каналов: бот студии один, а каналов может быть несколько (#6374).

Шифу 19.12 прислал боту видео для лыжного канала. Они легли в общий ящик РОББОКСа, а при живом черновике
первое же видео стало бы его медиа и ушло в @robbox_project кнопкой «Опубликовать». Правила:

  * реестр — ``docker/studio/channels.json``: у канала имя, слова-приметы и папка медиатеки на хосте;
  * файл с подписью, где есть примета канала, идёт в его ``incoming/`` (музыка — в ``music/``);
    подпись вида «лыжи: что на записи» ложится рядом как подпись клипа;
  * текст без файла с приметой канала и словом про материал («видео для канала …») ставит цель приёма
    на ``TARGET_TTL``: файлы без приметы в это окно идут тому же каналу — альбом из десятка видео приходит
    отдельными сообщениями, подпись есть только у первого;
  * «для роббокса» снимает цель; файл с подписью про РОББОКС или ответом на черновик и в окне другого
    канала остаётся файлом РОББОКСа;
  * ответ на черновик выпуска другого канала относится к этому каналу: файл (трек, видео) идёт в его
    медиатеку, слова записываются в ``requests.jsonl`` канала — сам бот такие просьбы пока не выполняет
    и честно об этом говорит; так же записывается просьба или вопрос с приметой канала;
  * материал другого канала не ставится в черновик РОББОКСа и не попадает в его ящик и музыку.

Нет реестра или примет в сообщении — студия ведёт себя как раньше.
"""

from __future__ import annotations

import json
import os
import re
import tempfile
import threading
import time
from pathlib import Path
from typing import Optional

import studio_inbox as inbox

REPO = Path(__file__).resolve().parents[2]
TARGET_TTL = 30 * 60  # с: сколько файлы без приметы идут каналу, названному текстом
STATE_KEY = "intake_target"
LETTER = "0-9A-Za-zА-Яа-яЁё_"
# Текст без файла ставит цель приёма, только если это слова о передаче материала, а не вопрос и не просьба
# к студии: «видосы для канала лыжи» — да; «как там ролик про лыжи?» и «сделай ролик для лыж короче» — нет.
ANNOUNCE_RE = re.compile(
    r"скин|кину|кида|лови|держи|шлю|отправл|закин|залил|залива|принимай|для\s+канала|в\s+канал"
    r"|(?:видео|видос\w*|фото\w*|фотк\w*|файл\w*|материал\w*|съ[её]мк\w*|запис\w*|музык\w*|трек\w*|песн\w*)\s+(?:для|на)\s",
    re.IGNORECASE,
)
REQUEST_RE = re.compile(
    r"\?|сдела|собер|покаж|пришли|передел|исправ|убер|добав|налож|смонтир|опублик|выложи|запости", re.IGNORECASE
)
HOME_RE = re.compile(r"роббокс|robbox", re.IGNORECASE)
HOME_BACK_RE = re.compile(r"для\s+(?:канала\s+)?@?(?:роббокс|robbox)", re.IGNORECASE)
PHOTO_EXT = (".jpg", ".jpeg", ".png", ".webp")
VIDEO_EXT = (".mp4", ".mov", ".m4v", ".mkv", ".webm")
AUDIO_EXT = (".mp3", ".m4a", ".ogg", ".wav", ".flac", ".opus")
_NOTICE_LOCK = threading.Lock()  # файлы альбома приходят разом: счётчик и его сообщение правит один поток за раз
NOTICE_INTERVAL = 1.2  # с между правками счётчика: в один чат — не чаще сообщения в секунду (FAQ ботов)
_last_notice = [0.0]


def registry_path() -> Path:
    return Path(os.environ.get("STUDIO_CHANNELS", REPO / "docker" / "studio" / "channels.json"))


def load(path: Optional[Path] = None) -> list:
    """Каналы реестра с абсолютной папкой медиатеки. Нет файла или он битый — пусто: приём идёт как раньше."""
    try:
        raw = json.loads(Path(path or registry_path()).read_text(encoding="utf-8"))
        items = raw.get("channels") or []
    except (OSError, ValueError, AttributeError):
        return []
    channels = []
    for item in items:
        if not isinstance(item, dict):
            continue
        aliases = [str(alias).strip().lower() for alias in item.get("aliases") or [] if str(alias).strip()]
        media = Path(str(item.get("media") or ""))
        if item.get("id") and aliases and media.is_absolute():
            # остальные поля записи (профиль, бренд, папка выпуска, канал публикации) читает studio_channel_issue
            channels.append(
                dict(item, id=str(item["id"]), title=str(item.get("title") or item["id"]), aliases=aliases, media=media)
            )
    return channels


def find(channels: list, channel_id: str) -> Optional[dict]:
    return next((channel for channel in channels if channel["id"] == channel_id), None)


def mentioned(channels: list, text: str) -> Optional[dict]:
    """Канал, примета которого начинает слово в тексте: «лыж» ловит «лыжи» и «лыжного», но не «булыжник»."""
    for channel in channels:
        for alias in channel["aliases"]:
            if re.search(f"(?<![{LETTER}])" + re.escape(alias), text or "", re.IGNORECASE):
                return channel
    return None


def clip_caption(channel: dict, text: str) -> str:
    """Подпись клипа из «лыжи: что на записи». Фраза без двоеточия («видео для канала …») — только маршрут."""
    for alias in channel["aliases"]:
        pattern = r"\s*(?:для\s+)?(?:канала\s+)?@?" + re.escape(alias) + f"[{LETTER}]*" + r"\s*[:—–]\s*(.+)"
        match = re.fullmatch(pattern, text or "", re.IGNORECASE | re.DOTALL)
        if match:
            return " ".join(match.group(1).split())[:320]
    return ""


def _target(channel_id: str, now: float, group: str = "", count: int = 0, notice=None) -> dict:
    return {"channel": channel_id, "at": now, "group": group, "count": count, "notice": notice}


def issue_channel(state: dict, message: dict) -> str:
    """Канал, на черновик выпуска которого отвечает сообщение (studio_channel_issue пишет их в state.issues).

    Считаются только черновики, которые прислал бот студии: у черновика из бота канала номер сообщения — из другого
    чата, и совпадение номеров увело бы файл РОББОКСа в чужую медиатеку."""
    replied = (message.get("reply_to_message") or {}).get("message_id")
    if not replied:
        return ""
    for record in (state.get("issues") or {}).values():
        if not isinstance(record, dict) or (record.get("via") or "studio") != "studio":
            continue
        if record.get("message_id") == replied or replied in (record.get("messages") or {}).values():
            return str(record.get("channel") or "")
    return ""


def decide(state: dict, message: dict, media: Optional[dict], channels: Optional[list] = None,
           now: Optional[float] = None) -> Optional[dict]:
    """Решение по сообщению Шифу, если оно про другой канал; None — обычный маршрут РОББОКСа.

    Вызывается под замком состояния: быстро и без сети."""
    channels = load() if channels is None else channels
    if not channels:
        return None
    now = time.time() if now is None else now
    text = (message.get("caption") or message.get("text") or "").strip()
    group = str(message.get("media_group_id") or "")
    base = {"message_id": message.get("message_id"), "note": text}
    named = mentioned(channels, text)
    replied = find(channels, issue_channel(state, message))  # ответ на черновик выпуска — про его канал
    stored = state.get(STATE_KEY) if isinstance(state.get(STATE_KEY), dict) else None
    live = bool(stored) and now - float(stored.get("at") or 0) <= TARGET_TTL
    if media is None:
        if named and ANNOUNCE_RE.search(text) and not REQUEST_RE.search(text):
            state[STATE_KEY] = _target(named["id"], now)
            answer = (
                f"Понял: файлы, которые пришлёшь в ближайшие {TARGET_TTL // 60} минут, кладу в медиатеку канала "
                f"{named['title']}. В черновики и музыку РОББОКСа они не попадут. "
                "Вернуть приём РОББОКСу — напиши «для роббокса»."
            )
            return dict(base, kind="channel_target", channel=named["id"], answer=answer)
        if stored and HOME_BACK_RE.search(text):
            state.pop(STATE_KEY, None)
            return dict(base, kind="channel_target", channel="", answer="Понял: файлы снова принимаю для РОББОКСа.")
        asked = replied or (named if REQUEST_RE.search(text) else None)
        if asked and text:
            # просьба или вопрос про другой канал: модель-мост знает только черновики РОББОКСа и ответила бы не о том
            return dict(base, kind="channel_request", channel=asked["id"])
        return None
    same_album = bool(group) and bool(stored) and stored.get("group") == group
    if named is None and replied is not None:
        channel = replied  # файл ответом на черновик выпуска: трек или видео для этого канала
    elif named is None:
        if HOME_RE.search(text) or message.get("reply_to_message") or not (live or same_album):
            # подпись про РОББОКС, ответ на сообщение (черновик) или окна другого канала нет — файл РОББОКСа
            return None
        channel = find(channels, stored.get("channel", ""))
    else:
        channel = named
    if channel is None:
        return None
    keep = bool(stored) and stored.get("channel") == channel["id"] and (live or same_album)
    state[STATE_KEY] = _target(
        channel["id"], now,
        group=group or (stored.get("group", "") if keep else ""),
        count=int(stored.get("count") or 0) if keep else 0,
        notice=stored.get("notice") if keep else None,
    )  # fmt: skip
    # подписью клипа становится только явная форма «лыжи: что на записи»; попутные слова («вот ещё», «держи»)
    # на экран не идут — они сохраняются рядом заметкой для того, кто собирает выпуск
    caption = clip_caption(channel, text) if named else ""
    return dict(base, kind="channel_upload", channel=channel["id"], media=media, caption=caption,
                remark="" if caption else " ".join(text.split())[:320])


def extension(media: dict) -> str:
    """Расширение файла канала или пусто: принимаем фото, видео и музыку, остальное — честный отказ."""
    suffix = Path(media.get("name") or "").suffix.lower()
    kind = media.get("kind")
    if kind == "photo":
        return suffix if suffix in PHOTO_EXT else ".jpg"
    if kind in ("video", "animation"):
        return suffix if suffix in VIDEO_EXT else ".mp4"
    if kind == "audio":
        return suffix if suffix in AUDIO_EXT else ".mp3"
    if kind == "document" and suffix in PHOTO_EXT + VIDEO_EXT + AUDIO_EXT:
        return suffix
    return ""


def store(bot, channel: dict, media: dict, caption: str, message_id: int, remark: str = "", stem: str = "") -> tuple:
    """Скачать файл в папку канала. Возвращает (путь или None, «received» / «duplicate» / причина отказа).

    `caption` — подпись клипа (файл-спутник `.txt`, её покажет ролик); `remark` — попутные слова Шифу о файле
    (`.note.txt`, в ролик не идут); `stem` — имя файла без расширения (по умолчанию `telegram-<номер сообщения>`:
    у бота канала номера сообщений свои в каждом чате, ему нужно имя с номером чата)."""
    suffix = extension(media)
    if not suffix or not isinstance(message_id, int) or message_id <= 0 or not media.get("file_id"):
        return None, "такой файл для канала не беру: только фото, видео и музыка"
    root = channel["media"]
    if not root.is_dir():
        return None, f"папки медиатеки канала нет на хосте студии ({root})"
    if inbox.too_big(media):
        return None, (
            f"файл {inbox.mb(media['size'])}, а бот может скачать только до {inbox.mb(inbox.BOT_FILE_LIMIT)} "
            f"(лимит Bot API). Пришли покороче или положи файл на хост студии в {root / 'incoming'}"
        )
    folder = root / ("music" if suffix in AUDIO_EXT else "incoming")
    stem = stem or f"telegram-{message_id}"
    folder.mkdir(exist_ok=True)
    previous = next((path for path in sorted(folder.glob(stem + ".*")) if path.suffix.lower() != ".txt"), None)
    if previous is not None:
        return previous, "duplicate"
    final = folder / (stem + suffix)
    with tempfile.TemporaryDirectory(dir=folder, prefix=".upload-") as pending:
        path, reason = inbox.download(bot, media, Path(pending), message_id)
        if path is None:
            return None, reason
        if not 0 < path.stat().st_size <= inbox.BOT_FILE_LIMIT:
            return None, "файл пришёл пустым или больше лимита бота"
        path.replace(final)
    if caption and suffix not in AUDIO_EXT:
        # подпись клипа: её читает движок (файл-спутник с тем же именем)
        final.with_suffix(".txt").write_text(caption + "\n", encoding="utf-8")
    elif remark:
        final.with_name(stem + ".note.txt").write_text(remark + "\n", encoding="utf-8")
    return final, "received"


def notice_text(channel: dict, count: int, last: Path, own_bot: bool = False) -> str:
    where = "music" if last.suffix.lower() in AUDIO_EXT else "incoming"
    if own_bot:
        # бот самого канала: в нём нет РОББОКСа и нечего «переключать» — только что принято и куда легло
        return (
            f"Принято файлов: {count}. Последний — {last.name} ({inbox.mb(last.stat().st_size)}), лежит в {where}/ "
            f"медиатеки канала {channel['title']}. Людей на кадре проверим до публикации."
        )
    return (
        f"Для канала {channel['title']} принято файлов: {count}. Последний — {last.name} "
        f"({inbox.mb(last.stat().st_size)}), лежит в {where}/ его медиатеки. В черновики и музыку РОББОКСа "
        "не попадает; людей на кадре проверим до публикации. Не туда? Напиши «для роббокса» и пришли файл ещё раз."
    )


def request_job(bot, chat_id: int, channel_id: str, text: str, message_id: int, out=print, studio: bool = False) -> bool:
    """Записать слова хозяина канала. ``studio`` — просьбу разберёт модель студии (``studio_channel_agent``);
    иначе честно сказать, что сам бот её не выполняет и разберёт Визуал."""
    channel = find(load(), channel_id)
    if channel is None:
        bot.send_message(chat_id, f"Канала {channel_id} нет в реестре студии — просьбу не записал.", parse_mode=None)
        return False
    line = json.dumps({"at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()), "chat": chat_id, "message_id": message_id,
                       "text": text[:2000]}, ensure_ascii=False)  # fmt: skip
    try:
        with (channel["media"] / "requests.jsonl").open("a", encoding="utf-8") as handle:
            handle.write(line + "\n")
    except OSError as exc:
        out(f"[studio-channels] просьба не записана: {type(exc).__name__}")
        bot.send_message(
            chat_id, f"Не смог записать просьбу к каналу {channel['title']} — напиши её Визуалу напрямую.",
            parse_mode=None, reply_to=message_id,
        )  # fmt: skip
        return False
    if studio:
        bot.send_message(
            chat_id,
            f"Принял для канала {channel['title']}. Студия разбирает просьбу: посмотрит медиатеку и ответит здесь, "
            "а если нужен ролик — пришлёт черновик (обычно 2–4 минуты).",
            parse_mode=None,
            reply_to=message_id,
        )
        out(f"[studio-channels] {channel_id}: просьба из сообщения {message_id} — студии")
        return True
    bot.send_message(
        chat_id,
        f"Записал для канала {channel['title']}. Сам бот такие просьбы пока не выполняет — её разберёт Визуал "
        "и пришлёт новый черновик. Кнопки под черновиком работают как обычно; файл (трек, видео) можно прислать "
        "ответом на черновик.",
        parse_mode=None,
        reply_to=message_id,
    )
    out(f"[studio-channels] {channel_id}: записана просьба из сообщения {message_id}")
    return True


def job(bot, state_path: Path, chat_id: int, channel_id: str, media: dict, caption: str, message_id: int, out=print,
        remark: str = "", stem: str = "", state_key: str = STATE_KEY, own_bot: bool = False) -> bool:
    """Принять файл для канала и обновить одно сообщение-счётчик: альбом не засыпает чат ответами.

    Бот самого канала (``studio_channel_bot``) передаёт своё имя файла (``stem``), счётчик на каждый чат
    (``state_key``: у хозяев канала разные чаты с ботом) и ``own_bot`` — текст счётчика без РОББОКСа."""
    import studio_state as st

    channel = find(load(), channel_id)
    if channel is None:
        bot.send_message(chat_id, f"Канала {channel_id} нет в реестре студии — файл не принял.", parse_mode=None)
        return False
    try:
        path, result = store(bot, channel, media, caption, message_id, remark, stem=stem)
    except OSError as exc:
        out(f"[studio-channels] не принял файл: {type(exc).__name__}")
        path, result = None, "не получилось сохранить файл на хосте студии"
    if path is None:
        bot.send_message(
            chat_id, f"Для канала {channel['title']} не принял: {result}", parse_mode=None, reply_to=message_id
        )
        return False
    if result == "duplicate":
        out(f"[studio-channels] повтор сообщения {message_id}: файл уже лежит")
        return True
    with _NOTICE_LOCK:
        with st.state_transaction(state_path) as current:
            target = current.get(state_key) if isinstance(current.get(state_key), dict) else None
            if not target or target.get("channel") != channel_id:
                target = _target(channel_id, time.time())
            target["count"] = int(target.get("count") or 0) + 1
            current[state_key] = target
            count, notice = target["count"], target.get("notice")
        text = notice_text(channel, count, path, own_bot=own_bot)
        pause = NOTICE_INTERVAL - (time.monotonic() - _last_notice[0])
        if pause > 0:
            time.sleep(pause)
        edited = bot.edit_message_text(chat_id, notice, text, parse_mode=None) if notice else None
        lost = edited is not None and not edited.get("ok") and re.search(
            r"not found|can't be edited", str(edited.get("description") or ""), re.IGNORECASE
        )
        if edited is None or lost:
            # счётчика ещё нет или Шифу его удалил — новое сообщение; занятость Telegram (429) нового не плодит:
            # число догонит правка следующего файла
            reply = bot.send_message(chat_id, text, parse_mode=None)
            sent = (reply.get("result") or {}).get("message_id") if reply.get("ok") else None
            with st.state_transaction(state_path) as current:
                target = current.get(state_key) if isinstance(current.get(state_key), dict) else None
                if sent and target and target.get("channel") == channel_id:
                    target["notice"] = sent
        _last_notice[0] = time.monotonic()
    out(f"[studio-channels] {channel_id}: принят {path.name}")
    return True
