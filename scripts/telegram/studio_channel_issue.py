#!/usr/bin/env python3
"""Выпуск для другого канала (#6380): ролик из его медиатеки → черновик хозяевам с кнопками → публикация в его канал.

Канал описан в ``docker/studio/channels.json`` (``studio_channels``): кроме примет и папки медиатеки —
``profile`` и ``brand`` в движке feed-studio, ``folder`` (папка материала внутри медиатеки), ``count`` (клипов
в выпуске), ``publish_to`` (канал Telegram, где бот — администратор) и ``bot_token_env`` (свой бот канала).

    python3 scripts/telegram/studio_channel_issue.py run grishkoski              # собрать и прислать черновик
    python3 scripts/telegram/studio_channel_issue.py run grishkoski --dry-run    # собрать файлы, ничего не слать

Правила:
  * ролик собирает движок закреплённой версии (``docker/studio/feed-studio.json``): ``reel`` с ключом выпуска
    (ISO-неделя) и журналом показанного канала, затем ``render``; нет материала (код 3) — слот без черновика;
  * черновик с кнопками «Опубликовать в <канал>» и «Не выпускать» уходит ботом канала всем его хозяевам
    (``studio_channel_bot``: токен в секретах, хозяева — ``<media>/owners.json``); своего бота у канала нет —
    ботом студии в личку Шифу. В канал ролик уходит только кнопкой; нажал один хозяин — копии у остальных
    показывают итог и теряют кнопки;
  * публикация — тем же ботом, что прислал черновик, в ``publish_to``; после подтверждения Telegram выпуск
    записывается в журнал канала как ``published`` (клипы 21 сутки не повторяются), отказ — как ``rejected``;
  * на неделю — один выпуск: пока черновик недели ждёт решения, новый не собирается (``--replace`` заменяет его,
    старый черновик теряет кнопки); опубликованную неделю второй выпуск не повторяет — второй пост за неделю
    собирается с другим ``--key``; два запуска одного канала одновременно не идут;
  * файлы черновика, который ждёт кнопки, не пересобираются: каталог выпуска не переиспользуется, сухой прогон
    пишет в ``drafts/dry-run/`` — в канал уходит ровно то, что хозяева видели в черновике;
  * черновики, очередь и слоты РОББОКСа этот модуль не трогает.
"""

from __future__ import annotations

import argparse
import html
import json
import re
import subprocess
import sys
from contextlib import contextmanager
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable, List, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent))

import channel_lib as lib  # noqa: E402
import studio_channels as channels  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
CONFIG = REPO / "docker" / "studio" / "feed-studio.json"
STATE = REPO / "docker" / "studio" / "state.json"
NOTHING_TO_SHOW = 3  # код движка: в папке нет материала для выпуска
PUBLISHING_TTL = 15 * 60  # с: дольше публикация не длится — значит, студию прервали на полпути
OPEN_STATUSES = ("proposed", "publishing")  # выпуск ещё может уйти в канал
ISSUE_ID = re.compile(r"[A-Za-z0-9_-]{1,32}")
AUDIO_EXT = (".mp3", ".m4a", ".ogg", ".wav", ".flac", ".opus")
ACTIONS = ("publish", "reject")

Runner = Callable[..., subprocess.CompletedProcess]


class IssueError(RuntimeError):
    """Выпуск не собран или не отправлен: причина — в тексте, её видит Шифу или журнал крона."""


def load_config(path: Path = CONFIG) -> dict:
    return json.loads(Path(path).read_text(encoding="utf-8"))


def channel_of(channel_id: str, registry: Optional[list] = None) -> dict:
    """Запись канала, годная для выпуска: профиль и бренд в движке, папка материала."""
    channel = channels.find(channels.load() if registry is None else registry, channel_id)
    if channel is None:
        raise IssueError(f"канала {channel_id!r} нет в реестре docker/studio/channels.json")
    missing = [key for key in ("profile", "brand") if not channel.get(key)]
    if missing:
        raise IssueError(f"у канала {channel_id} в реестре нет полей: {', '.join(missing)}")
    return channel


def engine(cfg: dict, args: List[str], run: Runner = subprocess.run, timeout: int = 900) -> subprocess.CompletedProcess:
    """Команда движка ровно той версии, что закреплена в репозитории (как у роликов РОББОКСа)."""
    fs_dir = cfg["dir"]
    head = run(["git", "-C", fs_dir, "rev-parse", "HEAD"], capture_output=True, text=True, timeout=10).stdout.strip()
    if head != cfg["ref"]:
        if not (Path(fs_dir) / ".git").exists() and cfg.get("repo"):
            run(["git", "clone", "-q", cfg["repo"], fs_dir], check=True, timeout=120)
        run(["git", "-C", fs_dir, "fetch", "-q", "origin"], check=True, timeout=90)
        run(["git", "-C", fs_dir, "checkout", "-q", "--detach", cfg["ref"]], check=True, timeout=30)
    return run([sys.executable, "-m", "feedstudio.cli", *args], cwd=fs_dir, capture_output=True, text=True, timeout=timeout)


def same_week(state: dict, channel_id: str, key: str, statuses) -> list:
    """Выпуски канала с тем же ключом в нужных состояниях: [(имя, запись)] в порядке записи в состоянии."""
    found = []
    for issue_id, record in (state.get("issues") or {}).items():
        if not isinstance(record, dict) or record.get("status") not in statuses:
            continue
        if record.get("channel") == channel_id and record.get("key") == key:
            found.append((issue_id, record))
    return found


@contextmanager
def channel_lock(channel: dict):
    """Один выпуск канала за раз: крон и ручной запуск не соберут и не пришлют два черновика одновременно."""
    import fcntl

    handle = open(channel["media"] / ".issue.lock", "a+")
    try:
        fcntl.flock(handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        handle.close()
        raise IssueError("выпуск этого канала уже собирается — дождись его")
    try:
        yield
    finally:
        handle.close()


def issue_key(moment: datetime) -> str:
    """Ключ выпуска — ISO-неделя: пересборка в ту же неделю даёт тот же ролик, следующая неделя — другой."""
    return moment.strftime("%G-W%V")


def new_issue_id(channel_id: str, key: str, taken) -> str:
    """Короткое имя выпуска для кнопок (callback_data ≤ 64 байт): канал, неделя, номер попытки."""
    stem = f"{re.sub(r'[^A-Za-z0-9]', '', channel_id)[:14]}-{key.replace('-', '')}"
    number = 1
    while f"{stem}-{number}" in taken:
        number += 1
    return f"{stem}-{number}"


def music_of(channel: dict) -> Optional[Path]:
    folder = channel["media"] / "music"
    if folder.is_dir() and any(path.suffix.lower() in AUDIO_EXT for path in folder.iterdir() if path.is_file()):
        return folder
    return None


def build(cfg: dict, channel: dict, out_dir: Path, key: str, pick: str = "", title: str = "",
          run: Runner = subprocess.run, out=print, copy: Optional[Path] = None, music_brief: Optional[dict] = None,
          find_music=None) -> Optional[dict]:  # fmt: skip
    """Раскадровка, подпись и ролик выпуска в out_dir. None — материала нет (слот пропускается).

    ``copy`` — текст выпуска от редактора канала (``studio_channel_agent``): заголовок, подписи клипов, абзац
    поста; движок проверяет его сам (``reel --copy``). Музыка: свои MP3 хозяев (``music/``), а если их нет —
    студия подбирает трек сама (``studio_music_finder``; ``music_brief`` — настроение и слова поиска от редактора),
    и в пост добавляется строка с автором — её требует лицензия CC BY."""
    media = channel["media"]
    folder = media / str(channel.get("folder") or "incoming")
    out_dir.mkdir(parents=True, exist_ok=True)
    board, post, video = out_dir / "board.json", out_dir / "post.html", out_dir / "reel.mp4"
    args = [
        "reel", "--profile", str(channel["profile"]), "--folder", str(folder), "--out", str(board),
        "--caption-out", str(post), "--seed", key, "--ledger", str(media / "ledger.json"),
        "--count", str(int(channel.get("count") or 4)),
    ]  # fmt: skip
    if pick:
        args += ["--pick", pick]
    if title:
        args += ["--title", title]
    if copy is not None:
        args += ["--copy", str(copy)]
    made = engine(cfg, args, run=run)
    if made.returncode == NOTHING_TO_SHOW:
        out(f"[studio-issue] {channel['id']}: в {folder} нет материала для выпуска — слот без черновика")
        return None
    if made.returncode:
        raise IssueError(f"движок не собрал раскадровку (код {made.returncode}): {(made.stderr or '').strip()[-300:]}")
    out((made.stdout or "").strip())
    args = ["render", str(board), str(video), "--brand", str(channel["brand"]), "--assets", str(folder),
            "--workers", str(int(cfg.get("workers") or 4))]  # fmt: skip
    music, credit, source = music_of(channel), "", "own"
    if music is None:
        source = "none"
        import studio_music_finder as finder

        found = (find_music or finder.find)(channel, music_brief, out=out, call=finder.default_call())
        if found:
            (music, credit), source = found, "found"
    if music is not None:
        args += ["--music", str(music)]
    else:
        out(f"[studio-issue] {channel['id']}: музыки в {media / 'music'} нет и подобрать не вышло — ролик без звука")
    rendered = engine(cfg, args, run=run)
    if rendered.returncode or not video.is_file():
        raise IssueError(f"движок не собрал ролик (код {rendered.returncode}): {(rendered.stderr or '').strip()[-300:]}")
    out((rendered.stdout or "").strip())
    if credit:
        # автор трека — последней строкой поста: в черновике и в канале одинаково
        text = post.read_text(encoding="utf-8").rstrip()
        post.write_text(text + "\n\n" + html.escape(credit, quote=False) + "\n", encoding="utf-8")
    return {"board": board, "post": post, "video": video, "credit": credit, "music": source}


def problems(caption: str, video: Path) -> list:
    """Что не даст отправить выпуск: общие правила Telegram, без словаря тегов и запретов РОББОКСа."""
    found = list(lib.html_problems(caption))
    if lib.visible_length(caption) > lib.CAPTION_LIMIT:
        found.append(f"подпись длиннее {lib.CAPTION_LIMIT} знаков")
    if not video.is_file():
        found.append(f"нет файла ролика {video.name}")
    elif video.stat().st_size > lib.VIDEO_MAX_BYTES:
        found.append(f"ролик {video.stat().st_size} байт больше 50 МБ (sendVideo)")
    return found


def headed(head: str, post: str) -> str:
    """Шапка над текстом поста, если вместе они влезают в подпись; иначе — один пост (HTML не режем посередине)."""
    return head + "\n\n" + post if lib.visible_length(head + "\n\n" + post) <= lib.CAPTION_LIMIT else post


def _signed(by: str) -> str:
    """Кто нажал кнопку — в итоге черновика, когда хозяев несколько."""
    return f" · {html.escape(by)}" if by else ""


def draft_caption(channel: dict, key: str, post: str) -> str:
    """Подпись черновика: для какого канала выпуск и текст поста, как он уйдёт."""
    return headed(f"<b>Черновик для {html.escape(channel['title'])}</b> · выпуск {key} — в канал только кнопкой", post)


def keyboard(issue_id: str, channel: dict) -> dict:
    target = str(channel.get("publish_to") or channel["title"])
    return {
        "inline_keyboard": [
            [{"text": f"Опубликовать в {target}", "callback_data": f"studio:issue:{issue_id}:publish"}],
            [{"text": "Не выпускать", "callback_data": f"studio:issue:{issue_id}:reject"}],
        ]
    }


def ledger_add(cfg: dict, channel: dict, board: Path, status: str, run: Runner = subprocess.run, out=print) -> bool:
    """Запись выпуска в журнал показанного канала. Сбой журнала выпуск не отменяет, но в журнале крона виден."""
    done = engine(cfg, ["ledger", "add", str(board), "--ledger", str(channel["media"] / "ledger.json"), "--status", status],
                  run=run, timeout=60)  # fmt: skip
    if done.returncode:
        out(f"[studio-issue] журнал не записан ({status}): {(done.stderr or '').strip()[-200:]}")
    return not done.returncode


def copies(record: dict, chat_id: Optional[int] = None, message_id: Optional[int] = None) -> list:
    """Копии черновика у хозяев: [(чат, сообщение)]. Запись старого вида — одно сообщение в чате chat_id.

    Нажатое сообщение добавляется, даже если его нет в записи: итог показывается там, где нажали."""
    found = []
    for chat, message in (record.get("messages") or {}).items():
        if re.fullmatch(r"-?\d+", str(chat)) and isinstance(message, int):
            found.append((int(chat), message))
    single = record.get("chat") or chat_id
    if not found and isinstance(record.get("message_id"), int) and single:
        found.append((int(single), record["message_id"]))
    if chat_id and isinstance(message_id, int) and (int(chat_id), message_id) not in found:
        found.append((int(chat_id), message_id))
    return found


def deliver(bot, chats: list, video: Path, caption: str, keys: dict, file_id: str = "") -> tuple:
    """Черновик хозяевам: первому — загрузкой файла, остальным — тем же видео по file_id (без второй загрузки).

    Возвращает (сообщения {чат: номер}, file_id, ответ Telegram на первую доставку, отказы [(чат, причина)])."""
    messages, refused, first = {}, [], None
    for chat in chats:
        if file_id and hasattr(bot, "send_video_id"):
            reply = bot.send_video_id(chat, file_id, caption=caption, keyboard=keys)
        else:
            reply = bot.send_media(chat, video, caption=caption, keyboard=keys)
        message_id = (reply.get("result") or {}).get("message_id")
        if not reply.get("ok") or not isinstance(message_id, int) or message_id <= 0:
            refused.append((chat, reply.get("description") or "нет ответа"))
            continue
        messages[str(chat)] = message_id
        if first is None:
            first = reply
            file_id = file_id or (((reply.get("result") or {}).get("video") or {}).get("file_id") or "")
    return messages, file_id, first, refused


def _not_started(reasons: list) -> bool:
    """Бот не может написать первым: человек ещё не открыл бота канала и не нажал «Старт» (или остановил его)."""
    return any(re.search(r"initiate|chat not found|blocked|deactivated", str(reason), re.IGNORECASE) for reason in reasons)


def share(bot, state_path: Path, channel: dict, chat_id: int, out=print) -> list:
    """Новому хозяину — черновики канала, которые ждут решения, с теми же кнопками. Возвращает имена выпусков."""
    import studio_state as st

    if not state_path.exists():
        return []
    shared = []
    for issue_id, record in (st.load_state(state_path).get("issues") or {}).items():
        if not isinstance(record, dict) or record.get("channel") != channel["id"] or record.get("status") != "proposed":
            continue
        if record.get("via") != "channel" or str(chat_id) in (record.get("messages") or {}):
            continue  # черновик бота студии новому хозяину бот канала переслать не может: кнопки там чужие
        out_dir = Path(record.get("dir") or "")
        post = out_dir / "post.html"
        if not post.is_file():
            continue
        caption = draft_caption(channel, str(record.get("key") or ""), post.read_text(encoding="utf-8").strip())
        messages, file_id, _first, refused = deliver(
            bot, [chat_id], out_dir / "reel.mp4", caption, keyboard(issue_id, channel), file_id=record.get("file_id") or ""
        )
        if not messages:
            out(f"[studio-issue] {issue_id}: копия новому хозяину {chat_id} не ушла: {refused[-1][1] if refused else '?'}")
            continue
        with st.state_transaction(state_path) as state:
            current = (state.get("issues") or {}).get(issue_id)
            if isinstance(current, dict):
                current.setdefault("messages", {}).update(messages)
                current["file_id"] = current.get("file_id") or file_id
        shared.append(issue_id)
        out(f"[studio-issue] {issue_id}: копия черновика новому хозяину {chat_id}")
    return shared


def run_issue(bot, cfg: dict, channel: dict, state_path: Path, chat_id: int, dry_run: bool = False, key: str = "",
              pick: str = "", title: str = "", now: Optional[datetime] = None, run: Runner = subprocess.run,
              out=print, replace: bool = False, via: str = "studio", editors: Optional[dict] = None,
              legacy_chat: Optional[int] = None, copy: Optional[Path] = None,
              music_brief: Optional[dict] = None) -> Optional[str]:
    """Собрать выпуск и прислать черновик. Возвращает имя выпуска; None — материала нет, неделя занята или сухой прогон.

    ``chat_id`` — чат или список чатов хозяев; ``via`` — чей бот шлёт («studio» — бот студии, «channel» — бот
    канала); ``editors`` — боты по ``via`` для правки заменённого черновика, присланного другим ботом;
    ``legacy_chat`` — чат черновика старого вида, где номер чата не записан (по умолчанию — первый из chat_id)."""
    chats = [chat_id] if isinstance(chat_id, int) else [int(item) for item in chat_id or []]
    with channel_lock(channel):
        return _run_issue(bot, cfg, channel, state_path, chats, dry_run, key, pick, title, now, run, out, replace, via,
                          editors or {}, legacy_chat, copy, music_brief)  # fmt: skip


def _run_issue(bot, cfg, channel, state_path, chats, dry_run, key, pick, title, now, run, out, replace, via, editors,
               legacy_chat, copy=None, music_brief=None) -> Optional[str]:  # fmt: skip
    import studio_state as st

    moment = now or datetime.now(timezone.utc)
    key = key or issue_key(moment)
    snapshot = st.load_state(state_path) if state_path.exists() else {}
    taken = set(snapshot.get("issues") or {})
    published = same_week(snapshot, channel["id"], key, ("published",))
    waiting = same_week(snapshot, channel["id"], key, OPEN_STATUSES)
    if published and not dry_run:
        out(f"[studio-issue] {channel['id']}: выпуск {key} уже опубликован ({published[-1][0]}) — новый не собираю; "
            "второй пост за неделю — с другим --key")  # fmt: skip
        return None
    if waiting and not dry_run:
        if not replace:
            out(f"[studio-issue] {channel['id']}: черновик {waiting[-1][0]} на {key} ждёт решения — новый не собираю; "
                "заменить его — --replace")  # fmt: skip
            return None
        busy = [issue_id for issue_id, record in waiting if record.get("status") == "publishing"]
        if busy:
            raise IssueError(f"выпуск {busy[-1]} сейчас публикуется или публикация оборвалась — сначала проверь канал")
    drafts = channel["media"] / "drafts"
    # каталог черновика не переиспользуется: остатки оборванного запуска и чужие черновики не перезаписываются
    existing = {path.name for path in drafts.iterdir() if path.is_dir()} if drafts.is_dir() else set()
    issue_id = new_issue_id(channel["id"], key, taken | existing)
    # сухой прогон — в своей папке: файлы черновика, который ждёт кнопки, публикуются как есть и не должны меняться
    out_dir = drafts / "dry-run" / issue_id if dry_run else drafts / issue_id
    files = build(cfg, channel, out_dir, key, pick=pick, title=title, run=run, out=out, copy=copy,
                  music_brief=music_brief)  # fmt: skip
    if files is None:
        return None
    post = files["post"].read_text(encoding="utf-8").strip()
    found = problems(post, files["video"])
    if found:
        raise IssueError("выпуск не прошёл проверку: " + "; ".join(found))
    if dry_run:
        out(f"[studio-issue] dry-run: не отправляю и не пишу в журнал; выпуск — {out_dir}")
        return None
    if not chats:
        raise IssueError("некому прислать черновик: у канала нет хозяев")
    messages, file_id, reply, refused = deliver(
        bot, chats, files["video"], draft_caption(channel, key, post), keyboard(issue_id, channel)
    )
    for chat, reason in refused:
        out(f"[studio-issue] {channel['id']}: черновик не дошёл до чата {chat}: {reason}")
    if not messages:
        hint = ""
        if via == "channel" and _not_started([reason for _, reason in refused]):
            hint = " — бот канала не может написать первым: хозяину нужно открыть бота канала и нажать «Старт»"
        raise IssueError(f"Telegram не подтвердил черновик: {refused[-1][1] if refused else 'нет ответа'}{hint}")
    first_chat, message_id = next(iter(messages.items()))
    replaced = []
    with st.state_transaction(state_path) as state:
        for old_id, record in same_week(state, channel["id"], key, ("proposed",)):
            record.update(status="superseded", superseded_by=issue_id)
            replaced.append((old_id, dict(record)))
        state.setdefault("issues", {})[issue_id] = {
            "channel": channel["id"], "key": key, "dir": str(out_dir), "status": "proposed",
            "message_id": message_id, "chat": int(first_chat), "messages": messages, "via": via, "file_id": file_id,
            "at": st.now_iso(), "music": files.get("credit") or "", "music_source": files.get("music") or "none",
        }  # fmt: skip
    for old_id, old in replaced:
        # прежний черновик недели теряет кнопки: опубликовать неделю дважды нельзя
        old_post = Path(old.get("dir") or "") / "post.html"
        old_text = old_post.read_text(encoding="utf-8").strip() if old_post.is_file() else ""
        old_via = old.get("via") or "studio"
        editor = bot if old_via == via else editors.get(old_via)
        if editor is None:
            out(f"[studio-issue] {channel['id']}: черновик {old_id} прислан другим ботом ({old_via}) — его кнопки "
                "остаются, но опубликовать он уже не даст")  # fmt: skip
        else:
            for chat, old_message in copies(old, legacy_chat or chats[0]):
                editor.edit_message_caption(chat, old_message, headed(f"<b>Заменён</b> черновиком {issue_id}", old_text))
        out(f"[studio-issue] {channel['id']}: черновик {old_id} заменён черновиком {issue_id}")
    ledger_add(cfg, channel, files["board"], "delivered", run=run, out=out)
    who = "хозяев канала" if via == "channel" else "Шифу"
    shown = ", ".join(f"{chat}: {number}" for chat, number in messages.items())
    out(f"[studio-issue] {channel['id']}: черновик {issue_id} у {who} — {len(messages)} из {len(chats)} "
        f"(сообщения {shown}); публикация — кнопкой")  # fmt: skip
    receipt = lib.video_receipt((reply.get("result") or {}).get("video"), lib.video_meta(files["video"]))
    if receipt:
        out(f"[studio-issue] {receipt}")
    return issue_id


def _refusal(description: str, target: str) -> str:
    """Причина отказа Telegram человеческими словами: чаще всего бот не администратор канала."""
    low = (description or "").lower()
    if "chat not found" in low or "not a member" in low or "not enough rights" in low or "administrator" in low or "forbidden" in low:
        return (
            f"Telegram не дал опубликовать в {target}: бот, который прислал этот черновик, там не администратор "
            f"с правом публикации ({description}). Добавь бота в администраторы канала и нажми кнопку ещё раз."
        )
    return f"Telegram не принял публикацию в {target}: {description or 'нет ответа'}. Черновик остаётся, кнопку можно нажать ещё раз."


def button_job(bot, state_path: Path, issue_id: str, action: str, chat_id: int, message_id: Optional[int], out=print,
               transport=None, cfg: Optional[dict] = None, registry: Optional[list] = None,
               run: Runner = subprocess.run, by: str = "") -> bool:
    """Кнопка хозяина под черновиком выпуска: публикация в канал или отказ. Долгая работа — вне замка состояния.

    Итог показывается во всех копиях черновика (у каждого хозяина своя), ``by`` — кто нажал."""
    import studio_state as st

    if action not in ACTIONS or not ISSUE_ID.fullmatch(issue_id or ""):
        bot.send_message(chat_id, "Непонятная кнопка выпуска.", parse_mode=None)
        return False
    stalled, blocked = False, ""
    with st.state_transaction(state_path) as state:
        record = (state.get("issues") or {}).get(issue_id)
        status = (record or {}).get("status")
        started = st.parse_iso((record or {}).get("publishing_at") or "")
        if status == "publishing" and (started is None or (datetime.now(timezone.utc) - started).total_seconds() > PUBLISHING_TTL):
            # студию прервали посреди публикации: ушёл ли пост, знает только канал — решает человек
            record["status"], stalled = "proposed", True
        elif record and status == "proposed":
            done = [other for other, _ in same_week(state, record.get("channel"), record.get("key"), ("published",))]
            if action == "publish" and done:
                blocked = done[-1]  # неделя уже вышла другим выпуском: второй раз не публикуем
            else:
                record["status"] = "publishing" if action == "publish" else "rejected"
                record["publishing_at"] = st.now_iso()
            record = dict(record)
    if record is None:
        bot.send_message(chat_id, f"Выпуска {issue_id} уже нет в списке черновиков.", parse_mode=None)
        return False
    if blocked:
        bot.send_message(
            chat_id,
            f"Выпуск недели {record.get('key')} уже опубликован ({blocked}) — {issue_id} второй раз не публикую. "
            "Нужен второй пост за неделю — собери выпуск с другим ключом.",
            parse_mode=None,
        )
        return False
    if stalled:
        bot.send_message(
            chat_id,
            f"Прошлая публикация выпуска {issue_id} оборвалась на полпути. Проверь канал: если поста там нет — "
            "нажми кнопку ещё раз, если есть — «Не выпускать», чтобы не вышел дубль.",
            parse_mode=None,
        )
        return False
    if status != "proposed":
        said = {
            "published": "уже опубликован", "rejected": "уже снят", "publishing": "публикуется прямо сейчас",
            "superseded": f"заменён черновиком {record.get('superseded_by') or 'поновее'} — публикуй его",
        }  # fmt: skip
        bot.send_message(chat_id, f"Выпуск {issue_id} {said.get(status, status)}.", parse_mode=None)
        return False
    cfg = cfg or load_config()
    out_dir = Path(record["dir"])
    post = (out_dir / "post.html").read_text(encoding="utf-8").strip()
    try:
        channel = channel_of(record["channel"], registry)
    except IssueError as error:
        channel = None
        reason = str(error)
    if action == "reject":
        if channel is not None:
            ledger_add(cfg, channel, out_dir / "board.json", "rejected", run=run, out=out)
        for chat, number in copies(record, chat_id, message_id):
            bot.edit_message_caption(chat, number, headed(f"<b>Не выпускаем</b> · {issue_id}{_signed(by)}", post))
        out(f"[studio-issue] {issue_id}: снят ({by or 'хозяин'})")
        return True
    target = str((channel or {}).get("publish_to") or "")
    video = out_dir / "reel.mp4"
    if channel is None or not target:
        reason = reason if channel is None else f"у канала {record['channel']} в реестре не задан publish_to"
        answer = f"Опубликовать некуда: {reason}."
        sent = {"ok": False}
    else:
        found = problems(post, video)
        if found:
            answer, sent = "Выпуск не прошёл проверку перед публикацией: " + "; ".join(found), {"ok": False}
        else:
            params = {"chat_id": target, "caption": post, "parse_mode": "HTML", "supports_streaming": True}
            params.update(lib.video_meta(video))
            files = {"video": video}
            cover = lib.video_cover(video)
            if cover is not None:
                params["cover"] = "attach://cover"
                files["cover"] = cover
            sent = (transport or lib.DirectTransport(token=bot.token))("sendVideo", params, files)
            answer = "" if sent.get("ok") else _refusal(sent.get("description", ""), target)
    with st.state_transaction(state_path) as state:
        current = (state.get("issues") or {}).get(issue_id)
        if current:
            current["status"] = "published" if sent.get("ok") else "proposed"
            if sent.get("ok"):
                current["published_message_id"] = sent.get("message_id")
                current["published_at"] = st.now_iso()
    if not sent.get("ok"):
        bot.send_message(chat_id, answer, parse_mode=None)
        out(f"[studio-issue] {issue_id}: не опубликован — {answer[:120]}")
        return False
    ledger_add(cfg, channel, out_dir / "board.json", "published", run=run, out=out)
    for chat, number in copies(record, chat_id, message_id):
        head = f"<b>Опубликовано в {html.escape(target)}</b> · {issue_id}{_signed(by)}"
        bot.edit_message_caption(chat, number, headed(head, post))
    out(f"[studio-issue] {issue_id}: опубликован в {target}, сообщение {sent.get('message_id')}")
    receipt = lib.video_receipt(sent.get("video"), lib.video_meta(video))
    if receipt:
        out(f"[studio-issue] {receipt}")
    return True


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("command", choices=["run"])
    ap.add_argument("channel")
    ap.add_argument("--dry-run", action="store_true", help="собрать файлы выпуска, не отправлять и не писать в журнал")
    ap.add_argument("--key", default="", help="ключ выпуска (по умолчанию — ISO-неделя)")
    ap.add_argument("--pick", default="", help="клипы по порядку, как у feedstudio reel --pick")
    ap.add_argument("--title", default="", help="заголовок выпуска вместо очередного из профиля")
    ap.add_argument("--replace", action="store_true", help="заменить черновик этой недели, который ждёт решения")
    ap.add_argument("--state", type=Path, default=STATE)
    args = ap.parse_args(argv)
    import channel_studio as cs
    import studio_channel_bot as bots

    try:
        channel = channel_of(args.channel)
        bot, chats, via, editors = None, [cs.SHIFU_CHAT_ID], "studio", {}
        if not args.dry_run:
            studio = _studio_bot(cs)
            own, owners = bots.delivery(channel)
            editors = {"studio": studio, "channel": own}
            if own is not None:
                # у канала свой бот: черновик всем хозяевам канала, кнопки и публикация — этим ботом
                bot, chats, via = own, owners, "channel"
            elif studio is not None:
                bot = studio
            else:
                raise IssueError("ни своего бота у канала, ни TG_STUDIO_BOT_TOKEN — черновик прислать некому")
        run_issue(bot, load_config(), channel, args.state, chats, dry_run=args.dry_run, key=args.key,
                  pick=args.pick, title=args.title, replace=args.replace, via=via, editors=editors,
                  legacy_chat=cs.SHIFU_CHAT_ID)  # fmt: skip
    except (IssueError, OSError, subprocess.SubprocessError) as error:
        print(f"[studio-issue] {args.channel}: {error}", file=sys.stderr)
        return 1
    return 0


def _studio_bot(cs):
    """Бот студии или None, если его токена нет: черновик тогда шлёт только бот канала."""
    try:
        return cs.StudioBot()
    except RuntimeError:
        return None


if __name__ == "__main__":
    sys.exit(main())
