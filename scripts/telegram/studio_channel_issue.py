#!/usr/bin/env python3
"""Выпуск для другого канала (#6380): ролик из его медиатеки → черновик Шифу с кнопками → публикация в его канал.

Канал описан в ``docker/studio/channels.json`` (``studio_channels``): кроме примет и папки медиатеки —
``profile`` и ``brand`` в движке feed-studio, ``folder`` (папка материала внутри медиатеки), ``count`` (клипов
в выпуске) и ``publish_to`` (канал Telegram, где бот студии — администратор).

    python3 scripts/telegram/studio_channel_issue.py run grishkoski              # собрать и прислать черновик
    python3 scripts/telegram/studio_channel_issue.py run grishkoski --dry-run    # собрать файлы, ничего не слать

Правила:
  * ролик собирает движок закреплённой версии (``docker/studio/feed-studio.json``): ``reel`` с ключом выпуска
    (ISO-неделя) и журналом показанного канала, затем ``render``; нет материала (код 3) — слот без черновика;
  * черновик — в личку Шифу с кнопками «Опубликовать в <канал>» и «Не выпускать»; в канал уходит только кнопкой;
  * публикация — тем же ботом в ``publish_to``; после подтверждения Telegram выпуск записывается в журнал
    канала как ``published`` (клипы 21 сутки не повторяются), отказ — как ``rejected``;
  * на неделю — один выпуск: пока черновик недели ждёт решения, новый не собирается (``--replace`` заменяет его,
    старый черновик теряет кнопки); опубликованную неделю второй выпуск не повторяет — второй пост за неделю
    собирается с другим ``--key``; два запуска одного канала одновременно не идут;
  * файлы черновика, который ждёт кнопки, не пересобираются: каталог выпуска не переиспользуется, сухой прогон
    пишет в ``drafts/dry-run/`` — в канал уходит ровно то, что Шифу видел в личке;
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
          run: Runner = subprocess.run, out=print) -> Optional[dict]:
    """Раскадровка, подпись и ролик выпуска в out_dir. None — материала нет (слот пропускается)."""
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
    made = engine(cfg, args, run=run)
    if made.returncode == NOTHING_TO_SHOW:
        out(f"[studio-issue] {channel['id']}: в {folder} нет материала для выпуска — слот без черновика")
        return None
    if made.returncode:
        raise IssueError(f"движок не собрал раскадровку (код {made.returncode}): {(made.stderr or '').strip()[-300:]}")
    out((made.stdout or "").strip())
    args = ["render", str(board), str(video), "--brand", str(channel["brand"]), "--assets", str(folder),
            "--workers", str(int(cfg.get("workers") or 4))]  # fmt: skip
    music = music_of(channel)
    if music is not None:
        args += ["--music", str(music)]
    else:
        out(f"[studio-issue] {channel['id']}: музыки в {media / 'music'} нет — ролик без звука")
    rendered = engine(cfg, args, run=run)
    if rendered.returncode or not video.is_file():
        raise IssueError(f"движок не собрал ролик (код {rendered.returncode}): {(rendered.stderr or '').strip()[-300:]}")
    out((rendered.stdout or "").strip())
    return {"board": board, "post": post, "video": video}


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


def run_issue(bot, cfg: dict, channel: dict, state_path: Path, chat_id: int, dry_run: bool = False, key: str = "",
              pick: str = "", title: str = "", now: Optional[datetime] = None, run: Runner = subprocess.run,
              out=print, replace: bool = False) -> Optional[str]:
    """Собрать выпуск и прислать черновик. Возвращает имя выпуска; None — материала нет, неделя занята или сухой прогон."""
    with channel_lock(channel):
        return _run_issue(bot, cfg, channel, state_path, chat_id, dry_run, key, pick, title, now, run, out, replace)


def _run_issue(bot, cfg, channel, state_path, chat_id, dry_run, key, pick, title, now, run, out, replace) -> Optional[str]:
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
    files = build(cfg, channel, out_dir, key, pick=pick, title=title, run=run, out=out)
    if files is None:
        return None
    post = files["post"].read_text(encoding="utf-8").strip()
    found = problems(post, files["video"])
    if found:
        raise IssueError("выпуск не прошёл проверку: " + "; ".join(found))
    if dry_run:
        out(f"[studio-issue] dry-run: не отправляю и не пишу в журнал; выпуск — {out_dir}")
        return None
    reply = bot.send_media(chat_id, files["video"], caption=draft_caption(channel, key, post), keyboard=keyboard(issue_id, channel))
    message_id = (reply.get("result") or {}).get("message_id")
    if not reply.get("ok") or not isinstance(message_id, int) or message_id <= 0:
        raise IssueError(f"Telegram не подтвердил черновик: {reply.get('description', '')}")
    replaced = []
    with st.state_transaction(state_path) as state:
        for old_id, record in same_week(state, channel["id"], key, ("proposed",)):
            record.update(status="superseded", superseded_by=issue_id)
            replaced.append((old_id, record.get("message_id"), record.get("dir") or ""))
        state.setdefault("issues", {})[issue_id] = {
            "channel": channel["id"], "key": key, "dir": str(out_dir), "status": "proposed",
            "message_id": message_id, "at": st.now_iso(),
        }  # fmt: skip
    for old_id, old_message, old_dir in replaced:
        # прежний черновик недели теряет кнопки: опубликовать неделю дважды нельзя
        old_post = Path(old_dir) / "post.html"
        old_text = old_post.read_text(encoding="utf-8").strip() if old_post.is_file() else ""
        if old_message:
            bot.edit_message_caption(chat_id, old_message, headed(f"<b>Заменён</b> черновиком {issue_id}", old_text))
        out(f"[studio-issue] {channel['id']}: черновик {old_id} заменён черновиком {issue_id}")
    ledger_add(cfg, channel, files["board"], "delivered", run=run, out=out)
    out(f"[studio-issue] {channel['id']}: черновик {issue_id} у Шифу (сообщение {message_id}); публикация — кнопкой")
    receipt = lib.video_receipt((reply.get("result") or {}).get("video"), lib.video_meta(files["video"]))
    if receipt:
        out(f"[studio-issue] {receipt}")
    return issue_id


def _refusal(description: str, target: str) -> str:
    """Причина отказа Telegram человеческими словами: чаще всего бот не администратор канала."""
    low = (description or "").lower()
    if "chat not found" in low or "not a member" in low or "not enough rights" in low or "administrator" in low or "forbidden" in low:
        return (
            f"Telegram не дал опубликовать в {target}: бот студии там не администратор с правом публикации "
            f"({description}). Добавь бота в администраторы канала и нажми кнопку ещё раз."
        )
    return f"Telegram не принял публикацию в {target}: {description or 'нет ответа'}. Черновик остаётся, кнопку можно нажать ещё раз."


def button_job(bot, state_path: Path, issue_id: str, action: str, chat_id: int, message_id: Optional[int], out=print,
               transport=None, cfg: Optional[dict] = None, registry: Optional[list] = None,
               run: Runner = subprocess.run) -> bool:
    """Кнопка Шифу под черновиком выпуска: публикация в канал или отказ. Долгая работа — вне замка состояния."""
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
        if message_id:
            bot.edit_message_caption(chat_id, message_id, headed(f"<b>Не выпускаем</b> · {issue_id}", post))
        out(f"[studio-issue] {issue_id}: снят Шифу")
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
    if message_id:
        bot.edit_message_caption(chat_id, message_id, headed(f"<b>Опубликовано в {html.escape(target)}</b> · {issue_id}", post))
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

    try:
        channel = channel_of(args.channel)
        bot = None if args.dry_run else cs.StudioBot()
        run_issue(bot, load_config(), channel, args.state, cs.SHIFU_CHAT_ID, dry_run=args.dry_run, key=args.key,
                  pick=args.pick, title=args.title, replace=args.replace)
    except (IssueError, OSError, subprocess.SubprocessError) as error:
        print(f"[studio-issue] {args.channel}: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
