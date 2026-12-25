#!/usr/bin/env python3
"""Планировщик канала @robbox_project: публикует следующий одобренный пост из docs/channel/queue/.

Берёт пост со статусом `approved` и самым ранним наступившим `not_before` (при равных — меньший номер), если с
прошлой публикации прошло не меньше 48 часов. Публикует через бота в контейнере telegram-bot на Sound Pi и
записывает в front matter `status: posted`, `message_id`, `posted_at`. Правки файла коммитит координатор.

    python -X utf8 scripts/telegram/channel_post.py --dry-run
    python -X utf8 scripts/telegram/channel_post.py --preview-all     # показать все посты вслух, ничего не слать
    python -X utf8 scripts/telegram/channel_post.py                   # боевой режим
    python -X utf8 scripts/telegram/channel_post.py --backfill        # разово: все approved подряд (пустой канал)
    python -X utf8 scripts/telegram/channel_post.py --send-draft 3    # заготовка поста 003 в личку Шифу
    python -X utf8 scripts/telegram/channel_post.py --republish-from 2 --extra-ids 3:8 [--dry-run]
        # чистка канала: deleteMessage у постов >= 2 (с доп. сообщениями), затем публикация заново по порядку

Правила — docs/process/telegram-channel.md. Токен остаётся в контейнере.
"""
from __future__ import annotations

import argparse
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Optional

sys.path.insert(0, str(Path(__file__).resolve().parent))
import channel_lib as lib  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
BACKFILL_PAUSE_S = 20.0


def run(
    queue_dir: Path,
    repo_root: Path,
    now: datetime,
    transport: Optional[lib.Transport],
    dry_run: bool,
    out=print,
) -> int:
    posts = lib.load_queue(queue_dir)
    choice = lib.next_post(posts, now)
    if choice.post is None:
        # Пропуск — не ошибка: код 0. Причину называем настоящую (нет одобренных / рано по сроку / пауза 48 ч).
        out(lib.skip_text(choice, now))
        return 0
    return 0 if publish_post(choice.post, repo_root, now, transport, dry_run, out) else 1


def publish_post(post: lib.Post, repo_root: Path, now: datetime, transport, dry_run: bool, out=print) -> bool:
    """Проверить, показать и (не в dry-run) отправить один пост; True — всё в порядке."""
    problems = lib.validate(post, repo_root)
    if problems:
        out(f"{post.name}: не публикую, проблемы:")
        for p in problems:
            out(f"  - {p}")
        return False
    method, params, media = lib.build_publish_request(post, repo_root)
    out(f"{'DRY-RUN: было бы отправлено' if dry_run else 'Отправляю'} {post.name}")
    out(lib.describe(method, params, media))
    if dry_run:
        return True
    result = transport(method, params, media)
    ids = lib.sent_ids(result) if result.get("ok") else []
    if not ids:
        out(f"Telegram не принял пост: {result.get('description')}")
        return False
    updates = {"status": "posted", "message_id": ids[0], "posted_at": now.isoformat()}
    if len(ids) > 1:
        updates["extra_message_ids"] = ",".join(str(i) for i in ids[1:])
    lib.set_front_matter(post.path, **updates)
    shown = f"{ids[0]} + {ids[1:]}" if len(ids) > 1 else str(ids[0])
    out(f"Опубликовано, message_id={shown}; {post.name} помечен posted (закоммить правку)")
    video = media.get("video") if isinstance(media, dict) else media
    if method == "sendVideo" and video is not None:
        receipt = lib.video_receipt(result.get("video"), lib.video_meta(Path(video)))
        if receipt:
            out(receipt)
    return True


def backfill(
    queue_dir: Path,
    repo_root: Path,
    transport,
    dry_run: bool,
    pause_s: float = BACKFILL_PAUSE_S,
    sleep=time.sleep,
    clock=lambda: datetime.now(timezone.utc),
    out=print,
) -> int:
    """Разовое наполнение пустого канала: все approved подряд (по номеру: от знакомства к свежему).

    Без правила 48 ч и без not_before. Сначала проверяются ВСЕ посты: хоть один с проблемой — не шлём ничего.
    Останавливается на первой ошибке Telegram, уже отправленные остаются posted.
    """
    posts = [p for p in lib.load_queue(queue_dir) if p.status == "approved"]
    if not posts:
        out("Нечего наполнять: нет approved-постов")
        return 0
    bad = {p.name: lib.validate(p, repo_root) for p in posts}
    bad = {k: v for k, v in bad.items() if v}
    if bad:
        for name, problems in bad.items():
            out(f"{name}: не наполняю, проблемы: " + "; ".join(problems))
        return 1
    for i, post in enumerate(posts):
        if not publish_post(post, repo_root, clock(), transport, dry_run, out):
            return 1
        if i < len(posts) - 1 and not dry_run:
            out(f"пауза {pause_s:g} с")
            sleep(pause_s)
    return 0


def parse_extra_ids(items: list) -> dict:
    """`3:8` или `3:8,9` (номер поста : message_id доп. сообщений), флаг можно повторять."""
    out: dict = {}
    for item in items or []:
        for chunk in item.split(";"):
            num, _, ids = chunk.partition(":")
            if not num.strip().isdigit() or not ids.strip():
                raise ValueError(f"--extra-ids ждёт N:ID[,ID], а не {chunk!r}")
            out.setdefault(int(num), []).extend(int(x) for x in ids.replace(",", " ").split())
    return out


def republish_from(
    queue_dir: Path,
    repo_root: Path,
    first: int,
    extra_ids: dict,
    transport,
    dry_run: bool,
    pause_s: float = BACKFILL_PAUSE_S,
    sleep=time.sleep,
    clock=lambda: datetime.now(timezone.utc),
    out=print,
) -> int:
    """Чистка канала: удалить опубликованные посты с номерами >= first (с доп. сообщениями) и выложить заново.

    deleteMessage работает только для сообщений моложе 48 ч: не вышло удалить — стоп и ошибка, ничего не
    публикуется. Сначала проверяются ВСЕ посты к публикации. Пост, у которого удалено всё, сбрасывается в approved
    (message_id, extra_message_ids и posted_at очищаются), поэтому повторный запуск продолжит с места остановки.
    """
    posts = [p for p in lib.load_queue(queue_dir) if lib.number_of(p) >= first]
    to_publish = [p for p in posts if p.status in ("approved", "posted")]
    bad = {p.name: lib.validate(p, repo_root) for p in to_publish}
    bad = {k: v for k, v in bad.items() if v}
    if bad:
        for name, problems in bad.items():
            out(f"{name}: не перезаливаю, проблемы: " + "; ".join(problems))
        return 1
    for p in posts:
        if p.status == "draft":
            out(f"{p.name}: draft, пропускаю")
    doomed = []
    for p in to_publish:
        if p.status != "posted":
            continue
        ids = ([p.message_id] if p.message_id else []) + p.extra_message_ids + extra_ids.get(lib.number_of(p), [])
        ids = list(dict.fromkeys(ids))
        if not ids:
            out(f"{p.name}: posted, но message_id неизвестен: не знаю, что удалять")
            return 1
        doomed.append((p, ids))
    for num in extra_ids:
        if not any(lib.number_of(p) == num for p, _ in doomed):
            out(f"--extra-ids {num}: поста {num:03d} среди опубликованных (posted) с номером >= {first} нет")
            return 1
    for p, ids in doomed:
        for mid in ids:
            params = {"chat_id": lib.CHANNEL_ID, "message_id": mid}
            out(f"{'DRY-RUN: было бы удалено' if dry_run else 'Удаляю'} {p.name}: deleteMessage {mid}")
            if dry_run:
                continue
            result = transport("deleteMessage", params, None)
            if not result.get("ok"):
                out(
                    f"deleteMessage {mid} ({p.name}) не вышел: {result.get('description')}. "
                    "Останавливаюсь (удалять можно только сообщения моложе 48 ч); публикации не было."
                )
                return 1
        if not dry_run:
            lib.set_front_matter(p.path, status="approved", message_id="", extra_message_ids="", posted_at="")
    if dry_run:
        # публикуем по свежему состоянию: у posted-постов в dry-run файл не менялся, показываем те же запросы
        for p in to_publish:
            method, params, media = lib.build_publish_request(p, repo_root)
            out(f"DRY-RUN: было бы отправлено {p.name}")
            out(lib.describe(method, params, media))
        return 0
    fresh = [p for p in lib.load_queue(queue_dir) if lib.number_of(p) >= first and p.status == "approved"]
    for i, post in enumerate(fresh):
        if not publish_post(post, repo_root, clock(), transport, dry_run, out):
            return 1
        if i < len(fresh) - 1:
            out(f"пауза {pause_s:g} с")
            sleep(pause_s)
    return 0


def preview_all(queue_dir: Path, repo_root: Path, out=print) -> int:
    bad = 0
    for post in lib.load_queue(queue_dir):
        out(f"=== {post.name} [{post.status}] не раньше {post.not_before.isoformat()}")
        method, params, media = lib.build_publish_request(post, repo_root)
        out(lib.describe(method, params, media))
        problems = lib.validate(post, repo_root)
        for p in problems:
            out(f"  !! {p}")
        bad += bool(problems)
        out("")
    out(f"Постов с проблемами: {bad}")
    return 1 if bad else 0


def send_draft(
    queue_dir: Path, repo_root: Path, number: int, transport: Optional[lib.Transport], dry_run: bool, out=print
) -> int:
    """Путь 2: готовая заготовка поста в личку Шифу. Он пересылает её в канал и ставит время в приложении.

    В Bot API нет отложенной отправки (проверено по документации 06.11.2026, версия 10.3), а userbot через аккаунт
    Шифу запрещён. Сообщение-заготовка — тот же текст в той же разметке и тот же файл, что ушли бы в канал.
    """
    matches = [p for p in lib.load_queue(queue_dir) if p.name.startswith(f"{number:03d}-")]
    if not matches:
        out(f"нет поста с номером {number:03d}")
        return 1
    post = matches[0]
    problems = lib.validate(post, repo_root)
    if problems:
        out(f"{post.name}: заготовку не шлю, проблемы:")
        for p in problems:
            out(f"  - {p}")
        return 1
    slot = post.not_before.astimezone(lib.SHIFU_TZ)
    note = (
        f"Заготовка {post.name}. Переслать в канал @robbox_project со скрытым именем отправителя "
        f"(«Скрыть имя автора»), затем долгий тап по кнопке отправки → «Отправить позже» на "
        f"{slot:%d.%m.%Y %H:%M} (GMT+1). Когда поставишь время, скажи координатору: он пометит пост posted."
    )
    steps = [lib.build_publish_request(post, repo_root, chat_id=lib.DRAFT_CHAT_ID)]
    steps.append(("sendMessage", {"chat_id": lib.DRAFT_CHAT_ID, "text": note}, None))
    for method, params, media in steps:
        out(f"{'DRY-RUN: было бы отправлено Шифу' if dry_run else 'Шлю Шифу'}")
        out(lib.describe(method, params, media))
        if dry_run:
            continue
        result = transport(method, params, media)
        if not result.get("ok"):
            out(f"Telegram не принял заготовку: {result.get('description')}")
            return 1
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dry-run", action="store_true", help="напечатать, что было бы отправлено, и ничего не слать")
    ap.add_argument("--preview-all", action="store_true", help="показать все посты очереди (dry-run, любой статус)")
    ap.add_argument(
        "--send-draft", type=int, metavar="N", help="прислать Шифу в личку заготовку поста N (путь без планировщика)"
    )
    ap.add_argument(
        "--backfill",
        action="store_true",
        help="разовое наполнение пустого канала: все approved подряд с паузой ~20 с, без правила 48 ч и not_before",
    )
    ap.add_argument(
        "--republish-from",
        type=int,
        metavar="N",
        help="удалить (deleteMessage, моложе 48 ч) опубликованные посты с номерами >= N с их доп. сообщениями "
        "и выложить заново по порядку, как --backfill",
    )
    ap.add_argument(
        "--extra-ids",
        action="append",
        metavar="N:ID[,ID]",
        help="message_id доп. сообщений поста N, если их нет в front matter (extra_message_ids); флаг можно повторять",
    )
    ap.add_argument("--queue", type=Path, default=REPO / "docs" / "channel" / "queue")
    ap.add_argument("--now", help="подменить текущее время (ISO, UTC) — для проверки расписания")
    ap.add_argument("--robot", default="ros2@10.1.1.22")
    ap.add_argument(
        "--transport",
        choices=("robot", "direct"),
        default="robot",
        help="robot — через контейнер telegram-bot на Sound Pi (по умолчанию); direct — через токен студии "
        "(TG_STUDIO_BOT_TOKEN), когда робот недоступен",
    )
    args = ap.parse_args()
    if args.send_draft is not None:
        transport = None if args.dry_run else lib.make_transport(args.transport, args.robot)
        return send_draft(args.queue, REPO, args.send_draft, transport, args.dry_run)
    if args.republish_from is not None:
        transport = None if args.dry_run else lib.make_transport(args.transport, args.robot)
        return republish_from(
            args.queue, REPO, args.republish_from, parse_extra_ids(args.extra_ids), transport, args.dry_run
        )
    if args.backfill:
        transport = None if args.dry_run else lib.make_transport(args.transport, args.robot)
        return backfill(args.queue, REPO, transport, args.dry_run)
    if args.preview_all:
        return preview_all(args.queue, REPO)
    now = datetime.fromisoformat(args.now.replace("Z", "+00:00")) if args.now else datetime.now(timezone.utc)
    transport = None if args.dry_run else lib.make_transport(args.transport, args.robot)
    return run(args.queue, REPO, now, transport, args.dry_run)


if __name__ == "__main__":
    sys.exit(main())
