#!/usr/bin/env python3
"""Медиатека сюжетов: новые записи → лист кадров → полный отрезок → решение владельца.

Клипы режет движок feed-studio (`library-scan`: окна по главам из субтитров `<видео>.srt` или по склейкам,
`privacy: check`) в медиатеке на хосте студии (`media` в docker/studio/feed-studio.json, папка `incoming/`).
Под полным отрезком — «Показывать» (`library-set --privacy ok`): лица и имена
в кадре решает человек, студия за него не решает (правило канала). Звук не берётся никогда. Эпик #6310.
«Размыть лица» (`library-blur`): движок закрывает лица клетками в копии отрезка и присылает её целиком;
«Показывать так» под копией разрешает уже её — в сюжеты исходник этого клипа больше не идёт.

    python3 scripts/telegram/studio_library.py scan      # крон «studio: медиатека»: лист кадров с кнопками Шифу
"""

from __future__ import annotations

import argparse
import fcntl
import html
import json
import math
import re
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Callable, List, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent))

REPO = Path(__file__).resolve().parents[2]
CONFIG = REPO / "docker" / "studio" / "feed-studio.json"
STATE = REPO / "docker" / "studio" / "state.json"
PRIVACY = {"ok": "ok", "no": "no"}  # кнопка -> приватность клипа
ANSWERS = {"ok": "показываем в сюжетах", "no": "не показываем"}
ANSWERS_BLURRED = {"ok": "показываем в сюжетах только с лицами в клетку", "no": "не показываем"}
CLIPS_PER_SHEET = 5
SHEETS_PER_SCAN = 2
CLIP_ID = re.compile(r"[A-Za-z0-9_-]{1,64}")

Runner = Callable[..., subprocess.CompletedProcess]


def load_config(path: Path = CONFIG) -> dict:
    return json.loads(Path(path).read_text(encoding="utf-8"))


def engine(cfg: dict, args: List[str], run: Runner = subprocess.run) -> subprocess.CompletedProcess:
    """Операции крона и кнопок по одному индексу не меняют его одновременно."""
    lock_path = Path(cfg["media"]) / ".studio-library.lock"
    lock_path.parent.mkdir(parents=True, exist_ok=True)
    with lock_path.open("a") as lock:
        fcntl.flock(lock.fileno(), fcntl.LOCK_EX)
        return _run_engine(cfg, args, run)


def _run_engine(cfg: dict, args: List[str], run: Runner) -> subprocess.CompletedProcess:
    fs_dir = cfg["dir"]
    head = run(["git", "-C", fs_dir, "rev-parse", "HEAD"], capture_output=True, text=True, timeout=10).stdout.strip()
    if head != cfg["ref"]:
        if not (Path(fs_dir) / ".git").exists() and cfg.get("repo"):
            run(["git", "clone", "-q", cfg["repo"], fs_dir], check=True, timeout=90)
        run(["git", "-C", fs_dir, "fetch", "-q", "origin"], check=True, timeout=60)
        run(["git", "-C", fs_dir, "checkout", "-q", "--detach", cfg["ref"]], check=True, timeout=30)
    return run([sys.executable, "-m", "feedstudio.cli", *args], cwd=fs_dir, capture_output=True, text=True, timeout=180)


def register(state: dict, clips: List[dict]) -> List[str]:
    """Номер кнопки стабилен даже при повторной отправке листа после ошибки Telegram."""
    registry = state.setdefault("clips", {})
    by_id = {str(record["id"]): key for key, record in registry.items()}
    next_key = max((int(key) for key in registry if key.isdigit()), default=0) + 1
    keys = []
    for clip in clips:
        clip_id = clip["id"]
        key = by_id.get(clip_id)
        if key is None:
            key = str(next_key)
            next_key += 1
            registry[key] = {
                "id": clip_id,
                "privacy": "check",
                "title": clip.get("title", ""),
                "file": clip.get("file", ""),
            }
            by_id[clip_id] = key
        keys.append(key)
    return keys


def local_items(media: Path) -> List[dict]:
    manifest = media / "library.json"
    if not manifest.is_file():
        return []
    return json.loads(manifest.read_text(encoding="utf-8"))["items"]


def pending_reviews(media: Path, state: dict) -> List[dict]:
    """Локальная медиатека — источник необработанных клипов, в состоянии — подтверждённая доставка листов."""
    sent = {record["id"] for record in state.get("clips", {}).values() if record.get("review_message_id")}
    return [item for item in local_items(media) if item["privacy"] == "check" and item["id"] not in sent]


def offer_keyboard(keys: List[str]) -> dict:
    rows = [
        [
            {"text": f"{number}: смотреть", "callback_data": f"studio:clip:{key}:view"},
            {"text": f"{number}: нет", "callback_data": f"studio:clip:{key}:no"},
        ]
        for number, key in enumerate(keys, 1)
    ]
    return {"inline_keyboard": rows}


def offer_caption(clips: List[dict]) -> str:
    """Подпись к листу кадров (HTML, ≤ 1024): что за клипы и что решает кнопка."""
    lines = [
        "<b>Медиатека: новые клипы на проверку</b>",
        "Строка на клип: начало, середина, конец. Это эскизы, а не проверка всего видео.",
        "",
    ]
    for number, clip in enumerate(clips, 1):
        title = clip.get("title") or "без подписи"
        title = title if len(title) <= 60 else title[:59].rstrip() + "…"
        when = ("загружено " if clip.get("date_basis") == "received" else "") + clip["date"][5:]
        lines.append(f"{number}) {when}, {clip['len']:.0f} с — {html.escape(title)}")
    lines += ["", "«Смотреть» пришлёт полный отрезок без звука. Решение «Показывать» — под ним."]
    return "\n".join(lines)


def scan(bot, cfg: dict, state_path: Path, chat_id: int, run: Runner = subprocess.run, out=print) -> int:
    """Одна доставка за раз: два запуска крона не пошлют один лист параллельно."""
    state_path.parent.mkdir(parents=True, exist_ok=True)
    lock_path = state_path.with_suffix(".library-scan.lock")
    with lock_path.open("a") as lock:
        try:
            fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            out("[studio-library] проверка уже идёт")
            return 0
        try:
            return _scan_locked(bot, cfg, state_path, chat_id, run, out)
        except (ValueError, OSError, subprocess.SubprocessError) as error:
            out(f"[studio-library] проверка не завершена: {type(error).__name__}")
            return -1


def _scan_locked(bot, cfg: dict, state_path: Path, chat_id: int, run: Runner, out) -> int:
    import studio_state as st

    args = ["--profile", cfg["profile"], "--media", cfg["media"]]
    proc = engine(cfg, ["library-scan", *args, "--json"], run=run)
    if proc.returncode:
        out(f"[studio-library] library-scan: код {proc.returncode}: {(proc.stderr or '').strip()[-300:]}")
        return -1
    pending = pending_reviews(Path(cfg["media"]), st.load_state(state_path))
    if not pending:
        out("[studio-library] нет неотправленных клипов на проверку")
        return 0
    sent = 0
    for start in range(0, min(len(pending), CLIPS_PER_SHEET * SHEETS_PER_SCAN), CLIPS_PER_SHEET):
        end = start + CLIPS_PER_SHEET
        batch = pending[start:end]
        if not _send_review(bot, cfg, args, state_path, chat_id, batch, run, out):
            return -1
        sent += len(batch)
    out(f"[studio-library] на проверку Шифу: {sent}; осталось в очереди: {len(pending) - sent}")
    return sent


def _send_review(
    bot, cfg: dict, args: List[str], state_path: Path, chat_id: int, clips: List[dict], run: Runner, out
) -> bool:
    import studio_state as st

    ids = [clip["id"] for clip in clips]
    if not all(CLIP_ID.fullmatch(clip_id) for clip_id in ids):
        out("[studio-library] недопустимый id клипа в медиатеке")
        return False
    with tempfile.TemporaryDirectory(prefix="studio_library_") as temporary:
        sheet = Path(temporary) / "sheet.jpg"
        proc = engine(
            cfg,
            ["library-check", *args, "--ids", ",".join(ids), "--full", "--out", str(sheet)],
            run=run,
        )
        if proc.returncode or not sheet.is_file():
            out(f"[studio-library] лист не собран: код {proc.returncode}: {(proc.stderr or '').strip()[-300:]}")
            return False
        with st.state_transaction(state_path) as state:
            keys = register(state, clips)
        result = bot.send_media(chat_id, sheet, caption=offer_caption(clips), keyboard=offer_keyboard(keys))
        message_id = (result.get("result") or {}).get("message_id")
        if not result.get("ok") or not isinstance(message_id, int) or message_id <= 0:
            out(f"[studio-library] лист не подтверждён, повторю в следующий запуск: {result.get('description', '')}")
            return False
        with st.state_transaction(state_path) as state:
            for key in keys:
                state["clips"][key]["review_message_id"] = message_id
        return True


def local_clip(cfg: dict, clip_id: str) -> dict:
    clip = next((item for item in local_items(Path(cfg["media"]).resolve()) if item["id"] == clip_id), None)
    if not clip:
        raise ValueError("клип не найден в медиатеке")
    return clip


def clip_segment(cfg: dict, clip_id: str) -> tuple:
    """Отрезок из локальной медиатеки, не из данных Telegram. Для просмотра и сверки при разрешении.

    У клипа с размытыми лицами (`blur`) отрезок — его копия с нуля: человек видит и разрешает то, что уйдёт."""
    root = Path(cfg["media"]).resolve()
    clip = local_clip(cfg, clip_id)
    source = clip.get("blur") or clip["file"]
    path = (root / source).resolve(strict=True)
    start, duration = (0.0 if clip.get("blur") else float(clip["start"])), float(clip["len"])
    if not path.is_relative_to(root) or not path.is_file() or not math.isfinite(start) or start < 0:
        raise ValueError("неверный источник клипа")
    if not 0 < duration <= 15:
        raise ValueError("неверная длительность клипа")
    info = path.stat()
    revision = [source, start, duration, info.st_size, info.st_mtime_ns]
    return path, start, duration, revision


def preview_keyboard(key: str, blurred: bool) -> dict:
    if blurred:
        return {
            "inline_keyboard": [
                [
                    {"text": "Показывать так", "callback_data": f"studio:clip:{key}:ok"},
                    {"text": "Не показывать", "callback_data": f"studio:clip:{key}:no"},
                ]
            ]
        }
    return {
        "inline_keyboard": [
            [
                {"text": "Показывать", "callback_data": f"studio:clip:{key}:ok"},
                {"text": "Не показывать", "callback_data": f"studio:clip:{key}:no"},
            ],
            [{"text": "Размыть лица", "callback_data": f"studio:clip:{key}:blur"}],
        ]
    }


def preview_caption(key: str, blurred: bool, note: str = "") -> str:
    if blurred:
        return " ".join(
            part
            for part in (
                f"Клип {key} с лицами в клетку, целиком, без звука.",
                note,
                "Проверь, что клетки закрывают каждое лицо на всём отрезке и имён в кадре нет.",
                "«Показывать так» — в сюжеты пойдёт только эта копия.",
            )
            if part
        )
    return (
        f"Клип {key} целиком, без звука. Перед разрешением проверь лица и имена на всём отрезке. "
        "Есть люди — «Размыть лица»: пришлю копию с лицами в клетку."
    )


def preview_clip(
    bot, cfg: dict, record: dict, key: str, chat_id: int, run: Runner = subprocess.run, note: str = ""
) -> str:
    """Полный отрезок — в личный чат владельца по запросу. Это не разрешение для канала."""
    path, start, duration, revision = clip_segment(cfg, record["id"])
    blurred = bool(local_clip(cfg, record["id"]).get("blur"))
    with tempfile.TemporaryDirectory(prefix="studio_clip_") as folder:
        preview = Path(folder) / "clip.mp4"
        proc = run(
            [
                "ffmpeg",
                "-nostdin",
                "-v",
                "error",
                "-ss",
                str(start),
                "-i",
                str(path),
                "-t",
                str(duration),
                "-map",
                "0:v:0",
                "-an",
                "-vf",
                "scale=trunc(min(iw\\,1280)/2)*2:-2",
                "-pix_fmt",
                "yuv420p",
                "-c:v",
                "libx264",
                "-preset",
                "veryfast",
                "-movflags",
                "+faststart",
                str(preview),
            ],
            capture_output=True,
            text=True,
            timeout=40,
        )
        if proc.returncode or not preview.is_file():
            return f"Не удалось собрать отрезок {key}."
        if clip_segment(cfg, record["id"])[3] != revision:
            return f"Отрезок {key} изменился. Нажми «Смотреть» ещё раз."
        caption = preview_caption(key, blurred, note)
        result = bot.send_media(chat_id, preview, caption=caption, keyboard=preview_keyboard(key, blurred))
        message_id = (result.get("result") or {}).get("message_id")
        if not result.get("ok") or not isinstance(message_id, int) or message_id <= 0:
            return f"Telegram не подтвердил отправку клипа {key}. Попробуй «Смотреть» ещё раз."
        record["preview_message_id"] = message_id
        record["preview_revision"] = revision
    return ""


def blur_clip(bot, cfg: dict, record: dict, key: str, chat_id: int, run: Runner = subprocess.run) -> str:
    """«Размыть лица»: движок делает копию отрезка с лицами в клетку, владельцу уходит копия целиком.
    Приватность не меняется: разрешение даёт «Показывать так» под копией."""
    proc = engine(cfg, ["library-blur", "--media", cfg["media"], "--id", record["id"], "--json"], run=run)
    if proc.returncode:
        return f"Не смог закрыть лица в клипе {key}. Клип остаётся на проверке."
    try:
        stats = json.loads((proc.stdout or "").strip().splitlines()[-1])["stats"]
        found, checked = int(stats["faces_frames"]), int(stats.get("checked_frames") or stats["frames"])
    except (ValueError, KeyError, IndexError, TypeError):
        return f"Движок не отчитался о клипе {key}. Клип остаётся на проверке."
    if found:
        note = f"Лица нашлись в {found} из {checked} проверенных кадров."
    else:
        note = "Детектор лиц не нашёл ни одного: если люди в кадре есть, не разрешай."
    return preview_clip(bot, cfg, record, key, chat_id, run=run, note=note)


def apply_clip_action(
    state: dict, key: str, action: str, cfg: Optional[dict] = None, run: Runner = subprocess.run
) -> str:
    """Кнопка владельца: меняется только приватность клипа, не статус поста или публикации."""
    record = (state.get("clips") or {}).get(key)
    if record is None:
        return "Этого клипа уже нет в списке на проверку."
    privacy = PRIVACY.get(action)
    if privacy is None:
        return "Непонятное действие."
    cfg = cfg or load_config()
    if privacy == "ok":
        if not record.get("preview_message_id"):
            return "Сначала открой полный отрезок кнопкой «Смотреть»."
        if clip_segment(cfg, record["id"])[3] != record.get("preview_revision"):
            return "Исходник или границы отрезка изменились. Снова открой «Смотреть» и проверь клип."
    proc = engine(cfg, ["library-set", "--media", cfg["media"], "--id", record["id"], "--privacy", privacy], run=run)
    if proc.returncode:
        return f"Не записал решение по клипу {key}."
    record["privacy"] = privacy
    blurred = bool(local_clip(cfg, record["id"]).get("blur"))
    return f"Клип {key}: {(ANSWERS_BLURRED if blurred else ANSWERS)[action]}."


def review_job(
    bot, state_path: Path, key: str, action: str, chat_id: int, message_id: Optional[int], out=print
) -> None:
    """Кнопка не блокирует long-poll или состояние на время FFmpeg/Telegram."""
    import studio_state as st

    snapshot = st.load_state(state_path)
    record = snapshot.get("clips", {}).get(key)
    try:
        if action == "view" and record:
            answer = preview_clip(bot, load_config(), record, key, chat_id)
        elif action == "blur" and record:
            answer = blur_clip(bot, load_config(), record, key, chat_id)
        elif action == "ok" and record and (not message_id or message_id != record.get("preview_message_id")):
            answer = "Открой полный отрезок и разреши его кнопкой под последним видео."
        else:
            answer = apply_clip_action(snapshot, key, action)
    except (ValueError, OSError, subprocess.SubprocessError) as error:
        out(f"[studio-library] клип {key}: {type(error).__name__}")
        answer = f"Не обработал клип {key}. Проверь, что исходник на месте, и попробуй снова."
    if record:
        with st.state_transaction(state_path) as state:
            current = state.get("clips", {}).get(key)
            if current and current["id"] == record["id"]:
                for field in ("privacy", "preview_message_id", "preview_revision"):
                    if field in record:
                        current[field] = record[field]
    if answer:
        bot.send_message(chat_id, answer, parse_mode=None)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("command", choices=["scan"])
    ap.add_argument("--state", type=Path, default=STATE)
    args = ap.parse_args(argv)
    import channel_studio as cs

    found = scan(cs.StudioBot(), load_config(), args.state, cs.SHIFU_CHAT_ID)
    return 0 if found >= 0 else 1


if __name__ == "__main__":
    sys.exit(main())
