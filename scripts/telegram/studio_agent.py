#!/usr/bin/env python3
"""Агент чата студии (#6765, ADR-0177 фаза 2): просьба Шифу → задача в песочнице → Hermes с инструментами → черновик.

Слово Шифу 21.12: студию не подменять руками, а научить работать со всем — «Гермес сделал бы без вопросов». Ответчик
без инструментов (``studio_reply``) умел только говорить и «предлагать кнопку»: на два PLY-скана мастерской он
ответил «Материалы приняли… нажми animate», а кнопки не было.

Граница доверия. Агент — профиль Hermes ``studioagent``: терминал только в контейнере ``robbox-studio-agent`` без сети,
без ключей и токенов (настройка профиля — ``docker/studio/agent/``). Его итог — файлы в каталоге задачи. Здесь,
в доверенном коде, текст проверяется правилами публикатора, черновик уходит Шифу с кнопками, а «Опубликовать»
по-прежнему нажимает он (решение 06.11).

Включается переменной ``STUDIO_AGENT=1`` у сервиса studio-watch; без неё разговор идёт старым ответчиком.
"""

from __future__ import annotations

import json
import os
import re
import shutil
import subprocess
import sys
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent))

import channel_lib as lib  # noqa: E402
import channel_studio as cs  # noqa: E402
import studio_progress as sp  # noqa: E402
import studio_reply as reply  # noqa: E402

ENABLE_ENV = "STUDIO_AGENT"
JOBS = Path(os.environ.get("STUDIO_AGENT_JOBS", str(Path.home() / "studio-agent" / "jobs")))
CONTAINER_JOBS = "/jobs"  # тот же каталог внутри песочницы (docker_volumes профиля)
PROFILE = os.environ.get("STUDIO_AGENT_PROFILE", "studioagent")
HERMES = os.environ.get("STUDIO_AGENT_HERMES", str(Path.home() / ".local" / "bin" / "hermes"))
BRIEF = Path(__file__).with_name("studio_agent_brief.md")
SETTLE = float(os.environ.get("STUDIO_AGENT_SETTLE", "20"))  # с тишины: текст и файлы следом — одна задача
RUN_BUDGET = 1500  # с на работу агента
TIMEOUT = RUN_BUDGET + 300
MAX_TURNS = 80
HISTORY = 8
MEDIA_EXT = tuple(sorted(lib.VIDEO_EXT)) + (".jpg", ".jpeg", ".png", ".gif")

_LOCK = threading.Lock()
_PENDING: dict = {"notes": [], "files": [], "at": 0.0, "running": False}


def enabled() -> bool:
    return os.environ.get(ENABLE_ENV) == "1"


# --------------------------------------------------------------------------- приём


def take(bot, state_path: Path, runner, note: str = "", file: Optional[dict] = None, out=print) -> None:
    """Слова или файл Шифу — в задачу агента. Что пришло в течение ``SETTLE`` с, едет одной задачей.

    ``file`` — {"path", "caption"}. Пока агент работает, новое копится и уходит следующей задачей.
    """
    with _LOCK:
        if note:
            _PENDING["notes"].append(note)
        if file:
            _PENDING["files"].append(file)
        _PENDING["at"] = time.monotonic()
        start = not _PENDING["running"]
        _PENDING["running"] = True
    if start:
        if runner is None:  # файл пришёл из работы приёма, у неё своего исполнителя нет
            threading.Thread(target=_loop, args=(bot, state_path, out), daemon=True, name="studio-agent").start()
        else:
            runner.submit("studio-agent", _loop, bot, state_path, out)


def _loop(bot, state_path: Path, out, sleep: Callable[[float], None] = time.sleep) -> None:
    """Ждёт тишины, берёт накопленное и запускает задачу; пока есть новое — следующую."""
    while True:
        while True:
            with _LOCK:
                quiet = time.monotonic() - _PENDING["at"]
            if quiet >= SETTLE:
                break
            sleep(min(SETTLE - quiet, SETTLE))
        with _LOCK:
            notes, files = list(_PENDING["notes"]), list(_PENDING["files"])
            _PENDING["notes"], _PENDING["files"] = [], []
            if not notes and not files:
                _PENDING["running"] = False
                return
        try:
            handle(bot, state_path, notes, files, out)
        except Exception as exc:  # noqa: BLE001 — задача упала: Шифу узнаёт причину, следующая идёт
            out(f"[studio-agent] задача упала: {type(exc).__name__}: {exc}")
            cs._say(bot, f"Студия не справилась с задачей: {type(exc).__name__}: {str(exc)[:300]}")


# --------------------------------------------------------------------------- задача


def job_id(now: Optional[datetime] = None) -> str:
    now = now or datetime.now(timezone.utc)
    return now.strftime("a%Y%m%d-%H%M%S")


def prepare(job: str, notes: list, files: list, history: list) -> Path:
    """Каталог задачи: in/ — файлы Шифу, out/ — итог агента, prompt.md — бриф и задача."""
    root = JOBS / job
    (root / "in").mkdir(parents=True, exist_ok=True)
    (root / "out").mkdir(exist_ok=True)
    listed = []
    for item in files:
        source = Path(item["path"])
        target = root / "in" / source.name
        if source.is_file():
            shutil.copy2(source, target)
        size = target.stat().st_size if target.exists() else 0
        listed.append({"name": source.name, "caption": item.get("caption") or "", "bytes": size})
    (root / "prompt.md").write_text(prompt(job, notes, listed, history), encoding="utf-8")
    return root


def prompt(job: str, notes: list, files: list, history: list) -> str:
    home = f"{CONTAINER_JOBS}/{job}"
    lines = [BRIEF.read_text(encoding="utf-8").replace("{JOB}", home), "", "## Задача", ""]
    if history:
        lines += ["Ход разговора до этого (последние реплики):", *history, ""]
    if notes:
        lines += ["Шифу написал:", *[f"«{note}»" for note in notes], ""]
    if files:
        lines.append("Шифу прислал файлы:")
        for item in files:
            caption = f" — подпись: «{item['caption']}»" if item["caption"] else ""
            lines.append(f"- {home}/in/{item['name']} ({item['bytes']} байт){caption}")
        lines.append("")
    lines.append(f"Сделай задачу до конца. Итог — в {home}/out: answer.txt всегда, post.json — если сделал пост.")
    return "\n".join(lines)


def run(root: Path, runner: Callable = subprocess.run) -> dict:
    """Hermes в профиле агента: {"code", "seconds"}; вывод — в hermes.out / hermes.err задачи."""
    cmd = [
        HERMES, "--profile", PROFILE, "chat", "--query-file", str(root / "prompt.md"), "-Q", "--yolo",
        "-t", "terminal", "--max-turns", str(MAX_TURNS), "--run-budget", str(RUN_BUDGET), "--in", str(root),
    ]  # fmt: skip
    started = time.monotonic()
    try:
        done = runner(cmd, capture_output=True, text=True, timeout=TIMEOUT, stdin=subprocess.DEVNULL)
    except subprocess.TimeoutExpired:
        return {"code": -1, "seconds": round(time.monotonic() - started), "reason": f"агент не уложился в {TIMEOUT} с"}
    (root / "hermes.out").write_text(done.stdout or "", encoding="utf-8")
    (root / "hermes.err").write_text(done.stderr or "", encoding="utf-8")
    result = {"code": done.returncode, "seconds": round(time.monotonic() - started)}
    if done.returncode != 0:
        tail = (done.stderr or done.stdout or "").strip().splitlines()[-1:] or [f"код {done.returncode}"]
        result["reason"] = tail[0][:300]
    return result


def collect(root: Path) -> tuple:
    """(ответ Шифу, черновик или None, проблемы черновика). Читает только out/ задачи."""
    out = root / "out"
    answer = ""
    if (out / "answer.txt").is_file():
        answer = reply.clean_answer((out / "answer.txt").read_text(encoding="utf-8", errors="replace"))
        if reply.answer_problems(answer):
            answer = ""
    if not (out / "post.json").is_file():
        return answer, None, []
    try:
        data = json.loads((out / "post.json").read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        return answer, None, [f"post.json не читается: {type(exc).__name__}"]
    body = str(data.get("body_html") or "").strip()
    media = _media(out, str(data.get("media") or ""))
    first = re.sub(r"<[^>]+>", "", body.splitlines()[0] if body else "")[:90]
    post = {
        "title": str(data.get("title") or "").strip() or first,
        "body_html": body,
        "tags": lib.extract_tags(body),
        "media_path": str(media) if media else "",
    }
    if data.get("media") and media is None:
        return answer, post, [f"медиа {data.get('media')} не в out/ задачи или не фото/GIF/видео"]
    return answer, post, problems(post, root)


def _media(out: Path, name: str) -> Optional[Path]:
    """Файл медиа — только внутри out/ задачи и только фото, GIF или видео."""
    if not name:
        return None
    candidate = Path(name)
    if not candidate.is_absolute():
        candidate = out.parent / candidate if candidate.parts[:1] == ("out",) else out / candidate
    if str(candidate).startswith(CONTAINER_JOBS + "/"):
        candidate = JOBS / Path(str(candidate)[len(CONTAINER_JOBS) + 1:])
    try:
        resolved = candidate.resolve(strict=True)
        resolved.relative_to(out.resolve())
    except (OSError, ValueError):
        return None
    return resolved if resolved.suffix.lower() in MEDIA_EXT and resolved.is_file() else None


def problems(post: dict, root: Path) -> list:
    """Проблемы черновика глазами публикатора (тот же lib.validate)."""
    draft = lib.Post(
        path=Path(f"{root.name}.md"), status="approved", media=post["media_path"],
        not_before=datetime.now(timezone.utc), message_id=None, posted_at=None, hashtags=list(post["tags"]),
        body=post["body_html"],
    )  # fmt: skip
    return lib.validate(draft, root)


def deliver(bot, state_path: Path, root: Path, post: dict, out=print) -> str:
    """Черновик Шифу с кнопками: медиа копируется к медиа студии, запись — в состояние (кнопки её находят)."""
    post_id = "p" + root.name[1:].replace("-", "")[:8] + "-" + root.name[-4:]
    record = dict(post, id=post_id, note=f"агент студии, задача {root.name}", agent_job=root.name)
    if post.get("media_path"):
        media_dir = Path(os.environ.get("STUDIO_TMP") or cs.REPO / "docker" / "studio" / "run") / "media" / "agent"
        media_dir.mkdir(parents=True, exist_ok=True)
        target = media_dir / f"{post_id}{Path(post['media_path']).suffix.lower()}"
        shutil.copy2(post["media_path"], target)
        record["media_path"] = str(target)
    cs.register_post(state_path, record)
    if not cs.send_post(bot, record, cs.SHIFU_CHAT_ID, out=out):
        return ""
    cs.register_post(state_path, record)
    return post_id


def handle(bot, state_path: Path, notes: list, files: list, out=print, runner: Callable = subprocess.run) -> bool:
    """Одна задача: каталог → агент → проверка (одна правка по замечаниям) → черновик и ответ Шифу."""
    state = cs.st.load_state(state_path)
    history = reply.conversation_history(state, HISTORY)
    job = job_id()
    title = (notes[0] if notes else f"файл {Path(files[0]['path']).name}")[:60]
    progress = sp.Progress(bot, cs.SHIFU_CHAT_ID, f"Студия: {title}")
    progress.step("Готовлю задачу и файлы")
    root = prepare(job, notes, files, history)
    out(f"[studio-agent] задача {job}: слов {len(notes)}, файлов {len(files)}")
    progress.step("Работаю над ней (до 25 мин)")
    result = run(root, runner)
    answer, post, found = collect(root)
    if post is not None and found:
        progress.step("Правлю пост по замечаниям проверки")
        with (root / "prompt.md").open("a", encoding="utf-8") as handle_file:
            handle_file.write("\n\n## Проверка нашла в out/post.json — исправь и проверь снова\n")
            handle_file.writelines(f"- {item}\n" for item in found)
        result = run(root, runner)
        answer, post, found = collect(root)
    made = "есть" if post else "нет"
    code, seconds = result.get("code"), result.get("seconds")
    out(f"[studio-agent] задача {job}: код {code}, {seconds} с, пост {made}, замечаний {len(found)}")
    if post is None and not answer:
        progress.fail(result.get("reason") or "агент закончил без ответа и без поста")
        return False
    if post is not None and found:
        progress.fail("пост не прошёл проверку: " + "; ".join(found[:3]))
        if answer:
            cs._say(bot, answer)
        return False
    post_id = ""
    if post is not None:
        progress.step("Присылаю черновик")
        post_id = deliver(bot, state_path, root, post, out)
        if not post_id:
            progress.fail("черновик не отправился в Telegram")
            return False
    progress.finish("Готово: черновик выше, кнопки на нём" if post_id else "Готово")
    if answer:
        cs._say(bot, answer)
        with cs.st.state_transaction(state_path) as current:
            current.setdefault("messages", []).append({"at": None, "role": "studio", "text": answer[:2000]})
    return True
