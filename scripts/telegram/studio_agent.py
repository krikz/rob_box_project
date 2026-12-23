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

import filecmp
import json
import os
import re
import shutil
import subprocess
import sys
import threading
import time
import urllib.request
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent))

import channel_lib as lib  # noqa: E402
import channel_studio as cs  # noqa: E402
import studio_feed_reel as feed_reel  # noqa: E402
import studio_progress as sp  # noqa: E402
import studio_reply as reply  # noqa: E402

ENABLE_ENV = "STUDIO_AGENT"
JOBS = Path(os.environ.get("STUDIO_AGENT_JOBS", str(Path.home() / "studio-agent" / "jobs")))
CONTAINER_JOBS = "/jobs"  # тот же каталог внутри песочницы (docker_volumes профиля)
PROFILE = os.environ.get("STUDIO_AGENT_PROFILE", "studioagent")
HERMES = os.environ.get("STUDIO_AGENT_HERMES", str(Path.home() / ".local" / "bin" / "hermes"))
BRIEF = Path(__file__).with_name("studio_agent_brief.md")
SETTLE = float(os.environ.get("STUDIO_AGENT_SETTLE", "20"))  # с тишины: текст и файлы следом — одна задача
RUN_BUDGET = 1200  # с на работу агента
TIMEOUT = RUN_BUDGET + 300
MAX_TURNS = 40
# Сторож расхода модели. 21.12 проба агента за 18 мин съела 5-часовое окно тарифа MiniMax целиком (66 вызовов,
# 5,8 млн токенов на входе) — до сброса молчали студия и Hermes на этом ключе. Окно занято больше START_PERCENT —
# задача не стартует; во время работы окно перевалило за STOP_PERCENT — агент останавливается. Ключ тот же у
# Личности и голоса робота (сверено 21.12), поэтому пороги низкие: робот важнее ролика.
QUOTA_URL = "https://api.minimax.io/backend/account/token_plan/remains_percent"
START_PERCENT = 40
STOP_PERCENT = 60
WEEK_START_PERCENT = 60  # то же для недельного окна
WEEK_STOP_PERCENT = 70
POLL = 30  # с между проверками окна во время работы
HISTORY = 8
MEDIA_EXT = tuple(sorted(lib.VIDEO_EXT)) + (".jpg", ".jpeg", ".png", ".gif")

_LOCK = threading.Lock()
_PENDING: dict = {"notes": [], "files": [], "targets": [], "at": 0.0, "running": False}
DRAFTS_SHOWN = 3  # черновиков на обсуждении в задаче агента: целевые и свежие
DRAFT_MEDIA_MAX = 60 * 1024 * 1024  # байт: медиа черновика копируется в задачу, если не больше


def enabled() -> bool:
    return os.environ.get(ENABLE_ENV) == "1"


# --------------------------------------------------------------------------- приём


def take(bot, state_path: Path, runner, note: str = "", file: Optional[dict] = None, out=print, post_id: str = "") -> None:
    """Слова или файл Шифу — в задачу агента. Что пришло в течение ``SETTLE`` с, едет одной задачей.

    ``file`` — {"path", "caption"}. ``post_id`` — черновик, о котором речь (код понял по reply или по единственному
    свежему черновику). Пока агент работает, новое копится и уходит следующей задачей.
    """
    with _LOCK:
        if note:
            _PENDING["notes"].append(note)
        if file:
            _PENDING["files"].append(file)
        if post_id and post_id not in _PENDING["targets"]:
            _PENDING["targets"].append(post_id)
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
            notes, files, targets = list(_PENDING["notes"]), list(_PENDING["files"]), list(_PENDING["targets"])
            _PENDING["notes"], _PENDING["files"], _PENDING["targets"] = [], [], []
            if not notes and not files:
                _PENDING["running"] = False
                return
        try:
            handle(bot, state_path, notes, files, out, targets=targets)
        except Exception as exc:  # noqa: BLE001 — задача упала: Шифу узнаёт причину, следующая идёт
            out(f"[studio-agent] задача упала: {type(exc).__name__}: {exc}")
            cs._say(bot, f"Студия не справилась с задачей: {type(exc).__name__}: {str(exc)[:300]}")


# --------------------------------------------------------------------------- задача


def _again(bot, state_path: Path, notes: list, files: list, out) -> None:
    """Задача, отложенная до сброса окна модели, — снова в очередь агента."""
    for note in notes:
        take(bot, state_path, None, note=note, out=out)
    for item in files:
        take(bot, state_path, None, file=item, out=out)


def engine_ready(run: Callable = subprocess.run) -> str:
    """Движок (``/engine`` песочницы) — на версии из feed-studio.json. Пусто — готов; иначе причина словами."""
    try:
        return feed_reel.ensure_ref(feed_reel.load_config(), run)
    except (OSError, ValueError) as exc:
        return f"движок: {type(exc).__name__}"


def job_id(now: Optional[datetime] = None) -> str:
    now = now or datetime.now(timezone.utc)
    return now.strftime("a%Y%m%d-%H%M%S")


def open_drafts(state: dict, targets: list = ()) -> list:
    """Черновики на обсуждении для задачи: сначала те, о которых речь, затем свежие; не больше ``DRAFTS_SHOWN``."""
    posts = state.get("posts") or {}
    proposed = [(post_id, record) for post_id, record in posts.items() if record.get("status") == "proposed"]
    proposed.sort(key=lambda item: (item[0] not in targets, -float(item[1].get("active_at") or 0)))
    return [dict(record, id=post_id, targeted=post_id in targets) for post_id, record in proposed[:DRAFTS_SHOWN]]


def prepare(job: str, notes: list, files: list, history: list, drafts: list = ()) -> Path:
    """Каталог задачи: in/ — файлы Шифу и медиа черновиков, work/ — черновые файлы агента, out/ — его итог.

    Все три каталога бриф обещает готовыми, prompt.md — бриф и задача."""
    root = JOBS / job
    (root / "in").mkdir(parents=True, exist_ok=True)
    for name in ("work", "out"):
        (root / name).mkdir(exist_ok=True)
    listed = []
    for item in files:
        source = Path(item["path"])
        target = root / "in" / source.name
        if source.is_file():
            shutil.copy2(source, target)
        size = target.stat().st_size if target.exists() else 0
        listed.append({"name": source.name, "caption": item.get("caption") or "", "bytes": size})
    shown = []
    for draft in drafts:
        media = Path(str(draft.get("media_path") or ""))
        name = ""
        if media.is_file() and media.stat().st_size <= DRAFT_MEDIA_MAX:
            (root / "in" / "drafts").mkdir(exist_ok=True)
            name = f"drafts/{draft['id']}{media.suffix.lower()}"
            shutil.copy2(media, root / "in" / name)
            cover = lib.video_cover(media)
            if cover is not None:
                shutil.copy2(cover, root / "in" / "drafts" / f"{draft['id']}{lib.COVER_SUFFIX}")
        shown.append({"id": draft["id"], "title": draft.get("title") or "", "body_html": draft.get("body_html") or "",
                      "media": name, "targeted": bool(draft.get("targeted"))})  # fmt: skip
    (root / "prompt.md").write_text(prompt(job, notes, listed, history, shown), encoding="utf-8")
    return root


def prompt(job: str, notes: list, files: list, history: list, drafts: list = ()) -> str:
    home = f"{CONTAINER_JOBS}/{job}"
    lines = [BRIEF.read_text(encoding="utf-8").replace("{JOB}", home), "", "## Задача", ""]
    if history:
        lines += ["Ход разговора до этого (последние реплики):", *history, ""]
    if drafts:
        lines.append("Черновики на обсуждении (Шифу их видит в чате с кнопками):")
        for draft in drafts:
            mark = " — Шифу говорит о нём" if draft["targeted"] else ""
            media = f"; медиа: {home}/in/{draft['media']}" if draft["media"] else "; без медиа"
            lines.append(f"- {draft['id']} «{draft['title']}»{mark}{media}")
            lines.append(f"  текст: {draft['body_html'][:1500]}")
        lines += ["Просьба о черновике — сделай его новый вариант и укажи в post.json \"replaces\": \"<id>\":"
                  " студия заменит черновик. Без replaces — новый пост.", ""]  # fmt: skip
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


def quota_used(fetch: Optional[Callable] = None) -> Optional[dict]:
    """Окно тарифа модели: {"percent", "reset"} — сколько занято и когда сброс (UTC). None — узнать не удалось."""
    key = os.environ.get("MINIMAX_API_KEY", "")
    if not key and fetch is None:
        return None
    try:
        if fetch is not None:
            data = fetch()
        else:
            request = urllib.request.Request(QUOTA_URL, headers={"Authorization": f"Bearer {key}"})
            with urllib.request.urlopen(request, timeout=20) as response:
                data = json.loads(response.read().decode("utf-8"))
        window = next(item for item in data.get("model_remains") or [] if item.get("model_name") == "general")
        percent = int(str(window.get("current_interval_used_percent") or "0").rstrip("%"))
        week = int(str(window.get("current_weekly_used_percent") or "0").rstrip("%"))
        end = datetime.fromtimestamp(int(window.get("end_time") or 0) / 1000, timezone.utc)
    except (OSError, ValueError, StopIteration, TypeError, AttributeError):
        return None
    left = max(0.0, (end - datetime.now(timezone.utc)).total_seconds())
    return {"percent": percent, "week": week, "reset": end.strftime("%H:%M UTC"), "seconds": left}


def _busy(window: Optional[dict], five_hours: int, week: int) -> str:
    """Причина не работать по окнам тарифа; пусто — можно."""
    if not window:
        return ""
    if window["percent"] >= five_hours:
        return f"окно модели занято на {window['percent']} %"
    if window.get("week", 0) >= week:
        return f"недельный запас модели израсходован на {window['week']} %"
    return ""


# Окружение Hermes — только эти переменные. studio-watch держит в окружении токены ботов (.env.secrets), а агенту
# они не нужны: ключ модели Hermes берёт из .env своего профиля (ADR-0177: «агент не видит токен бота»).
CLEAN_ENV = ("PATH", "HOME", "LANG", "LC_ALL", "USER", "LOGNAME", "XDG_RUNTIME_DIR", "DOCKER_HOST", "TZ")


def clean_env() -> dict:
    return {name: os.environ[name] for name in CLEAN_ENV if name in os.environ}


def _command(root: Path) -> list:
    return [
        HERMES, "--profile", PROFILE, "chat", "--query-file", str(root / "prompt.md"), "-Q", "--yolo",
        "-t", "terminal", "--max-turns", str(MAX_TURNS), "--run-budget", str(RUN_BUDGET), "--in", str(root),
    ]  # fmt: skip


def sweep(run: Callable = subprocess.run) -> int:
    """Убрать песочницы, пережившие своего агента; возвращает, сколько убрано.

    Остановленный по сроку или по окну модели Hermes контейнер за собой не убирает, и начатое в нём продолжает
    считаться: 22.12 рендер закрытой пробы занимал хост восемь часов. Уборщик самого Hermes трогает только
    завершившиеся контейнеры. Живой Hermes этого профиля — чужая задача (проба руками): её песочница остаётся.
    """
    options = {"capture_output": True, "text": True, "timeout": 60, "stdin": subprocess.DEVNULL}
    try:
        if run(["pgrep", "-f", "--", f"--profile {PROFILE} chat"], **options).returncode == 0:
            return 0
        listed = run(["docker", "ps", "-aq", "--filter", f"label=hermes-profile={PROFILE}"], **options)
        left = listed.stdout.split()
        if left:
            run(["docker", "rm", "-f", *left], **options)
    except (OSError, subprocess.SubprocessError) as exc:
        print(f"[studio-agent] песочница не убрана: {type(exc).__name__}")
        return 0
    return len(left)


def run(root: Path, runner: Optional[Callable] = None, quota: Callable = quota_used, clock=time.monotonic) -> dict:
    """Hermes в профиле агента: {"code", "seconds"[, "reason"]}; вывод — в hermes.out / hermes.err задачи.

    ``runner`` — подставка вида subprocess.run (тесты). Боевой путь — процесс со сторожем окна модели.
    """
    cmd, started = _command(root), clock()
    if runner is not None:
        try:
            options = {"capture_output": True, "text": True, "timeout": TIMEOUT, "stdin": subprocess.DEVNULL}
            done = runner(cmd, env=clean_env(), **options)
        except subprocess.TimeoutExpired:
            return {"code": -1, "seconds": round(clock() - started), "reason": f"агент не уложился в {TIMEOUT} с"}
        stdout, stderr, code, reason = done.stdout or "", done.stderr or "", done.returncode, ""
    else:
        sweep()  # от задачи, прерванной перезапуском studio-watch
        try:
            stdout, stderr, code, reason = _watched(cmd, root, quota, clock, started)
        finally:
            sweep()
    (root / "hermes.out").write_text(stdout, encoding="utf-8")
    (root / "hermes.err").write_text(stderr, encoding="utf-8")
    result = {"code": code, "seconds": round(clock() - started)}
    if code != 0:
        tail = (stderr or stdout).strip().splitlines()[-1:] or [f"код {code}"]
        result["reason"] = reason or tail[0][:300]
    return result


def _watched(cmd: list, root: Path, quota: Callable, clock, started: float) -> tuple:
    """Процесс Hermes, которого останавливает срок или занятое окно модели. (stdout, stderr, код, причина)."""
    live_out, live_err = root / "hermes.live.out", root / "hermes.live.err"
    with open(live_out, "w+", encoding="utf-8") as out, open(live_err, "w+", encoding="utf-8") as err:
        process = subprocess.Popen(cmd, stdout=out, stderr=err, text=True, stdin=subprocess.DEVNULL, env=clean_env())
        reason = ""
        while process.poll() is None:
            try:
                process.wait(timeout=POLL)
                break
            except subprocess.TimeoutExpired:
                pass
            if clock() - started > TIMEOUT:
                reason = f"агент не уложился в {TIMEOUT} с"
            busy = _busy(quota(), STOP_PERCENT, WEEK_STOP_PERCENT)
            if busy:
                reason = f"остановил агента: {busy} — модель нужна роботу"
            if reason:
                process.terminate()
                try:
                    process.wait(timeout=30)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
                break
        out.seek(0)
        err.seek(0)
        stdout, stderr = out.read(), err.read()
    code = process.returncode if not reason else -1
    return stdout, stderr, code, reason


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
        "replaces": str(data.get("replaces") or "").strip(),
    }
    if data.get("media") and media is None:
        return answer, post, [f"медиа {data.get('media')} не в out/ задачи или не фото/GIF/видео"]
    return answer, post, problems(post, root)


def _media(folder: Path, name: str) -> Optional[Path]:
    """Файл медиа — только внутри ``folder`` задачи (out/ или in/) и только фото, GIF или видео."""
    if not name:
        return None
    candidate = Path(name)
    if not candidate.is_absolute():
        candidate = folder.parent / candidate if candidate.parts[:1] == ("out",) else folder / candidate
    if str(candidate).startswith(CONTAINER_JOBS + "/"):
        candidate = JOBS / Path(str(candidate)[len(CONTAINER_JOBS) + 1:])
    try:
        resolved = candidate.resolve(strict=True)
        resolved.relative_to(folder.resolve())
    except (OSError, ValueError):
        return None
    return resolved if resolved.suffix.lower() in MEDIA_EXT and resolved.is_file() else None


def _cover(root: Path, media: Path) -> Optional[Path]:
    """Обложка ролика: рядом с ним в out/; у ролика, взятого из черновика как есть, — обложка черновика."""
    same = [draft for draft in sorted((root / "in" / "drafts").glob("*" + media.suffix))
            if filecmp.cmp(draft, media, shallow=False)]  # fmt: skip
    for folder, video in [(root / "out", media), *((root / "in", draft) for draft in same)]:
        cover = _media(folder, str(video.with_name(video.stem + lib.COVER_SUFFIX)))
        if cover is not None:
            return cover
    return None


def problems(post: dict, root: Path) -> list:
    """Проблемы черновика глазами публикатора (тот же lib.validate)."""
    draft = lib.Post(
        path=Path(f"{root.name}.md"), status="approved", media=post["media_path"],
        not_before=datetime.now(timezone.utc), message_id=None, posted_at=None, hashtags=list(post["tags"]),
        body=post["body_html"],
    )  # fmt: skip
    return lib.validate(draft, root)


def deliver(bot, state_path: Path, root: Path, post: dict, out=print, allowed=None) -> str:
    """Черновик Шифу с кнопками: медиа копируется к медиа студии, запись — в состояние (кнопки её находят).

    ``replaces`` — id черновика на обсуждении, который агент переделал: тот же id, прежнее сообщение убирается.
    Черновика нет, он не из задачи (``allowed``) или уже не на обсуждении (вышел, отклонён) — новый пост."""
    post_id = "p" + root.name[1:].replace("-", "")[:8] + "-" + root.name[-4:]
    wanted = post.get("replaces") or ""
    if allowed is not None and wanted not in allowed:
        wanted = ""
    replaced = (cs.st.load_state(state_path).get("posts") or {}).get(wanted) or {}
    old_message = None
    if replaced.get("status") == "proposed":
        post_id, old_message = wanted, replaced.get("message_id")
    post = {key: value for key, value in post.items() if key != "replaces"}
    record = dict(post, id=post_id, note=f"агент студии, задача {root.name}", agent_job=root.name)
    if post.get("media_path"):
        media_dir = Path(os.environ.get("STUDIO_TMP") or cs.REPO / "docker" / "studio" / "run") / "media" / "agent"
        media_dir.mkdir(parents=True, exist_ok=True)
        target = media_dir / f"{post_id}{Path(post['media_path']).suffix.lower()}"
        shutil.copy2(post["media_path"], target)
        record["media_path"] = str(target)
        # без обложки в ленте — случайный первый кадр; у переделанного черновика id прежний, обложка — нет
        cover, kept = _cover(root, Path(post["media_path"])), target.with_name(target.stem + lib.COVER_SUFFIX)
        kept.unlink(missing_ok=True)
        if cover is not None:
            shutil.copy2(cover, kept)
    cs.register_post(state_path, record)
    if not cs.send_post(bot, record, cs.SHIFU_CHAT_ID, out=out):
        return ""
    cs.register_post(state_path, record)
    if old_message:
        with cs.st.state_transaction(state_path) as state:
            current = state["posts"][post_id]
            current["title"] = record["title"]
            current["message_id"] = record.get("message_id")
            current.pop("last_motion", None)  # прежний ролик кнопок — не медиа нового варианта
            if old_message != record.get("message_id"):
                current.setdefault("old_message_ids", []).append(old_message)
        if old_message != record.get("message_id"):
            bot.delete_message(cs.SHIFU_CHAT_ID, old_message)
    return post_id


def handle(
    bot, state_path: Path, notes: list, files: list, out=print, runner: Optional[Callable] = None,
    quota: Callable = quota_used, targets: list = (),
) -> bool:
    """Одна задача: каталог → агент → проверка (одна правка по замечаниям) → черновик и ответ Шифу."""
    state = cs.st.load_state(state_path)
    history = reply.conversation_history(state, HISTORY)
    job = job_id()
    title = (notes[0] if notes else f"файл {Path(files[0]['path']).name}")[:60]
    progress = sp.Progress(bot, cs.SHIFU_CHAT_ID, f"Студия: {title}")
    progress.step("Смотрю запас модели")
    window = quota()
    busy = _busy(window, START_PERCENT, WEEK_START_PERCENT)
    if busy and window.get("week", 0) >= WEEK_START_PERCENT:
        progress.fail(f"{busy} — модель бережём для робота, задачу без тебя не начну")
        return False
    if busy:
        # не отказ: задача ждёт сброса 5-часового окна и стартует сама
        progress.fail(f"{busy} — начну сам после сброса в {window['reset']}")
        later = threading.Timer(window.get("seconds", 0) + 120, _again, args=(bot, state_path, notes, files, out))
        later.daemon = True
        later.start()
        return False
    progress.step("Готовлю задачу и файлы")
    # /engine в песочнице — каталог движка на хосте: на закреплённой версии, иначе в нём нет инструментов брифа
    engine_note = engine_ready()
    if engine_note:
        out(f"[studio-agent] {engine_note}")
    # черновики — только те, о которых речь: проба 22.12 без цели листала все и чуть не заменила чужой
    drafts = [draft for draft in open_drafts(state, list(targets)) if draft["targeted"]]
    root = prepare(job, notes, files, history, drafts)
    out(f"[studio-agent] задача {job}: слов {len(notes)}, файлов {len(files)}")
    progress.step(f"Работаю над ней (до {RUN_BUDGET // 60} мин)")
    result = run(root, runner, quota)
    answer, post, found = collect(root)
    if post is not None and found:
        progress.step("Правлю пост по замечаниям проверки")
        with (root / "prompt.md").open("a", encoding="utf-8") as handle_file:
            handle_file.write("\n\n## Проверка нашла в out/post.json — исправь и проверь снова\n")
            handle_file.writelines(f"- {item}\n" for item in found)
        result = run(root, runner, quota)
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
        post_id = deliver(bot, state_path, root, post, out, allowed=[draft["id"] for draft in drafts])
        if not post_id:
            progress.fail("черновик не отправился в Telegram")
            return False
    progress.finish("Готово: черновик выше, кнопки на нём" if post_id else "Готово")
    if answer:
        cs._say(bot, answer)
        with cs.st.state_transaction(state_path) as current:
            current.setdefault("messages", []).append({"at": None, "role": "studio", "text": answer[:2000]})
    return True
