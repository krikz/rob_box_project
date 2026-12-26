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

import fcntl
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
import uuid
from contextlib import contextmanager
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable, Iterator, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent))

import channel_lib as lib  # noqa: E402
import channel_studio as cs  # noqa: E402
import studio_agent_boards as boards  # noqa: E402
import studio_agent_check as check  # noqa: E402
import studio_feed_ledger as feed_ledger  # noqa: E402
import studio_feed_reel as feed_reel  # noqa: E402
import studio_file_look as look  # noqa: E402
import studio_inbox as inbox  # noqa: E402
import studio_jobs as jobs  # noqa: E402
import studio_media as smedia  # noqa: E402
import studio_progress as sp  # noqa: E402
import studio_queue as channel_queue  # noqa: E402
import studio_reply as reply  # noqa: E402
import studio_robot_log as robot_log  # noqa: E402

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

QUEUE = "agent_queue"  # ключ состояния: просьбы агенту — id, notes, files, targets, at[, tries, message_id, after,
# behind — id просьбы, над которой агент работал, когда пришла эта]; файлы — записи пачки (studio_pack.add)
MAX_TRIES = 2  # столько раз перезапуск может оборвать одну просьбу — третий раз она сама не начинается
STALE = 24 * 3600  # с: просьба старше суток без нового слова Шифу не начинается
BUSY_NAME = "agent.lock"  # в run/ студии: взят, пока агент работает, — studio_sync.sh не обновляет код студии
_LOCK = threading.Lock()
_WORKER: dict = {"running": False, "timer": None}  # разбор очереди в этом процессе
WITH_FILES = 60.0  # с: слова перед самыми файлами («сейчас пришлю видео») — об этих файлах
APART = 30 * 60.0  # с: файлы пришли в разное время — в задаче сказано, какой когда
FILES_KEPT = "Файлы остались у меня — присылать заново не нужно. Напиши «попробуй ещё», и начну снова."
TITLE = 60  # знаков просьбы в индикаторе и ответах
DRAFTS_SHOWN = 3  # черновиков на обсуждении в задаче агента: целевые и свежие
DRAFT_MEDIA_MAX = 60 * 1024 * 1024  # байт: медиа черновика копируется в задачу, если не больше
# Поля черновика о его медиа: у нового медиа не остаётся ни одного прежнего, у прежнего — все
MEDIA_FIELDS = (
    "media_path", "media_ref", "media_choice", "feed_studio", "feed_studio_delivered", "last_motion", "agent_job",
)  # fmt: skip


def enabled() -> bool:
    return os.environ.get(ENABLE_ENV) == "1"


# --------------------------------------------------------------------------- очередь
#
# Просьбы лежат в состоянии студии, а не в памяти: выкатка перезапускает сервис, и раньше задача (до 25 минут работы)
# пропадала вместе с просьбой — индикатор навсегда оставался на «Работаю над ней» (#7045).


def take(bot, state_path: Path, runner, note: str = "", out=print, post_id: str = "") -> None:
    """Слова Шифу — в очередь агента. Что пришло в течение ``SETTLE`` с, едет одной задачей.

    ``post_id`` — черновик, о котором речь (код понял по reply или по единственному свежему черновику). Файлы собирает
    ``studio_pack`` и ставит сюда же, вместе со словами о них.
    """
    with cs.st.state_transaction(state_path) as state:
        ahead = enqueue(state, [note] if note else [], [], [post_id] if post_id else [])
    follow(bot, state_path, runner, ahead, out)


def enqueue(state: dict, notes: list, files: list, targets: list) -> Optional[dict]:
    """Просьба — в очередь (под замком состояния) или к той, что ещё не начата.

    Возвращает просьбу, над которой агент работает, если новая встала за ней; иначе None."""
    queue = state.setdefault(QUEUE, [])
    fresh = _not_started(queue)
    ahead = next((item for item in queue if item.get("tries")), None)
    task = fresh or _new(queue)
    _add(task, notes, files, targets)
    task["at"] = time.time()
    if fresh or not ahead:
        return None
    task["behind"] = ahead["id"]
    return dict(ahead)


def follow(bot, state_path: Path, runner, ahead: Optional[dict], out=print) -> None:
    """Просьба в очереди — начать разбор. Агент занят другой (``ahead``) — Шифу узнаёт об этом сразу."""
    if ahead:
        said = f"Принял. Сейчас работаю над «{_title(ahead)}», это сделаю следующим. Допишешь до того — войдёт туда же."
        _submit(runner, "reply", cs._say, bot, said)
    _start(bot, state_path, runner, out)


def recall(state: dict, now: Optional[float] = None) -> dict:
    """Забрать из очереди просьбу, которую агент ещё не начал: пришли файлы, и она — о них (``studio_pack``).

    «Сейчас пришлю видео» и сами файлы — одна задача. Слова старше ``WITH_FILES`` без файлов — о другом."""
    now = time.time() if now is None else now
    queue = state.get(QUEUE) or []
    task = _not_started(queue)
    if task is None or not (task["files"] or now - task["at"] <= WITH_FILES):
        return {}
    queue.remove(task)
    return task


def resume(bot, state_path: Path, runner, out=print) -> bool:
    """После перезапуска сервиса: просьбы, оборванные, отложенные или ещё не начатые, продолжаются."""
    waiting = len(cs.st.load_state(state_path).get(QUEUE) or [])
    if not enabled() or not waiting:
        return False
    out(f"[studio-agent] после перезапуска в очереди просьб: {waiting} — продолжаю")
    _start(bot, state_path, runner, out)
    return True


def _not_started(queue: list) -> Optional[dict]:
    return next((task for task in queue if not task.get("tries") and not task.get("after")), None)


def _new(queue: list) -> dict:
    task = {"id": uuid.uuid4().hex[:8], "notes": [], "files": [], "targets": [], "at": 0.0}
    queue.append(task)
    return task


def _title(task: dict) -> str:
    """Просьба в одну строку: слова Шифу, подпись или сами файлы. Длинная кончается целым словом (проба 23.12)."""
    files = task["files"]
    said = [*task["notes"], *(item.get("caption") for item in files)]
    title = " ".join((next(filter(None, said), "") or _files_title(files)).split())
    return title if len(title) <= TITLE else title[: TITLE + 1].rsplit(" ", 1)[0] + "…"


def _files_title(files: list) -> str:
    if len(files) == 1 and files[0].get("path"):
        return f"файл {Path(files[0]['path']).name}"
    return f"{len(files)} {smedia.plural(len(files), 'файл', 'файла', 'файлов')}" if files else "просьба"


def _submit(runner, key: str, func: Callable, *args) -> None:
    """Работа — исполнителю студии; у файла из работы приёма и у таймера его нет, им — свой поток."""
    if runner is None:
        threading.Thread(target=func, args=args, daemon=True, name=key).start()
    else:
        runner.submit(key, func, *args)


def _add(task: dict, notes: list, files: list, targets: list) -> None:
    task["notes"] += notes
    task["files"] += files
    task["targets"] += [target for target in targets if target not in task["targets"]]


def _update(state_path: Path, task: dict, **fields) -> None:
    with cs.st.state_transaction(state_path) as state:
        for item in state.get(QUEUE) or []:
            if item["id"] == task.get("id"):
                item.update(fields)


def _drop(state_path: Path, task: dict, draft: str = "") -> bool:
    """Просьба закрыта: черновик у Шифу, или он получил ответ либо причину. True — её файлы снова ждут его слов.

    ``draft`` — её черновик: «только покороче», сказанное во время работы, — о нём, а не новый пост рядом. Поста нет —
    файлы не пропадают: их берёт просьба, сказанная во время работы, а без неё они возвращаются в пачку."""
    with cs.st.state_transaction(state_path) as state:
        queue = state.get(QUEUE) or []
        gone = next((item for item in queue if item["id"] == task.get("id")), None)
        if gone is None:
            return False
        queue.remove(gone)
        behind = [item for item in queue if item.get("behind") == gone["id"]]
        if draft:
            for item in behind:
                item["targets"] = item["targets"] or [draft]
        elif gone["files"] and behind:
            behind[0].update(files=gone["files"] + behind[0]["files"], notes=gone["notes"] + behind[0]["notes"])
            _add(behind[0], [], [], gone["targets"])
        elif gone["files"]:
            import studio_pack  # здесь: studio_pack сам тянет studio_agent

            studio_pack.back(state, gone["notes"], gone["files"], gone["targets"])
            return True
    return False


def _postpone(state_path: Path, task: dict, notes: list, files: list, targets: list, seconds: float) -> None:
    """Просьба ждёт сброса окна модели — вместе с теми, что уже ждут: после сброса это одна задача."""
    with cs.st.state_transaction(state_path) as state:
        queue = state.setdefault(QUEUE, [])
        queue[:] = [item for item in queue if item["id"] != task.get("id")]
        waiting = next((item for item in queue if item.get("after")), None) or _new(queue)
        _add(waiting, notes, files, targets)
        waiting["at"] = max(waiting["at"], task.get("at") or time.time())
        waiting["after"] = time.time() + seconds


def _wait(task: dict, now: float) -> float:
    """Через сколько секунд начинать: отложенную — к сроку, новую — когда Шифу помолчит ``SETTLE`` с."""
    if task.get("after"):
        return max(0.0, task["after"] - now)
    if task.get("tries") or task["at"] > now:  # оборвана перезапуском; часы хоста перевели назад
        return 0.0
    return max(0.0, SETTLE - (now - task["at"]))


def _next(state_path: Path) -> tuple:
    """(просьба, 0) — начинать; (None, секунды) — ближайшая ещё ждёт; (None, None) — очередь пуста.

    Попытка записывается до работы: если на ней сервис упадёт, следующий старт об этом узнает."""
    now = time.time()
    with cs.st.state_transaction(state_path) as state:
        queue = state.get(QUEUE) or []
        if not queue:
            return None, None
        task = min(queue, key=lambda item: _wait(item, now))
        wait = _wait(task, now)
        if wait > 0:
            return None, wait
        task["tries"] = (task.get("tries") or 0) + 1
        task.pop("after", None)
        return dict(task), 0.0


def _start(bot, state_path: Path, runner=None, out=print) -> None:
    """Начать разбор очереди, если он ещё не идёт."""
    with _LOCK:
        if _WORKER["running"]:
            return
        _WORKER["running"] = True
    _submit(runner, "studio-agent", _loop, bot, state_path, out)


def _wake(wait: Optional[float], bot, state_path: Path, out) -> None:
    """Вернуться к очереди через ``wait`` с — к сбросу окна модели; None — ждать нечего. Зовётся под ``_LOCK``."""
    if _WORKER["timer"] is not None:
        _WORKER["timer"].cancel()
    _WORKER["timer"] = None
    if wait is not None:
        timer = threading.Timer(wait, _start, args=(bot, state_path, None, out))
        timer.daemon = True
        timer.start()
        _WORKER["timer"] = timer


def _listen(bot, seconds: float, sleep: Callable[[float], None]) -> None:
    """Шифу может дописать ещё; «печатает…» — знак, что просьба получена."""
    typing = sp.ChatAction(bot, cs.SHIFU_CHAT_ID)
    typing.set("typing")
    sleep(seconds)
    typing.stop()


def _loop(bot, state_path: Path, out, sleep: Callable[[float], None] = time.sleep) -> None:
    """Разбор очереди: ждёт тишины, делает просьбу, убирает её; пока есть новые — следующую."""
    try:
        while True:
            with _LOCK:  # «пусто — заканчиваю» и «пришла новая» не разойдутся: _start ждёт этот же замок
                task, wait = _next(state_path)
                if task is None and (wait is None or wait > SETTLE):
                    _wake(wait, bot, state_path, out)
                    _WORKER["running"] = False
                    return
            if task is None:
                _listen(bot, wait, sleep)
                continue
            done = False
            try:
                with at_work():
                    done = handle(
                        bot, state_path, task["notes"], task["files"], out, targets=task["targets"], task=task
                    )
            except Exception as exc:  # noqa: BLE001 — задача упала: Шифу узнаёт причину, следующая идёт
                out(f"[studio-agent] задача упала: {type(exc).__name__}: {exc}")
                cs._say(bot, f"Студия не справилась с задачей: {type(exc).__name__}: {str(exc)[:300]}")
            if _drop(state_path, task) and not done:
                cs._say(bot, FILES_KEPT)
    except BaseException:
        with _LOCK:
            _WORKER["running"] = False
        raise


def run_dir() -> Path:
    """Рабочий каталог студии (``run/``): медиа, факты, отметки."""
    return Path(os.environ.get("STUDIO_TMP") or cs.REPO / "docker" / "studio" / "run")


@contextmanager
def at_work() -> Iterator[None]:
    """Замок на время задачи: пока он взят, studio_sync.sh не обновляет код студии — перезапуск оборвал бы агента.

    Процесс умер — замок снят. Время изменения файла — начало задачи: зависшую выкатка вечно не ждёт.
    """
    path = run_dir() / BUSY_NAME
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "a+", encoding="utf-8") as lock:
        fcntl.flock(lock.fileno(), fcntl.LOCK_EX)
        os.utime(path)
        yield


# --------------------------------------------------------------------------- задача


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

    Все три каталога бриф обещает готовыми, prompt.md — бриф и задача. Файл, который скачать не вышло, агенту назван:
    «собери из всех» без этого звучит как пропажа."""
    root = JOBS / job
    (root / "in").mkdir(parents=True, exist_ok=True)
    for name in ("work", "out"):
        (root / name).mkdir(exist_ok=True)
    listed, lost = [], []
    for item in files:
        source = Path(item.get("path") or "")
        if not source.is_file():
            lost.append(inbox.short_name(item.get("media") or {}))
            continue
        shutil.copy2(source, root / "in" / source.name)
        listed.append({
            "name": source.name, "caption": item.get("caption") or "", "bytes": source.stat().st_size,
            "at": item.get("at"), "about": look.told(item.get("about") or {}),
        })  # fmt: skip
    shown = [_show_draft(root, draft) for draft in drafts]
    (root / "prompt.md").write_text(prompt(job, notes, listed, history, shown, lost), encoding="utf-8")
    return root


def _look(files: list, progress) -> bool:
    """Кадры, речь и громкость файлов Шифу — словами в задачу: сам агент не видит и не слышит. True — видны люди."""
    known = [item for item in files if item.get("path") and look.kind(Path(item["path"]))]
    if not known or not look.enabled():
        return False
    progress.step("Смотрю кадры и слушаю звук")
    for number, item in enumerate(known, start=1):
        progress.note(f"Смотрю кадры и слушаю звук: {number} из {len(known)}")
        item["about"] = look.describe(Path(item["path"]), run_dir() / "media" / "look")
    progress.note("Смотрю кадры и слушаю звук: сверяю с журналом робота")
    robot_log.attach(known)
    return any(item["about"].get("people") for item in known)


def _show_draft(root: Path, draft: dict) -> dict:
    """Черновик в задаче: в in/drafts — копия медиа с обложкой и раскадровка ролика (пути песочницы)."""
    name = draft["id"]
    shown = {"id": name, "title": draft.get("title") or "", "body_html": draft.get("body_html") or "",
             "targeted": bool(draft.get("targeted"))}  # fmt: skip
    media = smedia.resolve(str(draft.get("media_path") or ""))
    if media is None or media.stat().st_size > DRAFT_MEDIA_MAX:
        return shown
    folder = root / "in" / "drafts"
    folder.mkdir(exist_ok=True)
    shown["media"] = f"drafts/{name}{media.suffix.lower()}"
    shutil.copy2(media, root / "in" / shown["media"])
    cover = lib.video_cover(media)
    if cover is not None:
        shutil.copy2(cover, folder / f"{name}{lib.COVER_SUFFIX}")
    board = boards.shown(media, root)
    if board:
        shown.update(board=f"drafts/{name}{feed_reel.BOARD_SUFFIX}", command=board.get("command"))
        (root / "in" / shown["board"]).write_text(json.dumps(board, ensure_ascii=False, indent=1), encoding="utf-8")
    made_in = str(draft.get("agent_job") or "")
    if made_in and (JOBS / made_in).is_dir():
        shown["job"] = made_in
    return shown


def _how_made(draft: dict, home: str) -> list:
    """Из чего сделано медиа черновика: поменять в ролике одно слово — не повод собирать его с нуля.

    Задача, где он сделан, названа всегда: «возьми другое видео» — о файлах, которые Шифу присылал в неё."""
    lines = []
    if draft.get("command"):
        lines = ["  ролик собран командой; другие слова, клипы, вид или музыка — повтори её с поправкой:",
                 f"  cd /engine && python3 -m feedstudio.cli {draft['command']}"]  # fmt: skip
    elif draft.get("board"):
        lines = [f"  раскадровка ролика: {home}/in/{draft['board']} — поправь копию в out/ и собери `render`"]
    if draft.get("job"):
        lines.append(f"  сделан в задаче {CONTAINER_JOBS}/{draft['job']}: файлы Шифу — в её in/, исходники — в work/"
                     " и out/, слова Шифу тогда — в prompt.md; только читай")  # fmt: skip
    return lines


def _ago(seconds: float) -> str:
    minutes = max(1, round(seconds / 60))
    return f"{minutes} мин" if minutes < 90 else f"{round(minutes / 60)} ч"


def _files_said(files: list, home: str, lost: list = (), now: Optional[float] = None) -> list:
    """Файлы Шифу в задаче: путь, подпись, что видно и слышно; пришли в разное время — ещё и когда."""
    now = time.time() if now is None else now
    times = [item["at"] for item in files if item.get("at")]
    apart = bool(times) and max(times) - min(times) > APART
    lines = ["Шифу прислал файлы:"] if files else []
    for item in files:
        age = f", прислан {_ago(now - item['at'])} назад" if apart and item.get("at") else ""
        caption = f" — подпись: «{item['caption']}»" if item["caption"] else ""
        lines.append(f"- {home}/in/{item['name']} ({item['bytes']} байт{age}){caption}")
        lines += [f"  {line}" for line in item.get("about") or []]
    if apart:
        lines.append("Файлы пришли в разное время: слова Шифу — прежде всего о последних.")
    if lost:
        lines.append(f"Не скачались (боту доступны файлы до 20 МБ), Шифу об этом уже сказано: {', '.join(lost)}.")
    return [*lines, ""] if lines else []


def _queue_said(home: str) -> list:
    """Очередь канала в задаче: на «что выйдет?» агент отвечает по ней, а новый порядок просит файлом.

    Простые просьбы («пост про хор первым») код понимает сам и до агента не доводит (``studio_queue_words``)."""
    try:
        plan = channel_queue.current()
    except (OSError, ValueError):
        return []  # очередь не читается: об этом в журнале скажет публикатор, задаче она не мешает
    if not plan:
        return ["Очередь канала пуста: одобренных постов нет.", ""]
    lines = ["Очередь канала — одобренные посты, по одному в слот (вт, чт, сб в 11:00 по GMT+1). Номера — для тебя:"]
    lines += [f"- {lib.number_of(post)}: {lib.slot_text(slot)} — «{lib.headline(post.body)}»" for post, slot in plan]
    return [
        *lines,
        f"Просит другой порядок выхода — запиши его в {home}/out/queue.json: {{\"order\": [номера подряд]}}; кого",
        "не назвал, встанут следом, как стояли. Снять с очереди — {\"remove\": [номера]}: пост станет черновиком.",
        "Очередь меняет студия и сама показывает ему итог.",
        "",
    ]


def prompt(job: str, notes: list, files: list, history: list, drafts: list = (), lost: list = ()) -> str:
    home = f"{CONTAINER_JOBS}/{job}"
    lines = [BRIEF.read_text(encoding="utf-8").replace("{JOB}", home), "", "## Задача", ""]
    if history:
        lines += ["Ход разговора до этого (последние реплики):", *history, ""]
    if drafts:
        lines.append("Черновики на обсуждении (Шифу их видит в чате с кнопками):")
        about = " — речь о нём, если слова Шифу не просят новый пост" if files else " — Шифу говорит о нём"
        for draft in drafts:
            mark = about if draft["targeted"] else ""
            media = f"; медиа: {home}/in/{draft['media']}" if draft.get("media") else "; без медиа"
            lines.append(f"- {draft['id']} «{draft['title']}»{mark}{media}")
            lines += _how_made(draft, home)
            lines.append(f"  текст: {draft['body_html'][:1500]}")
        lines += ["Просьба о черновике — сделай его новый вариант и укажи в post.json \"replaces\": \"<id>\":"
                  " студия заменит черновик. Меняешь только текст — поле media не пиши, медиа останется."
                  " Без replaces — новый пост.", ""]  # fmt: skip
    lines += _queue_said(home)
    if notes:
        lines += ["Шифу написал:", *[f"«{note}»" for note in notes], ""]
    lines += _files_said(files, home, lost)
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
    """(ответ Шифу, черновик или None, проблемы черновика). Читает только out/ и in/ задачи."""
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
    if not isinstance(data, dict):
        return answer, None, ["post.json — не объект {…}"]
    body = str(data.get("body_html") or "").strip()
    name = check.media_name(data, root)
    media = _media(out, name) or _media(root / "in", name)
    first = re.sub(r"<[^>]+>", "", body.splitlines()[0] if body else "")[:90]
    post = {
        "title": str(data.get("title") or "").strip() or first,
        "body_html": body,
        "tags": lib.extract_tags(body),
        "media_path": str(media) if media else "",
        "replaces": str(data.get("replaces") or "").strip(),
    }
    if name and media is None:
        return answer, post, [f"медиа {name} не в out/ задачи или не фото/GIF/видео"]
    return answer, post, problems(post, root)


def queue_requests(root: Path) -> list:
    """Что агент просит сделать с очередью (out/queue.json) — просьбами для ``studio_queue.job``. Пусто — ничего.

    Песочнице верят не на слово: номера сверяются с очередью, любой чужой — и очередь не меняется вовсе."""
    path = root / "out" / "queue.json"
    if not path.is_file():
        return []
    try:
        asked = json.loads(path.read_text(encoding="utf-8"))
        names = {lib.number_of(post): post.name for post, _slot in channel_queue.current()}
        gone, order = ([names[int(number)] for number in asked.get(key) or []] for key in ("remove", "order"))
    except (OSError, ValueError, TypeError, KeyError, AttributeError):
        return [{"do": "unclear"}]
    order = [name for name in order if name not in gone]
    found = [{"do": do, "posts": posts} for do, posts in (("drop", gone), ("head", order)) if posts]
    return found or [{"do": "unclear"}]


def _media(folder: Path, name: str) -> Optional[Path]:
    """Файл медиа — только внутри ``folder`` задачи (out/ или in/) и только фото, GIF или видео."""
    if not name:
        return None
    candidate = Path(name)
    if not candidate.is_absolute():
        candidate = folder.parent / candidate if candidate.parts[:1] == (folder.name,) else folder / candidate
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
    wanted = post.get("replaces") or ""
    if allowed is not None and wanted not in allowed:
        wanted = ""
    replaced = (cs.st.load_state(state_path).get("posts") or {}).get(wanted) or {}
    if replaced.get("status") != "proposed":
        replaced = {}
    record = {key: value for key, value in post.items() if key not in ("replaces", "media_path")}
    record.update(id=wanted if replaced else "p" + root.name[1:], note=f"агент студии, задача {root.name}")
    record.update(_media_fields(root, str(post.get("media_path") or ""), record["id"], replaced))
    if replaced:
        return record["id"] if _rework(bot, state_path, replaced, record, out) else ""
    cs.register_post(state_path, record)
    if not cs.send_post(bot, record, cs.SHIFU_CHAT_ID, out=out):
        return ""
    cs.register_post(state_path, record)
    return record["id"]


def _media_fields(root: Path, media: str, post_id: str, replaced: dict) -> dict:
    """Поля записи о медиа. Медиа то же, что в прежней версии, — все они прежние; новое копируется к медиа студии.

    Рядом с новым роликом ложатся обложка (без неё в ленте — случайный первый кадр) и раскадровка: по ней кнопка
    «Анимация» меняет оформление, а следующая задача — слова. У переделки имя файла своё: прежняя версия цела."""
    if not media:
        return {}
    source, before = Path(media), smedia.resolve(str(replaced.get("media_path") or ""))
    if before is not None and filecmp.cmp(before, source, shallow=False):
        return {key: replaced[key] for key in MEDIA_FIELDS if replaced.get(key)}
    folder = run_dir() / "media" / "agent"
    folder.mkdir(parents=True, exist_ok=True)
    stem = f"{post_id}-{root.name[1:]}" if replaced else post_id
    target = folder / f"{stem}{source.suffix.lower()}"
    shutil.copy2(source, target)
    cover, board = _cover(root, source), boards.made(root, source)
    if cover is not None:
        shutil.copy2(cover, folder / f"{stem}{lib.COVER_SUFFIX}")
    if board:
        path = folder / f"{stem}{feed_reel.BOARD_SUFFIX}"
        path.write_text(json.dumps(board, ensure_ascii=False, indent=1), encoding="utf-8")
    fields = {"media_path": str(target), "agent_job": root.name}
    return fields | {"feed_studio": feed_ledger.from_board(board, str(target))} if board else fields


def _rework(bot, state_path: Path, replaced: dict, record: dict, out) -> bool:
    """Новый вариант вместо прежнего. Не отправился — прежний цел: и сообщение в чате, и запись с её медиа."""
    fresh = {key: value for key, value in replaced.items() if key not in MEDIA_FIELDS} | record
    old_id = replaced.get("message_id")
    if not cs.send_post(bot, fresh, cs.SHIFU_CHAT_ID, out=out):
        return False
    if old_id and old_id != fresh.get("message_id"):
        fresh["old_message_ids"] = [*(replaced.get("old_message_ids") or []), old_id]
        jobs.retire_message(bot, cs.SHIFU_CHAT_ID, old_id, replaced.get("message_kind"), fresh["id"])
    fields = {key: fresh.get(key) for key in (*record, *MEDIA_FIELDS)}
    jobs.save_fields(state_path, fresh["id"], fields | jobs.message_fields(fresh))
    return True


def _refusal(task: dict) -> str:
    """Почему просьбу нельзя начинать без нового слова Шифу; пусто — можно."""
    if (task.get("tries") or 0) > MAX_TRIES:
        return "начинал дважды, и оба раза студия перезапускалась посреди работы"
    if task.get("at") and time.time() - task["at"] > STALE:
        return "она лежит больше суток, без твоего слова начинать не стал"
    return ""


def handle(
    bot, state_path: Path, notes: list, files: list, out=print, runner: Optional[Callable] = None,
    quota: Callable = quota_used, targets: list = (), task: Optional[dict] = None,
) -> bool:
    """Одна просьба: можно ли начинать → работа. ``task`` — её запись в очереди: попытка и прежний индикатор."""
    task = task or {}
    title = _title({"notes": notes, "files": files})
    progress = sp.Progress(bot, cs.SHIFU_CHAT_ID, f"Студия: {title}")
    progress.message_id = task.get("message_id")
    refusal = _refusal(task)
    if refusal:
        if progress.message_id:
            progress.fail(refusal)
        cs._say(bot, f"Просьбу «{title}» не сделал: {refusal}. Нужна — напиши её ещё раз.")
        return False
    if (task.get("tries") or 0) > 1:
        progress.step("Студия перезапустилась посреди работы — начинаю заново")
    progress.step("Смотрю запас модели")
    _update(state_path, task, message_id=progress.message_id)
    window = quota()
    busy = _busy(window, START_PERCENT, WEEK_START_PERCENT)
    if busy and window.get("week", 0) >= WEEK_START_PERCENT:
        progress.fail(f"{busy} — модель бережём для робота, задачу без тебя не начну")
        return False
    if busy:
        # не отказ: просьба остаётся в очереди и начинается сама после сброса 5-часового окна
        _postpone(state_path, task, notes, files, list(targets), window.get("seconds", 0) + 120)
        progress.fail(f"{busy} — начну сам после сброса в {window['reset']}")
        return False
    try:
        return _work(bot, state_path, notes, files, list(targets), task, progress, runner, quota, out)
    except Exception as exc:
        progress.fail(f"{type(exc).__name__}: {str(exc)[:200]}")
        raise


def _work(
    bot, state_path: Path, notes: list, files: list, targets: list, task: dict, progress, runner, quota, out,
) -> bool:
    """Работа над просьбой: каталог → агент → проверка (одна правка по замечаниям) → черновик и ответ Шифу."""
    progress.step("Готовлю задачу и файлы")
    state = cs.st.load_state(state_path)
    history = reply.conversation_history(state, HISTORY)
    job = job_id()
    # /engine в песочнице — каталог движка на хосте: на закреплённой версии, иначе в нём нет инструментов брифа
    engine_note = engine_ready()
    if engine_note:
        out(f"[studio-agent] {engine_note}")
    # черновики — только те, о которых речь: проба 22.12 без цели листала все и чуть не заменила чужой
    drafts = [draft for draft in open_drafts(state, targets) if draft["targeted"]]
    people = _look(files, progress)
    root = prepare(job, notes, files, history, drafts)
    out(f"[studio-agent] задача {job}: слов {len(notes)}, файлов {len(files)}")
    progress.step(f"Работаю над ней (до {RUN_BUDGET // 60} мин)")
    result = run(root, runner, quota)
    answer, post, found = collect(root)
    if found:
        progress.step("Правлю пост по замечаниям проверки")
        with (root / "prompt.md").open("a", encoding="utf-8") as handle_file:
            handle_file.write("\n\n## Проверка нашла в out/post.json — исправь и проверь снова\n")
            handle_file.writelines(f"- {item}\n" for item in found)
        result = run(root, runner, quota)
        answer, post, found = collect(root)
    about_queue = queue_requests(root)
    made = "есть" if post else "нет"
    code, seconds = result.get("code"), result.get("seconds")
    out(f"[studio-agent] задача {job}: код {code}, {seconds} с, пост {made}, замечаний {len(found)}")
    if post is None and not answer and not found and not about_queue:
        progress.fail(result.get("reason") or "агент закончил без ответа и без поста")
        return False
    if found:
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
        _drop(state_path, task, draft=post_id)  # черновик у Шифу: перезапуск до ответа не должен прислать второй
    done = "Готово: черновик выше, кнопки на нём" if post_id else "Готово"
    progress.finish(f"{done}. {look.PEOPLE_LINES[True]}" if post_id and people else done)
    if answer and not (about_queue and post is None):  # про очередь говорит код — то, что на диске, а не слова агента
        cs._say(bot, answer)
        with cs.st.state_transaction(state_path) as current:
            current.setdefault("messages", []).append({"at": None, "role": "studio", "text": answer[:2000]})
    for request in about_queue:
        channel_queue.job(bot, state_path, request, out)
    return True
