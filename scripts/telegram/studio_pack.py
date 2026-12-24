"""Пачка файлов от Шифу: несколько записей об одном — одна просьба агенту, со всеми сразу (#6310).

Разбор 24.12. Шифу прислал десять видео с промежутками до 48 с и следом слова: «Это все файлы на новый пост про то,
как теперь поёт Химера хором, нужно собрать из всего один ролик». Студия десять раз спросила «куда этот файл?»,
помнила только последний, и пост вышел из одного видео. Теперь:

  * файлы копятся в состоянии студии (``pack``) и скачиваются сразу, по одному;
  * слова Шифу до файлов, в подписи, после них или ответом на любой — описание всей пачки;
  * слов нет — один вопрос с кнопками, когда файлы перестали приходить; пришёл ещё файл — вопрос заменяется новым;
  * файл тяжелее 20 МБ боту не скачать: студия называет такие длительностью, запись, присланная легче, встаёт на место;
  * один файл без слов ответом на черновик — медиа этого черновика, как и раньше (``studio_inbox.attach_job``);
  * агент не справился или ответил без поста — файлы и слова ждут дальше: «попробуй ещё» не требует слать их заново;
  * перезапуск сервиса пачку не теряет (``resume``).

Одиночный MP3 — не пачка, а трек под ролик: его принимает ``studio_inbox``. Работает только с агентом студии
(``STUDIO_AGENT=1``): собрать один ролик из многих записей может он, а не ответчик.
"""

from __future__ import annotations

import threading
import time
from pathlib import Path
from typing import Optional

import channel_studio as cs
import studio_agent as agent
import studio_file_post as file_post
import studio_inbox as inbox
import studio_intent as intent
import studio_media as smedia
import studio_progress as sp

KEY = "pack"  # ключ состояния студии; поля пачки — в ``_new``
OPEN = 12 * 3600.0  # с без новых файлов и слов: дольше пачка не ждёт
ASK_AFTER = 30.0  # с тишины до вопроса, если слов нет
QUIET = 60.0  # с тишины до работы, если слова есть: 24.12 между файлами одной пачки проходило до 48 с
DRAFT_FIRST = 10 * 60.0  # с: позже ответ на черновик — снова о черновике, а не о присланных файлах
TRIES = 2  # попыток скачать: сбой сети — не повод просить файл заново
NOTE_CHARS = 2000
LIMIT = f"{inbox.BOT_FILE_LIMIT // 1024 // 1024} МБ"

NEW_POST = "Новый пост из этих файлов"  # кнопка; она же — слова Шифу в задаче агента
INTO_DRAFT = "Эти файлы — в этот черновик"
CANCELLED = "Понял: пост из этих файлов не собираю. Файлы сохранены — напиши, если понадобятся."
LOST = "Файлов, о которых спрашивал, уже не найти — пришли их ещё раз."
BUSY = "Уже работаю над этим черновиком — пришли файл ещё раз, когда закончу."
# Просьбы о тексте: черновик показан после файлов — «короче» сказано о нём
REWORK = (intent.ACTION_SHORTER, intent.ACTION_SIMPLER, intent.ACTION_ANGLE, intent.ACTION_EDIT)

_LOCK = threading.Lock()
_WORKER = {"running": False}  # разбор пачки в этом процессе
_NEWS = threading.Event()  # пришёл файл, слова или нажатие: паузу пересчитать


# --------------------------------------------------------------------------- состояние


def _new(now: float, files: list, notes: list, targets: list) -> dict:
    """``at`` — последнее слово или файл, ``files_at`` — последний файл, ``asked_at`` — вопрос с кнопками.

    ``told`` — слова Шифу есть, ``replied`` — файл прислан ответом на черновик, ``pressed`` — нажата кнопка."""
    told = bool(notes) or any(item.get("caption") for item in files)
    return {
        "files": files, "notes": notes, "targets": targets, "at": now, "files_at": now, "asked_at": 0.0,
        "ask_message_id": None, "told": told, "replied": False, "pressed": False,
    }  # fmt: skip


def opened(state: Optional[dict], now: Optional[float] = None) -> dict:
    """Пачка, которая ещё ждёт слов или работы; пусто — её нет."""
    pack = (state or {}).get(KEY) or {}
    now = time.time() if now is None else now
    return pack if pack.get("files") and now - pack["at"] <= OPEN else {}


def add(
    state: dict,
    media: dict,
    message_id: int,
    caption: str = "",
    reply_to: Optional[int] = None,
    now: Optional[float] = None,
) -> dict:
    """Файл — в пачку. Просьба, которую агент ещё не начал («сейчас пришлю видео»), забирается из очереди в неё же."""
    now = time.time() if now is None else now
    pack = opened(state, now)
    if not pack:
        before = agent.recall(state, now)
        pack = _new(now, before.get("files") or [], before.get("notes") or [], before.get("targets") or [])
        state[KEY] = pack
    item = {
        "message_id": message_id, "media": media, "caption": (caption or "").strip()[:NOTE_CHARS], "path": "",
        "reason": "", "at": now,
    }  # fmt: skip
    others = [old for old in pack["files"] if not _same_but_lighter(old, item)]
    item["copy"] = len(others) < len(pack["files"])
    pack["files"] = [*others, item]
    draft = _draft_of(state, reply_to)
    if draft:
        _aim(pack, [draft])
        pack["replied"] = True
    pack.update(at=now, files_at=now, told=pack["told"] or bool(item["caption"]))
    return pack


def _same_but_lighter(old: dict, item: dict) -> bool:
    """Запись, которую скачать не вышло, прислана ещё раз: та же длительность или то же имя."""
    before, media = old["media"], item["media"]
    if not old["reason"]:
        return False
    if before.get("seconds") and media.get("seconds"):
        return abs(before["seconds"] - media["seconds"]) <= 1
    return bool(before.get("name")) and before["name"] == media.get("name")


def _aim(pack: dict, targets: list) -> None:
    pack["targets"] += [target for target in targets if target not in pack["targets"]]


def _draft_of(state: dict, reply_to: Optional[int]) -> str:
    """Черновик на обсуждении, на который ответил Шифу; пусто — не на черновик."""
    if reply_to is None:
        return ""
    return next((post_id for post_id, record in intent.drafts(state) if reply_to in intent.message_ids(record)), "")


def hears(state: dict, note: str, reply_to: Optional[int] = None, now: Optional[float] = None) -> str:
    """Слова Шифу при открытой пачке: «note» — о ней, «cancel» — отказ, пусто — не о ней (или её нет)."""
    now = time.time() if now is None else now
    pack = opened(state, now)
    if not pack:
        return ""
    draft = _draft_of(state, reply_to)
    if file_post.cancels(note) and not draft:
        state.pop(KEY)
        return "cancel"
    files = {item["message_id"] for item in pack["files"]}
    on_files = reply_to is not None and reply_to in files | {pack["ask_message_id"]}
    if not on_files and _about_draft(state, pack, note, draft, now):
        return ""
    if draft:
        _aim(pack, [draft])
    pack["notes"].append((file_post.own_words(note) or note)[:NOTE_CHARS])
    pack.update(told=True, at=now)
    return "note"


def _about_draft(state: dict, pack: dict, note: str, draft: str, now: float) -> bool:
    """Слова — черновику, а не присланным файлам: публикация, ответ на черновик позже файлов, «короче» к новому."""
    drafts, action = intent.drafts(state), intent.classify(note)
    if not drafts:
        return False
    if action in (intent.ACTION_PUBLISH, intent.ACTION_POST):
        return True
    if draft or any(intent.quotes(note, record) for _post_id, record in drafts):
        return now - pack["files_at"] > DRAFT_FIRST
    return action in REWORK and max(intent.activity(record) for _post_id, record in drafts) >= pack["files_at"]


def back(state: dict, notes: list, files: list, targets: list, now: Optional[float] = None) -> None:
    """Агент закончил без поста: его файлы и слова снова ждут Шифу. Вопрос не задаётся — ответ он уже получил."""
    now = time.time() if now is None else now
    pack = opened(state, now)
    if pack:
        known = {item["message_id"] for item in pack["files"]}
        pack["files"] = [item for item in files if item.get("message_id") not in known] + pack["files"]
        pack["notes"] = notes + pack["notes"]
        _aim(pack, targets)
        return
    last = max(item.get("at") or 0.0 for item in files)
    state[KEY] = dict(_new(now, files, notes, targets), told=False, asked_at=now, files_at=min(last, now))


# --------------------------------------------------------------------------- шаги


def start(bot, state_path: Path, runner=None, out=print) -> None:
    """Начать разбор пачки; уже идёт — он узнаёт о новом сразу, а не после паузы."""
    with _LOCK:
        _NEWS.set()
        if _WORKER["running"]:
            return
        _WORKER["running"] = True
    agent._submit(runner, "studio-pack", _loop, bot, state_path, runner, out)


def resume(bot, state_path: Path, runner, out=print) -> bool:
    """После перезапуска сервиса: файлы докачиваются, вопрос или работа продолжаются."""
    files = opened(cs.st.load_state(state_path)).get("files") or []
    if not agent.enabled() or not files:
        return False
    out(f"[studio-pack] после перезапуска в пачке файлов: {len(files)} — продолжаю")
    start(bot, state_path, runner, out)
    return True


def _loop(bot, state_path: Path, runner, out) -> None:
    """Скачать файлы, дождаться тишины и отдать пачку агенту — или спросить, что с ней делать."""
    typing = sp.ChatAction(bot, cs.SHIFU_CHAT_ID)
    typing.set("typing")
    try:
        while True:
            with _LOCK:  # «делать нечего» и «пришёл файл» не разойдутся: start ждёт этот же замок
                _NEWS.clear()
                with cs.st.state_transaction(state_path) as state:
                    step, data = _advance(state, time.time())
                if step == "idle":
                    _WORKER["running"] = False
                    return
            if step == "wait":
                _NEWS.wait(data)
            else:
                STEPS[step](bot, state_path, runner, data, out)
    except BaseException:
        with _LOCK:
            _WORKER["running"] = False
        raise
    finally:
        typing.stop()


def _advance(state: dict, now: float) -> tuple:
    """Следующий шаг пачки и его данные. Зовётся под замком состояния: решение и запись о нём — одно целое."""
    pack = opened(state, now)
    if not pack:
        return "idle", None
    unread = next((item for item in pack["files"] if not item["path"] and not item["reason"]), None)
    if unread:
        return "download", dict(unread)
    asked = pack["asked_at"] >= pack["files_at"]
    go, alone = _can_go(pack, asked), _alone(pack)
    if asked and not go and not alone:
        return "idle", None
    left = _pause(pack) - max(0.0, now - pack["files_at"])
    if left > 0:
        return "wait", left
    if go:
        state.pop(KEY)
        targets = pack["targets"] or ([] if pack["pressed"] else _shown(state, now))
        return "give", (pack, agent.enqueue(state, pack["notes"], pack["files"], targets))
    if alone:
        state.pop(KEY)
        return "attach", pack
    prior = pack["ask_message_id"]
    pack.update(asked_at=now, ask_message_id=None)
    return "ask", (question(pack), _keyboard(state) if _ready(pack) else None, prior)


def _ready(pack: dict) -> list:
    return [item for item in pack["files"] if item["path"]]


def _can_go(pack: dict, asked: bool) -> bool:
    """Слова есть и файлы тоже. Не скачался ни один — сперва сказать об этом, а дальше решает новое слово Шифу."""
    return pack["told"] and (bool(_ready(pack)) or (asked and pack["at"] > pack["asked_at"]))


def _alone(pack: dict) -> bool:
    """Один файл без слов ответом на черновик: спрашивать не о чем — он и есть медиа черновика."""
    if len(pack["files"]) != 1 or not pack["replied"] or pack["told"]:
        return False
    path = pack["files"][0]["path"]
    return bool(path) and smedia.kind_of(Path(path)) is not None


def _pause(pack: dict) -> float:
    if pack["pressed"]:
        return 0.0
    return QUIET if pack["told"] else ASK_AFTER


def _shown(state: dict, now: float) -> list:
    """Единственный черновик, показанный только что: слова могут быть и о нём — решит агент."""
    fresh = [
        post_id for post_id, record in intent.drafts(state) if now - intent.activity(record) <= intent.LAST_SHOWN_WINDOW
    ]
    return fresh if len(fresh) == 1 else []


def _download(bot, state_path: Path, _runner, item: dict, out) -> None:
    """Скачать один файл; причина неудачи остаётся в пачке — её назовёт вопрос или «Беру в работу»."""
    path, reason = None, ""
    for _attempt in range(TRIES):
        try:
            path, reason = inbox.download(bot, item["media"], agent.run_dir() / "media" / "inbox", item["message_id"])
        except Exception as exc:  # noqa: BLE001 — сбой на одном файле не оставляет пачку без ответа
            path, reason = None, f"скачивание: {type(exc).__name__}"
        if path is not None or inbox.over_limit(reason):
            break
    reason = "" if path is not None else reason or "не скачался"
    with cs.st.state_transaction(state_path) as state:
        for kept in (state.get(KEY) or {}).get("files") or []:
            if kept["message_id"] == item["message_id"]:
                kept.update(path=str(path or ""), reason=reason)
    out(f"[studio-pack] файл {item['message_id']}: {reason or path.name}")


def _ask(bot, state_path: Path, _runner, data: tuple, out) -> None:
    """Один вопрос на всю пачку; прежний, заданный до новых файлов, убирается."""
    text, keyboard, prior = data
    if prior:
        bot.delete_message(cs.SHIFU_CHAT_ID, prior)
    sent = bot.send_message(cs.SHIFU_CHAT_ID, text, keyboard=keyboard, parse_mode=None)
    message_id = ((sent or {}).get("result") or {}).get("message_id")
    with cs.st.state_transaction(state_path) as state:
        if state.get(KEY):
            state[KEY]["ask_message_id"] = message_id
    out(f"[studio-pack] {text}")


def _attach(bot, state_path: Path, runner, pack: dict, out) -> None:
    item, draft = pack["files"][0], pack["targets"][0]
    key = f"post:{draft}"
    if runner is not None and not runner.claim(key):
        cs._say(bot, BUSY)
        return
    args = (bot, state_path, draft, item["media"], item["caption"], item["message_id"], out, Path(item["path"]))
    agent._submit(runner, key, inbox.attach_job, *args)


def _give(bot, state_path: Path, runner, data: tuple, out) -> None:
    """Пачка уже в очереди агента: сказать об этом Шифу и начать."""
    pack, ahead = data
    said = started(pack)
    if pack["ask_message_id"]:
        bot.edit_message_text(cs.SHIFU_CHAT_ID, pack["ask_message_id"], said, parse_mode=None)
    elif len(_ready(pack)) < len(pack["files"]) or _copies(pack):
        cs._say(bot, said)
    out(f"[studio-pack] {said}")
    agent.follow(bot, state_path, runner, ahead, out)


STEPS = {"download": _download, "ask": _ask, "attach": _attach, "give": _give}


def press(bot, state_path: Path, item_id: str, runner, out=print) -> None:
    """Кнопка под вопросом: файлы — в черновик ``item_id`` или в новый пост.

    Ключ ``post:<item_id>`` у исполнителя уже занят этой работой, поэтому один файл ставится в черновик здесь же."""
    draft = "" if item_id == cs.FILE_NEW_POST else item_id
    with cs.st.state_transaction(state_path) as state:
        pack = opened(state)
        alone = bool(pack and draft) and _alone(dict(pack, replied=True))
        if alone:
            state.pop(KEY)
        elif pack:
            pack["notes"].append(INTO_DRAFT if draft else NEW_POST)
            pack.update(targets=[draft] if draft else [], told=True, pressed=True, at=time.time())
    if not pack:
        cs._say(bot, LOST)
    elif alone:
        item, said = pack["files"][0], f"Ставлю в черновик {draft}."
        if pack["ask_message_id"]:
            bot.edit_message_text(cs.SHIFU_CHAT_ID, pack["ask_message_id"], said, parse_mode=None)
        args = (item["media"], item["caption"], item["message_id"], out, Path(item["path"]))
        inbox.attach_job(bot, state_path, draft, *args)
    else:
        start(bot, state_path, runner, out)


# --------------------------------------------------------------------------- слова


def _count(number: int) -> str:
    return f"{number} {smedia.plural(number, 'файл', 'файла', 'файлов')}"


def _missed(pack: dict) -> tuple:
    """Чего нет: (слишком тяжёлые, не скачавшиеся из-за сбоя) — как их назвать Шифу."""
    lost = [item for item in pack["files"] if item["reason"]]
    heavy = [inbox.short_name(item["media"]) for item in lost if inbox.over_limit(item["reason"])]
    return heavy, [inbox.short_name(item["media"]) for item in lost if not inbox.over_limit(item["reason"])]


def _copies(pack: dict) -> list:
    """Файл той же длины занял место не скачавшегося. Это догадка: Шифу её видит и может поправить."""
    names = [inbox.short_name(item["media"]) for item in _ready(pack) if item.get("copy")]
    return [f"{', '.join(names)} посчитал копией того, что не скачалось."] if names else []


def question(pack: dict) -> str:
    """Что пришло, чего не хватает и что с этим делать — одним сообщением."""
    total, ready = len(pack["files"]), len(_ready(pack))
    heavy, broken = _missed(pack)
    said = ["Получил файл." if total == 1 else f"Получил {_count(total)}."]
    if 0 < ready < total:
        said = [f"Получил {_count(total)}, скачал {ready}."]
    said += _copies(pack)
    if heavy:
        them = "его" if len(heavy) == 1 else "их"
        said.append(f"Тяжелее {LIMIT} боту не скачать: {', '.join(heavy)} — пришли {them} качеством пониже, добавлю.")
    if broken:
        said.append(f"Из-за сбоя не скачалось: {', '.join(broken)} — пришли ещё раз.")
    if ready:
        said.append(f"Напиши, какой пост {'с ним сделать' if ready == 1 else 'из них собрать'}, или жми кнопку.")
    elif pack["told"]:
        said.append("Слова записал: придёт файл — сразу соберу.")
    return " ".join(said)


def started(pack: dict) -> str:
    """Что ушло в работу и чего в ней нет."""
    ready = len(_ready(pack))
    heavy, broken = _missed(pack)
    said = [f"Беру в работу {_count(ready)}." if ready else "Беру в работу твои слова, файлов нет."]
    if heavy:
        said.append(f"Без этих: {', '.join(heavy)} — тяжелее {LIMIT}, боту не скачать.")
    if broken:
        said.append(f"Из-за сбоя не скачалось: {', '.join(broken)}.")
    return " ".join(said + _copies(pack))


def _keyboard(state: dict) -> dict:
    """Кнопки вопроса: черновики на обсуждении и «новый пост»."""
    drafts = [post_id for post_id, _record in intent.drafts(state)[: intent.PICK_MAX]]
    keyboard = intent.pick_keyboard(state, drafts, cs.ACTION_PACK)
    data = f"studio:post:{cs.FILE_NEW_POST}:{cs.ACTION_PACK}"
    keyboard["inline_keyboard"].append([{"text": NEW_POST, "callback_data": data}])
    return keyboard
