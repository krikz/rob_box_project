"""Тяжёлая работа студии: собрать черновик, переделать текст, сменить медиа.

Всё здесь идёт ВНЕ опроса кнопок (поток JobRunner в channel_studio.watch) и ВНЕ замка
состояния: модель думает десятки секунд, рендер — секунды. Состояние пишется короткими
транзакциями до и после.

Каждая работа ведёт индикатор (studio_progress.Progress): одно сообщение, которое правится
на месте по реальным шагам, плюс sendChatAction. Ошибка — строка «Не вышло на шаге …: причина».
Фразы об успехе строит код из результата вызова (ADR-0148), модель их не пишет.
"""

from __future__ import annotations

import json
import os
import subprocess
import time
from pathlib import Path
from typing import Optional

import channel_lib as lib
import channel_studio as cs
import studio_media as smedia
import studio_progress as sp
import studio_rules
import studio_state as st

REPO = Path(__file__).resolve().parents[2]
REFINE_LABELS = {
    cs.ACTION_SHORTER: "короче",
    cs.ACTION_SIMPLER: "проще",
    cs.ACTION_ANGLE: "другая подача",
    cs.ACTION_MEDIA: "другое медиа",
    cs.ACTION_FREEFORM: "правка по твоему сообщению",
    cs.ACTION_ANIMATE: "анимация",
    cs.ACTION_VIDEO: "видео",
}
# Действия, которым не нужны факты сессии: ролик берёт материал с песочницы, а не из facts.json.
NO_FACTS_ACTIONS = (cs.ACTION_ANIMATE, cs.ACTION_VIDEO)
# «Пришли пост» — готовое, модель и факты не нужны.
FACTS_FREE_ACTIONS = (cs.ACTION_POST,)
GH_REPO = os.environ.get("STUDIO_GH_REPO", "krikz/rob_box_project")


def run_dir() -> Path:
    return Path(os.environ.get("STUDIO_TMP", REPO / "docker" / "studio" / "run"))


def load_run_facts(path: Optional[Path] = None) -> list:
    """Факты последней сессии — из файла, который собрала studio_facts."""
    path = path or Path(os.environ.get("STUDIO_FACTS", run_dir() / "facts.json"))
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return []
    if isinstance(data, list):
        return data
    return data.get("visible_facts") or data.get("facts") or []


def _own_facts(record: dict, facts: list) -> list:
    """Факты черновика: свои (``own_facts``) как есть, остальные по ключам — из фактов сессии, а которых там нет,
    из самой записи (``fact_dicts``).

    Раньше — только из фактов сессии. У черновика, чьей темы в них нет (тема редактора движка, пост по файлу
    Шифу), своих фактов выходило ноль, и правка текста шла по ВСЕМ фактам сессии — сотням чужих.
    """
    own = list(record.get("own_facts") or [])
    have = {fact.get("key") for fact in own}
    keys = set(record.get("fact_keys") or []) - have
    session = [fact for fact in facts if fact.get("key") in keys]
    have |= {fact.get("key") for fact in session}
    stored = [f for f in record.get("fact_dicts") or [] if f.get("key") in keys and f.get("key") not in have]
    return own + session + stored


def _check_line(checks: dict) -> str:
    """«Проверяю цифры: 5/5 ✓, длина 640/1024» — из счёта, который посчитал код."""
    total, good = checks.get("numbers", 0), checks.get("numbers_ok", 0)
    mark = "✓" if total == good else "✗"
    line = f"Проверяю цифры: {good}/{total} {mark}"
    line += ", имена ✓" if not checks.get("names_bad") else f", имён не из фактов: {checks['names_bad']}"
    if checks.get("length"):
        line += f", длина {checks['length']}/{lib.CAPTION_LIMIT}"
    return line


check_line = _check_line


def _produce(record: dict, facts: list, instruction: str, shifu_rules: Optional[list] = None) -> dict:
    """Переписать текст поста моделью; проверка — кодом (studio_text.produce_post)."""
    import studio_text

    idea = {
        "title": record.get("title", ""),
        "show": record.get("show") or record.get("title", ""),
        "deadline": record.get("deadline", ""),
        "media_ref": record.get("media_ref", ""),
        # что за медиа у черновика и особое задание поста (пост по файлу Шифу) — правка текста их не теряет
        "media_choice": record.get("media_choice", ""),
        "brief": record.get("brief", ""),
        "file_notes": record.get("file_notes") or [],  # пост по файлу Шифу: те же проверки и при правке текста
        "fact_keys": record.get("fact_keys") or [],
        "current_body": record.get("body_html") or "",
        "shifu_rules": shifu_rules or [],
    }
    has_media = record.get("message_kind") == "media" or bool(record.get("media_path"))
    return studio_text.produce_post(idea, facts, instruction=instruction, has_media=has_media)


def update_draft(bot, record: dict, chat_id: int, new_media: Optional[Path] = None) -> tuple:
    """Показать новую версию черновика: прислать её последним сообщением, прежнее убрать. (ok, причина).

    До 20.12 черновик правился на месте (решение 06.11). Индикатор работы приходил ниже и уводил черновик
    с экрана, а картинку после editMessageMedia клиент ещё и показывал старую из кэша: кнопка нажата,
    «Готово» есть, результата не видно. Теперь новая версия всегда внизу чата и одна: прежнее сообщение
    удаляется, а если Telegram не даёт (старше 48 ч) — остаётся без кнопок с пометкой «новая версия ниже».

    ``record`` получает новые message_id, message_kind и old_message_ids — вызывающий сохраняет их
    (``message_fields``). Файл медиа пропал с диска — правим на месте, чтобы не потерять картинку в чате.
    """
    post_id = str(record.get("id") or "")
    old_id = record.get("message_id")
    if not old_id:
        return False, "у черновика нет message_id — править нечего"
    old_kind = record.get("message_kind")
    if new_media is not None:
        record["media_path"] = str(new_media)
    elif old_kind == "media" and smedia.resolve(record.get("media_path") or "") is None:
        return _edit_in_place(bot, record, chat_id)
    lines = []
    cs.send_post(bot, record, chat_id, out=lines.append)
    if record.get("message_id") in (None, old_id):
        refused = [line.split(": ", 1)[1] for line in lines if line.startswith("черновик не отправлен: ")]
        return False, (refused[0] if refused else "") or "Telegram не принял новую версию черновика"
    record["old_message_ids"] = [m for m in (record.get("old_message_ids") or []) + [old_id] if m]
    _retire_message(bot, chat_id, old_id, old_kind, post_id)
    return True, ""


# Поля сообщения черновика, которые update_draft меняет в записи: их сохраняет вызывающий.
MESSAGE_FIELDS = ("message_id", "message_kind", "old_message_ids", "feed_studio_delivered")


def message_fields(record: dict) -> dict:
    return {key: record[key] for key in MESSAGE_FIELDS if record.get(key) is not None}


def _retire_message(bot, chat_id: int, message_id: int, kind: Optional[str], post_id: str) -> None:
    """Прежнее сообщение черновика: удалить; Telegram не даёт — снять кнопки и сказать, где новая версия."""
    if bot.delete_message(chat_id, message_id).get("ok"):
        return
    note = f"<i>Черновик {cs.escape_html(post_id)}: новая версия — ниже</i>"
    first, second = (
        (bot.edit_message_caption, bot.edit_message_text)
        if kind == "media"
        else (bot.edit_message_text, bot.edit_message_caption)
    )
    result = first(chat_id, message_id, note)
    description = (result.get("description") or "").lower()
    if not result.get("ok") and ("no caption" in description or "no text" in description):
        second(chat_id, message_id, note)  # запись говорила одно, а сообщение другое


def _edit_in_place(bot, record: dict, chat_id: int) -> tuple:
    """Правка подписи в том же сообщении — когда прислать заново нельзя, не потеряв картинку."""
    caption = cs.draft_caption(record)
    keyboard = cs.post_keyboard(str(record.get("id") or ""))
    message_id = record.get("message_id")
    if record.get("message_kind") == "media":
        result = bot.edit_message_caption(chat_id, message_id, caption, keyboard=keyboard)
    else:
        result = bot.edit_message_text(chat_id, message_id, caption, keyboard=keyboard)
    if not result.get("ok"):
        result = _edit_as_it_really_is(bot, record, chat_id, caption, keyboard, result)
    if result.get("ok"):
        return True, ""
    description = result.get("description") or "Telegram не принял правку"
    if "not modified" in description:
        return False, "новая версия совпала со старой — Telegram не меняет сообщение"
    return False, description


def _edit_as_it_really_is(bot, record: dict, chat_id: int, caption: str, keyboard, failed: dict) -> dict:
    """Запись говорит одно, а сообщение в Telegram другое — правим по тому, что там на деле.

    Живая проверка 09.11: у i20261106-1-post в записи «media» (ролик пересадили вручную),
    а в Telegram — текстовое сообщение; editMessageCaption: «there is no caption in the
    message to edit». Есть медиа-файл — текстовое сообщение становится медиа с подписью,
    нет — правим текст. Обратный случай — правим подпись. Фактический вид пишем в
    ``record["message_kind"]`` (вызывающий сохраняет его).
    """
    description = (failed.get("description") or "").lower()
    message_id = record.get("message_id")
    if "no caption" in description:
        path = smedia.resolve(record.get("media_path") or "")
        if path is not None:
            result = bot.edit_message_media(chat_id, message_id, path, caption=caption, keyboard=keyboard)
            kind = "media"
        else:
            result = bot.edit_message_text(chat_id, message_id, caption, keyboard=keyboard)
            kind = "text"
    elif "no text" in description:
        result = bot.edit_message_caption(chat_id, message_id, caption, keyboard=keyboard)
        kind = "media"
    else:
        return failed
    if result.get("ok"):
        record["message_kind"] = kind
    return result


def save_fields(state_path: Path, post_id: str, fields: dict) -> None:
    """Дописать поля черновика под замком. active_at — отметка «черновик трогали» для studio_intent.target."""
    with st.state_transaction(state_path) as current:
        record = current.setdefault("posts", {}).setdefault(post_id, {"id": post_id})
        record.update(fields)
        record["active_at"] = time.time()


_save_fields = save_fields


def report(state_path: Path, post_id: str, action: str, progress, started: float, out, ok: bool) -> None:
    """Итог работы в журнал и в состояние: причина неудачи — в state.posts[id].last_error (#4513),
    удачная работа — в last_done.

    Раньше журнал писал «не вышло за 13.5 с» без причины, а причина жила только в индикаторе у Шифу.
    """
    seconds = time.monotonic() - started
    failure = progress.failure or {}
    line = f"пост {post_id or '—'}: {action} → {'готово' if ok else 'не вышло'} за {seconds:.1f} с"
    if not ok:
        line += f" на шаге «{failure.get('step', '?')}»: {failure.get('reason', 'причина не записана')}"
    out(line + f" (индикатор message_id={progress.message_id}, правок {progress.edits})")
    if not post_id:
        return
    with st.state_transaction(state_path) as current:
        record = (current.get("posts") or {}).get(post_id)
        if record is None:
            return  # черновика нет — пустую запись не заводим (разбор 06.11)
        if ok:
            record.pop("last_error", None)
            record["active_at"] = time.time()
            # Что сделано последним — словами индикатора: по этому ответчик скажет, где результат.
            record["last_done"] = {
                "at": st.now_iso(),
                "action": action,
                "result": str(getattr(progress, "result", "") or "")[:300],
            }
            return
        record["last_error"] = {
            "at": st.now_iso(),
            "action": action,
            "step": failure.get("step", ""),
            "reason": failure.get("reason", "причина не записана"),
        }


def request_material(post_id: str, what: str) -> str:
    """Материала нет: заводим issue «материал для канала: …». Возвращает ссылку или причину."""
    title = f"материал для канала: {what}"
    body = (
        f"Черновику студии {post_id} не хватает материала.\n\nЧто нужно: {what}\n\n"
        "Материал ждём в docs/channel/media/ — координатор кладёт его через PR, "
        "студия берёт свежие материалы из worktree на origin/develop."
    )
    try:
        done = subprocess.run(
            ["gh", "issue", "create", "--repo", GH_REPO, "--title", title, "--body", body],
            capture_output=True,
            text=True,
            timeout=60,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired):
        return "issue не заведён: gh недоступен"
    if done.returncode == 0 and done.stdout.strip():
        return done.stdout.strip().splitlines()[-1]
    return f"issue не заведён: {(done.stderr or '').strip()[:120] or 'gh вернул ошибку'}"


# --------------------------------------------------------------------------- кнопки черновика


def refine_job(
    bot, state_path: Path, post_id: str, action: str, reply_to: Optional[int] = None, out=print, instruction: str = ""
) -> bool:
    """Кнопки «Короче/Проще/Подача/Медиа»: индикатор шагов, работа, новая версия черновика внизу чата."""
    chat_id = cs.SHIFU_CHAT_ID
    started = time.monotonic()
    progress = sp.Progress(bot, chat_id, f"Черновик {post_id}: {REFINE_LABELS.get(action, action)}", reply_to=reply_to)
    progress.step("Беру черновик и факты сессии")
    try:
        ok = _refine(bot, state_path, post_id, action, progress, chat_id, out, instruction)
    except Exception as exc:  # noqa: BLE001 — упавшая работа тоже обязана оставить причину
        progress.fail(f"{type(exc).__name__}: {exc}")
        ok = False
    if not ok and progress.failure is None:
        progress.fail("работа закончилась без результата")
    report(state_path, post_id, action, progress, started, out, ok)
    return ok


def _refine(
    bot, state_path: Path, post_id: str, action: str, progress, chat_id: int, out, instruction: str = ""
) -> bool:
    record = (st.load_state(state_path).get("posts") or {}).get(post_id) or {}
    if not record.get("body_html"):
        progress.fail("черновика нет в состоянии студии — пришлю новый со следующей сессией")
        out(f"пост {post_id}: записи нет — переделка невозможна")
        return False
    if record.get("status") in ("approved", "rejected"):
        progress.fail(f"черновик уже {'одобрен' if record['status'] == 'approved' else 'отклонён'} — не трогаю")
        return False
    if record.get("status") == "expired":
        # ADR-0170 §2: любая кнопка протухшего черновика отвечает понятно. До #5251 TTL в бою не срабатывал,
        # и сюда никто не доходил; без этой ветки правка шла бы по черновику, который «Опубликовать» уже
        # не берёт.
        progress.fail(
            "черновик протух: 48 ч без ответа. Это не отказ — материал вернулся в очередь, "
            "студия пришлёт свежий черновик"
        )
        return False
    facts = load_run_facts()
    own = _own_facts(record, facts)
    if not facts and not own and action not in NO_FACTS_ACTIONS + FACTS_FREE_ACTIONS:
        progress.fail("факты сессии не найдены (docker/studio/run/facts.json)")
        return False
    progress.note(f"Беру черновик и факты сессии: своих {len(own)} из {len(facts)}")
    if action in NO_FACTS_ACTIONS:
        import studio_motion

        return studio_motion.refine_motion(bot, state_path, record, facts, action, progress, chat_id, instruction)
    if action == cs.ACTION_MEDIA:
        return _refine_media(bot, state_path, record, facts, progress, chat_id)
    if action == cs.ACTION_POST:
        return _refine_post(bot, state_path, record, progress, chat_id)
    return _refine_text(bot, state_path, record, own or facts, action, progress, chat_id, instruction)


def _remember_post_message(state_path: Path, record: dict, sent: dict, kind: str) -> None:
    """Присланный пост становится сообщением черновика: кнопки под ним, правки — в него.

    Разбор 09.11: пост про навигацию пришёл без кнопок, «Опубликовать» осталась под сообщением
    черновика от 08.11 далеко вверху; «публикуем» в ответ на пост студия не связала с черновиком.
    Старое сообщение остаётся в ``old_message_ids`` — reply на него тоже про этот черновик.
    """
    message_id = (sent.get("result") or {}).get("message_id")
    if not message_id:
        return
    old = [m for m in (record.get("old_message_ids") or []) + [record.get("message_id")] if m]
    fields = {"message_id": message_id, "message_kind": kind, "post_message_id": message_id, "old_message_ids": old}
    save_fields(state_path, record["id"], fields)


def _refine_post(bot, state_path: Path, record: dict, progress, chat_id: int) -> bool:
    """«Пришли пост» — прислать собранный черновик в чат: текст и его медиа.

    Шифу (07.11, 23:37): «Так теперь пришли мне собранный пост» → бот отвечал
    «я не могу сам отправить готовый файл» и предлагал собрать ролик заново.
    Действия «прислать готовое» в студии не было — теперь есть.
    """
    import channel_lib as lib

    body = (record.get("body_html") or record.get("body") or "").strip()
    if not body:
        progress.fail("у черновика нет текста — пришлю заново")
        return False
    media = record.get("media_path") or ""
    path = Path(media) if media else None
    if path is not None and not path.exists():
        path = None
    if path is not None:
        caption = body[: lib.CAPTION_LIMIT]
        progress.step(f"Присылаю пост с медиа: {path.name}", "upload_video")
        sent = bot.send_media(chat_id, path, caption=caption, keyboard=cs.post_keyboard(record["id"]))
        if not sent.get("ok"):
            progress.fail(sent.get("description") or "Telegram не принял файл")
            return False
        _remember_post_message(state_path, record, sent, "media")
        note = "" if len(body) <= lib.CAPTION_LIMIT else " (текст обрезан: не влезает в подпись)"
        progress.finish(f"Готово: прислал пост с медиа {path.name}{note}")
        return True
    progress.step("Присылаю пост текстом", "typing")
    sent = bot.send_message(
        chat_id, body[: lib.MESSAGE_LIMIT], keyboard=cs.post_keyboard(record["id"]), parse_mode="HTML"
    )
    if not sent.get("ok"):
        progress.fail(sent.get("description") or "Telegram не принял текст")
        return False
    _remember_post_message(state_path, record, sent, "text")
    progress.finish("Готово: прислал пост текстом")
    return True


def _refine_media(bot, state_path: Path, record: dict, facts: list, progress, chat_id: int) -> bool:
    post_id = record["id"]
    progress.step("Подбираю медиа", "upload_photo")
    variants = smedia.options(record, facts)
    choice = smedia.next_option(record, facts)
    if choice is None:
        if not variants:
            link = request_material(post_id, "картинка или видео к посту")
            progress.fail(f"материала нет ни в фактах, ни для инфографики; {link}")
        else:
            progress.fail("другого материала нет — в черновике уже единственный вариант")
        return False
    progress.note(f"Подбираю медиа: вариант {variants.index(choice) + 1} из {len(variants)}")
    if choice.startswith("infographic:"):
        progress.step(f"Рисую инфографику: {smedia.variant_label(choice)}", "upload_photo")
    path, reason = smedia.materialize(choice, record, facts, run_dir() / "media")
    if path is None:
        progress.fail(reason)
        return False
    progress.step(f"Присылаю черновик с новым медиа: {path.name}", "upload_photo")
    # media_ref — только готовый файл из репозитория: публикатор берёт его раньше media_path. Картинка студии
    # или ролик движка — media_ref пустой, иначе в канал ушёл бы прежний файл, а не тот, что в черновике.
    from_repo = not choice.startswith(("infographic:", smedia.SHIFU_FILE)) and choice != smedia.OWN_REEL
    updated = dict(record, media_path=str(path), media_choice=choice, media_ref=choice if from_repo else "")
    ok, reason = update_draft(bot, updated, chat_id, new_media=path)
    if not ok:
        progress.fail(reason)
        return False
    _save_fields(
        state_path,
        post_id,
        {k: updated.get(k) for k in ("media_path", "media_choice", "media_ref") if updated.get(k) is not None}
        | {"message_kind": "media"}
        | message_fields(updated),
    )
    label = path.name if from_repo else smedia.variant_label(choice)
    progress.finish(f"Готово: черновик с новым медиа ({label}) — следующим сообщением")
    return True


def _refine_text(
    bot, state_path: Path, record: dict, facts: list, action: str, progress, chat_id: int, instruction: str = ""
) -> bool:
    import studio_text

    progress.step(f"Пишу текст ({studio_text.DEFAULT_MODEL})")
    if not instruction:
        instruction = cs.REFINE_INSTRUCTIONS[action]
    else:
        # Свободная правка Шифу: его слова — задание, факты и правила канала остаются в силе.
        instruction = f"Правка от Шифу: «{instruction[:500]}». Выполни её; числа и имена — только из фактов."
    produced = _produce(record, facts, instruction, studio_rules.active(st.load_state(state_path)))
    if produced.get("error"):
        progress.fail(str(produced["error"])[:200])
        return False
    progress.step("Проверяю цифры и имена по фактам")
    progress.note(_check_line(produced.get("checks") or {}))
    if produced.get("problems"):
        progress.fail("; ".join(produced["problems"][:3]))
        return False
    progress.set_why(produced.get("why") or "")
    if produced.get("why_problems"):
        progress.note(f"Пояснение модели не показываю: {produced['why_problems'][0]}")
    updated = dict(record, body_html=produced.get("body_html") or "", tags=produced.get("tags") or record.get("tags"))
    if updated["body_html"] == (record.get("body_html") or ""):
        progress.fail("новая версия совпала со старой — второй раз тот же текст не шлю")
        return False
    progress.step("Присылаю новую версию черновика")
    ok, reason = update_draft(bot, updated, chat_id)
    if not ok:
        progress.fail(reason)
        return False
    fields = {"body_html": updated["body_html"], "tags": updated["tags"]} | message_fields(updated)
    _save_fields(state_path, record["id"], {k: v for k, v in fields.items() if v is not None})
    progress.finish("Готово: новая версия черновика — следующим сообщением")
    return True


# --------------------------------------------------------------------------- черновик сессии


def draft_job(
    bot, state_path: Path, facts_path: Path, chat_id: Optional[int] = None, note: str = "", out=print
) -> bool:
    """Собрать готовый пост из фактов и прислать Шифу — сразу с графикой и кнопками.

    Индикатор показывает настоящие шаги: факты → текст (MiniMax) → проверка → медиа → отправка.
    """
    import studio_draft

    chat_id = chat_id or cs.SHIFU_CHAT_ID
    title = "Студия: новый черновик" + (f" ({note})" if note else "")
    progress = sp.Progress(bot, chat_id, title)
    progress.step("Читаю факты сессии")
    facts = load_run_facts(facts_path)
    if not facts:
        progress.fail(f"фактов нет в {facts_path}")
        return False
    progress.note(f"Читаю факты сессии: {len(facts)}")
    progress.step("Выбираю тему: спрашиваю редактора движка feed-studio, что в ленте главное")
    state = st.load_state(state_path)
    topic = studio_draft.pick_topic(facts, state)
    by = f"сюжет движка «{', '.join(topic['story_topics'])}»" if topic.get("story_topics") else "по фактам студии"
    progress.note(f"Тема — {topic.get('source', '?').split(' (')[0]} ({by})")
    progress.step(f"Пишу текст ({studio_draft.st.DEFAULT_MODEL})")
    post = studio_draft.build_post(facts, shifu_rules=studio_rules.active(state), fact=topic)
    if post.get("error"):
        problems = "; ".join((post.get("problems") or [])[:3])
        progress.fail(f"{post['error']}{': ' + problems if problems else ''} (попыток: {post.get('attempts', 1)})")
        return False
    if post.get("attempts", 1) > 1:
        progress.note("Пишу текст: со второй попытки — первая не прошла проверку")
    progress.step("Проверяю цифры и имена по фактам")
    progress.note(_check_line(post.get("checks") or {}))
    progress.set_why(post.get("why") or "")
    post["id"] = studio_draft.post_id_for(post)
    post["status"] = "proposed"
    post["note"] = note
    existing = (st.load_state(state_path).get("posts") or {}).get(post["id"]) or {}
    if existing.get("queue_file") or existing.get("status") in ("approved", "rejected"):
        progress.fail(f"черновик {post['id']} уже {existing.get('status')} — второй не шлю")
        return False
    # Тему мог назвать редактор движка: её события в фактах сессии может и не быть — для даты на карточке добавляем.
    known = any(fact.get("key") == topic.get("key") for fact in facts)
    _attach_media(post, facts if known else facts + [topic], progress)
    manifest = studio_draft.story_manifest(post, topic)
    if manifest:
        post["feed_studio"] = manifest  # журнал показанного: эту тему сюжет следом не возьмёт
    cs.register_post(state_path, post)
    progress.step("Отправляю черновик", "upload_photo" if post.get("media_path") else "typing")
    sent = cs.send_post(bot, post, chat_id, out=out)
    if not sent:
        progress.fail("Telegram не принял черновик")
        return False
    cs.register_post(state_path, post)
    progress.finish(f"Готово: черновик {post['id']} ниже, кнопки под ним")
    out(f"индикатор message_id={progress.message_id}, черновик message_id={post.get('message_id')}")
    return True


def _attach_media(post: dict, facts: list, progress) -> None:
    """Первый вариант медиа: готовый файл или инфографика. Нет — честная строка и пост без медиа."""
    progress.step("Подбираю медиа", "upload_photo")
    variants = smedia.options(post, facts)
    if not variants:
        progress.note("Подбираю медиа: материала нет — черновик уйдёт без картинки")
        return
    choice = variants[0]
    if choice.startswith("infographic:"):
        progress.step(f"Рисую инфографику: {smedia.variant_label(choice)}", "upload_photo")
    path, reason = smedia.materialize(choice, post, facts, run_dir() / "media")
    if path is None:
        progress.note(f"Медиа не вышло: {reason} — черновик уйдёт без картинки")
        return
    post["media_path"] = str(path)
    post["media_choice"] = choice
    if choice.startswith("infographic:"):
        progress.note(f"Рисую инфографику: {smedia.variant_label(choice)} → {path.name}")
    else:
        post["media_ref"] = choice
        progress.note(f"Подбираю медиа: {choice}")
