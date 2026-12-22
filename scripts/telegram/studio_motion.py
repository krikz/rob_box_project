"""Кнопки «Анимация» и «Видео» черновика: план → материал → монтаж → черновик с роликом последним сообщением.

Работа идёт в потоке JobRunner (вне опроса и вне замка состояния), шаги — в индикаторе studio_progress.
«Анимация» даёт GIF ≤ 2 МБ, «Видео» — MP4 ≤ 50 МБ (решение Шифу, #4513); ролик движка feed-studio — всегда
MP4. Что собрать, решает studio_video (код, модель — только выбор между возможными шаблонами).
"""

from __future__ import annotations

from pathlib import Path

import channel_studio as cs
import studio_cloud
import studio_feed_reel as feed_reel
import studio_jobs as jobs
import studio_material as material
import studio_render as render
import studio_state as st
import studio_video as video

FORMATS = {cs.ACTION_ANIMATE: "gif", cs.ACTION_VIDEO: "mp4"}

# Просьба прислать тот же файл ещё раз (Шифу: «так много видосов»).
RESEND_MARKERS = ("пришли", "прислать", "покажи снова", "покажи ещё раз", "отправь ещё раз")
# Слова, по которым видно, что Шифу просит ДРУГОЙ материал, а не повтор того же.
# Разбор 14.11 (issue #4711): «Это не самый длинный заезд, ещё раз говорю найти
# самый длинный» — студия прочитала «ещё раз» как «пришли тот же ролик» и прислала
# старое видео. Повтор поиска — не повтор отправки.
NEW_MATERIAL_MARKERS = (
    "найди",
    "найти",
    "возьми",
    "возьм",
    "длинн",
    "покрыти",
    "максимальн",
    "другой",
    "другое",
    "новый",
    "новое",
    "заново",
    "пересобер",
    "исправ",
    "почини",
    "замени",
)


# «Без музыки» словами Шифу: ролик собирается без звуковой дорожки.
NO_MUSIC_MARKERS = (
    "без музыки", "без звука", "без трека", "без аудио", "убери музыку", "убери звук", "убери трек",
    "выключи музыку", "выключи звук",
)  # fmt: skip


def wants_resend(request: str) -> bool:
    """Просит ли Шифу прислать тот же файл ещё раз.

    Чистая просьба «пришли ещё раз» — да. Просьба с указанием, что нужен ДРУГОЙ
    материал («найди самый длинный заезд») — нет: тогда ролик надо собрать заново.
    """
    low = (request or "").lower()
    if not any(marker in low for marker in NEW_MATERIAL_MARKERS):
        return any(marker in low for marker in RESEND_MARKERS) or "ещё раз" in low or "еще раз" in low
    return False


def refine_flight(bot, state_path: Path, record: dict, scan: Path, request: str, progress, chat_id: int) -> bool:
    """Просьба о пролёте к черновику про скан: ролик рисует движок по облаку точек, черновик приходит с ним.

    22.12 на «сделай прикольный пролёт по мастерской, будто мы шмель или муха» студия собрала карточку поста:
    шаблоны «Видео» про облако точек не знают. Модель тут не нужна — путь камеры и кадры считает код."""
    style = studio_cloud.flight_style(request)
    seed = studio_cloud.flight_seed(record, request)
    what = "полёт мухи" if style == "fly" else "пролёт"
    progress.step(f"Рисую {what} по облаку точек {scan.name} (до {studio_cloud.TIMEOUT // 60} мин)", "upload_video")
    path, stats, reason = studio_cloud.render(scan, style=style, seed=seed)
    if path is None:
        progress.fail(reason)
        return False
    size = path.stat().st_size
    body = str(record.get("body_html") or "")
    if body and "нарисован" not in body.lower():
        body = studio_cloud.with_note(body)  # «нарисовано по точкам, не съёмка» — кодом, если в тексте этого нет
    choice = f"cloud:{style}:{seed}"
    updated = dict(record, media_path=str(path), media_choice=choice, body_html=body or record.get("body_html"))
    progress.step(f"Присылаю черновик с роликом: {path.name}, {render.mb(size)}", "upload_video")
    ok, why = jobs.update_draft(bot, updated, chat_id, new_media=path)
    if not ok:
        progress.fail(why or "Telegram не принял файл")
        return False
    jobs.save_fields(
        state_path,
        record["id"],
        jobs.message_fields(updated)
        | {
            "media_path": str(path),
            "media_choice": updated["media_choice"],
            "body_html": updated["body_html"],
            "message_kind": "media",
            "last_motion": {
                "template": "cloud",
                "style": style,
                "seed": seed,
                "format": "mp4",
                "bytes": size,
                "path": str(path),
                "scan": str(scan),
                "message_id": updated.get("message_id"),
                "request": (request or "").strip(),
            },
        },
    )
    seconds = stats.get("seconds") or studio_cloud.SECONDS
    progress.finish(f"Готово: {what} по скану, {seconds} с, {render.mb(size)}; черновик с ним — следующим сообщением")
    return True


def refine_motion(
    bot, state_path: Path, record: dict, facts: list, action: str, progress, chat_id: int, request: str = "", gate=None
) -> bool:
    post_id = record["id"]
    fmt = FORMATS[action]
    if studio_cloud.flight_request(record, request):
        scan = studio_cloud.latest_scan(jobs.run_dir() / "media" / "inbox")
        if scan is not None:
            return refine_flight(bot, state_path, record, scan, request, progress, chat_id)
        progress.note("Пролёт просят, но облака точек во входящих нет — собираю обычный ролик")
    progress.step("Смотрю, какой материал есть на песочнице (гейт только на чтение)", "typing")
    gate = gate or material.Gate()
    catalog, reason = material.runs_catalog(gate)
    if reason:
        progress.note(f"Материал песочницы недоступен: {reason}")
    else:
        # Материал, который уже уходил в канал, повторно не предлагаем (issue #4711):
        # 09.11 пост про PR #4555 получил ролик, байт-идентичный опубликованному
        # 06.11. Шифу звал «найди самый длинный заезд» — а приходило старое видео.
        used = material.published_runs(st.load_state(state_path))
        if used:
            fresh = material.fresh_catalog(catalog, used)
            if len(fresh) != len(catalog):
                progress.note(f"Убираю прогоны, чьё видео уже в канале: {', '.join(sorted(used))}")
            catalog = fresh
        progress.note(f"Материал песочницы: прогонов {len(catalog)} ({', '.join(i['id'] for i in catalog)})")
    progress.step("Выбираю шаблон ролика")
    plan, why = video.choose_plan(record, request, facts, catalog, fmt)
    if plan is None:
        progress.fail(why)
        return False
    progress.note(f"Шаблон {plan['template']} {plan.get('runs') or ''}: {why}")
    plan = video.normalize_plan(plan)
    fmt = video.plan_format(plan, fmt)  # ролик движка feed-studio — всегда MP4, и по кнопке «Анимация»
    kind = "ролик" if plan["template"] == "reel" else ("видео" if fmt == "mp4" else "анимация")
    # Трек: Шифу прислал MP3 в личку — студия помнит его и кладёт под ролик
    # («нуб музычку надо наложить на водосик», 07.11). Без трека в ролике звук
    # не появится: монтаж без аудиодорожки.
    request_low = (request or "").lower()
    music_info = st.load_state(state_path).get("music") or {}
    music_path = music_info.get("path") or ""
    wants_music = any(m in request_low for m in ("музык", "трек", "звук", "аудио"))
    no_music = any(m in request_low for m in NO_MUSIC_MARKERS)
    if music_path and not Path(music_path).exists():
        music_path = ""
    inbox = jobs.run_dir() / "media" / "inbox"
    is_reel = plan["template"] == "reel"
    has_tracks = bool(music_path) or (is_reel and bool(feed_reel.music_source(inbox)))
    if wants_music and not no_music and not has_tracks:
        progress.fail("трека нет — пришли MP3 в личку, наложу на ролик")
        return False
    if no_music:
        plan["no_music"] = True
    elif is_reel:
        # Ролик движка: треки — из папки студии. Назван трек или просят другой звук — берём его; иначе под
        # роликом остаётся прежний (правка текста музыку не меняет), а в первый раз трек выбирает движок.
        track, said = feed_reel.pick_track(inbox, str((record.get("last_motion") or {}).get("track") or ""), request)
        if track:
            plan["track"] = track
        if said:
            progress.note(said)
    if music_path and not no_music:
        plan["music"] = music_path
        if not is_reel:
            progress.note(f"Трек: {Path(music_path).name}")
    choice = f"{plan['template']}:{plan['layout']}/{plan['orientation']}:{','.join(plan.get('runs') or [])}"
    # Тот же план с тем же материалом — тот же ролик. Сборка занимает ~50 с,
    # а между нажатиями «Видео» ничего не меняется (жалоба Шифу, 07.11).
    # Слово «пересобери» в просьбе — явная команда пересобрать заново.
    fingerprint = video.fingerprint(plan, fmt, catalog)
    last = record.get("last_motion") or {}
    cached = last.get("path")
    force = "пересобер" in (request or "").lower()
    path, build_seconds, reused = None, 0.0, False
    if not force and last.get("fingerprint") == fingerprint and cached and Path(cached).exists():
        path = Path(cached)
        reused = True
        progress.note("Ролик уже собран с тем же материалом — переиспользую, заново не монтирую")
    if path is None:
        ctx = video.Context(gate, jobs.run_dir() / "media" / "video", facts, record, progress)
        path, reason = video.build(plan, fmt, ctx, catalog)
        if path is None:
            progress.fail(reason)
            return False
        build_seconds = ctx.build_seconds
    size = path.stat().st_size
    # Тот же файл уже присылали — второй раз не шлём (Шифу: «так много видосов»).
    # Но «ещё раз» в просьбе про поиск нового материала — это повтор ПОИСКА, а не
    # повтор отправки (issue #4711).
    again = wants_resend(request)
    already = last.get("delivered") == fingerprint and last.get("path") == str(path)
    video_message_id = last.get("message_id") if already else None
    # Под какой просьбой ролик уходил в чат в прошлый раз: новая просьба — Шифу
    # ждёт ролик в чате (нажал «Видео» после вопроса), та же самая просьба — второй
    # раз молчим, чтобы не сыпать одинаковыми роликами (разбор 14.11, issue #4713).
    last_request = str(last.get("request") or "")
    now_request = (request or "").strip()
    same_intent = last_request == now_request
    draft_shows_it = record.get("media_path") == str(path) and record.get("message_kind") == "media"
    should_send = (not already) or again or (not same_intent) or not draft_shows_it
    sent_to_chat = False
    updated = dict(record, media_path=str(path), media_choice=choice)
    # Ролик движка feed-studio идёт в журнал показанного, как сюжет: его тема и клип не повторятся следом.
    reel_manifest = feed_reel.manifest(path) if plan["template"] == "reel" else {}
    if reel_manifest:
        updated["feed_studio"] = reel_manifest
    if should_send:
        progress.step(f"Присылаю черновик с роликом: {path.name}, {render.mb(size)}", "upload_video")
        # Ролик приходит самим черновиком — последним сообщением, с подписью-постом и кнопками. Раньше он шёл
        # отдельным сообщением, а черновик правился на месте: Telegram кэширует превью, и после
        # editMessageMedia клиент показывал старую картинку («бот не прислал видео», Шифу, 07.11).
        ok, why = jobs.update_draft(bot, updated, chat_id, new_media=path)
        if not ok:
            progress.fail(why or "Telegram не принял файл")
            return False
        # reply на ролик — это reply на черновик (studio_intent.message_ids).
        video_message_id = updated.get("message_id")
        sent_to_chat = True
    else:
        progress.note("Этот ролик уже в черновике под эту же просьбу — второй раз не отправляю")
    jobs.save_fields(
        state_path,
        post_id,
        (jobs.message_fields(updated) if sent_to_chat else {})
        | ({"feed_studio": reel_manifest} if reel_manifest else {})
        | {
            "media_path": str(path),
            "media_choice": choice,
            "message_kind": "media",
            "last_motion": {
                "template": plan["template"],
                "layout": plan["layout"],
                "orientation": plan["orientation"],
                "runs": plan.get("runs") or [],
                "format": fmt,
                "bytes": size,
                "build_seconds": build_seconds,
                "path": str(path),
                "fingerprint": fingerprint,
                # трек ролика движка: «поменяй звук» возьмёт следующий, правка текста — тот же
                "track": feed_reel.track_of(path) if is_reel else "",
                "delivered": fingerprint if sent_to_chat else last.get("delivered"),
                "message_id": video_message_id,
                # Под какой просьбой ролик ушёл в чат: по этому тексту студия
                # понимает, что ролик по этой просьбе уже присылан (issue #4713).
                "request": now_request,
            },
        },
    )
    if not sent_to_chat:
        # Индикатор не должен врать: в чат ничего не ушло — так и говорим.
        progress.finish(f"Ролик по этой просьбе уже присылан, нового не слал: {path.name}, {render.mb(size)}")
        return True
    where = "черновик с ним — следующим сообщением"
    if reused:
        progress.finish(f"Готово: {kind}, {render.mb(size)}, готовый ролик — заново не монтировал; {where}")
    else:
        progress.finish(f"Готово: {kind}, {render.mb(size)}, собрано за {build_seconds} с; {where}")
    return True
