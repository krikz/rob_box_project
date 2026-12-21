"""Ответ студии на вопрос Шифу в личке.

Фаза обсуждения: Шифу нажал «Обсудить» или написал в личку. Отвечает МОДЕЛЬ БЕЗ ИНСТРУМЕНТОВ:
прямой вызов MiniMax (studio_text.call_minimax) по узкой схеме {"answer": "..."}.

Почему не агент hermes: `hermes -t ""` НЕ выключает инструменты. В hermes-agent
(cli.py, _build_cli_from_args) пустой --toolsets означает «набор по умолчанию»
(coding posture) — с файлами и терминалом. Такой агент дотягивался бы до
docker/studio/.env.secrets (токен бота, ключ MiniMax). Проверено по коду hermes-agent
на builder 06.11, поэтому агента в этом пути нет вовсе.

Безопасность ответа (ADR-0148: код решает, модель говорит):
  * у модели нет ни инструментов, ни окружения — только текст промпта;
  * ответ проверяется кодом: без html-разметки, без внутренних IP и ключей
    (channel_lib.FORBIDDEN, в том числе JWT-ключ MiniMax), ограниченной длины.

Контекст берём из state.json: идея на обсуждении и её факты — чтобы агент отвечал
по тому же, о чём идёт речь, и не выдумывал.

Запуск:
  scripts/telegram/studio_reply.py --message "текст вопроса" [--idea-id i20261106-1]
"""

from __future__ import annotations

import argparse
import json
import os
import re
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Optional

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "scripts" / "telegram"))

import channel_lib as lib  # noqa: E402

DEFAULT_STATE = REPO_ROOT / "docker" / "studio" / "state.json"

# Признаки секретов в ответе. Ключ MiniMax — это JWT: "eyJ...". Без такой проверки
# он уехал бы в чат вместе с ответом.
SECRET_PATTERNS = (
    "eyJ",
    "sk-",
    "ghp_",
    "github_pat_",
    "AAG",
)

MAX_ANSWER_CHARS = 900
MIN_ANSWER_CHARS = 2

# Внутренние адреса и ключи в ответе — не место. Список один на канал: channel_lib.FORBIDDEN.
FORBIDDEN = lib.FORBIDDEN

SYSTEM_PROMPT = (
    "Ты — студия Telegram-канала @robbox_project (проект робота РОББОКС). "
    "Отвечаешь Шифу, хозяину проекта, в его личке.\n"
    "Правила ответа: по-русски, КОРОТКО (2–5 предложений, до 400 знаков), просто, "
    "как мастер в мастерской; без канцелярита и без рекламы; «мы» и «РОББОКС».\n"
    "Это переписка в Telegram: пиши как живой человек, а не как отчёт. "
    "Если вопрос длинный и по делу — ответь по сути и предложи один следующий шаг.\n"
    "Опирайся только на факты идеи и на репозиторий. Если данных не хватает — скажи прямо, "
    "чего не хватает. Не выдумывай цифры и имена.\n"
    "Ты только отвечаешь словами: ты НЕ ищешь, НЕ запускаешь, НЕ скачиваешь и НЕ обещаешь это сделать — "
    "таких возможностей у тебя нет. Нужны данные или файл — назови, какие именно; их кладёт координатор "
    "в docs/channel/media/ через PR, или Шифу присылает файл в личку.\n"
    "MP3-трек принимаем в личке и кладём под ролик; если трек уже принят, не проси его снова.\n"
    "Действия над черновиком делает студия по кнопкам, а не ты. Если к вопросу подходит одно из них — "
    "предложи его полем offer (кнопку покажет код), а в тексте НЕ пиши «сделаю», «можно сделать», «запущу»: "
    "shorter — короче, simpler — проще, angle — другая подача, media — другая картинка, "
    "animate — ролик по теме поста (тем же движком, что сюжеты; для поста про заезды — GIF по прогонам), "
    "video — ролик MP4 по записям прогонов («до/после») или тот же ролик с другим звуком. "
    "post — прислать собранный пост целиком: текст и медиа (ролик, картинку).\n"
    "После любого действия черновик приходит заново — последним сообщением студии с кнопками. Если Шифу "
    "спрашивает, где результат или как его посмотреть, — скажи, что студия сделала последним (строки «Что "
    "студия сделала…» ниже) и что результат в последнем сообщении с кнопками; предложи post — прислать ещё раз. "
    "Про влитые правки и PR в таком ответе не рассказывай: спрашивают про черновик.\n"
    "Чего нет в этом списке, студия не умеет — так и скажи: «так пока не умею».\n"
    "Ответ — только текст ответа, без вступлений вроде «Конечно» и без markdown-заголовков. "
    "Без разметки: Telegram сам покажет текст как есть."
)


def conversation_history(state: dict, limit: int = 8) -> list:
    """Последние реплики диалога: без них каждый вопрос звучал бы с нуля."""
    notes = state.get("messages") or []
    history = []
    for note in notes[-limit:]:
        text = (note.get("text") or "").strip()
        if not text:
            continue
        role = "Шифу" if note.get("role", "shifu") == "shifu" else "Студия"
        history.append(f"{role}: {text}")
    return history


def load_state(path: Path) -> dict:
    if not path.exists():
        return {}
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (ValueError, OSError):
        return {}


def session_facts() -> list:
    """Факты последней сессии (docker/studio/run/facts.json) — тем же путём, что studio_jobs.

    Импорт ленивый: мост к модели не тянет за собой весь jobs-модуль при старте,
    а факты нужны только когда чертёж уже есть.
    """
    import studio_jobs as jobs

    return jobs.load_run_facts()


def _fact_numbers(fact: dict) -> str:
    """Числа факта: «goals=10, sim_s=1561» — по ним модель отвечает фактично."""
    numbers = fact.get("numbers") or {}
    return ", ".join(f"{key}={numbers[key]}" for key in sorted(numbers))


def _fact_line(fact: dict) -> str:
    """Строка факта: источник, утверждение и числа."""
    label = fact.get("run_label") or fact.get("key") or ""
    claim = fact.get("claim") or ""
    line = " — ".join(part for part in (label, claim) if part)
    numbers = _fact_numbers(fact)
    return f"{line} ({numbers})" if numbers else line


def _draft_fact_lines(idea: dict, session: list) -> list:
    """Факты черновика с числами: из fact_dicts поста, а если их нет — из фактов сессии."""
    lines = []
    seen = set()
    for fact in idea.get("fact_dicts") or []:
        key = fact.get("key")
        if key:
            seen.add(key)
        lines.append(f"— {_fact_line(fact)}")
    by_key = {fact.get("key"): fact for fact in session if fact.get("key")}
    for key in idea.get("fact_keys") or []:
        if key in seen:
            continue
        fact = by_key.get(key)
        if fact:
            lines.append(f"— {_fact_line(fact)}")
    return lines


def _run_lines(session: list) -> list:
    """Прогоны робота из фактов последней сессии — с числами каждого."""
    lines = []
    for fact in session:
        if fact.get("kind") != "robot_run":
            continue
        lines.append(f"— {fact.get('run_id') or fact.get('key')}: {_fact_numbers(fact)}")
    return lines


def _delivered_lines(idea: dict) -> list:
    """Что студия уже отправила Шифу по этому черновику: ролик, прогон, message_id."""
    motion = idea.get("last_motion") or {}
    if not motion:
        return []
    runs = ", ".join(motion.get("runs") or []) or "—"
    size = motion.get("bytes") or 0
    lines = [
        f"— {motion.get('format') or 'mp4'}, шаблон {motion.get('template') or '—'}, "
        f"прогоны: {runs}, {size / 1024 / 1024:.1f} МБ"
    ]
    message_id = motion.get("message_id")
    if message_id:
        lines.append(
            f"— ролик по этому черновику УЖЕ присылан в чат (message_id={message_id}). "
            "Если Шифу спрашивает, где ролик или какие есть заезды, отвечай по этим данным: "
            "назови прогон и скажи, что ролик уже в чате, а не «нигде нет записей»."
        )
    return lines


# Как назвать действие в ответе: слова кнопок и просьб, а не внутренние имена.
ACTION_NAMES = {
    "media": "кнопка «Медиа»",
    "animate": "кнопка «Анимация»",
    "video": "ролик по просьбе",
    "shorter": "кнопка «Короче»",
    "simpler": "кнопка «Проще»",
    "angle": "кнопка «Подача»",
    "edit": "правка текста по просьбе",
    "post": "«пришли пост»",
    "file": "файл от Шифу",
}
MEDIA_NAMES = {
    "infographic:card": "картинка — карточка поста",
    "infographic:timeline": "картинка — список правок по датам",
    "infographic:numbers": "картинка — карточка цифр",
}


def _when(stamp) -> str:
    """«2026-12-20T10:36:26Z» → «20.12 10:36 UTC»; не разобралось — как есть."""
    match = re.match(r"^\d{4}-(\d{2})-(\d{2})T(\d{2}):(\d{2})", str(stamp or ""))
    return f"{match.group(2)}.{match.group(1)} {match.group(3)}:{match.group(4)} UTC" if match else str(stamp or "")


def _media_line(idea: dict) -> str:
    """Что сейчас стоит медиа черновика — словами."""
    choice = str(idea.get("media_choice") or "")
    motion = idea.get("last_motion") or {}
    path = str(idea.get("media_path") or "")
    if choice.startswith("feed-studio:") or (motion.get("template") == "reel" and motion.get("path") == path):
        track = str(motion.get("track") or "")
        return "ролик движком feed-studio" + (f", трек {track}" if track else "")
    if choice in MEDIA_NAMES:
        return MEDIA_NAMES[choice]
    if choice.startswith("inbox:"):
        video = path.lower().endswith((".mp4", ".mov"))
        sound = ", звук в нём родной — музыку студия на него не клала" if video else ""
        return f"файл от Шифу ({choice.split(':', 1)[1]}){sound}"
    if path.lower().endswith((".mp4", ".mov")):
        return "ролик"
    if path.lower().endswith(".gif"):
        return "анимация (GIF)"
    return "картинка" if path else ""


def _slot_words(idea: dict) -> str:
    """Когда выйдет одобренный пост — срок из записи (его ставит очередь, ``channel_studio.free_slot``).

    Раньше здесь стояло «выйдет в ближайший слот»: у второго одобренного за день поста это неправда (20.12).
    """
    try:
        moment = datetime.fromisoformat(str(idea.get("not_before") or "").replace("Z", "+00:00"))
    except ValueError:
        moment = None
    if moment is None or moment.tzinfo is None:
        return "срок выхода в записи не указан — дату Шифу не называй"
    return f"выйдет {lib.slot_text(moment)}"


def _action_lines(idea: dict) -> list:
    """Что студия сделала с черновиком последним и где сейчас результат.

    Разбор 20.12: Шифу нажал «Медиа», не увидел результата и спросил «и где?» — модель ответила про влитый PR:
    о нажатой кнопке и её итоге она ничего не знала.
    """
    lines = []
    done, error = idea.get("last_done") or {}, idea.get("last_error") or {}
    if done:
        name = ACTION_NAMES.get(str(done.get("action")), str(done.get("action") or "действие"))
        lines.append(f"— последнее удачное действие ({_when(done.get('at'))}, {name}): {done.get('result') or 'готово'}")
    if error:
        name = ACTION_NAMES.get(str(error.get("action")), str(error.get("action") or "действие"))
        lines.append(
            f"— последняя неудача ({_when(error.get('at'))}, {name}): на шаге «{error.get('step') or '?'}» — "
            f"{error.get('reason') or 'причина не записана'}"
        )
    if idea.get("status") == "approved":
        lines.append(f"— черновик ОДОБРЕН: пост стоит в очереди канала, {_slot_words(idea)}; кнопками его уже не правят")
    elif idea.get("status") == "proposed" and idea.get("message_id"):
        lines.append(
            f"— черновик с результатом — ПОСЛЕДНЕЕ сообщение студии с кнопками в этом чате "
            f"(message_id={idea['message_id']}); прежние версии студия удаляет. Номера сообщений Шифу не называй — "
            "скажи «последнее сообщение с кнопками»"
        )
    media = _media_line(idea)
    if media and idea.get("message_id"):
        lines.append(f"— сейчас в черновике: {media}")
    seen = idea.get("file_look") or {}
    if str(idea.get("media_choice") or "").startswith("inbox:") and (seen.get("seen") or seen.get("speech")):
        # «Что там на видео?» — студия смотрела файл сама (studio_file_look); это описание модели, а не слова Шифу.
        people = {True: " В кадре, по её мнению, есть люди.", False: " Людей в кадре она не видит."}
        line = f"— что студия увидела в файле Шифу (описание модели): {seen.get('seen') or '—'}"
        line += people.get(seen.get("people"), "")
        if seen.get("speech"):
            line += f" Речь (распознано автоматически, возможны ошибки): «{seen['speech'][:200]}»"
        lines.append(line)
    return lines


FILE_FRESH = 6 * 3600  # с: дольше о присланном файле ответчику не напоминаем
FILE_STATES = {
    "download": "студия его скачивает и соберёт с ним пост",
    "wait": "студия ждёт от Шифу слов, что на нём, — тогда соберёт с ним пост",
    "settle": "студия собирает с ним пост: ждёт, не допишет ли Шифу ещё",
    "build": "студия прямо сейчас собирает с ним пост — черновик придёт отдельным сообщением с кнопками",
}


def _file_lines(state: dict, now: Optional[float] = None) -> list:
    """Последний файл от Шифу и что студия с ним делает.

    Разбор 20.12: Шифу прислал видео, написал, что на нём, и попросил не трогать звук — модель отнесла это к
    трекам студии («заменим музыку на трек …») и ответила, что черновика нет: о присланном файле она не знала.
    """
    import studio_file_post as file_post  # здесь: studio_file_post тянет channel_studio

    now = time.time() if now is None else now
    refused = file_post.rejected(state, now)
    if refused:
        # 21.12: два PLY-скана студия не взяла («пост с ним не соберу»), а ответчик написал «Материалы приняли».
        return [
            f"Последний файл от Шифу: {refused['name']} — студия такие файлы не берёт: пост она собирает только из "
            "фото, GIF или видео, и Шифу уже получил от неё «пост с ним не соберу». Не пиши, что материалы приняты, "
            "не обещай по этому файлу пост или ролик и не предлагай кнопок. Скажи прямо, что этот файл студия не "
            "умеет, и что сработает: фото, GIF или видео с его словами."
        ]
    intake = (state or {}).get("intake") or {}
    if not intake.get("message_id") or now - float(intake.get("at") or 0) > FILE_FRESH:
        return []
    kind = {"video": "видео", "animation": "GIF", "photo": "фото"}.get(str(intake.get("kind") or ""), "файл")
    name = f"{kind} {intake['name']}" if intake.get("name") else kind
    doing = FILE_STATES.get(str(intake.get("phase") or ""))
    if intake.get("phase") == "wait" and intake.get("failed"):
        # 20.12: сборка не вышла, а ответчик говорил «студия ждёт описание» (Шифу его уже дал) и звал нажать post —
        # кнопки нет. Собрать заново студия может сама: по его следующим словам о файле.
        doing = (
            f"собрать с ним пост у студии не вышло ({str(intake['failed'])[:200]}). Шифу уже написал, что на файле. "
            "Его следующие слова о файле или «сделай пост» студия сама возьмёт и соберёт пост заново — кнопок для "
            "этого нет: не предлагай post и не проси ничего нажимать"
        )
    if not doing:
        doing = _file_post_words(state, str(intake.get("post_id") or ""))
    seen = intake.get("look") or {}
    if not seen.get("seen") and not seen.get("speech") and intake.get("name"):
        # 20.12 ответчик сказал «посмотреть содержимое не могу»: файл пришёл до разбора кадров, а модель решила,
        # что студия не умеет вовсе. Говорим, как есть: этот файл не разбирали, новые разбираются.
        doing += ". Кадры и звук этого файла студия не разбирала — что на нём, известно только со слов Шифу"
    if seen.get("seen"):
        people = {True: " В кадре, по её мнению, есть люди.", False: " Людей в кадре она не видит."}
        doing += f". Что видно на кадрах (описание модели студии): {seen['seen'][:300]}"
        doing += people.get(seen.get("people"), "")
    if seen.get("speech"):
        doing += f" Речь в ролике (распознано автоматически, возможны ошибки): «{seen['speech'][:200]}»"
    return [
        f"Последний файл от Шифу: {name} — {doing}. Слова Шифу «это…», «на видео…», «звук не "
        "трогай» — про этот файл, а не про треки студии: файл идёт в пост как есть, у видео звук родной. Музыку "
        "не предлагай, пока о ней не просили."
    ]


def _file_post_words(state: dict, post_id: str) -> str:
    """Где файл Шифу сейчас: в черновике на обсуждении или в одобренном посте очереди."""
    if not post_id:
        return "пост с ним не собирали"
    record = ((state or {}).get("posts") or {}).get(post_id) or {}
    if record.get("status") == "approved":
        return f"он в посте {post_id}: пост одобрен и стоит в очереди канала"
    return f"он в черновике {post_id}"


def _media_words(media: str) -> str:
    """Чем пост выйдет — словами: файл Шифу, ролик или картинка студии. Нет медиа — пусто."""
    path = (media or "").replace("\\", "/")
    name = path.rsplit("/", 1)[-1]
    if not name:
        return ""
    if "/media/inbox/" in path:
        return f"{'видео' if name.lower().endswith(('.mp4', '.mov')) else 'фото'} от Шифу ({name})"
    if name.lower().endswith(".mp4"):
        return "ролик студии"
    return "анимация" if name.lower().endswith(".gif") else "картинка студии"


def _track_lines() -> list:
    """Треки студии для роликов — MP3, которые Шифу прислал боту."""
    inbox = Path(os.environ.get("STUDIO_TMP") or REPO_ROOT / "docker" / "studio" / "run") / "media" / "inbox"
    names = sorted(path.name for path in inbox.glob("*.mp3")) if inbox.is_dir() else []
    if not names:
        return []
    return [
        f"Треки студии для роликов: {', '.join(names[:8])}. Новый трек у Шифу не проси. Другой звук — слова "
        "«другой трек» или «трек <слово из названия>», «без музыки» — без звука; ещё один MP3 — прислать боту."
    ]


QUEUE_SHOWN = 5  # одобренных постов в задании ответчика: дальше недели вперёд не заглядываем
HEADLINE_RE = re.compile(r"<b>(.+?)</b>", re.S)


def _headline(body: str) -> str:
    """Тезис поста — первая жирная строка; нет её — начало текста."""
    match = HEADLINE_RE.search(body or "")
    text = re.sub(r"<[^>]+>", "", match.group(1) if match else (body or ""))
    text = " ".join(text.split()).rstrip(".")
    return text if len(text) <= 90 else text[:89].rsplit(" ", 1)[0] + "…"


def _queue_lines() -> list:
    """Очередь канала: что выйдет и когда, что вышло последним — из файлов очереди, а не со слов модели.

    Разбор 20.12: в очереди стояли три поста на вт, чт и сб, а ответчик о ней не знал — на «что выйдет и когда?»
    ему нечем было ответить, кроме выдумки. Сроки — те, что ставит очередь (``channel_studio.free_slot``).
    """
    queue = Path(os.environ.get("STUDIO_QUEUE_DIR") or REPO_ROOT / "docs" / "channel" / "queue")
    try:
        posts = lib.load_queue(queue) if queue.is_dir() else []
    except (OSError, ValueError):
        return []
    approved = sorted((post for post in posts if post.status == "approved"), key=lambda post: post.not_before)
    lines = ["Очередь канала (по одному посту в слот, вт/чт/сб в 11:00 по GMT+1; файлы очереди Шифу не называй):"]
    for post in approved[:QUEUE_SHOWN]:
        # чем выйдет пост: без этого модель путала ролики двух постов («в Гипножабе робот читает рэп», 20.12)
        media = _media_words(post.media)
        lines.append(f"— {lib.slot_text(post.not_before)}: «{_headline(post.body)}»" + (f" — {media}" if media else ""))
    if not approved:
        lines.append("— одобренных постов в очереди нет: следующий выйдет, когда Шифу одобрит черновик")
    posted = [post for post in posts if post.status == "posted" and post.posted_at]
    if posted:
        last = max(posted, key=lambda post: post.posted_at)
        lines.append(f"Последний вышедший пост — {lib.slot_text(last.posted_at)}: «{_headline(last.body)}»")
    return lines


def discussed_idea(state: dict, idea_id: str = "") -> dict:
    """Идея или черновик, о которых идёт речь: указанный — или последняя идея на обсуждении.

    Черновик лежит в ``state["posts"]``, а не в ``state["ideas"]``: по id надо искать
    и там, иначе модель обсуждает не тот объект и отвечает «нигде нет записей
    заездов», хотя ролик по этому черновику уже отправлен (issue #4713).
    """
    ideas = state.get("ideas") or []
    if idea_id:
        for idea in ideas:
            if idea.get("id") == idea_id:
                return idea
        post = (state.get("posts") or {}).get(idea_id)
        return post if isinstance(post, dict) else {}
    for idea in reversed(ideas):
        if idea.get("status") == "discuss":
            return idea
    return {}


def build_prompt(message: str, idea: dict, state: dict) -> str:
    lines = [SYSTEM_PROMPT, ""]
    if idea:
        lines.append(f"Идея на обсуждении ({idea.get('id')}): {idea.get('title', '')}")
        facts = idea.get("facts") or []
        if facts:
            lines.append("Факты идеи (источники):")
            lines.extend(f"— {f}" for f in facts)
        body = (idea.get("body_html") or "").strip()
        if body:
            lines.append(f"Текущий черновик идеи: {body[:1200]}")
        # Факты студии с числами: без них агент отвечает «записей заездов нет»,
        # хотя прогон и ролик по черновику есть (issue #4713).
        session = session_facts()
        draft_lines = _draft_fact_lines(idea, session)
        if draft_lines:
            lines.append("Факты черновика (с числами):")
            lines.extend(draft_lines)
        run_lines = _run_lines(session)
        if run_lines:
            lines.append("Прогоны в студии (по данным последней сессии):")
            lines.extend(run_lines)
        delivered = _delivered_lines(idea)
        if delivered:
            lines.append("Что уже отправлено Шифу по этому черновику:")
            lines.extend(delivered)
        actions = _action_lines(idea)
        if actions:
            lines.append("Что студия сделала с этим черновиком и где результат:")
            lines.extend(actions)
    else:
        lines.append("Идея на обсуждении не указана — ответь по общему состоянию студии.")
        if not any((post or {}).get("status") == "proposed" for post in ((state or {}).get("posts") or {}).values()):
            # 20.12 и 21.12: «Нажми post / animate», а черновика нет — кнопки тоже нет, Шифу искал её и злился.
            lines.append(
                "Черновика сейчас нет — кнопок под твоим ответом не будет: offer — none, и не пиши «нажми …». "
                "Пост студия собирает сама, когда Шифу присылает фото, GIF или видео и пишет, что на них."
            )
    lines.extend(_file_lines(state))
    lines.extend(_queue_lines())
    music = (state or {}).get("music") or {}
    tracks = _track_lines()
    if tracks:
        # Треки у студии есть — бот не должен просить их снова (Шифу: «ты что грнешь у тебя все есть», 07.11)
        # и не должен обещать «поставим принятый трек», когда просят ДРУГОЙ звук (20.12).
        lines.extend(tracks)
    elif music.get("path"):
        lines.append(f"Трек уже принят: {music.get('name') or music.get('path')} — накладываем на ролик.")
    history = conversation_history(state)
    if history:
        lines.append("")
        lines.append("Ход разговора:")
        lines.extend(history)
    lines.append("")
    lines.append(f"Вопрос Шифу: {message}")
    lines.append("")
    lines.append(
        'Верни СТРОГО JSON: {"answer": "текст ответа", '
        '"offer": "none|shorter|simpler|angle|media|animate|video|post"}'
    )
    return "\n".join(lines)


# Что модель может предложить кнопкой (узкая схема, ADR-0148): действие делает код, модель только предлагает.
OFFERS = ("shorter", "simpler", "angle", "media", "animate", "video", "post")


def ask_model(prompt: str, timeout: int = 120, call=None) -> str:
    """Ответ модели без инструментов. Пустая строка — модель не ответила или схема не та."""
    return ask_model_full(prompt, timeout, call)[0]


def ask_model_full(prompt: str, timeout: int = 120, call=None) -> tuple:
    """(ответ, предложение кнопкой). Предложение вне OFFERS отбрасывается кодом."""
    if call is None:
        import studio_text

        call = studio_text.call_minimax
    result = call(prompt, timeout=timeout)
    answer = result.get("answer") if isinstance(result, dict) else None
    offer = result.get("offer") if isinstance(result, dict) else None
    return (answer.strip() if isinstance(answer, str) else ""), (offer if offer in OFFERS else "")


def strip_log_noise(text: str) -> str:
    """Убрать служебные строки, которые агент печатает вместе с ответом."""
    lines = []
    for raw in text.splitlines():
        line = raw.strip()
        if not line:
            continue
        lowered = line.lower()
        if lowered.startswith(("hermes:", "warning:", "error:", "traceback", "usage:", "session")):
            continue
        if line.startswith(("╭", "│", "╰", "─", "┌", "└")):
            continue
        lines.append(line)
    return "\n".join(lines).strip()


def clean_answer(text: str) -> str:
    """Привести ответ к виду, безопасному для отправки в Telegram.

    Убираем разметку (ответ идёт обычным текстом), режем лишнее и проверяем,
    что в нём нет внутренних адресов и ключей.
    """
    answer = strip_log_noise(text)
    # html-теги в ответе агента — мусор: текст отправляется как есть.
    answer = re.sub(r"<[^>]+>", "", answer)
    answer = re.sub(r"[`*_]{1,3}", "", answer)
    answer = answer.strip()
    if len(answer) > MAX_ANSWER_CHARS:
        answer = answer[:MAX_ANSWER_CHARS].rsplit(" ", 1)[0] + "…"
    return answer


def answer_problems(answer: str) -> list:
    """Проблемы ответа, из-за которых его нельзя отправлять Шифу."""
    problems = []
    if len(answer) < MIN_ANSWER_CHARS:
        problems.append("ответ слишком короткий")
    for pattern, what in FORBIDDEN:
        if pattern.search(answer):
            problems.append(f"в ответе {what}")
    if any(marker in answer for marker in SECRET_PATTERNS):
        problems.append("в ответе похоже на ключ")
    return problems


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--message", required=True, help="вопрос Шифу")
    ap.add_argument("--idea-id", default="", help="id идеи, если нужно обсудить конкретную")
    ap.add_argument("--state", type=Path, default=DEFAULT_STATE)
    ap.add_argument("--timeout", type=int, default=120)
    ap.add_argument("--json", action="store_true", help='вывод {"answer", "offer"}: кнопку строит вызывающий')
    args = ap.parse_args()

    state = load_state(args.state)
    idea = discussed_idea(state, args.idea_id)
    prompt = build_prompt(args.message, idea, state)
    raw, offer = ask_model_full(prompt, timeout=args.timeout)
    answer = clean_answer(raw)
    if not answer:
        print("Модель не ответила. Попробуем позже — идея осталась на обсуждении.", file=sys.stderr)
        return 1
    problems = answer_problems(answer)
    if problems:
        # Плохой ответ в чат не отправляем: лучше тишина, чем внутренний IP в посте.
        print(f"Ответ не прошёл проверку: {'; '.join(problems)}", file=sys.stderr)
        return 2
    if args.json:
        print(json.dumps({"answer": answer, "offer": offer}, ensure_ascii=False))
        return 0
    print(answer)
    return 0


if __name__ == "__main__":
    sys.exit(main())
