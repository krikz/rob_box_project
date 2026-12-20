#!/usr/bin/env python3
"""Редактор канала — модель студии: свободная просьба хозяина канала → ответ и, если нужен, черновик выпуска.

Слово Шифу 20.12: ролики должна делать сама студия, а не Визуал руками; в студии есть MiniMax — модели надо
объяснить, как это делается. Хозяин пишет боту канала словами: «проанализируй и предложи черновик», «повеселее»,
«где взять музыку». Раньше бот записывал просьбу в ``requests.jsonl`` и обещал, что её разберёт Визуал. Теперь:

  1. каталог медиатеки канала: клип, длительность, подпись хозяина, что видно на кадрах (описание делает модель
     по листу кадров один раз на файл, кэш — ``<медиатека>/looks.json``), выходил ли клип в канал;
  2. модель (``STUDIO_CHANNEL_MODEL``, по умолчанию MiniMax-M4) получает просьбу, что умеет студия, стиль канала
     из профиля движка и каталог и отвечает JSON: ответ хозяевам и, если нужен ролик, план — клипы по порядку
     с отрезками, подписи на экране, заголовок, абзац поста;
  3. код проверяет план (клипы из каталога, их число, длины, без повторов) — одна попытка исправления с причинами;
     не вышло — ролик выбирает движок сам, как в выпуске по расписанию, и хозяин видит это в ответе;
  4. ролик собирает обычный конвейер выпуска (``studio_channel_issue.run_issue`` → ``reel --pick … --copy …``):
     движок ещё раз проверяет текст (длины, запреты профиля), черновик уходит всем хозяевам с кнопками.
     В канал — только кнопкой хозяина.

Просьбы канала разбираются по одной (``start`` — фоновый поток с замком канала): бот в это время принимает файлы
и кнопки. Ход разбора — в журнале сервиса и строкой ``studio`` в ``requests.jsonl``.

    STUDIO_CHANNEL_AGENT=0 — выключить (просьба только записывается, как раньше).
"""

from __future__ import annotations

import json
import os
import re
import sys
import tempfile
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent))

import channel_lib as lib  # noqa: E402

MODEL = "MiniMax-M4"  # план выпуска: проба 20.12 — отвечает за ~3 с
LOOK_MODEL = "MiniMax-M3.1-Flash"  # кадры по картинке: проба 20.12 (studio_file_look) — ~9 с на лист
LOOKS_NAME = "looks.json"
LOOK_VERSION = 2  # 2: лучший момент и пустые места клипа (20.12: отрезок клипа пришёлся на белый снег)
SHEET_FRAMES = 12  # кадров на листе (studio_file_look.SHEET_FRAMES): кадр i — около (i − 1) · длительность / 12
LOOK_BATCH = 12  # новых клипов, описанных за одну просьбу: остальные — со следующей
CLIPS_MIN, CLIPS_MAX = 3, 6
CAPTION_MAX = 60  # движок режет подпись клипа на 66 знаках (reel.CAPTION_LIMIT) — модели даём запас
TITLE_MAX = 56
ABOUT_MAX = 300
ANSWER_MAX = 700
MIN_CLIP_SECONDS = 2.4  # короче движок не берёт (reel.MIN_VIDEO_SECONDS)
WINDOW_SECONDS = 4.4  # отрезок клипа в ролике — около 4 с: начало не позже конца записи минус отрезок
VIDEO_EXT = (".mp4", ".mov", ".m4v")
# Подпись про съёмку, а не про занятие («лыжи рядом с камерой», «видны крупным планом») — проба 20.12.
CAMERA_RE = re.compile(r"(?i)камер|\bкадр|крупн\w*\s+план|съёмк|съемк|объектив")
PHOTO_EXT = (".jpg", ".jpeg", ".png")
LOCKS: dict = {}

STUDIO_CAN = """Что умеет студия канала (говори только об этом):
- принимает в этом боте видео, фото и музыку (MP3) для канала; «Подпись: …» в подписи к файлу — подпись клипа
  на экране; файлы больше 20 МБ бот не скачает (ограничение Telegram для ботов);
- собирает вертикальный ролик 1080×1920 из клипов медиатеки: отрезок около 4 с из каждого клипа, подпись на экране,
  заголовок на первом клипе, финал с логотипом и контактом; звук исходных видео не берёт;
- музыку берёт из MP3, присланных хозяевами; их нет — подбирает сама в открытой библиотеке под настроение ролика
  (лицензия CC BY или CC0, автор — строкой в посте); из трека — самый громкий отрезок, склейки — в долю такта;
- черновик приходит всем хозяевам канала с кнопками «Опубликовать» и «Не выпускать»; в канал — только кнопкой;
- бесплатная музыка для рекламного ролика: Pixabay Music (pixabay.com/music) и Mixkit (mixkit.co/free-stock-music) —
  без указания автора; Incompetech и Free Music Archive — с указанием автора в посте; лицензию проверять
  на странице трека.
Не умеет: монтировать звук исходных видео, публиковать без кнопки хозяина, ставить в ролик файлы не из медиатеки."""

PLAN_PROMPT = """Ты — редактор Telegram-канала {title}. Канал ведут его хозяева; ты собираешь им ролики из их съёмки.
{about}

Хозяин канала написал боту: «{request}»

Медиатека канала (свежие сверху; «в канале» — когда клип уже выходил):
{catalog}

Стиль канала. Примеры заголовков: {titles}. Мысли, которые канал повторяет: {points}.
Хэштеги, контакт и финал ролика добавит код.

{studio_can}

Про музыку в answer не пиши: её подбирает код после тебя и сам скажет хозяевам, какой трек поставил.

Реши, что сделать:
- просьба о ролике, черновике, выпуске («собери», «предложи», «проанализируй», «повеселее», «другие клипы») — план
  ролика в draft и короткий ответ, что ты сделал и почему;
- вопрос — ответ в answer, draft: null;
- непонятно, что нужно, — переспроси в answer, draft: null.

Правила ролика:
- {clips_min}–{clips_max} клипов, имена — ровно как в списке медиатеки; первый — самый ясный и цепляющий;
- новые и ещё не выходившие клипы — вперёд; прислал хозяин новые и просит черновик — бери их;
- клипы с качеством «плохо» не бери;
- первый клип — ясный момент: ребёнок или группа в движении, лица и действие видны; не случайный кадр в упор;
- start — бери «лучший момент» клипа из описания, если он есть; пустые места (снег, небо, смаз) не бери;
- caption — подпись на экране до {caption_max} знаков: что делает ребёнок и чему учится, чем это важно родителям;
  подписи не повторяются; своя подпись хозяина у клипа — бери её или близко к ней;
- подписи, заголовок и абзац — про детей и занятие, а не про съёмку: без слов «камера», «кадр», «крупный план»;
- title — заголовок до {title_max} знаков; about — абзац поста до {about_max} знаков: тепло и по делу;
- только то, что есть в подписях хозяина и в описании кадров: без выдуманных цифр, мест, имён и обещаний;
  детей по именам не называй;
- music — какая музыка подойдёт ролику: настроение по-русски и 1–3 английских слова для поиска трека
  (upbeat, happy, acoustic, playful, winter, adventure…); свои MP3 хозяев студия поставит вместо подбора.

Ответь строго JSON:
{{"answer": "что сказать хозяевам: 1–3 предложения",
 "draft": null или {{"title": "…", "about": "…", "clips": [{{"name": "файл из списка", "start": 3.5, "caption": "…"}}],
            "music": {{"mood": "…", "search": ["upbeat", "acoustic"]}}}}}}
"""

LOOK_PROMPT = (
    "Это {what} из медиатеки Telegram-канала {title}. Опиши по-русски, что происходит: кто, что делает, где. "
    "Пиши про людей и действие, а не про съёмку (без «камера», «кадр», «крупный план»). Только то, что видно.\n"
    'Ответь строго JSON: {{"seen": "одна-две фразы до 220 знаков", "people": "да" или "нет", '
    '"quality": "хорошо", "средне" или "плохо" (резкость, свет, тряска), '
    '"best": номер кадра (1–{frames}), с которого начинается самый ясный и живой момент, или null, '
    '"empty": [номера кадров, где ничего не разобрать: снег, небо, смаз, палец на объективе]}}'
)


def enabled() -> bool:
    return os.environ.get("STUDIO_CHANNEL_AGENT", "1") != "0" and bool(os.environ.get("MINIMAX_API_KEY"))


def model() -> str:
    return os.environ.get("STUDIO_CHANNEL_MODEL") or MODEL


def _now() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def _plain(value, limit: int = 0) -> str:
    text = " ".join(str(value or "").split())
    return text[:limit] if limit else text


def folder_of(channel: dict) -> Path:
    return channel["media"] / str(channel.get("folder") or "incoming")


def looks_path(channel: dict) -> Path:
    return channel["media"] / LOOKS_NAME


def load_looks(channel: dict) -> dict:
    try:
        data = json.loads(looks_path(channel).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def save_looks(channel: dict, looks: dict) -> None:
    path = looks_path(channel)
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(json.dumps(looks, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    temporary.replace(path)


def _seconds(path: Path) -> float:
    return float(lib.video_meta(path).get("duration") or 0)


def _captions(folder: Path) -> dict:
    """Подписи хозяина: captions.json в папке и файлы-спутники .txt/.md — как их читает движок (sources/folder.py)."""
    try:
        data = json.loads((folder / "captions.json").read_text(encoding="utf-8-sig"))
    except (OSError, ValueError):
        return {}
    return {str(key): _plain(value) for key, value in data.items() if isinstance(value, str)} if isinstance(data, dict) else {}


def _own_caption(path: Path, captions: dict) -> str:
    caption = captions.get(path.name, "")
    for suffix in (".txt", ".md"):
        side = path.with_suffix(suffix)
        if not caption and side.is_file():
            caption = _plain(side.read_text(encoding="utf-8-sig"))
    return caption


def _published(channel: dict) -> dict:
    """Клип → дата последней публикации в канал (журнал показанного канала, только подтверждённые выпуски)."""
    try:
        entries = json.loads((channel["media"] / "ledger.json").read_text(encoding="utf-8")).get("entries") or []
    except (OSError, ValueError, AttributeError):
        return {}
    shown: dict = {}
    for entry in entries:
        if not isinstance(entry, dict) or entry.get("status") != "published":
            continue
        for clip in entry.get("clips") or []:
            shown[str(clip)] = max(shown.get(str(clip), ""), str(entry.get("at") or "")[:10])
    return shown


def catalog(channel: dict, seconds: Callable[[Path], float] = _seconds) -> list:
    """Клипы медиатеки, свежие сверху: имя, вид, длительность, подпись хозяина, описание кадров, когда выходил."""
    folder = folder_of(channel)
    if not folder.is_dir():
        return []
    captions = _captions(folder)
    looks = load_looks(channel)
    shown = _published(channel)
    files = [path for path in folder.iterdir() if path.is_file() and path.suffix.lower() in VIDEO_EXT + PHOTO_EXT]
    items = []
    for path in sorted(files, key=lambda item: (item.stat().st_mtime, item.name), reverse=True):
        video = path.suffix.lower() in VIDEO_EXT
        length = seconds(path) if video else 0.0
        if video and length < MIN_CLIP_SECONDS:
            continue
        stat = path.stat()
        look = looks.get(path.name)
        if not isinstance(look, dict) or look.get("size") != stat.st_size or look.get("version") != LOOK_VERSION:
            look = None  # файл заменили или описание старого вида (без лучшего момента) — описать заново
        items.append({
            "name": path.name, "path": path, "kind": "video" if video else "photo", "seconds": round(length, 1),
            "caption": _own_caption(path, captions), "look": look, "shown": shown.get(path.name, ""),
            "added": datetime.fromtimestamp(stat.st_mtime, timezone.utc).strftime("%d.%m"),
        })  # fmt: skip
    return items


def _sheet(path: Path, out_dir: Path) -> Optional[Path]:
    import studio_file_look as file_look

    return file_look.sheet(path, out_dir)


def _look_call(prompt: str, image: bytes) -> dict:
    import studio_text

    return studio_text.call_minimax(prompt, model=os.environ.get("STUDIO_CHANNEL_LOOK_MODEL") or LOOK_MODEL, image=image)


def describe(channel: dict, items: list, call=None, sheet=None, out=print, limit: int = LOOK_BATCH) -> int:
    """Описать кадры клипов без описания (не больше ``limit`` за раз); описание — в кэш медиатеки и в ``items``."""
    call = call or _look_call
    sheet = sheet or _sheet
    todo = [item for item in items if not item["look"]][:limit]
    if not todo:
        return 0
    looks = load_looks(channel)
    done = 0
    with tempfile.TemporaryDirectory(prefix="channel_look_") as work:
        for item in todo:
            picture = sheet(item["path"], Path(work))
            if picture is None:
                out(f"[studio-agent] {channel['id']}: {item['name']} — лист кадров не собрался")
                continue
            video = item["kind"] == "video"
            what = (f"лист из {SHEET_FRAMES} кадров одного видео ({item['seconds']:g} с), кадры пронумерованы по порядку "
                    "слева направо и сверху вниз" if video else "фотография")  # fmt: skip
            prompt = LOOK_PROMPT.format(what=what, title=channel["title"], frames=SHEET_FRAMES if video else 1)
            answer = call(prompt, image=Path(picture).read_bytes())
            seen = _plain((answer or {}).get("seen"), 240)
            if (answer or {}).get("error") or not seen:
                out(f"[studio-agent] {channel['id']}: {item['name']} — кадры не описаны: {(answer or {}).get('error') or 'пусто'}")
                continue
            look = {
                "seen": seen,
                "people": _plain(answer.get("people"), 3).lower(),
                "quality": _plain(answer.get("quality"), 10).lower(),
                "size": item["path"].stat().st_size,
                "version": LOOK_VERSION,
                "at": _now(),
            }
            if video:
                look.update(_moments(answer, item["seconds"]))
            looks[item["name"]] = look
            item["look"] = look
            done += 1
    save_looks(channel, looks)
    return done


def _frame_second(number, seconds: float) -> Optional[float]:
    """Номер кадра листа (1–12) → секунда ролика: кадры листа идут через равные промежутки от начала."""
    try:
        index = int(number)
    except (TypeError, ValueError):
        return None
    if not 1 <= index <= SHEET_FRAMES:
        return None
    return round((index - 1) * seconds / SHEET_FRAMES, 1)


def _moments(answer: dict, seconds: float) -> dict:
    """Лучший момент (начало отрезка, не позже конца записи минус отрезок) и пустые места клипа — в секундах."""
    best = _frame_second(answer.get("best"), seconds)
    if best is not None:
        best = round(min(best, max(0.0, seconds - WINDOW_SECONDS)), 1)
    raw = answer.get("empty") if isinstance(answer.get("empty"), list) else []
    empty = sorted({second for second in (_frame_second(number, seconds) for number in raw) if second is not None})
    return {"best": best, "empty": empty}


def _mostly_empty(look: dict, start: float, seconds: float) -> bool:
    """Больше половины кадров листа, попавших в отрезок, — пустые (снег, небо, смаз)."""
    step = seconds / SHEET_FRAMES if seconds else 0
    inside = [index * step for index in range(SHEET_FRAMES) if step and start <= index * step < start + WINDOW_SECONDS]
    empty = set(look.get("empty") or [])
    hits = [moment for moment in inside if round(moment, 1) in empty]
    return bool(inside) and len(hits) * 2 > len(inside)


def catalog_lines(items: list) -> str:
    lines = []
    for item in items:
        kind = f"видео {item['seconds']:g} с" if item["kind"] == "video" else "фото"
        parts = [f"- {item['name']} · {kind} · прислан {item['added']}"]
        parts.append(f"в канале: {item['shown']}" if item["shown"] else "в канале не выходил")
        if item["caption"]:
            parts.append(f"подпись хозяина: «{item['caption']}»")
        look = item["look"] or {}
        if look.get("seen"):
            parts.append(f"на кадрах: {look['seen']}")
            if look.get("quality"):
                parts.append(f"качество: {look['quality']}")
            if look.get("best") is not None:
                parts.append(f"лучший момент: с {look['best']:g} с")
            if look.get("empty"):
                parts.append("пустые места (снег, небо, смаз): ~" + ", ".join(f"{second:g}" for second in look["empty"][:6]) + " с")
        else:
            parts.append("кадры не описаны")
        lines.append(" · ".join(parts))
    return "\n".join(lines)


def build_prompt(request: str, channel: dict, items: list, profile: dict) -> str:
    settings = ((profile.get("editorial") or {}).get("reel") or {}) if isinstance(profile, dict) else {}
    titles = "; ".join(f"«{item}»" for item in (settings.get("titles") or [])[:6]) or "нет"
    points = "; ".join(f"«{item}»" for item in (settings.get("points") or [])[:8]) or "нет"
    about = " ".join(str(item) for item in (settings.get("about") or [])[:1])
    return PLAN_PROMPT.format(
        title=channel["title"], about=f"О канале: {about}" if about else "", request=_plain(request, 1500),
        catalog=catalog_lines(items), titles=titles, points=points, studio_can=STUDIO_CAN,
        clips_min=CLIPS_MIN, clips_max=CLIPS_MAX, caption_max=CAPTION_MAX, title_max=TITLE_MAX, about_max=ABOUT_MAX,
    )  # fmt: skip


def check_plan(plan: dict, items: list) -> tuple:
    """(план сборки или None, ответ хозяевам, замечания). План сборки: {"pick": "a.mp4@3.5,b.mp4", "copy": {…}}."""
    answer = _plain((plan or {}).get("answer"), ANSWER_MAX)
    draft = (plan or {}).get("draft")
    if not draft:
        return None, answer, ([] if answer else ["нет ни ответа, ни плана ролика"])
    if not isinstance(draft, dict):
        return None, answer, ["draft — не объект"]
    by_name = {item["name"]: item for item in items}
    problems, picks, captions, names, seen = [], [], {}, set(), set()
    for clip in draft.get("clips") if isinstance(draft.get("clips"), list) else []:
        clip = clip if isinstance(clip, dict) else {}
        name = _plain(clip.get("name"))
        item = by_name.get(name)
        if item is None:
            problems.append(f"клипа «{name}» нет в медиатеке")
            continue
        if name in names:
            problems.append(f"клип {name} взят дважды")
            continue
        names.add(name)
        pick = name
        look = item["look"] or {}
        start = clip.get("start")
        if start is None and look.get("best") is not None:
            start = look["best"]  # модель отрезок не назвала — лучший момент из описания кадров, а не наугад
        if start is not None and item["kind"] == "video":
            try:
                start = float(start)
            except (TypeError, ValueError):
                start = -1.0
            latest = max(0.0, item["seconds"] - WINDOW_SECONDS)
            if not 0 <= start <= latest:
                problems.append(f"{name}: start {clip.get('start')} вне записи (от 0 до {latest:g} с)")
            elif _mostly_empty(look, start, item["seconds"]):
                problems.append(f"{name}: отрезок с {start:g} с почти пустой (снег, небо, смаз) — возьми другой момент")
            else:
                pick = f"{name}@{start:g}"
        caption = _plain(clip.get("caption"))
        if CAMERA_RE.search(caption):
            problems.append(f"подпись к {name} — про съёмку, а не про занятие: «{caption}»")
        elif len(caption) > CAPTION_MAX:
            problems.append(f"подпись к {name} длиннее {CAPTION_MAX} знаков")
        elif caption and caption.lower() in seen:
            problems.append(f"подпись «{caption}» повторяется")
        elif caption:
            seen.add(caption.lower())
            captions[name] = caption
        picks.append(pick)
    need = min(CLIPS_MIN, len(items))
    if len(picks) < need:
        problems.append(f"клипов в плане {len(picks)}, нужно от {need}")
    if len(picks) > CLIPS_MAX:
        problems.append(f"клипов в плане {len(picks)}, нужно не больше {CLIPS_MAX}")
    title = _plain(draft.get("title"))
    if not title or len(title) > TITLE_MAX:
        problems.append(f"заголовок пустой или длиннее {TITLE_MAX} знаков")
    about = _plain(draft.get("about"))
    if len(about) > ABOUT_MAX:
        problems.append(f"абзац поста длиннее {ABOUT_MAX} знаков")
    for what, words in (("заголовок", title), ("абзац поста", about)):
        if CAMERA_RE.search(words):
            problems.append(f"{what} — про съёмку, а не про занятие: «{CAMERA_RE.search(words).group(0)}…»")
    if problems:
        return None, answer, problems
    music = draft.get("music") if isinstance(draft.get("music"), dict) else {}
    import studio_music_finder as finder

    brief = {"mood": _plain(music.get("mood"), 160), "search": finder.words_of(music.get("search")), "title": title}
    copy = {"title": title, "captions": captions, "about": about}
    return {"pick": ",".join(picks), "copy": copy, "music": brief}, answer, []


def _plan_call(prompt: str) -> dict:
    import studio_text

    return studio_text.call_minimax(prompt, model=model())


def plan(request: str, channel: dict, items: list, profile: dict, call=None) -> dict:
    """Ответ и план ролика от модели; замечания — одна попытка исправления. {"error"} — модель не ответила."""
    call = call or _plan_call
    prompt = build_prompt(request, channel, items, profile)
    first = call(prompt)
    if not isinstance(first, dict) or first.get("error"):
        return {"error": str((first or {}).get("error") or "пустой ответ")[:200]}
    draft, answer, problems = check_plan(first, items)
    wanted = bool(first.get("draft"))
    if not problems:
        return {"draft": draft, "answer": answer, "wanted": wanted, "attempts": 1, "problems": []}
    retry = call(prompt + "\n\nПрошлый ответ не прошёл проверку: " + "; ".join(problems[:6])
                 + ". Исправь и ответь снова тем же JSON.")  # fmt: skip
    if isinstance(retry, dict) and not retry.get("error"):
        draft, answer2, problems = check_plan(retry, items)
        answer = answer2 or answer
        wanted = wanted or bool(retry.get("draft"))
        if not problems:
            return {"draft": draft, "answer": answer, "wanted": wanted, "attempts": 2, "problems": []}
    return {"draft": None, "answer": answer, "wanted": wanted, "attempts": 2, "problems": problems}


def _profile(cfg: dict, channel: dict) -> dict:
    path = Path(str(channel.get("profile") or ""))
    if not path.is_absolute():
        path = Path(str(cfg.get("dir") or "")) / path
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def _remember(channel: dict, message_id: int, result: dict) -> None:
    line = json.dumps({"at": _now(), "reply_to": message_id, "studio": result}, ensure_ascii=False)
    try:
        with (channel["media"] / "requests.jsonl").open("a", encoding="utf-8") as handle:
            handle.write(line + "\n")
    except OSError:
        pass


def _key(state_path: Path, channel: dict, message_id: int, now: datetime) -> str:
    """Ключ выпуска: неделя; неделя уже опубликована — свой ключ на эту просьбу (второй пост за неделю)."""
    import studio_channel_issue as issue
    import studio_state as st

    week = issue.issue_key(now)
    snapshot = st.load_state(state_path) if state_path.exists() else {}
    if issue.same_week(snapshot, channel["id"], week, ("published",)):
        return f"{week}-r{message_id}"
    return week


def handle(bot, channel: dict, chat_id: int, request: str, message_id: int, state_path: Path, out=print,
           call=None, look_call=None, sheet=None, seconds=None, run_issue=None, now: Optional[datetime] = None,
           editors: Optional[dict] = None) -> str:  # fmt: skip
    """Просьба хозяина канала → ответ ему и, если нужен ролик, черновик всем хозяевам. Возвращает итог для журнала."""
    import studio_channel_bot as bots
    import studio_channel_issue as issue

    items = catalog(channel, seconds=seconds or _seconds)
    if not items:
        bot.send_message(chat_id, "В медиатеке канала пока нет видео и фото — пришлите их сюда, и студия соберёт ролик.",
                         parse_mode=None, reply_to=message_id)  # fmt: skip
        return "empty"
    described = describe(channel, items, call=look_call, sheet=sheet, out=out)
    cfg = issue.load_config(issue.CONFIG)
    result = plan(request, channel, items, _profile(cfg, channel), call=call)
    record = {key: result.get(key) for key in ("answer", "attempts", "problems", "error")}
    record.update(described=described, clips=len(items), model=model())
    if result.get("error"):
        _remember(channel, message_id, record)
        bot.send_message(chat_id, f"Студия не смогла разобрать просьбу: {result['error']}. Попробуйте ещё раз чуть позже.",
                         parse_mode=None, reply_to=message_id)  # fmt: skip
        return "model-error"
    answer = result.get("answer") or ""
    draft = result.get("draft")
    if draft is None and not result.get("wanted"):
        _remember(channel, message_id, record)
        bot.send_message(chat_id, answer or "Не понял просьбу — напишите, что сделать с роликом.", parse_mode=None,
                         reply_to=message_id)  # fmt: skip
        return "answered"
    owners = bots.owner_ids(channel)
    key = _key(state_path, channel, message_id, now or datetime.now(timezone.utc))
    with tempfile.TemporaryDirectory(prefix="channel_copy_") as work:
        copy = None
        if draft is not None:
            copy = Path(work) / "copy.json"
            copy.write_text(json.dumps(draft["copy"], ensure_ascii=False), encoding="utf-8")
        record.update(pick=(draft or {}).get("pick", ""), copy=(draft or {}).get("copy"), music=(draft or {}).get("music"),
                      key=key)  # fmt: skip
        try:
            issue_id = (run_issue or issue.run_issue)(
                bot, cfg, channel, state_path, owners, key=key, pick=(draft or {}).get("pick", ""), copy=copy,
                replace=True, via="channel", editors=editors or {"channel": bot}, out=out,
                music_brief=(draft or {}).get("music"),
            )  # fmt: skip
        except issue.IssueError as error:
            record["issue_error"] = str(error)[:300]
            _remember(channel, message_id, record)
            bot.send_message(chat_id, f"Ролик не собрался: {error}", parse_mode=None, reply_to=message_id)
            return "issue-error"
    record["issue"] = issue_id
    _remember(channel, message_id, record)
    if not issue_id:
        bot.send_message(chat_id, (answer + "\n\n" if answer else "") + "Черновик не собрался — причина в журнале студии.",
                         parse_mode=None, reply_to=message_id)  # fmt: skip
        return "no-issue"
    note = _music_note(state_path, issue_id) + ("" if draft is not None else (
        "\n\nПлан модели не прошёл проверку, поэтому клипы и подписи выбрал движок сам: " + "; ".join(result["problems"][:3])
    ))  # fmt: skip
    bot.send_message(chat_id, (answer or "Собрал черновик.") + note + f"\n\nЧерновик {issue_id} — в этом чате, кнопки под ним.",
                     parse_mode=None, reply_to=message_id)  # fmt: skip
    return "draft"


def _music_note(state_path: Path, issue_id: str) -> str:
    """Что с музыкой в собранном выпуске — со слов кода, а не модели: она пишет ответ до подбора трека."""
    import studio_state as st

    record = ((st.load_state(state_path) if state_path.exists() else {}).get("issues") or {}).get(issue_id) or {}
    music = str(record.get("music") or "")
    if record.get("music_source") == "own":
        # 20.12: хозяин прислал боту MP3, ролик вышел с ним, а ответ сказал «без звука» — строка смотрела только на подбор
        return "\n\nМузыка — ваш трек из присланных боту: свои треки хозяев всегда в приоритете."
    if music:
        return f"\n\n{music} — подобрана студией под ролик; свой MP3 пришлите сюда, он будет в приоритете."
    return "\n\nМузыку студия не подобрала — ролик без звука. Пришлите MP3 сюда, и следующий выпуск будет с ним."


def start(bot, channel: dict, chat_id: int, request: str, message_id: int, state_path: Path, out=print,
          editors: Optional[dict] = None) -> threading.Thread:  # fmt: skip
    """Разобрать просьбу в фоне: бот тем временем принимает файлы и кнопки; просьбы канала — по одной."""
    lock = LOCKS.setdefault(channel["id"], threading.Lock())

    def work() -> None:
        with lock:
            started = time.monotonic()
            try:
                result = handle(bot, channel, chat_id, request, message_id, state_path, out=out, editors=editors)
            except Exception as exc:  # noqa: BLE001 — одна просьба не роняет бота канала; причина — хозяину и в журнал
                out(f"[studio-agent] {channel['id']}: просьба {message_id} упала: {type(exc).__name__}: {exc}")
                bot.send_message(chat_id, f"Студия споткнулась на этой просьбе ({type(exc).__name__}). Визуал посмотрит журнал.",
                                 parse_mode=None, reply_to=message_id)  # fmt: skip
                return
            out(f"[studio-agent] {channel['id']}: просьба {message_id} — {result} за {time.monotonic() - started:.0f} с")

    thread = threading.Thread(target=work, name=f"agent-{channel['id']}-{message_id}", daemon=True)
    thread.start()
    return thread
