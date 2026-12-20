#!/usr/bin/env python3
"""Музыка к ролику канала — студия подбирает сама (слово Шифу 20.12: «где брать так, чтобы бот мог подтянуть сам
и подобрать по теме видео»).

MiniMax Music для новых пользователей закрыт (20.12 на ключе студии: HTTP 410 «no longer available to new users»),
поэтому трек берётся из открытых библиотек, только с лицензией, которая разрешает ставить музыку в рекламный ролик:

  1. основной источник — каталог Kevin MacLeod (incompetech.com, ~1400 инструментальных треков, все CC BY 4.0):
     у каждого трека настроение («Bright, Bouncy»), описание, темп и длина. Каталог — один JSON, кэш на неделю
     (``<медиатека>/music-auto/incompetech.json``), лимитов нет;
  2. запасной — Openverse (Jamendo, ccMixter и др.), только CC BY и CC0: без регистрации там 10 поисков в сутки
     (20.12: HTTP 429 «anon_search 10/day»), поэтому выдача по слову кэшируется на неделю. Музыка в видео —
     переработка (CC 4.0, §1(a): синхронизация с изображением): ND её запрещает, а SA потребовала бы той же лицензии
     у самого ролика. Жанры, которые не идут к роликам канала (рок, рэп, метал…), — мимо;
  3. трек выбирает модель студии по названию, настроению, описанию и длине под ролик; модель молчит — код:
     совпадения со словами поиска, спокойные жанры, длина около двух-трёх минут;
  4. файл — в ``<медиатека>/music-auto/`` (описание лицензии — рядом, ``.json``); последние треки подряд не повторяются;
     библиотеки молчат — берётся уже скачанный трек;
  5. в пост — строка «Музыка: «название» — автор (CC BY 4.0)»: этого требует CC BY.

Свои MP3 хозяев канала (``<медиатека>/music/``) — всегда в приоритете: подбор идёт, только когда их нет.
Ничего не вышло — ролик без звука, как раньше; причина — в журнале.

    STUDIO_MUSIC_AUTO=0 — не подбирать.
"""

from __future__ import annotations

import html
import json
import os
import re
import subprocess
import tempfile
import time
import urllib.parse
import urllib.request
from pathlib import Path
from typing import Optional

INCOMPETECH = "https://incompetech.com/music/royalty-free/pieces.json"
INCOMPETECH_MP3 = "https://incompetech.com/music/royalty-free/mp3-royaltyfree/"
OPENVERSE = "https://api.openverse.org/v1/audio/"
LICENSES = "by,cc0"
AUTO_NAME = "music-auto"
USED_NAME = "used.json"
CATALOG_NAME = "incompetech.json"
SEARCH_NAME = "openverse.json"
CACHE_DAYS = 7
KEEP_RECENT = 4  # столько последних треков не берём снова
DEFAULT_SEARCH = ("upbeat", "happy", "bright")
MIN_SECONDS, MAX_SECONDS = 40, 360
MAX_BYTES = 20 * 1024 * 1024
PER_QUERY = 20
SHOWN = 12  # кандидатов модели
ENOUGH = 6  # столько кандидатов из каталога — в запасную библиотеку не идём
AVOID = {
    "rock", "hardrock", "metal", "heavymetal", "grunge", "punk", "hardcore", "stoner", "industrial", "noise",
    "hiphop", "rap", "gangstarap", "trap", "dub", "dubstep", "psytrance", "darkambient", "gothic", "experimental",
    "cabaret", "blues", "drumnbass",
    # настроения каталога, которые не идут к роликам о детях на склоне
    "dark", "horror", "somber", "eerie", "mysterious", "suspense", "suspenseful", "tense", "aggressive", "unnerving",
    "menacing", "ominous", "sad", "creepy", "grim", "spooky", "scary", "intense", "mystical",
}  # fmt: skip
# Слова поиска от редактора → настроения каталога Kevin MacLeod (их 21: bright, bouncy, uplifting, humorous…).
SYNONYMS = {
    "upbeat": ("bouncy", "uplifting", "driving"), "happy": ("bright", "uplifting", "humorous"),
    "cheerful": ("bright", "bouncy"), "playful": ("bouncy", "humorous"), "fun": ("humorous", "bouncy"),
    "joyful": ("bright", "uplifting"), "positive": ("uplifting", "bright"), "light": ("bright", "relaxed"),
    "calm": ("calming", "relaxed"), "gentle": ("calming", "relaxed"), "energetic": ("driving", "action"),
    "adventure": ("driving", "epic"), "inspiring": ("uplifting", "epic"), "kids": ("humorous", "bouncy"),
    "acoustic": ("guitar", "ukulele", "piano"), "winter": ("bells", "christmas", "snow"),
}  # fmt: skip
PREFER = {"corporate", "filmscore", "soundtrack", "folk", "acoustic", "pop", "indie", "easylistening", "children",
          "ambient", "classical", "jazz", "lounge", "world", "country", "singersongwriter",
          "bright", "bouncy", "uplifting", "playful", "happy", "calming", "relaxed", "peaceful", "light",
          "grooving", "humorous"}  # fmt: skip
WORD_RE = re.compile(r"^[a-z][a-z -]{1,24}$")

CHOOSE_PROMPT = """Подбери фоновую музыку к короткому вертикальному ролику Telegram-канала {channel}.
Ролик: «{title}». Настроение: {mood}.
Нужна светлая музыка без резких перепадов, под которую смотрят ролик о занятиях; инструментал лучше вокала.
Кандидаты (лицензия разрешает ставить трек в рекламный ролик, автора укажем в посте):
{candidates}

Ответь строго JSON: {{"pick": номер кандидата, "why": "коротко, почему он"}}. Ни один не подходит — {{"pick": null, "why": "…"}}."""


def enabled() -> bool:
    return os.environ.get("STUDIO_MUSIC_AUTO", "1") != "0"


def default_call():
    """Модель студии для выбора трека (как у редактора канала); ключа нет — выбор по ``score``."""
    if not os.environ.get("MINIMAX_API_KEY"):
        return None

    def call(prompt: str) -> dict:
        import studio_text

        return studio_text.call_minimax(prompt, model=os.environ.get("STUDIO_CHANNEL_MODEL") or "MiniMax-M4")

    return call


def _request(url: str):
    return urllib.request.Request(url, headers={"User-Agent": "feed-studio (studio channel music)"})


def _get_json(url: str):
    with urllib.request.urlopen(_request(url), timeout=40) as response:
        return json.loads(response.read().decode("utf-8"))


def _download(url: str, dest: Path) -> None:
    with urllib.request.urlopen(_request(url), timeout=90) as response, open(dest, "wb") as handle:
        total = 0
        while True:
            chunk = response.read(1 << 16)
            if not chunk:
                break
            total += len(chunk)
            if total > MAX_BYTES:
                raise OSError(f"трек больше {MAX_BYTES // (1024 * 1024)} МБ")
            handle.write(chunk)


def _seconds(path: Path) -> float:
    try:
        done = subprocess.run(
            ["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", str(path)],
            capture_output=True, text=True, timeout=30, stdin=subprocess.DEVNULL,
        )  # fmt: skip
        return float((done.stdout or "0").strip() or 0)
    except (OSError, subprocess.SubprocessError, ValueError):
        return 0.0


def words_of(values) -> list:
    """Слова поиска: короткие английские, не больше трёх; остальное — мимо (модель могла написать что угодно)."""
    found = []
    for value in values if isinstance(values, (list, tuple)) else []:
        word = " ".join(str(value or "").lower().split())
        if WORD_RE.match(word) and word not in found:
            found.append(word)
    return found[:3]


def auto_dir(channel: dict) -> Path:
    return channel["media"] / AUTO_NAME


def _cached(path: Path, days: float = CACHE_DAYS):
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    if not isinstance(data, dict) or time.time() - float(data.get("at") or 0) > days * 86400:
        return None
    return data


def _store(path: Path, data: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(json.dumps(data, ensure_ascii=False) + "\n", encoding="utf-8")
    temporary.replace(path)


def _length(value) -> int:
    """«00:05:07» → 307."""
    parts = [int(part) for part in re.findall(r"\d+", str(value or ""))][-3:]
    seconds = 0
    for part in parts:
        seconds = seconds * 60 + part
    return seconds


def _clean(value, limit: int) -> str:
    return html.unescape(" ".join(str(value or "").split()))[:limit]


def _feels(text: str) -> list:
    return [word.strip().lower().replace(" ", "") for word in str(text or "").split(",") if word.strip()]


def from_incompetech(piece: dict) -> Optional[dict]:
    """Трек каталога Kevin MacLeod → кандидат или None (длина, настроение)."""
    filename = str(piece.get("filename") or "")
    seconds = _length(piece.get("length"))
    feels = _feels(piece.get("feel"))
    if not filename.lower().endswith(".mp3") or not MIN_SECONDS <= seconds <= MAX_SECONDS or set(feels) & AVOID:
        return None
    return {
        "id": "incompetech-" + re.sub(r"[^A-Za-z0-9]+", "-", filename[:-4]).strip("-").lower(),
        "title": _clean(piece.get("title"), 120),
        "creator": "Kevin MacLeod",
        "license": "by",
        "version": "4.0",
        "seconds": seconds,
        "genres": feels,
        "description": _clean(piece.get("description"), 220),
        "instruments": _clean(piece.get("instruments"), 120),
        "bpm": str(piece.get("bpm") or ""),
        "url": INCOMPETECH_MP3 + urllib.parse.quote(filename),
        "page": "https://incompetech.com/music/royalty-free/index.html?isrc=" + str(piece.get("isrc") or ""),
        "source": "incompetech.com",
    }


def from_openverse(item: dict) -> Optional[dict]:
    """Запись Openverse → кандидат или None: лицензия, длительность, жанр, файл."""
    license_name = str(item.get("license") or "").lower()
    if license_name not in ("by", "cc0"):
        return None
    seconds = float(item.get("duration") or 0) / 1000
    if not MIN_SECONDS <= seconds <= MAX_SECONDS:
        return None
    genres = [str(genre).lower().replace(" ", "") for genre in item.get("genres") or []]
    if set(genres) & AVOID or item.get("mature"):
        return None
    url = str(item.get("url") or "")
    if not url.startswith("https://") or str(item.get("filetype") or "").lower() not in ("mp3", "mp32"):
        return None
    return {
        "id": str(item.get("id") or ""),
        "title": _clean(item.get("title"), 120),
        "creator": _clean(item.get("creator"), 80),
        "license": license_name,
        "version": str(item.get("license_version") or ""),
        "seconds": round(seconds),
        "genres": genres,
        "description": "",
        "bpm": "",
        "url": url,
        "page": str(item.get("foreign_landing_url") or item.get("detail_url") or ""),
        "source": str(item.get("source") or "openverse"),
    }


def incompetech(channel: dict, get=_get_json, out=print) -> list:
    """Каталог Kevin MacLeod: из кэша медиатеки (неделя) или с сайта; сайт молчит — старый кэш, если есть."""
    path = auto_dir(channel) / CATALOG_NAME
    cached = _cached(path)
    if cached is None:
        try:
            pieces = get(INCOMPETECH)
            if not isinstance(pieces, list) or not pieces:
                raise ValueError("каталог пустой")
            cached = {"at": time.time(), "pieces": pieces}
            _store(path, cached)
        except (OSError, ValueError) as error:
            out(f"[studio-music] каталог incompetech не получен: {type(error).__name__}: {error}")
            cached = _cached(path, days=3650) or {"pieces": []}
    return [found for found in (from_incompetech(piece) for piece in cached.get("pieces") or [] if isinstance(piece, dict)) if found]


def _matches(item: dict, words: list) -> int:
    """Сколько слов поиска (или их настроений из SYNONYMS) есть в названии, настроении, описании, инструментах."""
    haystack = " ".join([item["title"], " ".join(item["genres"]), item.get("description", ""), item.get("instruments", "")])
    haystack = haystack.lower()
    hits = 0
    for word in words:
        variants = (word, *SYNONYMS.get(word, ()))
        if any(re.search(r"\b" + re.escape(variant), haystack) for variant in variants):
            hits += 1
    return hits


def openverse(channel: dict, words: list, get=_get_json, out=print) -> list:
    """Кандидаты Openverse по словам; выдача по слову — из кэша (неделя): без регистрации 10 поисков в сутки."""
    path = auto_dir(channel) / SEARCH_NAME
    cache = _cached(path, days=3650) or {"at": time.time(), "words": {}}
    found, seen, changed = [], set(), False
    for word in words:
        entry = cache["words"].get(word)
        if not entry or time.time() - float(entry.get("at") or 0) > CACHE_DAYS * 86400:
            query = {"q": word, "license": LICENSES, "category": "music", "page_size": PER_QUERY, "mature": "false"}
            try:
                data = get(OPENVERSE + "?" + urllib.parse.urlencode(query))
            except (OSError, ValueError) as error:
                out(f"[studio-music] поиск «{word}» не удался: {type(error).__name__}: {error}")
                continue
            entry = {"at": time.time(), "results": data.get("results") or []}
            cache["words"][word] = entry
            changed = True
        for item in entry.get("results") or []:
            picked = from_openverse(item) if isinstance(item, dict) else None
            if picked and picked["id"] and picked["id"] not in seen:
                seen.add(picked["id"])
                found.append(picked)
    if changed:
        _store(path, cache)
    return found


def search(channel: dict, words, get=_get_json, out=print) -> list:
    """Кандидаты под слова: каталог Kevin MacLeod по совпадениям; мало — ещё Openverse."""
    words = words_of(list(words)) or list(DEFAULT_SEARCH)
    pieces = [(item, _matches(item, words)) for item in incompetech(channel, get=get, out=out)]
    found = [item for item, hits in sorted(pieces, key=lambda pair: (-pair[1], -score(pair[0]))) if hits]
    if len(found) < ENOUGH:
        found += openverse(channel, words, get=get, out=out)
    for item in found:
        item["hits"] = _matches(item, words)
    return found


def score(item: dict) -> float:
    """Запасной выбор без модели: совпадения со словами, инструментал и спокойные жанры, длина около двух-трёх минут."""
    value = 2.0 * float(item.get("hits") or 0)
    value += 2.0 if item.get("source") == "incompetech.com" or "instrumental" in item["title"].lower() else 0.0
    value += min(2, len(set(item["genres"]) & PREFER))
    value -= abs(item["seconds"] - 150) / 150
    return value


def label(item: dict) -> str:
    return "CC0" if item["license"] == "cc0" else f"CC BY {item['version']}".strip()


def choose(candidates: list, brief: dict, channel_title: str, call=None, out=print) -> Optional[dict]:
    """Трек под ролик: модель по метаданным; молчит или ошиблась — лучший по ``score``."""
    if not candidates:
        return None
    shown = sorted(candidates, key=score, reverse=True)[:SHOWN]
    if call is not None:
        lines = "\n".join(
            f"{number}) «{item['title']}» — {item['creator']} · {', '.join(item['genres'][:4]) or 'жанр не указан'} · "
            f"{item['seconds'] // 60}:{item['seconds'] % 60:02d}" + (f" · {item['description'][:120]}" if item.get("description") else "")
            for number, item in enumerate(shown, start=1)
        )  # fmt: skip
        prompt = CHOOSE_PROMPT.format(
            channel=channel_title, title=str(brief.get("title") or "ролик канала")[:80],
            mood=str(brief.get("mood") or "светлое, бодрое")[:160], candidates=lines,
        )  # fmt: skip
        answer = call(prompt)
        pick = (answer or {}).get("pick") if isinstance(answer, dict) and not answer.get("error") else None
        if isinstance(pick, int) and 1 <= pick <= len(shown):
            return dict(shown[pick - 1], why=str(answer.get("why") or "")[:200])
        out(f"[studio-music] модель трек не выбрала ({(answer or {}).get('error') or (answer or {}).get('why') or 'нет номера'})")
    return shown[0]


def _recent(folder: Path) -> list:
    try:
        data = json.loads((folder / USED_NAME).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return []
    return [str(item) for item in data.get("recent", [])] if isinstance(data, dict) else []


def remember(channel: dict, track_id: str) -> None:
    folder = auto_dir(channel)
    folder.mkdir(parents=True, exist_ok=True)
    recent = [item for item in _recent(folder) if item != track_id][-(KEEP_RECENT - 1):] + [track_id]
    (folder / USED_NAME).write_text(json.dumps({"recent": recent}, ensure_ascii=False) + "\n", encoding="utf-8")


def credit(item: dict) -> str:
    """Строка для поста — её требует CC BY; у CC0 автора всё равно называем."""
    where = f" ({item['source']})" if item.get("source") == "incompetech.com" else ""
    return f"Музыка: «{item['title']}» — {item['creator']}{where}, {label(item)}"


def _track_path(channel: dict, item: dict) -> Path:
    safe = re.sub(r"[^A-Za-z0-9-]", "", item["id"])[:64] or "track"
    return auto_dir(channel) / f"{safe}.mp3"


def fetch(channel: dict, item: dict, download=_download, seconds=_seconds) -> Path:
    """Файл трека в music-auto (уже скачанный — как есть) и описание лицензии рядом."""
    path = _track_path(channel, item)
    path.parent.mkdir(parents=True, exist_ok=True)
    if not (path.is_file() and path.stat().st_size > 100_000):
        with tempfile.NamedTemporaryFile(dir=path.parent, suffix=".part", delete=False) as handle:
            temporary = Path(handle.name)
        try:
            download(item["url"], temporary)
            length = seconds(temporary)
            if length < 20:
                raise OSError(f"файл не похож на трек: {length:.0f} с")
            temporary.replace(path)
            path.chmod(0o644)  # временный файл создаётся с правами 600
        finally:
            temporary.unlink(missing_ok=True)
    meta = {key: item.get(key) for key in ("id", "title", "creator", "license", "version", "seconds", "url", "page", "source", "why")}
    path.with_suffix(".json").write_text(json.dumps(dict(meta, credit=credit(item)), ensure_ascii=False, indent=1) + "\n",
                                         encoding="utf-8")  # fmt: skip
    return path


def downloaded(channel: dict) -> list:
    """Уже скачанные треки (с описанием лицензии) — запас, когда библиотеки молчат."""
    found = []
    for meta_path in sorted(auto_dir(channel).glob("*.json")):
        if meta_path.name in (USED_NAME, CATALOG_NAME, SEARCH_NAME):
            continue
        try:
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        track = meta_path.with_suffix(".mp3")
        if isinstance(meta, dict) and meta.get("credit") and track.is_file():
            found.append((str(meta.get("id") or track.stem), track, str(meta["credit"])))
    return found


def find(channel: dict, brief: Optional[dict] = None, out=print, call=None, get=None, download=None,
         seconds=None) -> Optional[tuple]:  # fmt: skip
    """(файл трека, строка для поста) или None: подбор выключен, ничего не нашлось и скачанных нет."""
    if not enabled():
        return None
    brief = dict(brief or {})
    words = words_of(brief.get("search")) or words_of(channel.get("music_search")) or list(DEFAULT_SEARCH)
    recent = set(_recent(auto_dir(channel)))
    found = search(channel, words, get=get or _get_json, out=out)
    fresh = [item for item in found if item["id"] not in recent] or found
    picked = choose(fresh, brief, channel.get("title") or channel.get("id") or "", call=call, out=out)
    if picked is not None:
        try:
            path = fetch(channel, picked, download=download or _download, seconds=seconds or _seconds)
        except OSError as error:
            out(f"[studio-music] {channel.get('id')}: трек «{picked['title']}» не скачался: {error}")
        else:
            remember(channel, picked["id"])
            out(f"[studio-music] {channel.get('id')}: {credit(picked)} — {picked['seconds']} с, слова: {', '.join(words)}"
                + (f"; почему: {picked['why']}" if picked.get("why") else ""))  # fmt: skip
            return path, credit(picked)
    stock = [entry for entry in downloaded(channel) if entry[0] not in recent] or downloaded(channel)
    if stock:
        track_id, path, line = stock[0]
        remember(channel, track_id)
        out(f"[studio-music] {channel.get('id')}: новый трек не подобран — беру скачанный раньше: {line}")
        return path, line
    out(f"[studio-music] {channel.get('id')}: по словам {', '.join(words)} трека нет — ролик без звука")
    return None
