"""Ролик к посту движком feed-studio: клип медиатеки по теме, заголовок и мысли поста, финал, трек.

20.12: кнопка «Анимация» в черновике собирала GIF старым рисовальщиком карточек, а ролики, которые
нравятся (сюжет и дайджест), делает движок feed-studio. Кнопка теперь идёт тем же движком:

  1. `story --only` — сюжет по одному событию: PR поста в минуту его влития (события собирает сам движок); тема
     канала, клип медиатеки, пометки «иллюстрация / стенд»; без модели;
  2. `--copy` — заголовок и мысли первой сцены из текста поста, который уже проверил код студии; движок проверяет их
     своими правилами канала; `--id` — id раскадровки по черновику: по нему чередуется оформление;
  3. `render` — MP4 с оформлением канала, обложкой и треком.

Движка нет, тема PR — кухня, клипа нет или рендер упал — причина строкой: вызывающий собирает карточку поста.
Каталог движка кнопка выставляет на закреплённую версию сама (``ensure_ref``), как и слот сюжета (studio_digest.sh).
"""

from __future__ import annotations

import hashlib
import json
import os
import re
import subprocess
import sys
import tempfile
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Optional

import studio_feed_ledger as feed_ledger
import studio_media as smedia

REPO_ROOT = Path(__file__).resolve().parents[2]
WINDOW = timedelta(seconds=60)  # окно сбора событий вокруг влития PR: в нём один-два PR, а не неделя ленты
NOTHING_TO_SHOW = 3  # код движка «сюжета нет»: событие есть, но для канала это кухня
POINT_MAX = 120  # знаков в строке под заголовком ролика: длиннее — пять строк мелкого текста
TIME_FORMAT = "%Y-%m-%dT%H:%M:%SZ"
BOARD_SUFFIX = ".board.json"
GITHUB_PR_RE = re.compile(r"github\.com/([^/\s()]+/[^/\s()]+)/pull/\d+")
DEFAULT_REPO = "krikz/rob_box_project"  # репозиторий событий движка, если в факте нет ссылки на PR


def config_path() -> Path:
    return Path(os.environ.get("STUDIO_DIGEST_CONFIG") or REPO_ROOT / "docker" / "studio" / "feed-studio.json")


def load_config() -> dict:
    try:
        config = json.loads(config_path().read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    return config if isinstance(config, dict) else {}


def pr_fact(record: dict, facts: list) -> dict:
    """Влитый PR, о котором пост: у него есть время влития — по нему движок найдёт событие."""
    keys = set(record.get("fact_keys") or [])
    for fact in list(record.get("fact_dicts") or []) + list(facts or []):
        key = str(fact.get("key") or "")
        if key in keys and fact.get("kind") == "merged_pr" and key.startswith("pr:") and _merged_at(fact):
            return fact
    return {}


def _merged_at(fact: dict) -> Optional[datetime]:
    try:
        return datetime.strptime(str(fact.get("merged_at") or ""), TIME_FORMAT).replace(tzinfo=timezone.utc)
    except ValueError:
        return None


def post_copy(record: dict, facts: list) -> tuple:
    """(заголовок, мысли) ролика — те же, что на карточке поста: текст уже проверен кодом студии."""
    spec = smedia.card_spec(record, facts)
    if spec is None:
        return "", []
    return spec["headline"], [smedia._clip(line["text"], POINT_MAX) for line in spec["lines"]]


def copy_mark(record: dict, facts: list) -> str:
    """Отпечаток текста ролика: поправили пост — ролик собирается заново, а не берётся прежний."""
    headline, points = post_copy(record, facts)
    return hashlib.sha1(json.dumps([headline, points], ensure_ascii=False).encode("utf-8")).hexdigest()[:12]


def possible(record: dict, facts: list) -> bool:
    """Можно ли собрать ролик движком: движок на месте, пост — про влитый PR, у поста есть заголовок и мысль."""
    if os.environ.get("STUDIO_FEED_REEL") == "0":
        return False
    config = load_config()
    engine = Path(str(config.get("dir") or ""))
    if not config.get("dir") or not (engine / "feedstudio" / "cli.py").is_file():
        return False
    return bool(pr_fact(record, facts)) and bool(post_copy(record, facts)[0])


def music_source(inbox: Path, fallback: str = "") -> str:
    """Треки, которые Шифу прислал студии (движок чередует их сам); нет — последний принятый трек."""
    if inbox.is_dir() and any(inbox.glob("*.mp3")):
        return str(inbox)
    return fallback if fallback and Path(fallback).is_file() else ""


# «Поменяй звук», «другой трек», «не та музыка» — взять следующий трек, а не тот же самый.
OTHER_TRACK_MARKERS = ("поменя", "смени", "замени", "друг", "следующ", "не тот", "не та", "не то", "ещё один", "еще один")
TRACK_WORD_MIN = 4  # знаков в слове просьбы, по которому узнаём трек по названию
MUSIC_LINE = re.compile(r"музыка: (.+?\.mp3)")  # строка движка: «музыка: трек.mp3 с 56.0 с, склейки в долю…»
TRACK_KEY = "studio_track"


def _words(text: str) -> set:
    return {word for word in re.findall(r"[a-zа-яё0-9]+", (text or "").lower()) if len(word) >= TRACK_WORD_MIN}


def pick_track(inbox: Path, current: str = "", request: str = "") -> tuple:
    """(файл трека или "", что сказать в индикаторе). Пусто — трек выбирает движок из папки.

    Назван трек («трек bondage») — он; просят другой звук — следующий по кругу после текущего;
    иначе — тот же, что уже стоит под роликом: правка текста не должна менять музыку.
    """
    tracks = sorted(inbox.glob("*.mp3")) if inbox.is_dir() else []
    if not tracks:
        return "", ""
    low = (request or "").lower()
    named = [track for track in tracks if _words(low) & _words(track.stem.replace("_", " "))]
    if len(named) == 1:
        return str(named[0]), f"Трек по названию: {named[0].name}"
    names = [track.name for track in tracks]
    if any(marker in low for marker in OTHER_TRACK_MARKERS):
        if len(tracks) == 1:
            return str(tracks[0]), f"Трек у студии один ({names[0]}) — другого нет: пришли MP3 боту, встанет в очередь"
        following = tracks[(names.index(current) + 1) % len(tracks)] if current in names else tracks[0]
        return str(following), f"Другой трек: {following.name} (всего {len(tracks)})"
    if current in names:
        return str(tracks[names.index(current)]), f"Трек прежний: {current}"
    return "", ""


def track_of(video: Path) -> str:
    """Имя трека, который движок положил под ролик (из его же вывода); неизвестно — пусто."""
    try:
        board = json.loads(Path(video).with_name(Path(video).stem + BOARD_SUFFIX).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return ""
    return str(board.get(TRACK_KEY) or "")


def manifest(video: Path) -> dict:
    """Связь ролика с раскадровкой для журнала показанного: тема и клипы не повторятся в сюжете следом."""
    try:
        board = json.loads(Path(video).with_name(Path(video).stem + BOARD_SUFFIX).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    return feed_ledger.from_board(board, str(video))


def _tail(done) -> str:
    text = (getattr(done, "stderr", "") or "") + (getattr(done, "stdout", "") or "")
    lines = [line.strip() for line in str(text).splitlines() if line.strip()]
    return lines[-1][:200] if lines else f"код {getattr(done, 'returncode', '?')}"


THEMES = ("neon", "blueprint", "led", "paper")  # оформления движка (feedstudio.themes), по кругу


def board_of(video: Path) -> Optional[Path]:
    """Раскадровка ролика: у ролика кнопки — рядом (`<имя>.board.json`), у сюжета и дайджеста — `board.json` каталога."""
    for candidate in (Path(video).with_name(Path(video).stem + BOARD_SUFFIX), Path(video).with_name("board.json")):
        if candidate.is_file():
            return candidate
    return None


def _read_board(path: Optional[Path]) -> dict:
    try:
        board = json.loads(path.read_text(encoding="utf-8")) if path else {}
    except (OSError, ValueError):
        return {}
    return board if isinstance(board, dict) else {}


def next_theme(record: dict) -> str:
    """Следующее оформление после того, что стоит в ролике черновика; ролика или темы нет — первое."""
    reel = smedia.own_reel(record)
    current = str(_read_board(board_of(Path(reel)) if reel else None).get("theme") or "")
    return THEMES[(THEMES.index(current) + 1) % len(THEMES)] if current in THEMES else THEMES[0]


def restyle_possible(record: dict) -> bool:
    """У черновика уже есть ролик движка с раскадровкой — его можно собрать заново в другом оформлении или с другим треком."""
    if os.environ.get("STUDIO_FEED_REEL") == "0":
        return False
    engine = Path(str(load_config().get("dir") or ""))
    reel = smedia.own_reel(record)
    return bool(reel) and board_of(Path(reel)) is not None and (engine / "feedstudio" / "cli.py").is_file()


def _render(engine_run, config: dict, board_path: Path, out: Path, music: str, theme: str):
    develop = Path(os.environ.get("STUDIO_DEVELOP_WORKTREE") or REPO_ROOT.parent / "rob_box_develop")
    assets = develop / str(config.get("assets") or "")
    if not assets.is_dir():
        assets = REPO_ROOT / str(config.get("assets") or "")
    render = [
        "render", str(board_path), str(out),
        "--brand", str(config.get("brand") or ""),
        "--assets", str(assets),
        "--workers", str(config.get("workers") or 4),
        "--crf", "22",
    ]  # fmt: skip
    if theme:
        render += ["--theme", theme]
    if music:
        render += ["--music", music]
    return engine_run(render, 600)


def _engine(config: dict, run):
    engine = Path(str(config.get("dir") or ""))
    env = dict(os.environ, PYTHONPATH=os.pathsep.join([str(engine), os.environ.get("PYTHONPATH", "")]))

    def engine_run(args: list, timeout: int):
        cmd = [sys.executable, "-m", "feedstudio.cli", *args]
        return run(cmd, cwd=str(engine), env=env, capture_output=True, text=True, timeout=timeout, stdin=subprocess.DEVNULL)

    return engine_run


def _remember_track(done, board: dict, board_path: Path, progress) -> None:
    """Какой трек движок положил под ролик — чтобы «поменяй звук» взял следующий, а правка текста — тот же."""
    played = MUSIC_LINE.search(str(getattr(done, "stdout", "") or ""))
    board[TRACK_KEY] = Path(played.group(1)).name if played else ""
    board_path.write_text(json.dumps(board, ensure_ascii=False, indent=1), encoding="utf-8")
    if played:
        progress.note(f"Трек: {board[TRACK_KEY]}")


def restyle(record: dict, work: Path, progress, music: str = "", theme: str = "", run=subprocess.run) -> tuple:
    """Тот же ролик заново: та же раскадровка, другое оформление (``theme``) или другой трек. (путь или None, причина).

    Для сюжета и дайджеста — единственный путь: события у них свои, заново их не собрать. Текст сцен остаётся
    тем, что в раскадровке.
    """
    config = load_config()
    reel = smedia.own_reel(record)
    source = board_of(Path(reel)) if reel else None
    board = _read_board(source)
    if not config or not board:
        return None, "у черновика нет ролика движка с раскадровкой"
    theme = theme or str(board.get("theme") or "")
    board["theme"] = theme
    stem = f"{record.get('id') or 'post'}-reel-{theme or 'same'}"
    work.mkdir(parents=True, exist_ok=True)
    board_path, out = work / f"{stem}{BOARD_SUFFIX}", work / f"{stem}.mp4"
    board_path.write_text(json.dumps(board, ensure_ascii=False, indent=1), encoding="utf-8")
    progress.step(f"Движок feed-studio: тот же ролик, оформление {theme or 'прежнее'}" + (", с треком" if music else ", без звука"), "record_video")
    done = _render(_engine(config, run), config, board_path, out, music, theme)
    if done.returncode != 0 or not out.is_file():
        return None, f"движок не собрал ролик: {_tail(done)}"
    _remember_track(done, board, board_path, progress)
    return out, ""


def _event_id(fact: dict) -> str:
    """id события движка для PR поста: «gh:<владелец>/<репо>:pr:<N>», репозиторий — из ссылки факта."""
    number = str(fact["key"]).split(":", 1)[1]
    match = GITHUB_PR_RE.search(str(fact.get("source") or ""))
    return f"gh:{match.group(1) if match else DEFAULT_REPO}:pr:{number}"


def _channel(config: dict) -> str:
    """id канала из профиля движка: им начинается id раскадровки («robbox-post-<черновик>»)."""
    path = Path(str(config.get("dir") or "")) / str(config.get("profile") or "")
    try:
        profile = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return "studio"
    return str(profile.get("id") or "studio") if isinstance(profile, dict) else "studio"


def ensure_ref(config: dict, run=subprocess.run) -> str:
    """Каталог движка — на версии из feed-studio.json. Пусто — на ней; иначе причина словами.

    Версию выставлял только слот сюжета (studio_digest.sh), а код кнопки приезжает с синхронизацией клона сразу после
    влития. Без этого между влитием нового пина и слотом кнопка звала бы флаги новой версии у старого движка.
    """
    ref, engine = str(config.get("ref") or ""), str(config.get("dir") or "")
    if not ref or not engine:
        return ""

    def git(*args, timeout=60):
        cmd = ["git", "-C", engine, *args]
        return run(cmd, capture_output=True, text=True, timeout=timeout, stdin=subprocess.DEVNULL)

    try:
        head = git("rev-parse", "HEAD")
        if head.returncode == 0 and head.stdout.strip() == ref:
            return ""
        for args in (("fetch", "-q", "origin"), ("checkout", "-q", "--detach", ref)):
            done = git(*args, timeout=120)
            if done.returncode != 0:
                return f"движок не встал на версию {ref[:7]}: {_tail(done)}"
    except (OSError, subprocess.SubprocessError) as exc:
        return f"движок не встал на версию {ref[:7]}: {type(exc).__name__}"
    return ""


def build(
    record: dict, facts: list, work: Path, progress, music: str = "", run=subprocess.run, theme: str = ""
) -> tuple:
    """Собрать ролик по PR поста. (путь к MP4 или None, причина). ``theme`` — оформление; пусто — выбирает движок.

    Один вызов движка (feed-studio#16): `story --only <событие PR> --copy <текст поста> --id <черновик>`. До этого было
    три шага в обход CLI — сбор окна, своя строка JSONL, правка раскадровки руками, — и текст, вписанный руками,
    движок не проверял.
    """
    config = load_config()
    fact = pr_fact(record, facts)
    merged = _merged_at(fact)
    if not config or merged is None:
        return None, "нет движка feed-studio или пост не про влитый PR"
    headline, points = post_copy(record, facts)
    if not headline:
        return None, "у поста нет заголовка для ролика"
    number = str(fact["key"]).split(":", 1)[1]
    stem = f"{record.get('id') or 'post'}-reel"
    work.mkdir(parents=True, exist_ok=True)
    copy_path, board_path, out = work / f"{stem}.copy.json", work / f"{stem}{BOARD_SUFFIX}", work / f"{stem}.mp4"
    board_path.unlink(missing_ok=True)  # прежняя раскадровка не должна сойти за новую, если движок упадёт
    copy_path.write_text(json.dumps({"title": headline, "points": points}, ensure_ascii=False), encoding="utf-8")
    reason = ensure_ref(config, run)
    if reason:
        return None, reason
    engine_run = _engine(config, run)
    story = [
        "story",
        "--profile", str(config.get("profile") or ""),
        "--since", (merged - WINDOW).strftime(TIME_FORMAT),
        "--until", (merged + WINDOW).strftime(TIME_FORMAT),
        "--only", _event_id(fact),
        "--copy", str(copy_path),
        "--id", f"{_channel(config)}-post-{record.get('id')}",
        "--out", str(board_path),
    ]  # fmt: skip
    media = str(config.get("media") or "")
    if media and Path(media).is_dir():
        story += ["--media", media]
    if theme:
        story += ["--theme", theme]
    progress.step(f"Движок feed-studio: сюжет по PR #{number} с текстом поста", "typing")
    done = engine_run(story, 180)
    if done.returncode == NOTHING_TO_SHOW:
        if "нет событий" in str(done.stdout or ""):
            return None, f"движок не нашёл PR #{number} среди событий в минуту его влития"
        return None, "для канала этот PR — кухня: сюжета движок в нём не видит"
    if done.returncode != 0 or not board_path.is_file():
        return None, f"движок не собрал раскадровку: {_tail(done)}"
    board = json.loads(board_path.read_text(encoding="utf-8"))
    clips = ", ".join(board.get("clips") or []) or "без клипа"
    look = f", оформление {board.get('theme')}" if board.get("theme") else ""
    progress.note(f"Движок feed-studio: тема {', '.join(board.get('topics') or ['?'])}, клип — {clips}{look}")
    review = board.get("copy_review") or {}
    if review.get("state") == "needs_edit":
        # Текст ролика — текст поста, его уже проверил код студии; у движка свои правила канала («тул» и т. п.).
        progress.note("Движок отметил в тексте ролика: " + "; ".join(review.get("problems") or [])[:200])
    progress.step("Движок feed-studio: собираю ролик" + (" с треком" if music else " без звука"), "record_video")
    done = _render(engine_run, config, board_path, out, music, theme)
    if done.returncode != 0 or not out.is_file():
        return None, f"движок не собрал ролик: {_tail(done)}"
    _remember_track(done, board, board_path, progress)
    return out, ""


PR_ID = re.compile(r":pr:(\d+)$")


def story_leads(count: int = 2, run=subprocess.run, now: Optional[datetime] = None) -> list:
    """Главные события сильнейших непоказанных сюжетов движка за окно ленты, от сильного к слабому.

    [{"key": "pr:N", "topics": [...], "channel": "...", "title": "..."}]. Тему дневника выбирает тот же
    редактор, что и сюжет: по одному факту студия выбирала правку производительности недельной давности, когда
    в ленте были экскурсия и подъезд к людям (#6307). Следующий сюжет получаем тем же вызовом `story`, пометив
    тему предыдущего показанной. Движка нет, сеть упала, сюжетов нет — пустой список: выберет студия.
    """
    config = load_config()
    engine = Path(str(config.get("dir") or ""))
    if os.environ.get("STUDIO_FEED_REEL") == "0" or not (engine / "feedstudio" / "cli.py").is_file():
        return []
    now = now or datetime.now(timezone.utc)
    try:
        channel = json.loads((engine / str(config.get("profile") or "")).read_text(encoding="utf-8"))["id"]
    except (OSError, ValueError, KeyError):
        return []
    queue = Path(os.environ.get("STUDIO_QUEUE_DIR") or REPO_ROOT / "docs" / "channel" / "queue")
    state = Path(os.environ.get("STUDIO_STATE") or REPO_ROOT / "docker" / "studio" / "state.json")
    quiet = lambda _line: None  # noqa: E731
    # показанное по журналу движка плюс темы одобренных постов, которые ещё ждут слота, и черновиков,
    # которые ещё ждут решения Шифу
    shown = (
        feed_ledger.snapshot(queue, state, channel, out=quiet)
        + feed_ledger.approved_entries(queue, channel, now, quiet)
        + feed_ledger.open_entries(state, channel, now, quiet)
    )
    engine_run = _engine(config, run)
    leads = []
    with tempfile.TemporaryDirectory(prefix="studio_leads_") as tmp:
        work = Path(tmp)
        window = [
            "--profile", str(config.get("profile") or ""),
            "--since", (now - timedelta(days=int(config.get("days") or 7))).strftime(TIME_FORMAT),
            "--until", now.strftime(TIME_FORMAT),
            "--events", str(work / "events.jsonl"),
            "--ledger", str(work / "ledger.json"),
        ]  # fmt: skip
        for index in range(count):
            (work / "ledger.json").write_text(json.dumps({"entries": shown}, ensure_ascii=False), encoding="utf-8")
            board_path = work / f"board-{index}.json"
            try:
                done = engine_run(["story", *window, "--out", str(board_path)], 300)
            except (OSError, subprocess.TimeoutExpired):
                break
            board = _read_board(board_path) if done.returncode == 0 else {}
            scene = next((item for item in board.get("scenes") or [] if item.get("type") != "outro"), {})
            numbers = [PR_ID.search(str(finding.get("id") or "")) for finding in scene.get("findings") or []]
            numbers = [match.group(1) for match in numbers if match]
            if not board.get("topics") or not numbers:
                break
            leads.append({"key": f"pr:{numbers[0]}", "topics": list(board["topics"]), "channel": channel,
                          "title": str(scene.get("title") or "")})  # fmt: skip
            # следующий вызов даст следующий сюжет: тема этого считается вышедшей
            taken = (now - feed_ledger.PAST_MARGIN).isoformat()
            shown = shown + [{"at": taken, "status": "published", "kind": "story", "board": f"lead-{index}",
                              "channel": channel, "topics": list(board["topics"]), "clips": []}]  # fmt: skip
    return leads
