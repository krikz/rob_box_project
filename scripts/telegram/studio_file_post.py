"""Файл от Шифу без черновика — заявка на пост: студия сама собирает его с этим файлом (разбор 20.12).

20.12 Шифу прислал видео с роботом, следом в три сообщения написал, что на нём, и попросил оставить звук.
Черновика на обсуждении не было: файл лёг в ящик со словами «возьму в следующий» (оттуда его никто не брал),
а на слова Шифу ответила модель-мост — про музыку и про то, что «черновика нет». Пост появился, только когда
его собрали руками.

Теперь:
  * файл без черновика становится заявкой (``state["intake"]``). Подпись у файла есть — пост собирается сразу;
    нет — студия спрашивает, что на файле, и ждёт (``WAIT``);
  * следующие слова Шифу — описание файла: их берёт код (``studio_messages``), а не модель-мост;
  * Шифу пишет несколькими сообщениями подряд — сборка ждёт ``SETTLE`` секунд тишины и берёт все;
  * по его словам код ищет в истории develop правки о том же (заголовки влитых PR) и даёт модели их описания
    как справку. Что на файле — модель знает только со слов Шифу;
  * файл уходит в черновик как есть: у видео родной звук, музыку студия на него не кладёт;
  * сервис перезапустили, пока заявка ждала тишины или собиралась, — сборку поднимает ``resume``.
  * сборка не вышла — заявка ждёт слов Шифу ``RETRY_WAIT``, а не полчаса: 20.12 он вернулся через 48 минут
    («сделай пост»), и его слова ушли модели-мосту, которая собрать пост не может и выдумала кнопку.

Не сделано: альбом (несколько фото одним сообщением) — заявкой становится последний файл.
"""

from __future__ import annotations

import re
import subprocess
import time
from pathlib import Path
from typing import Optional

import channel_lib as lib
import channel_studio as cs
import studio_cloud
import studio_file_look as look
import studio_intent as intent
import studio_media as smedia
import studio_progress as sp

WAIT = 30 * 60.0  # с: сколько файл ждёт слов Шифу; дальше его слова — снова обычный разговор
# с: столько ждёт заявка, сборка которой не вышла. Шифу уже описал файл и ждёт пост — его следующие слова («сделай
# пост», «вот мой видосик») про этот файл, даже через час. Черновик, который трогали позже, важнее (``takes``).
RETRY_WAIT = 12 * 3600.0
RETRY_HINT = "Напиши «сделай пост» или что поправить — соберу заново"
SETTLE = 20.0  # с тишины после последних слов: Шифу пишет несколькими сообщениями (20.12 — три за 32 с)
SETTLE_MAX = 120.0  # с: дольше не ждём, даже если он всё ещё пишет
HISTORY_DAYS = 60  # насколько назад искать правки о том же
# Сколько правок брать справкой и сколько строк описания из каждой. Больше — не лучше: по двум правкам модель
# написала о режиме «на постоянку», которого в ролике нет и который на роботе не проверяли (живая проба 20.12).
RELATED_MAX = 1
REFERENCE_LINES = 3
WORD_MIN = 7  # букв: короче — слишком общее слово; чужая правка в справке хуже, чем никакой
TITLE_HITS_MAX = 6  # слово, которое есть в стольких заголовках и больше, ничего не различает
FILE_KIND = "shifu_file"
PHASE_DOWNLOAD, PHASE_WAIT, PHASE_SETTLE, PHASE_BUILD, PHASE_DONE = "download", "wait", "settle", "build", "done"
KIND_WORDS = {"video": "видео", "animation": "GIF", "photo": "фото"}
NOTE_CHARS = 500

WORD_RE = re.compile(r"[a-zа-я]+")
MERGE_RE = re.compile(r"^Merge pull request #(\d+) from ")
HEADLINE_RE = re.compile(r"^\s*<b>(.+?)</b>", re.S)
# Строки индикатора студии (studio_progress): 20.12 Шифу вставил в ответ индикатор неудачной сборки целиком. Это
# слова студии (её шаги, что она увидела на кадрах), а не его слова о файле — в описание они не идут.
INDICATOR_LINE_RE = re.compile(r"^\s*(?:[✓✗⏳]|Не вышло\b|Готово:|Пост с твоим файлом:)")
# Прямая просьба собрать пост: «сделай черновик уже», «собери пост». 20.12 Шифу писал её вместе с вопросом
# («А слов тебе моих не хватает? … сделай черновик уже») — вопрос не делает её разговором.
BUILD_RE = re.compile(r"(?i)\b(?:сделай|собери|делай|давай|напиши)\b[^.?!\n]{0,40}?\b(?:пост|черновик)\w{0,3}\b")
# Справка — о том, что это за функция. Строки о проверках (где проверено, где нет) к присланной съёмке не относятся:
# 20.12 «живой прогон на роботе не делал» из справки стало в посте «живую проверку на настоящем роботе пока не
# делали» — под видео с настоящим роботом. Строки с именами из кода тоже мимо: читателю они ничего не говорят.
REFERENCE_SKIP_RE = re.compile(r"(?i)провер|прогон|испыт|тестир|\bстенд|\bhil\b|симулятор|эмулятор|заглушк")
STOP_WORDS = frozenset(
    "который которая которое которые сделать сделали сделай говорит говорят показать покажи показывает "
    "работает работать оставить оставь поставь сегодня вчера теперь просто пожалуйста настоящий настоящем "
    "настоящего роботом роботу роббокс канала каналу сначала потом сейчас только можешь нужно хорошо".split()
)

BRIEF = (
    "Пост выходит с файлом, который прислал товарищ Шифу ({what}). Пиши о том, что на файле: это известно "
    "только с его слов (первый факт) — перескажи их своими словами, самого Шифу не упоминай и его слова не "
    "цитируй. То, что он сказал о самом файле (например, что в ролике говорит робот), скажи читателю одной "
    "фразой, без подробностей, которых в его словах нет. Его просьбы к студии («звук не трогай», «без музыки») "
    "в текст не переноси. Остальные факты — справка о том, что это за функция: бери из них только то, что "
    "объясняет показанное, и не приукрашивай: действия робота называй теми же словами, что в справке. Где "
    "снято (настоящий робот, симулятор) и что уже работает, утверждай, только если это сказал Шифу. О проверках "
    "(где проверено, где нет) не пиши вовсе: файл сам показывает, что есть. Имён из кода не пиши. Слова Шифу "
    "пиши так же, как он: не искажай их. Распознанная речь из ролика — подсказка, а не его слова: бери из неё "
    "только то, что с ним не спорит, и не цитируй — перескажи смысл."
)


# --------------------------------------------------------------------------- заявка в состоянии (под замком)


def expect(state: dict, media: dict, message_id, caption: str, now: Optional[float] = None) -> dict:
    """Файл для нового поста только что пришёл и ещё качается: заявка открыта уже сейчас.

    Шифу может дописать, что на файле, раньше, чем файл скачается, — эти слова тоже описание, а не разговор.
    Прежнюю заявку новая заменяет.
    """
    now = time.time() if now is None else now
    notes = [caption.strip()[:NOTE_CHARS]] if (caption or "").strip() else []
    state["intake"] = {
        "path": "",
        "name": "",
        "kind": media.get("kind") or "",
        "message_id": message_id,
        "at": now,
        "notes": notes,
        "notes_at": now,
        "phase": PHASE_DOWNLOAD,
        "post_id": "",
    }
    return state["intake"]


def open_intake(state: dict, path: Path, media: dict, message_id, caption: str, now: Optional[float] = None) -> dict:
    """Файл скачан: заявка получает его путь и ждёт слов Шифу — или тишины, если слова уже есть."""
    intake = state.get("intake") or {}
    if intake.get("message_id") != message_id or intake.get("phase") != PHASE_DOWNLOAD:
        intake = expect(state, media, message_id, caption, now)  # файл пришёл кнопкой «Новый пост с этим файлом»
    intake.update(path=str(path), name=Path(path).name, phase=PHASE_SETTLE if intake["notes"] else PHASE_WAIT)
    return intake


def drop(state: dict, message_id) -> None:
    """Файл не скачался или не годится в пост: заявки нет, слова Шифу дальше идут обычным путём."""
    if (state.get("intake") or {}).get("message_id") == message_id:
        state["intake"]["phase"] = PHASE_DONE


# Сколько ответчик и «черновика нет» помнят непринятый файл: столько же, сколько ответчик помнит присланный.
REJECTED_FRESH = 6 * 3600


def reject(state: dict, message_id, path: Path, now: Optional[float] = None) -> None:
    """Файл не годится в пост (не фото, не GIF, не видео): заявки нет, но что именно не подошло — помнится.

    21.12 Шифу переслал два PLY-скана мастерской: студия ответила «пост с ним не соберу», а ответчик следом написал
    «Материалы приняли… Нажми animate» — о непринятом файле он не знал, кнопки не было.
    """
    drop(state, message_id)
    at = time.time() if now is None else now
    state["rejected_file"] = {"name": Path(path).name, "message_id": message_id, "at": at}


def rejected(state: dict, now: Optional[float] = None) -> dict:
    """Последний непринятый файл, если он свежий и после него не пришёл другой файл; иначе пусто."""
    item = (state or {}).get("rejected_file") or {}
    now = time.time() if now is None else now
    at = float(item.get("at") or 0)
    newer_file = float(((state or {}).get("intake") or {}).get("at") or 0) > at
    if not item.get("name") or now - at > REJECTED_FRESH or newer_file:
        return {}
    return item


def waiting(state: dict, now: Optional[float] = None) -> dict:
    """Заявка, которая ждёт слов Шифу (или тишины после них). Пусто — такой нет или она протухла.

    Сборка по заявке уже не вышла (``failed``) — ждёт ``RETRY_WAIT``: Шифу описал файл и ждёт пост.
    """
    intake = state.get("intake") or {}
    if intake.get("phase") not in (PHASE_DOWNLOAD, PHASE_WAIT, PHASE_SETTLE):
        return {}
    now = time.time() if now is None else now
    window = RETRY_WAIT if intake.get("failed") else WAIT
    if now - max(float(intake.get("at") or 0), float(intake.get("notes_at") or 0)) > window:
        return {}
    return intake


def takes(state: dict, note: str, reply_to: Optional[int] = None, now: Optional[float] = None) -> bool:
    """Эти слова Шифу — про присланный файл?

    Да, если файл ждёт слов, а слова — не вопрос. Вопрос с прямой просьбой собрать пост («слов не хватает? сделай
    черновик уже») — тоже про файл. Ответ на чужое сообщение — не про файл. Черновик, который трогали уже после
    файла, важнее: слова без reply уходят к нему обычным путём.
    """
    intake = waiting(state, now)
    if not intake or not (note or "").strip() or ("?" in note and not BUILD_RE.search(note)):
        return False
    if reply_to is not None:
        return reply_to in (intake.get("message_id"), intake.get("ask_message_id"))
    touched = max((intent.activity(record) for _post_id, record in intent.drafts(state)), default=0.0)
    return float(intake.get("at") or 0) >= touched


CANCEL_WORDS = ("отмена", "отмени", "не надо", "не нужно", "не делай", "не собирай", "забей", "передумал")
CANCEL_ANSWER = "Понял: пост с этим файлом не собираю. Файл сохранён — пришли его снова, когда понадобится."
# «Не надо музыку», «звук не нужен» — просьба о самом файле, а не отказ от поста (20.12 Шифу просил оставить звук).
ABOUT_FILE_RE = re.compile(r"(?i)музык|звук|трек|голос|подпис|текст|обрез|кадр")


def cancels(note: str) -> bool:
    """«Не надо», «отмена» в ответ на вопрос о файле — не описание, а отказ от поста.

    Только короткая реплика (до трёх слов) и не о самом файле: «не надо музыку» — просьба, её место в описании.
    """
    low = " ".join((note or "").lower().split())
    if len(low.split()) > 3 or ABOUT_FILE_RE.search(low):
        return False
    return any(word in low for word in CANCEL_WORDS)


def close(state: dict) -> None:
    """Шифу отказался от поста: заявка закрыта, его слова дальше идут обычным путём."""
    if state.get("intake"):
        state["intake"]["phase"] = PHASE_DONE


def telling(notes: list) -> bool:
    """В словах Шифу есть о чём писать: хотя бы одно слово от пяти букв («ок», «вот», «да» — не описание)."""
    return any(len(word) >= 5 for word in WORD_RE.findall(" ".join(notes).lower().replace("ё", "е")))


QUESTION_WAIT = 10 * 60.0  # с: сколько вопрос «в черновик или новый пост» собирает слова Шифу о файле
QUESTION_ANSWER = "Записал к файлу. Теперь выбери кнопкой выше, куда он: в черновик или в новый пост."


def answers_question(state: dict, note: str, reply_to: Optional[int] = None, now: Optional[float] = None) -> bool:
    """Шифу пишет о файле, пока студия ждёт от него кнопку «в черновик или новый пост»."""
    pending = state.get("pending_request") or {}
    if pending.get("action") != cs.ACTION_FILE or reply_to is not None or "?" in (note or ""):
        return False
    now = time.time() if now is None else now
    return bool((note or "").strip()) and now - float(pending.get("at") or 0) <= QUESTION_WAIT


def add_note(state: dict, note: str, now: Optional[float] = None) -> dict:
    """Слова Шифу о файле — в заявку; строки индикатора студии, вставленные в его ответ, — не его слова.

    Сборку слова начинают в любом случае: «сделай пост» после неудачной сборки — просьба собрать заново.
    """
    intake = state["intake"]
    words = own_words(note)
    notes = intake.setdefault("notes", [])
    if words:
        notes.append(words[:NOTE_CHARS])
    intake["notes_at"] = time.time() if now is None else now
    if intake.get("phase") != PHASE_DOWNLOAD:  # файл ещё качается — сборку начнёт accept, когда он ляжет на диск
        intake["phase"] = PHASE_SETTLE
    return intake


def own_words(note: str) -> str:
    """Слова Шифу без строк индикатора студии («✓ …», «Не вышло …», «Пост с твоим файлом: …»)."""
    kept = [line for line in (note or "").splitlines() if not INDICATOR_LINE_RE.match(line)]
    return "\n".join(kept).strip()


# --------------------------------------------------------------------------- справка: правки проекта о том же


def stems(notes: list) -> list:
    """Основы слов Шифу, по которым ищем правки: длинные слова без самых общих, до восьми."""
    found = []
    for word in WORD_RE.findall(" ".join(notes).lower().replace("ё", "е")):
        if len(word) < WORD_MIN or word in STOP_WORDS:
            continue
        stem = word[: max(6, len(word) - 2)]  # «гипножаба» → «гипножа»: совпадёт с «Гипножабу»
        if stem not in found:
            found.append(stem)
    return found[:8]


def merged_titles(repo_root: Path = cs.REPO, days: int = HISTORY_DAYS) -> list:
    """[(номер PR, заголовок)] правок, влитых в develop за ``days`` дней, — из истории клона, без сети.

    Только первая линия истории: это сами вливания. У merge-коммита заголовок PR — первая строка тела,
    у squash — тема коммита с номером в скобках.
    """
    import studio_facts

    cmd = ["git", "-C", str(repo_root), "log", "--first-parent", "origin/develop", f"--since={days}.days"]
    cmd.append("--pretty=format:%s%x1f%b%x1e")
    try:
        done = subprocess.run(cmd, capture_output=True, encoding="utf-8", errors="replace", timeout=60, check=True)
    except (OSError, subprocess.SubprocessError):
        return []
    rows = []
    for chunk in done.stdout.split("\x1e"):
        subject, _, body = chunk.strip("\n").partition("\x1f")
        merge = MERGE_RE.match(subject)
        if merge:
            number = merge.group(1)
            title = next((line.strip() for line in body.splitlines() if line.strip()), "")
        else:
            number, title = studio_facts.pr_of(subject), subject.strip()
        if number and title:
            rows.append((number, title))
    return rows


def related_prs(notes: list, titles: list) -> list:
    """Номера правок, чьи заголовки говорят о том же, что слова Шифу; при равенстве — ранняя: с неё началось."""
    import studio_facts

    low = [(n, t.lower().replace("ё", "е")) for n, t in titles if not studio_facts.is_boring(t)]
    score: dict = {}
    for stem in stems(notes):
        hits = {number for number, title in low if stem in title}
        if not hits or len(hits) >= TITLE_HITS_MAX:
            continue
        for number in hits:
            score[number] = score.get(number, 0) + 1
    best = sorted(score, key=lambda number: (-score[number], int(number)))[:RELATED_MAX]
    return sorted(best, key=int)


def related_facts(numbers: list, fetch=None) -> list:
    """Факты найденных правок — как их собирает студия (заголовок, описание, где проверено)."""
    if fetch is None:
        import studio_facts

        def fetch(key):
            return studio_facts.refetch_fact_by_key(studio_facts.DEFAULT_REPO, key)

    facts = [fetch(f"pr:{number}") for number in numbers]
    return [fact for fact in facts if fact and fact.get("claim")]


def as_reference(fact: dict) -> dict:
    """Правка как справка к присланному файлу: заголовок без кухни и имён из кода, описание без строк о проверках.

    Сам факт (``fact_dicts`` черновика) остаётся целым: вернётся в ожидание — оговорка о проверке при нём.
    """
    import studio_text

    def readable(line: str) -> bool:
        return not REFERENCE_SKIP_RE.search(line) and not studio_text.CODE_NAME_RE.search(line)

    evidence = [line for line in fact.get("evidence") or [] if readable(line)]
    claim = studio_text.CODE_NAME_RE.sub("", smedia.reader_title(fact.get("claim") or "", limit=200))
    claim = re.sub(r"\s+([,.;:])", r"\1", " ".join(claim.split()))
    return {**fact, "claim": f"Правка проекта: {claim}", "evidence": evidence[:REFERENCE_LINES]}


# --------------------------------------------------------------------------- текст


def file_info(path: Path) -> dict:
    """Что код знает о файле сам: длительность ролика и есть ли в нём звук. Не видео или нет ffprobe — пусто."""
    if Path(path).suffix.lower() not in lib.VIDEO_EXT:
        return {}
    info = {"seconds": lib.video_meta(Path(path)).get("duration"), "sound": None}
    cmd = ["ffprobe", "-v", "error", "-select_streams", "a", "-show_entries", "stream=codec_type", "-of", "csv=p=0"]
    try:
        probe = subprocess.run(cmd + [str(path)], capture_output=True, text=True, timeout=20)
    except (OSError, subprocess.SubprocessError):
        return info
    if probe.returncode == 0:
        info["sound"] = "audio" in probe.stdout
    return info


def kind_word(intake: dict) -> str:
    return KIND_WORDS.get(str(intake.get("kind") or ""), "файл")


def file_fact(intake: dict, info: dict) -> dict:
    """Слова Шифу о файле — факт, который живёт только с этим черновиком: событием проекта он не становится."""
    words = " ".join(note.rstrip(". ") + "." for note in intake.get("notes") or [])
    lines = [f"Что на файле, со слов товарища Шифу: {words}"]
    if info.get("seconds"):
        # «Музыка не наложена» — для Шифу (итог в индикаторе), не для читателя: модель вставляла её в каждый текст.
        sound = {True: ", со звуком самой съёмки", False: ", без звука"}
        lines.append(f"Ролик — {info['seconds']} с{sound.get(info.get('sound'), '')}.")
    lines += look.evidence(info.get("look") or {})  # что слышно в ролике — подсказка, с пометкой
    if intake.get("scan") is not None:
        lines += studio_cloud.evidence(intake["scan"])  # ролик нарисован по скану, не снят
    return {
        "kind": FILE_KIND,
        "key": f"file:{intake.get('name')}",
        "claim": f"Товарищ Шифу прислал {kind_word(intake)} для поста в канал",
        "source": f"личка студии, файл {intake.get('name')}",
        "evidence": lines,
        "visible": False,
    }


def headline(body: str) -> str:
    """Тезис поста — его первая жирная строка: заголовок черновика для читателя."""
    match = HEADLINE_RE.match(body or "")
    text = re.sub(r"<[^>]+>", "", match.group(1)) if match else ""
    return " ".join(text.split()).rstrip(".")[:90]


def compose(intake: dict, background: list, rules: list, info: dict) -> dict:
    """Заготовка поста по словам Шифу и справке; ``{"error": …}`` — текст не вышел."""
    import studio_draft

    own = file_fact(intake, info)
    what = kind_word(intake) + (f", {info['seconds']} с" if info.get("seconds") else "")
    idea = {
        "title": f"Пост к файлу от товарища Шифу ({kind_word(intake)})",
        "show": own["evidence"][0],
        "deadline": "",
        "media_ref": "",
        "media_choice": f"inbox:{intake.get('name')}",
        "fact_keys": [fact["key"] for fact in background if fact.get("key")],
        "shifu_rules": rules,
        "brief": BRIEF.format(what=what),
        # слова Шифу о файле: по ним код проверяет текст сверх обычного (studio_text.file_post_problems)
        "file_notes": list(intake.get("notes") or []),
    }
    reference = [as_reference(fact) for fact in background]
    produced, attempts = studio_draft.write_text(idea, [own] + reference)
    if produced.get("error"):
        return {"error": produced["error"], "attempts": attempts}
    if not produced.get("ok"):
        return {"error": "не прошёл проверку", "problems": produced.get("problems") or [], "attempts": attempts}
    body = produced.get("body_html") or ""
    fallback = smedia.reader_title(background[0]["claim"]) if background else (intake.get("notes") or ["Пост"])[0]
    return {
        "title": headline(body) or fallback[:90],
        "body_html": body,
        "tags": produced.get("tags") or [],
        "media_ref": "",
        "fact_keys": idea["fact_keys"],
        "fact_dicts": background,
        "own_facts": [own] + reference,
        "brief": idea["brief"],
        "file_notes": idea["file_notes"],
        "show": idea["show"],
        "source": own["source"],
        "why": produced.get("why") or "",
        "checks": produced.get("checks") or {},
        "attempts": attempts,
    }


# --------------------------------------------------------------------------- работа


def accept(bot, state_path: Path, path: Path, media: dict, caption: str, message_id, progress, started, out) -> bool:
    """Файл скачан, черновика для него нет: открыть заявку; подпись есть — собрать пост, нет — спросить."""
    import studio_jobs as jobs

    scan = None
    if studio_cloud.is_cloud(path):
        # 21.12: облако точек (скан) — не отказ: пролёт рисует движок, дальше обычный пост по файлу
        progress.step(f"Рисую пролёт по облаку точек {path.name} (до {studio_cloud.TIMEOUT // 60} мин)", "upload_video")
        flight, scan, reason = studio_cloud.render(path)
        if flight is None:
            progress.fail(reason)
            jobs.report(state_path, "", "file", progress, started, out, False)
            return True
        scan = scan or {}
        points = scan.get("points")
        seconds = scan.get("seconds", studio_cloud.SECONDS)
        progress.note(f"Пролёт готов: {seconds} с" + (f", {points} точек" if points else ""))
        path, media = Path(flight), dict(media, kind="video")
    if smedia.kind_of(path) is None:
        import studio_agent  # здесь: studio_agent тянет channel_studio

        with cs.st.state_transaction(state_path) as state:
            reject(state, message_id, path)
        if studio_agent.enabled():
            # #6765: файл не фото и не видео (21.12 — PLY-скан мастерской) — не отказ, а задача агенту
            progress.finish(f"Получил файл {path.name} — передал агенту студии вместе с твоими словами")
            studio_agent.take(bot, state_path, None, file={"path": str(path), "caption": caption}, out=out)
            jobs.report(state_path, "", "file", progress, started, out, True)
            return True
        progress.finish(f"Получил файл {path.name}, сохранил. Пост с ним не соберу: только фото, GIF, видео")
        jobs.report(state_path, "", "file", progress, started, out, True)
        return True
    with cs.st.state_transaction(state_path) as state:
        opened = open_intake(state, path, media, message_id, caption)
        if scan is not None:
            opened.update(scan=scan, kind="video")  # заявка открылась на документ, а пост — с роликом
        intake = dict(opened)
    if intake["notes"]:
        return build(bot, state_path, message_id, out, progress=progress, started=started)
    sound = ", звук оставлю родной" if path.suffix.lower() in lib.VIDEO_EXT else ""
    progress.finish(
        f"Получил {kind_word(intake)} {path.name}. Напиши, что на нём, — соберу с ним пост. "
        f"Файл пойдёт как есть{sound}"
    )
    with cs.st.state_transaction(state_path) as state:
        if (state.get("intake") or {}).get("message_id") == message_id:
            state["intake"]["ask_message_id"] = progress.message_id
    jobs.report(state_path, "", "file", progress, started, out, True)
    return True


def build(
    bot, state_path: Path, message_id, out=print, progress=None, started=None, sleep=time.sleep, clock=time.time
) -> bool:
    """Собрать пост по заявке ``message_id`` и прислать черновик. Любой исход — с причиной в индикаторе."""
    import studio_jobs as jobs

    started = time.monotonic() if started is None else started
    with cs.st.state_transaction(state_path) as state:
        intake = state.get("intake") or {}
        if intake.get("message_id") != message_id or intake.get("building") or intake.get("phase") == PHASE_DONE:
            # Заявку заменил другой файл, её уже собирает другая работа или пост по ней готов: второго не будет.
            out(f"заявка по файлу {message_id}: сборка не нужна ({intake.get('phase') or 'заявки нет'})")
            return False
        intake["building"] = True
        name = intake.get("name") or "файл"
    progress = progress or sp.Progress(bot, cs.SHIFU_CHAT_ID, f"Пост с твоим файлом: {name}", reply_to=message_id)
    post_id = ""
    try:
        post_id = _build(bot, state_path, message_id, progress, sleep, clock, out)
    except Exception as exc:  # noqa: BLE001 — упавшая сборка тоже обязана оставить причину
        progress.fail(f"{type(exc).__name__}: {exc}")
    if not post_id and progress.failure is None:
        progress.fail("работа закончилась без результата")
    _release(state_path, message_id, post_id, (progress.failure or {}).get("reason") or "")
    jobs.report(state_path, post_id, "file", progress, started, out, bool(post_id))
    return bool(post_id)


def _build(bot, state_path: Path, message_id, progress, sleep, clock, out) -> str:
    import studio_draft
    import studio_inbox
    import studio_jobs as jobs
    import studio_rules
    import studio_text

    progress.step("Жду, не допишешь ли ещё, — соберу всё вместе")
    intake = _settle(state_path, message_id, sleep, clock)
    if not intake:
        progress.fail("пока ждал, пришёл следующий файл — заявка теперь о нём")
        return ""
    notes = intake.get("notes") or []
    path = Path(intake.get("path") or "")
    if not telling(notes):
        said = f"по словам «{' '.join(notes)[:80]}» пост не написать" if notes else "слов о файле нет"
        progress.fail(f"{said} — напиши, что на нём")
        return ""
    if not intake.get("path") or not path.is_file():
        progress.fail(f"файла {path.name or 'от тебя'} нет на диске — пришли его ещё раз")
        return ""
    progress.note(f"Твои слова о файле: «{' '.join(notes)[:160]}»")
    progress.step("Ищу в проекте правки про это")
    background = related_facts(related_prs(notes, merged_titles()))
    if background:
        names = "; ".join(f"«{smedia.reader_title(fact['claim'])}»" for fact in background)
        progress.note(f"Нашёл в проекте про это: {names} — возьму справкой")
    else:
        progress.note("В правках проекта про это не нашёл — пишу только с твоих слов")
    info = file_info(path)
    # пролёт по скану нарисовал код: смотреть его кадры моделью незачем — что на нём, знает код
    seen = {} if intake.get("scan") is not None else _look(state_path, message_id, path, progress)
    info["look"] = seen
    progress.step(f"Пишу текст ({studio_text.DEFAULT_MODEL})")
    post = compose(intake, background, studio_rules.active(cs.st.load_state(state_path)), info)
    if post.get("error"):
        problems = "; ".join((post.get("problems") or [])[:3])
        progress.fail(
            f"{post['error']}{': ' + problems if problems else ''} (попыток: {post.get('attempts', 1)}). {RETRY_HINT}"
        )
        return ""
    progress.step("Проверяю цифры и имена по фактам")
    progress.note(jobs.check_line(post.get("checks") or {}))
    progress.set_why(post.get("why") or "")
    post["id"] = studio_draft.post_id_for(post)
    existing = (cs.st.load_state(state_path).get("posts") or {}).get(post["id"]) or {}
    if existing.get("queue_file") or existing.get("status") in ("approved", "rejected"):
        progress.fail(f"черновик {post['id']} уже {existing.get('status')} — второй не шлю")
        return ""
    if intake.get("scan") is not None:
        post["body_html"] = studio_cloud.with_note(post["body_html"])
    post.update(status="proposed", note="твой файл", media_path=str(path), media_choice=f"inbox:{path.name}")
    post["shifu_file"] = str(path)
    if seen:
        post["file_look"] = look.kept(seen)  # «что там на видео?» — ответчик знает и когда заявку сменит другая
    cs.register_post(state_path, post)
    progress.step("Отправляю черновик", "upload_video" if path.suffix.lower() in lib.VIDEO_EXT else "upload_photo")
    if not cs.send_post(bot, post, cs.SHIFU_CHAT_ID, out=out):
        progress.fail("Telegram не принял черновик")
        return ""
    cs.register_post(state_path, post)
    jobs.save_fields(state_path, post["id"], {"privacy_check": look.privacy_note(seen) or studio_inbox.PRIVACY_NOTE})
    sound = " Звук в ролике родной, музыка не наложена." if info.get("sound") else ""
    progress.finish(
        f"Готово: черновик {post['id']} с твоим файлом ниже, кнопки под ним.{sound} " + look.people_line(seen)
    )
    return post["id"]


def _look(state_path: Path, message_id, path: Path, progress) -> dict:
    """Кадры и речь файла (studio_file_look): Шифу видит итог в индикаторе, ответчик — в заявке."""
    import studio_jobs as jobs

    seen = look.watch(path, progress, jobs.run_dir() / "media" / "look")
    if seen:
        with cs.st.state_transaction(state_path) as state:
            if (state.get("intake") or {}).get("message_id") == message_id:
                state["intake"]["look"] = look.kept(seen)
    return seen


def _settle(state_path: Path, message_id, sleep, clock) -> dict:
    """Дождаться тишины после слов Шифу и перевести заявку в сборку. Пусто — заявку заменил другой файл."""
    began = clock()
    while True:
        intake = cs.st.load_state(state_path).get("intake") or {}
        if intake.get("message_id") != message_id:
            return {}
        quiet = clock() - float(intake.get("notes_at") or 0)
        if quiet >= SETTLE or clock() - began >= SETTLE_MAX:
            break
        sleep(max(0.5, min(2.0, SETTLE - quiet)))
    with cs.st.state_transaction(state_path) as state:
        intake = state.get("intake") or {}
        if intake.get("message_id") != message_id:
            return {}
        intake["phase"] = PHASE_BUILD
        return dict(intake)


def _release(state_path: Path, message_id, post_id: str, failure: str = "") -> None:
    """Сборка кончилась. Пост есть — заявка закрыта; нет — она снова ждёт слов Шифу (``RETRY_WAIT``) с причиной:
    он может дописать или попросить собрать заново, а ответчик — сказать, почему поста нет."""
    with cs.st.state_transaction(state_path) as state:
        intake = state.get("intake") or {}
        if intake.get("message_id") != message_id:
            return  # пока собирали, пришёл другой файл: заявка уже его
        intake.pop("building", None)
        if post_id:
            intake.update(phase=PHASE_DONE, post_id=post_id)
            intake.pop("failed", None)
        else:
            intake.update(phase=PHASE_WAIT, at=time.time(), failed=(failure or "сборка не вышла")[:300])


def job_key(message_id) -> str:
    """Ключ работы по заявке: один на скачивание файла и на сборку — вторая сборка той же заявки не начнётся."""
    return f"file:{message_id}"


def resume(bot, state_path: Path, runner, out=print) -> bool:
    """После перезапуска сервиса: заявка со словами Шифу, сборка которой оборвалась, собирается заново."""
    with cs.st.state_transaction(state_path) as state:
        intake = state.get("intake") or {}
        if intake.get("phase") not in (PHASE_SETTLE, PHASE_BUILD) or not intake.get("notes"):
            return False
        if time.time() - float(intake.get("notes_at") or 0) > WAIT:
            return False
        intake.pop("building", None)  # отметка осталась от процесса, которого уже нет
        intake["phase"] = PHASE_SETTLE
        message_id, name = intake.get("message_id"), intake.get("name")
    if not runner.claim(job_key(message_id)):
        return False
    out(f"[studio-watch] заявка по файлу {name} не была собрана — собираю")
    runner.submit(job_key(message_id), build, bot, state_path, message_id, out)
    return True
