"""Медиа черновика студии: что показать к посту и как это отправить в Telegram.

Решение Шифу (06.11): черновик приходит сразу с графикой. Источников два, оба —
из репо или из фактов сессии, ничего не выдумывается:

  1. готовое медиа: факты вида ``media`` (новые файлы в develop) и ``media_ref`` поста;
  2. инфографика ``scripts/telegram/infographic.py``: карточка цифр темы, таймлайн PR той же темы
     (обязательно со своим PR поста) и карточка самого поста — заголовок и главная мысль из его текста.
     У каждой строки источник, он печатается в подвале картинки.
     Фон — уже лежащая в репо подложка ``channel_bg`` (docs/channel/media/bg/*.jpg) по теме
     поста: API image-01 студия не зовёт, генерация фона — только через робота (channel_bg).

Картинка обязана быть про пост. 20.12 пост «Робот засыпает, когда кадр пустой» ушёл с таймлайном пяти
чужих PR того же дня: свой PR (#4802, «… (#3780 C)») в таймлайн не попал из-за номера карточки с буквой,
и таймлайн собрался из «остальных». Теперь таймлайн — только из PR поста и PR той же темы, а когда
рисовать нечего — карточка поста, а не чужая картинка.

Кнопка «Медиа» перебирает варианты по кругу (``next_option``).
"""

from __future__ import annotations

import html
import re
from pathlib import Path
from typing import Optional

import channel_lib as lib

REPO = Path(__file__).resolve().parents[2]

# Метод Bot API и тип InputMedia по расширению файла (Bot API 10.3: sendPhoto,
# sendAnimation, sendVideo; InputMediaPhoto/Animation/Video для editMessageMedia).
KINDS = {}
for _ext in lib.PHOTO_EXT:
    KINDS[_ext] = ("sendPhoto", "photo", "upload_photo")
for _ext in lib.ANIMATION_EXT:
    KINDS[_ext] = ("sendAnimation", "animation", "upload_video")
for _ext in lib.VIDEO_EXT:
    KINDS[_ext] = ("sendVideo", "video", "upload_video")

# Подложка по теме поста: только готовые файлы из docs/channel/media/bg (кэш channel_bg).
BG_BY_TAG = {
    "#навигация": "bg-doorway",
    "#симуляция": "bg-doorway",
    "#светодиоды": "bg-led",
    "#тесты": "bg-night",
    "#честность": "bg-night",
    "#железо": "bg-nodes",
    "#raspberrypi": "bg-nodes",
    "#ros2": "bg-nodes",
}
BG_DEFAULT = "bg-code"

TIMELINE_MAX = 5  # шаблон timeline: 2–6 событий; на 1280×720 до подвала влезает 5
TEXT_MAX = 60  # знаков в строке события: дальше текст уходит за край панели
PR_CLAIM_RE = re.compile(r"^PR #(\d+) влит в develop:\s*(.+)$")
CONVENTIONAL_RE = re.compile(r"^[a-z]+(?:\([^)]*\))?!?:\s*")
SCOPE_RE = re.compile(r"^[a-z]+\(([^)]+)\)!?:")  # «feat(face): …» → face
CYRILLIC_RE = re.compile(r"[А-Яа-яЁё]")  # канал русский: английский заголовок PR — кухня, а не строка для читателя


def kind_of(path: Path) -> Optional[tuple]:
    """(метод отправки, тип InputMedia, sendChatAction) или None, если тип не поддержан."""
    return KINDS.get(Path(path).suffix.lower())


def resolve(ref: str, repo_root: Path = REPO) -> Optional[Path]:
    """Файл по ссылке поста: абсолютный путь, клон или worktree develop. None — файла нет."""
    if not ref:
        return None
    path = Path(ref)
    if path.is_absolute():
        return path if path.is_file() else None
    found = lib.resolve_media(repo_root, ref)
    return found if found.is_file() else None


# Ссылка на карточку в заголовке PR: «(#4495)», «(#3780 C)», «(#4495, шаг 2)» — читателю номер не нужен.
ISSUE_REF_RE = re.compile(r"\s*\(#\d+[^()]*\)")
ISSUE_NUMBER_RE = re.compile(r"\(#(\d+)[^()]*\)")


def _short(text: str) -> str:
    text = ISSUE_REF_RE.sub("", " ".join(text.split())).strip()
    if len(text) <= TEXT_MAX:
        return text
    cut = text[: TEXT_MAX - 1]
    if " " in cut:
        cut = cut.rsplit(" ", 1)[0]
    return cut.rstrip(" ,.;:—-") + "…"


def _scope(fact: dict) -> str:
    match = PR_CLAIM_RE.match((fact.get("claim") or "").strip())
    scope = SCOPE_RE.match(match.group(2)) if match else None
    return scope.group(1).strip().lower() if scope else ""


def _focus_groups(facts: list, focus_keys: list) -> tuple:
    """(факты поста, PR той же темы, остальные). Тема — та же карточка (#NNNN) или та же область коммита (face)."""
    own = [f for f in facts if f.get("key") in set(focus_keys or [])]
    refs = {m for f in own for m in ISSUE_NUMBER_RE.findall(f.get("claim") or "")}
    scopes = {_scope(f) for f in own} - {""}

    def related(fact: dict) -> bool:
        return bool(refs & set(ISSUE_NUMBER_RE.findall(fact.get("claim") or ""))) or (_scope(fact) in scopes)

    near = [f for f in facts if f not in own and related(f)]
    return own, near, [f for f in facts if f not in own and f not in near]


def _focus_order(facts: list, focus_keys: list) -> list:
    """Сначала факты поста, потом PR той же темы, потом остальные."""
    own, near, rest = _focus_groups(facts, focus_keys)
    return own + near + rest


def reader_title(claim: str, limit: int = 90) -> str:
    """Заголовок для читателя из факта: без «PR #N влит в develop:» и типа коммита.

    «PR #4507 влит в develop: fix(rtabmap): один источник параметров — …» →
    «Один источник параметров — …». Такой заголовок может попасть на ролик, а
    внутренняя кухня проекта в канал не идёт (Шифу, 07.11).
    """
    text = (claim or "").strip()
    match = PR_CLAIM_RE.match(text)
    if match:
        text = CONVENTIONAL_RE.sub("", match.group(2)).strip()
    text = ISSUE_REF_RE.sub("", text).strip()  # «(#3780 C)» — номер карточки читателю не нужен (20.12)
    text = CODE_LEAD_RE.sub("", text)  # «find_person v2 — подъехать к человеку…» → «подъехать к человеку…»
    text = text[:limit].rstrip(" .,:;")
    return text[:1].upper() + text[1:]


# Имя из кода в начале заголовка PR: «find_person v2 — …», «face_node: …». Читателю нужно то, что после него.
CODE_LEAD_RE = re.compile(r"^[A-Za-z][A-Za-z0-9]*(?:_[A-Za-z0-9]+)+(?:\s+v\d+)?\s*(?:—|–|-|:)\s+(?=\S)")


# Подвал картинки виден в канале: номеров PR там нет (решение Шифу 07.11). Номер PR остаётся в поле
# ``pr`` события — для сверки и журнала, infographic.py его не рисует.
TIMELINE_SOURCE = "журнал изменений РОББОКС"
TIMELINE_TITLE = "Что изменилось у РОББОКСа"
TIMELINE_SUBTITLE = "по датам: что поменялось в роботе"

# Подпись прогона робота. Она же уходит в подвал картинки («Источник: …»),
# поэтому обязана быть публичным текстом (channel_lib.POST_FORBIDDEN).
ROBOT_RUN_SOURCE = "журнал прогонов РОББОКС"

# Названия вариантов инфографики — для строки прогресса в индикаторе.
# Раньше там было всегда «таймлайн влитых PR», даже когда рисовалась карточка цифр.
INFOGRAPHIC_LABELS = {
    "infographic:numbers": "цифры темы",
    "infographic:timeline": "таймлайн влитых PR",
    "infographic:card": "карточка поста",
}


# Ролик движка feed-studio, уже собранный для этого черновика: у сюжета и дайджеста — сам пост, у дневника —
# ролик по кнопке «Анимация». Кнопка «Медиа» ходит по кругу и возвращается к нему: без этого после первого
# нажатия ролик сюжета заменялся карточкой насовсем.
OWN_REEL = "reel:own"


# Файл, который Шифу прислал для этого черновика. Он тоже в круге кнопки «Медиа»: после карточки или ролика
# к нему можно вернуться, не присылая заново. Вариант — «inbox:<имя файла>», путь — в записи (``shifu_file``).
SHIFU_FILE = "inbox:"


def variant_label(choice: str) -> str:
    """Человеческое название варианта медиа — для строки прогресса."""
    if choice == OWN_REEL:
        return "ролик движка"
    if choice.startswith(SHIFU_FILE):
        return "файл от Шифу"
    return INFOGRAPHIC_LABELS.get(choice, "инфографика")


def shifu_file(post: dict) -> str:
    """Путь к файлу от Шифу для этого черновика, если он на месте; иначе пустая строка.

    У записей до ``shifu_file`` файл известен, только пока он и есть медиа черновика (``media_choice``).
    """
    path = str(post.get("shifu_file") or "")
    if not path and str(post.get("media_choice") or "").startswith(SHIFU_FILE):
        path = str(post.get("media_path") or "")
    return path if path and Path(path).is_file() and kind_of(Path(path)) else ""


def own_reel(post: dict) -> str:
    """Путь к ролику движка этого черновика, если файл на месте; иначе пустая строка."""
    motion = post.get("last_motion") or {}
    candidates = [(post.get("feed_studio") or {}).get("media"), motion.get("path") if motion.get("template") == "reel" else ""]
    for candidate in candidates:
        if candidate and Path(str(candidate)).is_file() and kind_of(Path(str(candidate))):
            return str(candidate)
    return ""


def is_public(text: str) -> bool:
    """Текст можно показать в канале: без приватного и без внутренней кухни (channel_lib.POST_FORBIDDEN)."""
    return not any(pattern.search(text or "") for pattern, _what in lib.POST_FORBIDDEN)


def timeline_events(facts: list, limit: int = TIMELINE_MAX, focus_keys: Optional[list] = None,
                    related_only: bool = False) -> list:  # fmt: skip
    """События таймлайна — из фактов «PR влит в develop». Дата берётся из факта, номер PR — в ``pr``.

    Строка с кухней («один источник параметров — patch_rtabmap_launch.py») на картинку не идёт.
    ``related_only`` — только PR поста и PR той же темы, без «остальных».
    """
    events = []
    own, near, rest = _focus_groups(facts, focus_keys or [])
    for fact in own + near + ([] if related_only else rest):
        if fact.get("kind") != "merged_pr":
            continue
        match = PR_CLAIM_RE.match((fact.get("claim") or "").strip())
        merged = fact.get("merged_at") or ""
        if not match or len(merged) < 10:
            continue
        number, title = match.groups()
        text = _short(CONVENTIONAL_RE.sub("", title))
        if not is_public(text) or not CYRILLIC_RE.search(text):
            continue
        text = text[:1].upper() + text[1:]
        events.append(
            {
                "date": f"{merged[8:10]}.{merged[5:7]}", "text": text, "source": TIMELINE_SOURCE, "pr": f"#{number}",
                "key": fact.get("key") or "", "at": merged,
            }
        )
        if len(events) >= limit:
            break
    return events


def timeline_spec(post: dict, facts: list) -> Optional[dict]:
    """Данные для infographic.py (timeline) или None, если событий меньше двух.

    У поста с фактами таймлайн — только из его PR и PR той же темы, и его собственный PR на картинке обязан
    быть: иначе это картинка про другое (20.12: пост про сон лица и пять чужих PR дня)."""
    focus = post.get("fact_keys") or []
    events = timeline_events(facts, focus_keys=focus, related_only=bool(focus))
    if len(events) < 2 or (focus and not any(event["key"] in focus for event in events)):
        return None
    events.sort(key=lambda event: event["at"])  # «по датам»: от старого к новому, через Новый год — тоже
    tags = post.get("tags") or lib.extract_tags(post.get("body_html") or "")
    slug = next((BG_BY_TAG[t] for t in tags if t in BG_BY_TAG), BG_DEFAULT)
    return {
        "template": "timeline",
        "title": TIMELINE_TITLE,
        "subtitle": TIMELINE_SUBTITLE,
        "events": events,
        "background": {"slug": slug, "prompt": "cached studio background"},
    }


# Числа темы: какое поле факта на картинку и как оно называется для читателя.
# Порядок важен: первые четыре поля попадают на карточку (infographic.py: 2–4).
NUMBER_FIELDS = (
    ("goals", "цель маршрута пройдена", "цели маршрута пройдены", "целей маршрута пройдено"),  # достигнутые
    ("sim_s", "секунда симуляции", "секунды симуляции", "секунд симуляции"),
    ("map_snapshots", "снимок карты", "снимка карты", "снимков карты"),
)
NUMBERS_MIN = 2  # infographic.py рисует шаблон numbers только с 2–4 числами

# Заголовки карточки цифр — по виду факта, читательским языком.
NUMBERS_TITLES = {
    "robot_run": ("Что показал робот на складе", "цифры прогона: маршрут, время, карта"),
}
NUMBERS_TITLE_DEFAULT = ("Цифры темы", "по данным факта")


def plural(number: int, one: str, few: str, many: str) -> str:
    """Русское склонение числительного: 1 цель, 2 цели, 5 целей."""
    value = abs(int(number))
    if value % 10 == 1 and value % 100 != 11:
        return one
    if 2 <= value % 10 <= 4 and not 12 <= value % 100 <= 14:
        return few
    return many


def chosen_fact(post: dict, facts: list) -> dict:
    """Факт, на котором построен пост: по ключам поста, а не «первый в списке»."""
    keys = set(post.get("fact_keys") or [])
    if not keys:
        return {}
    for fact in post.get("fact_dicts") or []:
        if fact.get("key") in keys:
            return fact
    for fact in facts or []:
        if fact.get("key") in keys:
            return fact
    return {}


def numbers_source(fact: dict) -> str:
    """Подпись источника под карточкой цифр: публичный текст (в подвале её видно)."""
    source = str(fact.get("source") or "")
    if source and is_public(source):
        return source
    return "журнал РОББОКС"


def numbers_spec(post: dict, facts: list) -> Optional[dict]:
    """Данные для infographic.py (numbers) из чисел ВЫБРАННОЙ темы.

    Разбор 13.11 (issue #4702): пост про голос получил картинку «последние 5
    влитых PR» — тема и картинка разные. Теперь у темы есть свои числа, и
    карточка строится именно из них.

    None — если у темы нет своих чисел: тогда таймлайн остаётся последним
    вариантом, а не первым.
    """
    fact = chosen_fact(post, facts)
    if not fact:
        return None
    numbers = fact.get("numbers") or {}
    source = numbers_source(fact)
    items = []
    for field, one, few, many in NUMBER_FIELDS:
        value = numbers.get(field)
        if not isinstance(value, int) or isinstance(value, bool) or value <= 0:
            continue
        label = plural(value, one, few, many)
        total = numbers.get("goals_set")
        if field == "goals" and isinstance(total, int) and total > value:
            # дошёл не до всех: «7 — из 13 целей маршрута достигнуто», а не «7 целей пройдено»
            label = f"из {total} {plural(total, 'цели маршрута', 'целей маршрута', 'целей маршрута')} достигнуто"
        items.append({"value": value, "label": label, "source": source})
    if len(items) < NUMBERS_MIN:
        return None
    title, subtitle = NUMBERS_TITLES.get(fact.get("kind") or "", NUMBERS_TITLE_DEFAULT)
    tags = post.get("tags") or lib.extract_tags(post.get("body_html") or "")
    slug = next((BG_BY_TAG[t] for t in tags if t in BG_BY_TAG), BG_DEFAULT)
    return {
        "template": "numbers",
        "title": title,
        "subtitle": subtitle,
        "items": items,
        "background": {"slug": slug, "prompt": "cached studio background"},
    }


def visible_text(spec: dict) -> list:
    """Всё, что infographic.py напечатает на картинке: заголовки, строки событий, подвал."""
    events = spec.get("events") or []
    items = spec.get("items") or []
    lines = spec.get("lines") or []
    return (
        [spec.get("title") or "", spec.get("subtitle") or "", spec.get("headline") or ""]
        + [str(ev.get(k) or "") for ev in events for k in ("date", "text", "source")]
        + [str(it.get(k) or "") for it in items for k in ("value", "label", "source")]
        + [str(line.get(k) or "") for line in lines for k in ("text", "source")]
    )


# Карточка поста — первая картинка черновика, когда своего медиа и цифр темы нет. Всё на ней — из текста самого
# поста (его уже проверил код): заголовок, одна-две главные мысли и оговорка «где проверено»; рубрика — по хэштегу.
CARD_RUBRICS = (
    ("#какэтоработает", "Как это работает"),
    ("#цифры", "РОББОКС в цифрах"),
    ("#честность", "Честно о РОББОКСе"),
    ("#дневник", "Дневник РОББОКСа"),
)
CARD_TITLE = "Дневник РОББОКСа"
CARD_SUBTITLE = "что поменялось в роботе"
CARD_HEADLINE_MAX = 110  # знаков: три строки крупного шрифта
CARD_LINE_MAX = 170  # знаков одной мысли: три строки под заголовком
CARD_LINES_MAX = 3  # мыслей под заголовком: главная, деталь и оговорка о проверке
BOLD_RE = re.compile(r"^\s*<b>(.+?)</b>", re.DOTALL)
QUOTE_RE = re.compile(r"<blockquote[^>]*>(.+?)</blockquote>", re.DOTALL)
HTML_TAG_RE = re.compile(r"<[^>]+>")
HASHTAG_RE = re.compile(r"(?<!\w)#\w+")
SENTENCE_RE = re.compile(r"(.+?[.!?…])(?:\s|$)")
# «Проверили в симуляторе», «на роботе не испытывали», «проверка на стенде» — про испытание. «Робот проверяет
# точку» — про поведение робота, а не про проверку правки: такие формы сюда не входят (20.12).
CHECK_RE = re.compile(r"(?i)\bпровер(?:или|яли|ено|ена|ен|ка|ку|ки|ке|кой)\b|\bиспыт(?:али|ывали|ан|ано|ана|ание|ания)\b")
NOT_RE = re.compile(r"(?i)\bне\b")


def _plain(fragment: str) -> str:
    return " ".join(html.unescape(HTML_TAG_RE.sub(" ", fragment or "")).split())


def _clip(sentence: str, limit: int = CARD_LINE_MAX) -> str:
    sentence = (sentence or "").strip()
    if len(sentence) <= limit:
        return sentence
    cut = sentence[: limit - 1].rsplit(" ", 1)[0]
    return cut.rstrip(" ,.;:—-") + "…"


def _sentences(text: str) -> list:
    found = [part.strip() for part in SENTENCE_RE.findall(text or "")]
    return found or ([text.strip()] if (text or "").strip() else [])


def _first_sentence(text: str, limit: int = CARD_LINE_MAX) -> str:
    return _clip((_sentences(text) or [""])[0], limit)


def _checked_line(body: str) -> str:
    """Где проверено: сначала честное «на роботе ещё не проверяли», иначе — первое предложение о проверке."""
    found = [s for s in _sentences(HASHTAG_RE.sub(" ", _plain(body))) if CHECK_RE.search(s)]
    negative = [s for s in found if NOT_RE.search(s)]
    return _clip((negative or found or [""])[0])


def card_lines(body: str, bold_end: int, max_lines: int = CARD_LINES_MAX) -> list:
    """Строки карточки из текста поста: главная мысль, деталь, оговорка о проверке. Лишнее отбрасываем с середины.

    Главная мысль — первое предложение после заголовка, а не начало раскрывающейся цитаты: 20.12 на карточке
    стояло «Проверили в VR-эмуляторе и на пульте», а что изменилось — осталось в подписи.
    """
    quote = QUOTE_RE.search(body)
    outside = QUOTE_RE.sub("\n\n", body[bold_end:])
    paragraphs = [HASHTAG_RE.sub(" ", _plain(part)).strip() for part in re.split(r"\n\s*\n", outside)]
    sentences = [_sentences(part) for part in paragraphs if part]
    thoughts = [_clip(found[0]) for found in sentences if found]
    if quote:
        thoughts.append(_first_sentence(_plain(quote.group(1))))
    # запас на случай одного абзаца: его следующие предложения — лучше, чем пустая карточка
    thoughts += [_clip(sentence) for found in sentences for sentence in found[1:]]
    checked = _checked_line(body[bold_end:])
    main = [line for line in dict.fromkeys(thoughts) if line and line != checked and is_public(line)]
    lines = [{"text": line, "source": TIMELINE_SOURCE} for line in main[:2]]
    if checked and is_public(checked):
        lines.append({"text": checked, "source": TIMELINE_SOURCE, "tone": "note"})
    while len(lines) > max(1, max_lines):
        lines.pop(1 if len(lines) > 2 or lines[-1].get("tone") else -1)  # деталь уходит раньше оговорки
    return lines


def card_spec(post: dict, facts: list, max_lines: int = CARD_LINES_MAX) -> Optional[dict]:
    """Карточка поста для infographic.py (card) или None, если в тексте нет заголовка и мысли для неё."""
    body = post.get("body_html") or ""
    bold = BOLD_RE.match(body)
    headline = _plain(bold.group(1)) if bold else ""
    if not headline or len(headline) > CARD_HEADLINE_MAX or not is_public(headline):
        return None
    lines = card_lines(body, bold.end(), max_lines)
    if not lines:
        return None
    tags = post.get("tags") or lib.extract_tags(body)
    title = next((label for tag, label in CARD_RUBRICS if tag in tags), CARD_TITLE)
    own = [f for f in facts if f.get("key") in set(post.get("fact_keys") or [])]
    when = next((str(f.get("merged_at") or "") for f in own if len(str(f.get("merged_at") or "")) >= 10), "")
    subtitle = f"{when[8:10]}.{when[5:7]} · {CARD_SUBTITLE}" if when else CARD_SUBTITLE
    slug = next((BG_BY_TAG[t] for t in tags if t in BG_BY_TAG), BG_DEFAULT)
    return {
        "template": "card",
        "title": title,
        "subtitle": subtitle,
        "headline": headline,
        "lines": lines,
        "background": {"slug": slug, "prompt": "cached studio background"},
    }


def fitting_card_spec(post: dict, facts: list) -> Optional[dict]:
    """Карточка с наибольшим числом строк, которое помещается на широком холсте. None — карточки нет."""
    try:
        import infographic
    except ImportError:
        return card_spec(post, facts)  # нет Pillow — мерить нечем; причину назовёт тот, кто будет рисовать
    spec = None
    for count in range(CARD_LINES_MAX, 0, -1):
        spec = card_spec(post, facts, max_lines=count)
        if spec is None:
            return None
        try:
            infographic.render({key: value for key, value in spec.items() if key != "background"}, "wide")
        except infographic.LayoutError:
            continue
        return spec
    return spec  # и одна строка не влезла: пусть рисующий назовёт причину


def _cached_background(cfg: dict):
    """Подложка только из кэша репо: студия не генерирует фон сама (ключ image-01 — у робота)."""
    import channel_bg

    def _no_remote(_request: dict) -> dict:
        return {"ok": False, "description": "фона нет в кэше, а генерировать студия не будет"}

    return channel_bg.load_background(cfg, remote=_no_remote)


def render_timeline(post: dict, facts: list, out_dir: Path) -> tuple:
    """Нарисовать инфографику к посту. Возвращает (путь или None, причина при неудаче)."""
    spec = timeline_spec(post, facts)
    if spec is None:
        return None, "влитых PR в фактах меньше двух — таймлайн не из чего рисовать"
    hidden = [text for text in visible_text(spec) if not is_public(text)]
    if hidden:
        return None, f"на картинку попала бы внутренняя кухня: «{hidden[0][:60]}» — не рисую"
    try:
        import infographic
    except ImportError as exc:  # нет Pillow — честно говорим, что именно сломалось
        return None, f"инфографика недоступна: {exc}"
    out_dir.mkdir(parents=True, exist_ok=True)
    out = out_dir / f"{post.get('id') or 'post'}-timeline.png"
    # make_channel_media.font() без шрифта делает SystemExit — это не повод ронять
    # работу студии: ловим и отдаём причину строкой в индикатор.
    try:
        try:
            image = infographic.render(spec, "wide", bg_loader=_cached_background)
        except Exception:  # noqa: BLE001 — фон не обязателен: без него рисуем на панели
            spec.pop("background", None)
            image = infographic.render(spec, "wide")
        image.save(out, optimize=True)
    except (Exception, SystemExit) as exc:  # noqa: BLE001
        return None, f"инфографика не нарисовалась: {exc}"
    return out, ""


def render_numbers(post: dict, facts: list, out_dir: Path) -> tuple:
    """Нарисовать карточку цифр ВЫБРАННОЙ темы. (путь или None, причина при неудаче)."""
    spec = numbers_spec(post, facts)
    if spec is None:
        return None, "у выбранной темы нет своих чисел — карточку цифр рисовать не из чего"
    hidden = [text for text in visible_text(spec) if not is_public(text)]
    if hidden:
        return None, f"на картинку попала бы внутренняя кухня: «{hidden[0][:60]}» — не рисую"
    try:
        import infographic
    except ImportError as exc:  # нет Pillow — честно говорим, что именно сломалось
        return None, f"инфографика недоступна: {exc}"
    out_dir.mkdir(parents=True, exist_ok=True)
    out = out_dir / f"{post.get('id') or 'post'}-numbers.png"
    try:
        try:
            image = infographic.render(spec, "wide", bg_loader=_cached_background)
        except Exception:  # noqa: BLE001 — фон не обязателен: без него рисуем на панели
            spec.pop("background", None)
            image = infographic.render(spec, "wide")
        image.save(out, optimize=True)
    except (Exception, SystemExit) as exc:  # noqa: BLE001
        return None, f"инфографика не нарисовалась: {exc}"
    return out, ""


def render_card(post: dict, facts: list, out_dir: Path) -> tuple:
    """Нарисовать карточку самого поста: заголовок и главная мысль. (путь или None, причина при неудаче)."""
    spec = fitting_card_spec(post, facts)
    if spec is None:
        return None, "в тексте поста нет заголовка и главной мысли для карточки"
    hidden = [text for text in visible_text(spec) if not is_public(text)]
    if hidden:
        return None, f"на картинку попала бы внутренняя кухня: «{hidden[0][:60]}» — не рисую"
    try:
        import infographic
    except ImportError as exc:  # нет Pillow — честно говорим, что именно сломалось
        return None, f"инфографика недоступна: {exc}"
    out_dir.mkdir(parents=True, exist_ok=True)
    out = out_dir / f"{post.get('id') or 'post'}-card.png"
    try:
        try:
            image = infographic.render(spec, "wide", bg_loader=_cached_background)
        except infographic.LayoutError:
            raise
        except Exception:  # noqa: BLE001 — фон не обязателен: без него рисуем на панели
            spec.pop("background", None)
            image = infographic.render(spec, "wide")
        image.save(out, optimize=True)
    except (Exception, SystemExit) as exc:  # noqa: BLE001
        return None, f"карточка не нарисовалась: {exc}"
    return out, ""


PR_NUMBER_RE = re.compile(r"#(\d+)")


def fact_prs(fact: dict) -> set:
    """Все номера PR, которые называет факт: из текста, источника и поля ``pr``."""
    text = " ".join(str(fact.get(k) or "") for k in ("claim", "source"))
    found = set(PR_NUMBER_RE.findall(text))
    own = str(fact.get("pr") or "").strip().lstrip("#")
    if own:
        found.add(own)
    return found


def own_media(post: dict, facts: list) -> list:
    """Медиа-факты, которые принадлежат посту: его собственные или из того же PR.

    Единственное место этого правила. Разбор 09.11: пост про диалог (#4555) получил
    график дрейфа из другой правки (#4508): черновик сессии брал любую картинку
    сессии, а правило «из того же PR» жило только в ``studio_draft.pick_media``.
    """
    keys = set(post.get("fact_keys") or [])
    wanted = {key.split(":", 1)[1] for key in keys if key.startswith("pr:")}
    for fact in facts:
        if fact.get("key") in keys:
            wanted |= fact_prs(fact)
    wanted.discard("")
    return [
        fact
        for fact in facts
        if fact.get("kind") == "media" and fact.get("source") and (fact.get("key") in keys or wanted & fact_prs(fact))
    ]


def options(post: dict, facts: list, repo_root: Path = REPO) -> list:
    """Варианты медиа по порядку: файл от Шифу, ролик движка, своё медиа поста, цифры темы, карточка, таймлайн.

    Медиа из фактов — только своё (``own_media``): чужая картинка к посту не подходит.
    ``media_ref`` поста, который указывает на медиа-факт ДРУГОГО PR, — след старого выбора
    (у p20261109-810 в записи остался график дрейфа из #4508): он тоже отбрасывается.

    Общего таймлайна «что влито за день» к посту нет (issue #4702): только PR той же темы. Но и он — не про сам
    пост: 20.12 черновик о карточке «кто перед роботом» дважды пришёл со списком пяти правок мостика, и оба раза
    картинку сменили кнопкой «Медиа» через 6 и 20 секунд. Первой идёт карточка самого поста, таймлайн — по кнопке.
    """
    own = [f["source"] for f in own_media(post, facts)]
    foreign = {f.get("source") for f in facts if f.get("kind") == "media"} - set(own)
    ref = post.get("media_ref") or ""
    sent = shifu_file(post)
    found = [SHIFU_FILE + Path(sent).name] if sent else []
    if own_reel(post):
        found.append(OWN_REEL)
    for ref in ([ref] if ref not in foreign else []) + own:
        if ref and ref not in found and resolve(ref, repo_root) is not None and kind_of(Path(ref)):
            found.append(ref)
    if numbers_spec(post, facts) is not None:
        found.append("infographic:numbers")
    if card_spec(post, facts) is not None:
        found.append("infographic:card")
    # Таймлайн — только к посту с фактами: у сюжета и дайджеста фактов студии нет, и «таймлайн темы» собрался бы
    # из любых свежих PR — тот самый список чужих правок, от которого ушли 20.12.
    if post.get("fact_keys") and timeline_spec(post, facts) is not None:
        found.append("infographic:timeline")
    return found


def next_option(post: dict, facts: list, repo_root: Path = REPO) -> Optional[str]:
    """Следующий вариант после текущего (по кругу). None — вариантов, кроме текущего, нет."""
    variants = options(post, facts, repo_root)
    current = post.get("media_choice") or post.get("media_ref") or ""
    if OWN_REEL in variants and str(post.get("media_path") or "") == own_reel(post):
        current = OWN_REEL  # сюжет приходит без media_choice, ролик по кнопке — с именем шаблона: это он и есть
    others = [v for v in variants if v != current]
    if not others:
        return None
    if current in variants:
        index = variants.index(current)
        return variants[(index + 1) % len(variants)]
    return others[0]


def materialize(choice: str, post: dict, facts: list, out_dir: Path, repo_root: Path = REPO) -> tuple:
    """Вариант → файл на диске. (путь или None, причина)."""
    if choice == "infographic:timeline":
        return render_timeline(post, facts, out_dir)
    if choice == "infographic:numbers":
        return render_numbers(post, facts, out_dir)
    if choice == "infographic:card":
        return render_card(post, facts, out_dir)
    if choice == OWN_REEL:
        reel = own_reel(post)
        return (Path(reel), "") if reel else (None, "ролика движка уже нет на диске")
    if choice.startswith(SHIFU_FILE):
        sent = shifu_file(post)
        if sent and Path(sent).name == choice[len(SHIFU_FILE) :]:  # noqa: E203
            return Path(sent), ""
        return None, "файла от Шифу уже нет на диске — пришли его ещё раз"
    path = resolve(choice, repo_root)
    if path is None:
        return None, f"файла {choice} нет ни в клоне, ни в worktree develop"
    problems = lib.media_problems(path, choice)
    if problems:
        return None, "; ".join(problems)
    return path, ""
