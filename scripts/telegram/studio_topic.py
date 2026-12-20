"""Выбор темы поста: интерес читателя решает код, а не модель (ADR-0148).

Разбор 13.11 (issue #4702): сессия собрала 44 видимых факта и предложила один
пост — худший из них: мелкую правку голоса. Причина была не в сборе фактов,
а в выборе: тема бралась «первой в списке» (``studio_draft.KIND_PRIORITY`` +
свежесть), поэтому свежий однострочный fix всегда оказывался впереди.

Здесь порядок тем решает код — по правилам, записанными в константы:

  * вид события (KIND_WEIGHT) — прогон робота интереснее правки;
  * масштаб события (SCALE_MAX) — сколько целей прошёл робот, сколько минут
    симуляции, сколько файлов тронул PR: большое событие читателю интереснее
    мелкой правки;
  * интерес читателя (INTEREST_MAX) — видно ли по теме, что делает робот;
  * постабельность (POSTABILITY_BONUS) — есть ли своя картинка к теме;
  * повтор (REPEAT_PENALTY) — тему, которую уже показывали, уводят в конец
    очереди (факт из ленты при этом НЕ исчезает — решение Шифу 06.11);
  * кухня (KITCHEN_PENALTY) — синхронизация веток, сборка, скрипты, CI и
    выкатка темой не становятся, но из ленты не уходят (#6307);
  * давность (STALE_PENALTY_*) — неделю свежесть тему не выбирает, старше
    недели факт теряет баллы по дням (#6307); при равенстве баллов свежий
    факт по-прежнему приоритетнее старого.

Модуль чистый: ни сети, ни модели, ни файлов. Только функции и числа.
"""

from __future__ import annotations

import re
from datetime import datetime, timezone

# --- веса вида события --------------------------------------------------------
# Сколько баллов даёт вид факта. Прогон робота — самый интересный читателю:
# это то, что он видит на складе.
KIND_WEIGHT = {
    "robot_run": 60,
    "merged_pr": 30,
    "closed_issue": 28,
    "media": 22,
    "adr": 14,
    "decisions": 12,
    "run": 10,
}
KIND_WEIGHT_OTHER = 10

# --- масштаб события ----------------------------------------------------------
# Событие тем интереснее, чем оно крупнее: больше целей, длиннее симуляция,
# больше изменённых файлов. Потолок один на все виды событий.
SCALE_MAX = 40
# Прогон робота: балл за каждую цель маршрута и за каждые 60 секунд симуляции.
SCALE_ROBOT_GOAL = 4
SCALE_ROBOT_GOALS_CAP = 20  # баллов максимум за цели
SCALE_ROBOT_MINUTE = 1
SCALE_ROBOT_MINUTES_CAP = 20  # баллов максимум за минуты симуляции
# PR: балл за каждый изменённый файл (потолок тот же).
SCALE_PR_FILE = 2

# --- интерес читателя ---------------------------------------------------------
# Темы, которые читатель канала видит в поведении робота. Тема «про репозиторий»
# читателю неинтересна, даже если правка большая: `e2e`, `refactor`, `ci`,
# `chore` — про стенд и про репозиторий (ADR-0171, раздел 2а).
INTEREST_MAX = 20
INTEREST_PER_WORD = 4
INTEREST_WORDS = (
    "навигац",
    "маршрут",
    "локализац",
    "карт",
    "склад",
    "депо",
    "заезд",
    "проезд",
    "лицо",
    "face",
    "музык",
    "music",
    "голос",
    "voice",
    "микрофон",
    "wake",
    "диалог",
    "dialog",
    "светодиод",
    "led",
    "камер",
    "camera",
    "заряд",
    "аккумулятор",
    "робот",
    "robot",
    "симуляц",
    "sim",
    "gazebo",
)

# --- постабельность ----------------------------------------------------------
# Тема с собственной картинкой лучше темы без картинки: пост выходит с
# графикой, и картинка совпадает с темой.
POSTABILITY_BONUS = 10

# --- давность -----------------------------------------------------------------
# Неделю свежесть тему не выбирает (п. 2 контракта #4702: решают вид, масштаб и
# интерес). Старше недели факт теряет баллы за каждый день, но не больше
# STALE_PENALTY_MAX. Разбор #6307 (20.12): масштаб упирается в потолок у любого PR
# от 20 файлов, и черновик 20.12 вышел про PR #4802 от 17.11 — 78 баллов против
# 74 у восьми тем этой недели; свежесть до сравнения не доходила.
# Возраст меряется от самого свежего факта списка, а не по часам: выбор остаётся
# чистой функцией фактов. Факт без даты штрафа не получает — его возраст неизвестен.
FRESH_DAYS = 7
STALE_PENALTY_PER_DAY = 3
STALE_PENALTY_MAX = 60
SECONDS_PER_DAY = 86400

# --- повтор -------------------------------------------------------------------
# Тему, которую уже показывали и не взяли, предлагают снова, но в самом конце
# очереди. Штраф больше любой суммы баллов (60 + 40 + 20 + 10 = 130) вместе с
# наибольшим штрафом за давность, поэтому показанная тема всегда ниже любой
# непоказанной, даже месячной давности, а порядок между показанными остаётся
# прежним. Из ленты факт при этом НЕ исчезает (решение Шифу 06.11): когда
# остальные темы закончатся, до неё очередь дойдёт.
MAX_SCORE = 130  # вид события + масштаб + интерес + своя графика
REPEAT_PENALTY = MAX_SCORE + STALE_PENALTY_MAX + 20

# Минимальная длина утверждения: короткое («новый ADR») — не тема для поста.
MIN_CLAIM_CHARS = 20

PR_NUMBER_RE = re.compile(r"#(\d+)")


def _text(fact: dict) -> str:
    """Всё, чем факт описывает событие: утверждение, источник, доказательства."""
    parts = [fact.get("claim") or "", fact.get("source") or ""]
    parts += list(fact.get("evidence") or [])
    return " ".join(str(part) for part in parts)


# --- незавершённая работа (черновик) -----------------------------------------
# Заголовок, начинающийся с «WIP », — это черновик: работу ещё не доделали,
# и показывать её читателю нельзя (ADR-0171, раздел 2а).
#
# Раньше отсев технических правок смотрел на начало названия, а «WIP
# refactor(e2e): …» начинается с «WIP », а не с «refactor(» — такая правка
# проходила в ленту как видимая и семь изменённых файлов давали ей больше
# очков, чем содержательной правке о музыке в голосе.
DRAFT_PREFIXES = ("wip ", "wip:", "[wip]", "(wip)")
CLAIM_MARKER = "влит в develop:"
# Штраф уводит черновик на самое дно: он остаётся в списке (факт из очереди
# не убирается), но темой поста не становится, пока есть обычные темы.
DRAFT_PENALTY = MAX_SCORE + STALE_PENALTY_MAX + 20

# --- кухня ----------------------------------------------------------------------
# Правка «про репозиторий» — синхронизация веток, сборка, скрипты, CI, выкатка —
# не тема поста (#6307, п. 2): читатель её не видит. studio_facts отсекает часть
# таких правок по типу (BORING_PREFIXES), но «merge: develop → feature/lyrical»,
# «build(…)» и правки с областью scripts/ci/deploy проходили в ленту видимыми и
# по числу файлов стояли вровень с темами недели (19–20.12: синхронизация №5 —
# 70 баллов, «fix(scripts)» — 74). Как и черновик, такой факт остаётся в ленте,
# но темой не становится, пока есть обычные. Область считается кухней, только
# если в скобках нет ничего, кроме кухни: «fix(nav,scripts)» — про навигацию.
KITCHEN_PREFIXES = ("merge:", "merge ", "build:", "build(", "revert", "chore", "ci:", "ci(")
# studio — сама студия контента: ролики и посты, а не робот (20.12: «прогон — считать достигнутые цели» шёл бы
# в дневник как новость навигации).
KITCHEN_SCOPES = frozenset({"ci", "deploy", "scripts", "lint", "deps", "release", "build", "studio"})
KITCHEN_PENALTY = DRAFT_PENALTY
SCOPE_RE = re.compile(r"^[a-z]+\(([^)]*)\)")


def _title(text: str) -> str:
    """Заголовок правки: из утверждения факта («PR #N влит в develop: …») снимается префикс вида факта."""
    body = (text or "").strip()
    marker = body.lower().find(CLAIM_MARKER)
    if marker >= 0:
        # Отдельно, а не прямо в срез: black ставит перед «:» пробел, а flake8
        # (E203) за это ругается.
        start = marker + len(CLAIM_MARKER)
        body = body[start:].strip()
    return body


def is_draft(text: str) -> bool:
    """Черновик ли это: заголовок начинается с «WIP » (в любом регистре).

    Работает и с заголовком PR, и с утверждением факта («PR #N влит в develop:
    WIP …») — ради этого снимается префикс вида факта.
    """
    return _title(text).lower().startswith(DRAFT_PREFIXES)


def is_kitchen(text: str) -> bool:
    """Правка про репозиторий, а не про робота: синхронизация, сборка, скрипты, CI, выкатка (#6307).

    Как и is_draft, понимает и заголовок PR, и утверждение факта.
    """
    body = _title(text).lower()
    if body.startswith(KITCHEN_PREFIXES):
        return True
    match = SCOPE_RE.match(body)
    if not match:
        return False
    scopes = {scope.strip() for scope in match.group(1).split(",") if scope.strip()}
    return bool(scopes) and scopes <= KITCHEN_SCOPES


def kind_score(fact: dict) -> int:
    """Баллы за вид события."""
    return KIND_WEIGHT.get(fact.get("kind") or "", KIND_WEIGHT_OTHER)


def scale_score(fact: dict) -> int:
    """Баллы за масштаб события: сколько работы за собой событие оставило.

    Для прогона робота — цели маршрута и минуты симуляции, для PR — число
    изменённых файлов. Всё берётся из чисел самого факта: выдумывать нечего.
    """
    kind = fact.get("kind") or ""
    numbers = fact.get("numbers") or {}
    score = 0
    if kind == "robot_run":
        goals = _as_number(numbers.get("goals"))
        seconds = _as_number(numbers.get("sim_s"))
        if goals is not None:
            score += min(int(goals * SCALE_ROBOT_GOAL), SCALE_ROBOT_GOALS_CAP)
        if seconds is not None:
            score += min(int(seconds // 60 * SCALE_ROBOT_MINUTE), SCALE_ROBOT_MINUTES_CAP)
    elif kind in ("merged_pr", "closed_issue"):
        score += len(fact.get("paths") or []) * SCALE_PR_FILE
    return min(score, SCALE_MAX)


def interest_score(fact: dict) -> int:
    """Баллы за интерес читателя: видно ли по теме поведение робота."""
    low = (fact.get("claim") or "").lower()
    hits = sum(1 for word in INTEREST_WORDS if _mentions(low, word))
    return min(hits * INTEREST_PER_WORD, INTEREST_MAX)


def postability_score(fact: dict, facts: list) -> int:
    """Баллы за наличие своей графики к теме.

    Своё медиа — факт вида ``media`` из того же PR или с тем же ключом.
    """
    if not _has_own_media(fact, facts):
        return 0
    return POSTABILITY_BONUS


def repeat_penalty(fact: dict) -> int:
    """Штраф за тему, которую уже показывали (счётчик показов в факте)."""
    attempts = _as_number(fact.get("attempts")) or 0
    if attempts <= 0:
        return 0
    return REPEAT_PENALTY


def draft_penalty(fact: dict) -> int:
    """Штраф за незавершённую работу: «WIP …» — черновик, не тема для канала."""
    if is_draft(fact.get("claim") or ""):
        return DRAFT_PENALTY
    return 0


def kitchen_penalty(fact: dict) -> int:
    """Штраф за правку про репозиторий (#6307): влитый PR синхронизации, сборки, скриптов, CI, выкатки."""
    if fact.get("kind") == "merged_pr" and is_kitchen(fact.get("claim") or ""):
        return KITCHEN_PENALTY
    return 0


def newest_time(facts: list) -> float | None:
    """Момент самого свежего события в списке: от него меряется давность (секунды эпохи)."""
    moments = [_time_key(fact) for fact in facts or [] if _fact_time(fact) is not None]
    return max(moments) if moments else None


def stale_penalty(fact: dict, newest: float | None) -> int:
    """Штраф за давность: неделю — ничего, дальше STALE_PENALTY_PER_DAY за день, не больше STALE_PENALTY_MAX."""
    if newest is None or _fact_time(fact) is None:
        return 0
    age_days = (newest - _time_key(fact)) / SECONDS_PER_DAY
    if age_days <= FRESH_DAYS:
        return 0
    return min(int((age_days - FRESH_DAYS) * STALE_PENALTY_PER_DAY), STALE_PENALTY_MAX)


def score(fact: dict, facts: list, newest: float | None = None) -> int:
    """Итоговые баллы факта: чем больше, тем интереснее тема.

    Свежесть в пределах недели сюда НЕ входит: при равенстве баллов решает она,
    но сама по себе свежесть тему не выбирает (иначе свежий мелкий fix снова
    победил бы). Факт старше недели теряет баллы за давность — от самого свежего
    факта списка (``newest``; не задан — считается по ``facts``).
    """
    if newest is None:
        newest = newest_time(facts)
    return (
        kind_score(fact)
        + scale_score(fact)
        + interest_score(fact)
        + postability_score(fact, facts)
        - stale_penalty(fact, newest)
        - repeat_penalty(fact)
        - draft_penalty(fact)
        - kitchen_penalty(fact)
    )


def rank(facts: list) -> list:
    """Факты от лучшей темы к худшей.

    Порядок детерминирован: сначала баллы, потом (при равенстве) свежесть,
    потом исходный порядок — список не «прыгает» между сессиями.
    """
    usable = [f for f in facts or [] if _claim_len(f) >= MIN_CLAIM_CHARS]
    if not usable:
        return []
    newest = newest_time(usable)
    rows = [(score(fact, usable, newest), _time_key(fact), index, fact) for index, fact in enumerate(usable)]
    rows.sort(key=lambda row: (-row[0], -row[1], row[2]))
    return [row[3] for row in rows]


def _claim_len(fact: dict) -> int:
    return len((fact.get("claim") or "").strip())


def _mentions(low_text: str, word: str) -> bool:
    """Есть ли слово в тексте. Для латиницы — по границам слова.

    Без границ «led» нашлось бы внутри «travelled», а «sim» — внутри «simple».
    """
    if word.isascii():
        return bool(re.search(rf"\b{re.escape(word)}\b", low_text))
    return word in low_text


def _as_number(value) -> float | None:
    """Число из факта или None — если числа нет, балл не начисляем."""
    if isinstance(value, bool) or value is None:
        return None
    if isinstance(value, (int, float)):
        return float(value)
    try:
        return float(str(value).replace(",", "."))
    except (TypeError, ValueError):
        return None


def _fact_time(fact: dict) -> datetime | None:
    """Момент события из факта: для прогона — конец прогона, для PR — merge."""
    for field in ("ended_at", "merged_at", "closed_at", "created_at"):
        moment = _parse_time(fact.get(field))
        if moment is not None:
            return moment
    return None


def _parse_time(value) -> datetime | None:
    """Разбор метки времени: ``Z`` и ``+00:00`` (Python 3.10 не понимает ``Z``)."""
    if not value:
        return None
    text = str(value).strip()
    if text.endswith("Z"):
        text = text[:-1] + "+00:00"
    try:
        moment = datetime.fromisoformat(text)
    except ValueError:
        return None
    if moment.tzinfo is None:
        moment = moment.replace(tzinfo=timezone.utc)
    return moment


def _time_key(fact: dict) -> float:
    """Числовой ключ свежести (для сортировки): больше — свежее."""
    moment = _fact_time(fact)
    if moment is None:
        return 0.0
    return moment.timestamp()


def _has_own_media(fact: dict, facts: list) -> bool:
    """Есть ли у темы своя картинка: медиа-факт того же PR или с тем же ключом."""
    key = fact.get("key")
    numbers = _pr_numbers(fact)
    for other in facts or []:
        if other.get("kind") != "media":
            continue
        if key and other.get("key") == key:
            return True
        if numbers & _pr_numbers(other):
            return True
    return False


def _pr_numbers(fact: dict) -> set:
    """Номера PR, которые называет факт."""
    found = set(PR_NUMBER_RE.findall(_text(fact)))
    own = str(fact.get("pr") or "").strip().lstrip("#")
    if own:
        found.add(own)
    return found
