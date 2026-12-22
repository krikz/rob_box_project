"""Генератор текста поста для канала: факты → MiniMax → JSON → проверка кодом.

Правила ролей (ADR-0148 «код решает, LLM говорит»):
  * факты собирает код (studio_facts.py) — у каждого есть источник;
  * текст пишет модель, но только по этим фактам и правилам канала;
  * проверяет код: числа и имена собственные в тексте есть среди фактов, лимиты и разметку
    проверяет channel_lib.validate, лиц/внутренних IP/ключей быть не должно.

Модель — MiniMax-M3.1-Flash (та же, что у профилей Hermes). У неё thinking выключить
нельзя: API отвечает HTTP 400, поэтому глубина размышлений задаётся reasoning_effort
(см. ниже). Для MiniMax-M3 выключение через thinking={"type": "disabled"} работает.
"""

from __future__ import annotations

import argparse
import base64
import json
import os
import re
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Optional

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "scripts" / "telegram"))

import channel_lib as lib  # noqa: E402
import studio_rules  # noqa: E402

DEFAULT_MODEL = "MiniMax-M3.1-Flash"
# Черновик уходит подписью к картинке: лимит Telegram 1024 знака после разбора разметки.
# Модели даём запас — заголовок черновика тоже займёт место в подписи.
CAPTION_TARGET = 900
WHY_LIMIT = 300  # поле why: короткое «почему так» для индикатора студии
API_URL = "https://api.minimax.io/v1/chat/completions"

# Модели MiniMax и их «мышление» (проверено вживую 06.11.2026, см. также
# rob_box_llm/providers/minimax.py::apply_model_thinking пакета ядра krikz/rob_box_dialog_core):
#
#   MiniMax-M3           — thinking выключается: thinking={"type": "disabled"}
#   MiniMax-M3.1-Flash   — thinking выключить НЕЛЬЗЯ (HTTP 400), модель требует
#                          adaptive thinking и умеет брать «глубину» reasoning_effort.
#                          Без reasoning_effort размышления не ограничены: они съедают
#                          весь max_tokens, и content приходит ПУСТЫМ (finish_reason=length).
#                          Поэтому для Flash всегда ставим reasoning_effort.
THINKING_DISABLED_MODELS = ("MiniMax-M3",)
DEFAULT_REASONING_EFFORT = "low"


def thinking_params(model: str) -> dict:
    """Как выразить «думай меньше» для конкретной модели MiniMax."""
    if model in THINKING_DISABLED_MODELS:
        return {"thinking": {"type": "disabled"}}
    return {"reasoning_effort": DEFAULT_REASONING_EFFORT}


# Числа в тексте: «48 часов», «3 попытки», «99.5%». Дробные и проценты — отдельно.
NUMBER_RE = re.compile(r"\d+(?:[.,]\d+)?")
# Имена собственные — только технические: латиница в CamelCase (Nav2, RTABMap) или
# snake_case (done_claim). Русские слова с заглавной буквы (начало предложения) не проверяем:
# иначе валидатор ругается на «Проверили», «Иначе» и отбрасывает нормальные тексты.
PROPER_RE = re.compile(r"\b[A-Za-z][A-Za-z0-9]*[a-z][A-Za-z0-9]*\b|\b[a-z][a-z0-9]*(?:_[a-z0-9]+)+\b")

# Слова латиницей, которые встречаются в любом тексте и фактом не являются.
STOP_PROPER = {
    "PR",
    "PRs",
    "HTTP",
    "GitHub",
    "API",
    "HTML",
    "JSON",
    "ID",
    "OK",
    "MiniMax",
    "Telegram",
    "Robot",
    "Dev",
    "Ops",
    "Release",
    "Nightly",
    "CI",
    "CD",
    "TODO",
    "FIXME",
}

# Кириллические имена: любая заглавная кириллица вне стоп-слов — кандидат в имя.
# Имя может стоять в начале фразы («Саша проверил…») — это самое естественное
# место для имени, поэтому начало предложения не даёт права её пропустить.
# Ложные срабатывания отсекаются стоп-словами (STOP_CYRILLIC) и фактами.
CYRILLIC_NAME_RE = re.compile(r"\b[А-ЯЁ][а-яё]{2,}\b")

# Имя латиницей и кириллицей — одно имя. Шифу пишет «нокия», «силеро», модель — «Nokia», «Silero»: 20.12 пост
# по его видео дважды отбила проверка за «Nokia», и черновика не было вовсе. Сверяем по общему ключу:
# кириллица — латиницей, неоднозначные латинские буквы сведены, двойные — в одну. Выдуманное имя («Sasha»
# при фактах без «Саши») по-прежнему ловится: его нет ни в одной записи.
_CYR_LAT = str.maketrans(
    {
        "а": "a", "б": "b", "в": "v", "г": "g", "д": "d", "е": "e", "ё": "e", "ж": "zh", "з": "z", "и": "i",
        "й": "i", "к": "k", "л": "l", "м": "m", "н": "n", "о": "o", "п": "p", "р": "r", "с": "s", "т": "t",
        "у": "u", "ф": "f", "х": "h", "ц": "ts", "ч": "ch", "ш": "sh", "щ": "sh", "ъ": "", "ы": "i", "ь": "",
        "э": "e", "ю": "iu", "я": "ia",
    }
)  # fmt: skip
_LAT_FOLD = (
    (re.compile(r"ph"), "f"),
    (re.compile(r"ck"), "k"),
    (re.compile(r"c(?=[eiy])"), "s"),
    (re.compile(r"c(?!h)"), "k"),
    (re.compile(r"x"), "ks"),
    (re.compile(r"q"), "k"),
    (re.compile(r"w"), "v"),
    (re.compile(r"j"), "dzh"),
    (re.compile(r"y"), "i"),
    (re.compile(r"tz"), "ts"),
)
TRANSLIT_WORD_RE = re.compile(r"[a-zа-яё]+")
TRANSLIT_MIN = 3  # букв: короче ключ ничего не различает


def translit_key(word: str) -> str:
    """Ключ слова для сверки латиницы с кириллицей: «Nokia» и «нокия» → «nokia», «Yandex» и «Яндекс» → «iandeks»."""
    low = (word or "").lower()
    if re.search(r"[а-яё]", low):
        key = low.translate(_CYR_LAT)
    else:
        key = low
        for pattern, replacement in _LAT_FOLD:
            key = pattern.sub(replacement, key)
    return re.sub(r"(.)\1+", r"\1", key)


def translit_keys(blob: str) -> set:
    """Ключи всех слов текста фактов (``translit_key``)."""
    return {translit_key(word) for word in TRANSLIT_WORD_RE.findall(blob.lower()) if len(word) >= TRANSLIT_MIN}


def known_in_other_script(name: str, keys: set) -> bool:
    """Имя есть в фактах в другом письме: «Nokia» при «нокия», «Силеро» при «Silero»."""
    return name.isalpha() and len(name) >= TRANSLIT_MIN and translit_key(name) in keys


# Окончания, по которым видно, что слово — обычное глагольное слово, а не имя.
# Без этого фильтра каждое предложение поста начиналось бы с «ложного имени»
# («Проверяем», «Работает», «Сделали») и пост отклонялся бы впустую.
# Корни глаголов прошедшего времени. Нужны, чтобы слова на -ла/-ли не
# считались именами: «Настроили» и «Настроила» дают один корень (слово без
# последних двух букв), а «Данила», «Мила», «Людмила» именами остаются —
# их корни («дани», «мил», «людмил») в списке отсутствуют.
VERB_STEMS = frozenset(
    {
        "провер",
        "сдела",
        "настро",
        "добав",
        "измен",
        "постав",
        "убра",
        "почин",
        "поня",
        "нача",
        "законч",
        "продолж",
        "повтор",
        "получ",
        "собер",
        "взял",
        "нашл",
        "прочит",
        "откры",
        "закры",
        "разобр",
        "показа",
        "принес",
        "пришл",
        "увид",
        "выясн",
        "остав",
        "переда",
        "запуст",
        "додела",
        "опубликов",
        "подтверд",
        "сохран",
        "обработа",
        "выгруз",
        "скача",
        "загруз",
        "сравн",
        "напис",
        "скопиров",
        "приня",
        "реши",
        "отмен",
        "верну",
        "подари",
        "пойма",
        "учи",
        "мыл",
        "замер",
        "поменя",
        "обнов",
        "синхронизиров",
        "разверн",
        "перенес",
        "проанализиров",
        "вычисл",
        "вылож",
        "вычит",
        "уточн",
        "откат",
        "забыл",
        "забы",
        "съехал",
        "съеха",
        "поехал",
        "поеха",
        "доехал",
        "доеха",
        "наехал",
        "сел",
        "работа",
        "стои",
        "заня",
        "выигр",
        "проигра",
        "помещ",
        "помест",
        "пересел",
        "сел",
        "вынул",
        "выну",
        "надел",
        "над",
        "залез",
        "зале",
        "запер",
        "запер",
        "открыл",
        "закрыл",
        "слыш",
        "крич",
        "показал",
        "показ",
        "покрут",
        "крут",
        "прокрут",
        "зафиксирова",
        "задефиксирова",
        "перекачал",
        "перекач",
        "откатил",
        "откат",
    }
)

VERBISH_ENDINGS = (
    "ем",
    "ём",
    "ет",
    "ит",
    "ат",
    "ят",
    "ут",
    "ют",
    "но",
    "емся",
    "лся",
    "лась",
    "лось",
    "ать",
    "ять",
    "ить",
    "ешь",
    "ите",
    "ают",
    "яют",
    "уем",
    "аем",
    "яем",
    "ло",
    "ны",
    "ем",
)

# Слова канала, которые всегда с заглавной и не являются именами.
STOP_CYRILLIC = {
    "Запуск",
    "Проверка",
    "Сборка",
    "Обновление",
    "Исправление",
    "Замена",
    "Настройка",
    "Тест",
    "Работа",
    "Результат",
    "Результаты",
    "Ошибка",
    "Проблема",
    "Итог",
    "Итоги",
    "Вывод",
    "Выводы",
    "Замечание",
    "Замечания",
    "Причина",
    "Цель",
    "Задача",
    "План",
    "Шаг",
    "Шаги",
    "Новость",
    "Новости",
    "Пример",
    "Вариант",
    "Способ",
    "Метод",
    "Прогон",
    "Замер",
    "Съёмка",
    "Сбор",
    "Ветка",
    "Продукт",
    "Линия",
    "Точка",
    "Команда",
    "Сценарий",
    "Формат",
    "РОББОКС",
    "Робот",
    "Робота",
    "Роботу",
    "Роботом",
    "Роботы",
    "Мы",
    "Нам",
    "Наш",
    "Наша",
    "Наши",
    "Шифу",
    "Привет",
    "Пост",
    "Посты",
    "Канал",
    "Канала",
    "Слот",
    "Ссылка",
    "Так",
    "Тогда",
    "Теперь",
    "Если",
    "Когда",
    "Что",
    "Это",
    "Для",
    "Он",
    "Она",
    "Оно",
    "Они",
    "Его",
    "Её",
    "Их",
    "Вот",
    "Да",
    "Нет",
    "Как",
    "Где",
    "Зачем",
    "Почему",
    "Смотри",
    "Сделал",
    "Сделано",
    "Работает",
    "Работа",
    "Часть",
    "Раз",
    "Пара",
    "Вместе",
    "Есть",
    "Быть",
    "Главное",
    "Суть",
    "Идея",
    "Идеи",
    "Факт",
    "Факты",
    "Источник",
    "Разбор",
    "Замер",
    "Замеры",
    "Результат",
    "Проверка",
    "Проверки",
    "Правило",
    "Правила",
    "Смысл",
    "Вывод",
    "Причина",
    "Причины",
    "Симптом",
    "Ошибка",
    "Ошибки",
    "Ремонт",
    "Прогон",
    "Прогоны",
    "Шаг",
    "Шаги",
    "Слоты",
    "Тема",
    "Темы",
    "Угол",
    "Углы",
    "Съёмка",
    "Сцена",
    "Сценарий",
    "Ролик",
    "Ролики",
    "Кадр",
    "Кадры",
    "Видео",
    "Гифка",
    "Гифки",
    "Инфографика",
    "Файл",
    "Файлы",
    "Строка",
    "Строки",
    "Порядок",
    "Задача",
    "Задачи",
    "Вопрос",
    "Вопросы",
    "Ответ",
    "Ответы",
    "Итак",
    "Короче",
    "Потом",
    "Сейчас",
    "Раньше",
    "Позже",
    "Здесь",
    "Там",
    "Иначе",
    "Поэтому",
    "Проверили",
    "Изменение",
    "Изменения",
    "Оговорка",
    "Оговорки",
    "Пример",
    "Примеры",
    "Мысль",
    "Мысли",
    "Сводка",
    "Итог",
    "Итоги",
    "Также",
    "Кроме",
    "После",
    "Перед",
    "Между",
    "Через",
    "Вместо",
    "Согласно",
    "Благодаря",
    "Наконец",
    "Однако",
    "Хотя",
    "Пока",
    "Потому",
    "Проверяем",
    "Проверим",
    "Работали",
    "Сделали",
    "Сделаем",
    "Поставили",
    "Добавили",
    "Изменили",
    "Настроили",
    "Убрали",
    "Поняли",
    "Починили",
    "Идём",
    "Идем",
    "Пошли",
    "Ждём",
    "Ждем",
    "Начали",
    "Закончили",
    "Продолжили",
    "Повторили",
    "Получилось",
    "Вышло",
    "Выходит",
    "Кажется",
    "Похоже",
    "Значит",
    "Сразу",
    "Правда",
    "Честно",
    "Кстати",
    "Сначала",
    "Затем",
    "Сегодня",
    "Вчера",
    "Завтра",
    "Утром",
    "Вечером",
    "Днём",
    "Ночью",
    "Отдельно",
    "Почти",
    "Кто",
    "Куда",
    "Откуда",
    "Сколько",
    "Какой",
    "Какая",
    "Какие",
    "Чей",
    "Чья",
    "Мой",
    "Твой",
    "Ваш",
    "Им",
    "Ему",
    "Ей",
    "Все",
    "Всё",
    "Каждый",
    "Каждая",
    "Любой",
    "Любая",
    "Самый",
    "Самая",
    "Первое",
    "Первая",
    "Второе",
    "Третье",
    "Новое",
    "Новая",
    "Старый",
    "Старая",
    "Свежий",
    "Свежая",
    "Дальше",
    "Сперва",
    "Два",
    "Три",
    "Десять",
    "Сто",
    "Мало",
    "Много",
    "Больше",
    "Меньше",
    "Хорошо",
    "Плохо",
    "Быстро",
    "Медленно",
    "Легко",
    "Сложно",
    "Просто",
    "Понятно",
    "Странно",
    "Жаль",
    "Зато",
    "Ну",
    "А",
    "И",
    "Но",
    "Или",
    "Чтобы",
    "Без",
    "При",
    "Про",
    "Из",
    "По",
    "На",
    "За",
    "К",
    "О",
    "У",
    "С",
    "В",
    "Во",
    "Со",
    "От",
    "До",
    "Ты",
    "Вы",
    "Этот",
    "Эта",
    "Эти",
    "Такой",
    "Такая",
    "Сам",
    "Всю",
    "Сюда",
    "Туда",
    "Оттуда",
    "Вслух",
    "Против",
    "Около",
    "Вдруг",
    "Вроде",
    "Едва",
    "Чуть",
    "Совсем",
    "Довольно",
    "Слишком",
    "Очень",
    "Крайне",
    "Весь",
    "Вся",
    "Другой",
    "Другая",
    "Другие",
    "Первый",
    "Второй",
    "Третий",
    "Нынешний",
    "Текущий",
    "Новый",
    "Команда",
    "Команды",
    "Кейс",
    "Кейсы",
    "Штука",
    "Человек",
    "Люди",
}


def extract_fact_text(facts: list) -> str:
    """Всё, что модель имеет право утверждать: утверждения, источники, пути."""
    parts = []
    for fact in facts:
        claim = fact.get("claim", "")
        source = fact.get("source", "")
        parts.append(f"- {claim} (источник: {source})")
        for evidence in fact.get("evidence", []) or []:
            parts.append(f"  - доказательство: {evidence}")
    return "\n".join(parts)


def load_rules(repo_root: Path) -> str:
    """Правила канала: тон, теги, лимиты, приватность."""
    path = repo_root / "docs" / "process" / "telegram-channel.md"
    if not path.is_file():
        return "Правила канала не найдены — пиши просто, по-русски, короткими абзацами."
    text = path.read_text(encoding="utf-8")
    return text[:12000]


def media_line(idea: dict) -> str:
    """Что за медиа у поста — и про что оно, чтобы текст с ним не спорил.

    Ролик «до/после» — это измерение дрейфа локализации (HIL). Если такое
    медиа у поста, текст не должен утверждать, что нового замера нет
    (Шифу, 07.11: «текст не соответствует видео»).
    """
    ref = str(idea.get("media_ref") or "")
    choice = str(idea.get("media_choice") or "")
    parts = []
    if ref:
        parts.append(ref)
    if choice.startswith("inbox:"):
        parts.append("файл, который прислал товарищ Шифу, — пост выходит с ним; текст не должен с ним спорить")
    if choice.startswith("compare:") or ":stacked" in choice or ":side_by_side" in choice:
        parts.append("ролик «до/после» с замерами дрейфа локализации на складе Depot (HIL)")
        parts.append(
            "это измерение из песочницы — про него можно и нужно сказать в тексте, "
            "и нельзя писать, что нового замера нет"
        )
    if not parts:
        return "готового медиа нет"
    return "; ".join(parts)


def build_prompt(facts: list, rules: str, media_ref: str = "") -> str:
    """Промпт: только факты и правила, никаких просьб «придумай».

    По брифу сначала в личку уходит СПИСОК ИДЕЙ, а не готовые посты: текст пишется
    позже, только для идеи, которую Шифу взял. Поэтому здесь body_html не просим.
    """
    return (
        "Ты готовишь СПИСОК ИДЕЙ для Telegram-канала проекта робота. У тебя есть только "
        "факты ниже и правила канала. НИЧЕГО, чего нет в фактах, ты не пишешь: ни новых "
        "чисел, ни новых имён, ни предположений. Если фактов мало — верни пустой массив ideas.\n\n"
        f"ПРАВИЛА КАНАЛА:\n{rules}\n\n"
        "В постах не пиши внутреннюю кухню проекта: номера PR и issue, имена "
        "веток, файлы и пути репозитория. Пиши про то, что изменилось для "
        "робота и для читателя.\n\n"
        f"ФАКТЫ (источник каждого обязателен):\n{extract_fact_text(facts)}\n\n"
        f"МЕДИА: {media_ref or 'готового медиа нет — в поле media_ref оставь пустым'}\n\n"
        "Верни СТРОГО JSON без пояснений:\n"
        '{"ideas": [{"id": "i1", "title": "о чём пост — одна строка", '
        '"facts": ["использованные факты"], "show": "что показать: готовое медиа из '
        'репозитория, инфографика или «нужна съёмка»", "deadline": "примерный срок", '
        '"media_ref": "путь к готовому медиа или пустая строка"}]}\n\n'
        "Требования: title — до 80 знаков, без кавычек; facts — только точные формулировки "
        "фактов выше, иначе идея будет отклонена; show — что именно показать читателю; "
        "deadline — когда лучше опубликовать (например «на следующей неделе»); "
        "media_ref — путь к файлу из репозитория, если он уже готов, иначе пустая строка."
    )


def call_minimax(
    prompt: str,
    model: str = DEFAULT_MODEL,
    api_key: Optional[str] = None,
    timeout: int = 240,
    image: Optional[bytes] = None,
) -> dict:
    """MiniMax → JSON. Ошибка — не исключение наружу, а {"error": ...}.

    ``image`` — JPEG, который модель видит вместе с заданием (лист кадров файла Шифу, studio_file_look). Проба 20.12:
    MiniMax-M3.1-Flash описывает кадры по картинке в сообщении за ~9 с.
    """
    key = api_key or os.environ.get("MINIMAX_API_KEY", "")
    if not key:
        return {"error": "MINIMAX_API_KEY не задан"}
    content = prompt
    if image is not None:
        picture = "data:image/jpeg;base64," + base64.b64encode(image).decode("ascii")
        content = [{"type": "text", "text": prompt}, {"type": "image_url", "image_url": {"url": picture}}]
    payload = {
        "model": model,
        "messages": [{"role": "user", "content": content}],
        "temperature": 0.3,
        "max_tokens": 8000,
        **thinking_params(model),
    }
    try:
        import requests

        response = requests.post(API_URL, json=payload, headers={"Authorization": f"Bearer {key}"}, timeout=timeout)
    except Exception as e:  # noqa: BLE001 — текст ошибки без ключа
        return {"error": f"сеть MiniMax: {type(e).__name__}"}
    if response.status_code != 200:
        return {"error": f"HTTP {response.status_code}: {response.text[:200]}"}
    try:
        data = response.json()
    except ValueError:
        return {"error": "ответ MiniMax не JSON"}
    choice = (data.get("choices") or [{}])[0]
    content = choice.get("message", {}).get("content", "") or ""
    if not content.strip():
        # Размышления съели весь бюджет токенов — у Flash это без reasoning_effort.
        finish = choice.get("finish_reason")
        usage = data.get("usage") or {}
        return {
            "error": f"модель вернула пустой ответ (finish_reason={finish}, "
            f"completion_tokens={usage.get('completion_tokens')}) — "
            "размышления съели max_tokens, нужен reasoning_effort"
        }
    if "<think>" in content:
        content = content.split("</think>")[-1]
    start, end = content.find("{"), content.rfind("}")
    if start < 0 or end <= start:
        return {"error": "в ответе нет JSON", "raw": content[:400]}
    try:
        stop = end + 1
        return json.loads(content[start:stop])
    except ValueError as e:
        return {"error": f"JSON не разобрался: {e}", "raw": content[:400]}


def _fact_numbers(fact: dict) -> set:
    """Числа, которые есть в конкретном факте.

    Из чисел факта убираем номера прогонов (8+ цифр) и даты: они не разрешают
    упоминать «12 м» в тексте. Раньше разрешалось всё, что встречалось где угодно,
    и «12» из run_id legitimировал «12 метров».
    """
    text = " ".join(
        [
            fact.get("claim", "") or "",
            *(fact.get("evidence", []) or []),
        ]
    )
    # Даты и метки времени — не числа утверждения. Метку времени надо убирать
    # целиком: «2026-11-06T12:30Z» иначе оставляет «12» и «30», и они
    # legitimировали бы «12 м» в тексте.
    text = re.sub(r"\b\d{4}-\d{2}-\d{2}T\d{2}:\d{2}(?::\d{2})?Z?\b", " ", text)
    text = re.sub(r"\b\d{4}-\d{2}-\d{2}\b", " ", text)
    text = re.sub(r"\b\d{2}:\d{2}\b", " ", text)
    numbers = set()
    for match in NUMBER_RE.findall(text):
        digits = match.replace(",", "").replace(".", "")
        if len(digits) >= 8:
            # Идентификатор прогона: цифр много, смысла в тексте поста не несёт.
            continue
        numbers.add(match.replace(",", "."))
    return numbers


def _fact_refs(fact: dict) -> set:
    """Номера PR/issue из источника факта: «PR #4502» — их можно упоминать в тексте."""
    return set(re.findall(r"#(\d{1,6})\b", fact.get("source") or ""))


def _claim_matches_fact(claim: str, fact_claim: str) -> bool:
    """Совпадает ли источник, указанный моделью, с фактом.

    Модель цитирует факт — но не может его ДОПИСАТЬ. Раньше сверка шла
    по префиксу в обе стороны, и приписка «12 м, Саша рад» проходила:
    начиналась с факта «12 м», а значит «содержала» его. Теперь приписка
    с именем или числом, которых в факте нет, — уже не совпадение.
    """
    raw_claim = (claim or "").strip()
    raw_fact = (fact_claim or "").strip()
    low_claim = raw_claim.lower()
    low_fact = raw_fact.lower()
    if not low_claim or not low_fact:
        return False
    if low_fact.startswith(low_claim):
        # Модель процитировала часть факта — законно.
        return True
    if not low_claim.startswith(low_fact):
        return False
    cut = len(raw_fact)
    tail = raw_claim[cut:]
    if not tail.strip(" ,;:-—."):
        return True
    # Хвост есть — проверяем, что в нём нет придуманного: чисел и имён.
    if re.search(r"\d", tail):
        return False
    if re.search(r"[А-ЯЁ][а-яё]{1,}", tail):
        return False
    if re.search(r"\b(?:раз|два|три|четыре|пять|шесть|семь|восемь|девять|десять)\b", tail):
        return False
    return True


# Частые русские имена: слово из этого списка — человек, а не термин.
FIRST_NAMES = frozenset(
    {
        "александр",
        "александра",
        "алексей",
        "алексея",
        "анастасия",
        "андрей",
        "анна",
        "антон",
        "артём",
        "артем",
        "борис",
        "вадим",
        "валентин",
        "валерий",
        "василий",
        "василий",
        "вениамин",
        "виктор",
        "виктория",
        "виталий",
        "владимир",
        "владислава",
        "вячеслав",
        "геннадий",
        "георгий",
        "григорий",
        "даниил",
        "данила",
        "данил",
        "денис",
        "дмитрий",
        "евгений",
        "егор",
        "елена",
        "елисей",
        "емельян",
        "ефим",
        "жанна",
        "захар",
        "иван",
        "иванна",
        "игорь",
        "илья",
        "ирина",
        "кирилл",
        "константин",
        "лаврентий",
        "леонид",
        "леонид",
        "любовь",
        "людмила",
        "максим",
        "марк",
        "марина",
        "мартин",
        "матвей",
        "мария",
        "михаил",
        "мила",
        "михаил",
        "надежда",
        "николай",
        "никита",
        "олив",
        "ольга",
        "павел",
        "павел",
        "пётр",
        "петр",
        "платон",
        "полина",
        "прасковья",
        "пётр",
        "рафаил",
        "римма",
        "роберт",
        "roman",
        "россия",
        "руслан",
        "самвел",
        "светлана",
        "сергей",
        "севастьян",
        "симеон",
        "соломония",
        "софия",
        "степан",
        "тамара",
        "тарас",
        "теодосий",
        "тимур",
        "тимофей",
        "трофим",
        "фаина",
        "фёдор",
        "федор",
        "фома",
        "фёдор",
        "харитон",
        "юрий",
        "юлия",
        "яков",
        "ярослав",
        "саша",
        "сабрина",
        "севастьян",
        "эдуард",
        "эльвира",
        "эмма",
        "яна",
        "яндекс",
    }
)

# Окончания отчеств и фамилий: «Ильич», «Ивановна», «Петров».
NAME_ENDINGS = (
    "ич",
    "ична",
    "ичну",
    "ичей",
    "овна",
    "евна",
    "ична",
    "ын",
    "ин",
    "ов",
    "ев",
    "ёв",
    "ук",
    "юк",
    "як",
    "енко",
    "ич",
)


def _looks_like_name(word: str, plain: str) -> bool:
    """Похоже ли это слово на имя человека.

    Три признака: есть в списке имён, оканчивается как отчество или фамилия,
    либо стоит рядом с другим заглавленным словом («Иван Иванов»).
    """
    lowered = word.lower()
    # Ищем и полную форму («мила»), и основу («мил»): в списке имена записаны
    # в разных формах, и «Мила» обязана ловиться.
    stem = lowered.rstrip("аяеию")
    if lowered in FIRST_NAMES or stem in FIRST_NAMES:
        return True
    if word.lower().endswith(NAME_ENDINGS):
        return True
    # Рядом стоит другое заглавленное слово — похоже на «имя фамилия».
    pattern = rf"\b{re.escape(word)}\s+[А-ЯЁ][а-яё]{{2,}}\b"
    if re.search(pattern, plain):
        return True
    return False


def _is_common_word(word: str, plain: str) -> bool:
    """Обычное ли это слово, а не имя.

    1. Если то же слово есть в тексте в нижнем регистре — это обычное слово:
       «Запуск стенда прошёл, запуск занимает минуту».
    2. Если слово выведено от глагола («Запуск» от «запустили») — тоже
       обычное слово: корни глаголов лежат в VERB_STEMS.
    """
    lowered = word.lower()
    if lowered != plain.lower() and re.search(rf"(?<![А-ЯЁ]){re.escape(lowered)}\b", plain):
        return True
    for length in (5, 6, 4):
        prefix = lowered[:length]
        if len(prefix) < 4:
            continue
        for stem in VERB_STEMS:
            if stem.startswith(prefix):
                return True
    return False


def check_against_facts(body: str, facts: list, own_facts: Optional[list] = None) -> list:
    """Каждое число и имя собственное в тексте должно быть среди фактов.

    own_facts — факты конкретной идеи (её post_id). Если он передан, сверка идёт
    только с ними: число из чужого факта того же поста не должно legitimировать
    утверждение. Иначе — со всеми переданными фактами.
    """
    # Пустой список own_facts — это «сверяться не с чем», а не «сверяйся со всем».
    # Различать None (не передали) и [] (передали пустым) обязательно: иначе
    # число из чужого факта проходило проверку.
    scope = facts if own_facts is None else own_facts
    problems = []
    # HTML убираем: атрибуты (<a href="...">) — не имена собственные, а синтаксис разметки.
    plain = re.sub(r"<[^>]+>", " ", body)

    allowed = set()
    refs = set()
    for fact in scope:
        allowed |= _fact_numbers(fact)
        refs |= _fact_refs(fact)
    for match in NUMBER_RE.findall(plain):
        normalized = match.replace(",", ".")
        digits = match.replace(",", "").replace(".", "")
        if len(digits) >= 8:
            problems.append(f"идентификатор прогона «{match}» не место в тексте поста")
            continue
        if normalized not in allowed and match not in refs:
            problems.append(f"число «{match}» не найдено среди фактов")

    # Имена проверяем по ВСЕМ фактам сессии, числа — только по своим.
    # Разница принципиальная: число в тексте — это утверждение, и оно должно
    # опираться на факты именно этого поста. Имя — это слово проекта: «Параметры»
    # может встретиться в другом факте сессии, и это не выдумка. Выдуманное имя
    # («Саша», «Данила») не встречается нигде — и по-прежнему ловится.
    name_scope = facts if facts else scope
    blob = " ".join(
        [
            part
            for fact in name_scope
            for part in [fact.get("claim", "") or "", fact.get("source", "") or "", *(fact.get("evidence", []) or [])]
        ]
    ).lower()
    keys = translit_keys(blob)
    for match in PROPER_RE.findall(plain):
        if match in STOP_PROPER:
            continue
        if match.lower() not in blob and not known_in_other_script(match, keys):
            problems.append(f"имя «{match}» не найдено среди фактов")

    for match in CYRILLIC_NAME_RE.findall(plain):
        if match in STOP_CYRILLIC:
            continue
        lowered = match.lower()
        if _is_common_word(match, plain):
            continue
        # Обычное глагольное слово — не имя: «Проверяем», «Сделали», «Работает».
        if lowered.endswith(VERBISH_ENDINGS):
            continue
        # Слова на -ла/-ли: «Настроили» — глагол, «Данила» — имя.
        # Различаем по корню: у обеих форм глагола корень один.
        if lowered.endswith(("ла", "ли")):
            # «Настроили» — глагол, «Данила» — имя. Различаем по корню:
            # у форм на -ли и -ла корень один (слово без двух букв),
            # а у части глаголов отличается на одну букву — берём оба.
            core = lowered[:-2]
            if core in VERB_STEMS or core[:-1] in VERB_STEMS:
                continue
        if not _looks_like_name(match, plain):
            # Обычное слово с заглавной буквы — не имя.
            continue
        if lowered not in blob and not known_in_other_script(match, keys):
            problems.append(f"имя «{match}» не найдено среди фактов")
    return problems


def match_fact_keys(idea: dict, facts: list) -> list:
    """Ключи фактов, которые идея действительно использует.

    Модель возвращает тексты утверждений, а не ключи. Сопоставляем по началу текста:
    если утверждение модели начинается с утверждения факта — факт использован.
    """
    used = []
    for claim in idea.get("facts") or []:
        claim = (claim or "").strip().lower()
        if not claim:
            continue
        for fact in facts:
            fact_claim = (fact.get("claim") or "").strip().lower()
            if not fact_claim:
                continue
            if claim.startswith(fact_claim[:60]) or fact_claim.startswith(claim[:60]):
                key = fact.get("key")
                if key and key not in used:
                    used.append(key)
                break
    return used


def extract_tags(body: str) -> list:
    """Хештеги из текста — по порядку появления, только из словаря канала.

    Реализация — в channel_lib (общий модуль канала), здесь только реэкспорт:
    так правило хештегов одно на канал, а не по копии в каждом скрипте.
    """
    return lib.extract_tags(body)


def with_tags(body: str, tags: list) -> str:
    """Хештеги из поля ``tags``, которых нет в тексте, — в его последнюю строку.

    Правило «хештеги последней строкой» модель знает, но 20.12 дважды подряд дала их только полем ``tags``, и пост
    по видео Шифу не вышел вовсе. Дописать их — работа кода. Хештег не из словаря канала не дописывается: его
    по-прежнему отбивает проверка.
    """
    missing = [tag for tag in dict.fromkeys(tags or []) if tag in lib.TAG_DICTIONARY and tag not in (body or "")]
    if not missing or not (body or "").strip():
        return body
    lines = body.rstrip().split("\n")
    last = lines[-1].strip()
    if last and all(word.startswith("#") for word in last.split()):
        lines[-1] = f"{last} {' '.join(missing)}"
        return "\n".join(lines)
    return body.rstrip() + "\n\n" + " ".join(missing)


def validate_idea(idea: dict, facts: list) -> list:
    """Проверка идеи кодом: тема, источники, что показать, срок.

    Идея — это ещё не пост: текста в ней нет by design (бриф: сначала список идей).
    Поэтому проверяем то, что в идее есть.
    """
    problems = []
    title = (idea.get("title") or "").strip()
    if not title:
        problems.append("пустая тема идеи")
    elif len(title) > 120:
        problems.append(f"тема {len(title)} знаков, много")
    if not (idea.get("facts") or []):
        problems.append("у идеи нет фактов")
    # Поле facts из ответа модели проверяем: Шифу не должен увидеть выдуманные источники.
    for claim in idea.get("facts") or []:
        claim = (claim or "").strip().lower()
        if not claim:
            continue
        known = any(_claim_matches_fact(claim, (fact.get("claim") or "").strip()) for fact in facts)
        if not known:
            problems.append(f"источник «{claim[:40]}» не найден среди фактов")
    title = (idea.get("title") or "").strip()
    if title:
        # Заголовок — тоже текст для читателя: имя или ключ в нём недопустимы.
        problems += check_against_facts(title, facts)
    if not (idea.get("show") or "").strip():
        problems.append("не сказано, что показать")
    if not (idea.get("deadline") or "").strip():
        problems.append("не назван примерный срок")
    return problems


def validate_post(
    body: str,
    tags: list,
    facts: list,
    has_media: bool = False,
    own_facts: Optional[list] = None,
) -> list:
    """Проверка готового поста кодом: факты, лимиты, разметка, теги, приватность.

    own_facts — факты именно этой идеи: сверка идёт только с ними, иначе число
    из чужого факта того же поста legitimировало бы выдумку.
    """
    problems = check_against_facts(body, facts, own_facts=own_facts)
    if not body.strip():
        problems.append("пустой текст")
    # Пределы — из channel_lib: публикатор проверяет те же 2–4, иначе одобренный пост упал бы в очереди.
    if not lib.MIN_TAGS <= len(tags) <= lib.MAX_TAGS:
        problems.append(f"хештегов {len(tags)}, нужно {lib.MIN_TAGS}–{lib.MAX_TAGS}")
    for tag in tags:
        if tag not in lib.TAG_DICTIONARY:
            problems.append(f"хештег {tag} не в словаре канала")
        if tag not in body:
            problems.append(f"хештег {tag} не упомянут в тексте")
    limit = lib.CAPTION_LIMIT if has_media else lib.MESSAGE_LIMIT
    length = lib.visible_length(body)
    if length > limit:
        problems.append(f"текст {length} знаков, лимит {limit}")
    problems += lib.html_problems(body)
    for pattern, what in lib.POST_FORBIDDEN:
        if pattern.search(body):
            problems.append(f"в тексте {what}")
    problems += code_name_problems(body)
    problems += distorted_quotes(body, facts)
    return problems


# Цитата в посте — «сказал ровно так». 20.12, сухой прогон дневника: «…у точки аудиотория 101» вместо «аудитория 101»
# из описания PR. Цитату, почти совпадающую с цитатой фактов, но не дословную, код отбивает с причиной.
FACT_QUOTE_RE = re.compile(r"«([^«»]{12,})»")
QUOTE_LIKENESS = 0.85


def _quote_norm(text: str) -> str:
    return " ".join((text or "").lower().replace("ё", "е").split())


def distorted_quotes(body: str, facts: list) -> list:
    """Цитаты фактов, переписанные не слово в слово. Своя цитата модели (ни на что не похожая) — не наше дело здесь."""
    import difflib

    parts = [part for fact in facts for part in [fact.get("claim") or "", *(fact.get("evidence") or [])]]
    known = _quote_norm(" ".join(parts))
    originals = {_quote_norm(quote): quote for quote in FACT_QUOTE_RE.findall(" ".join(parts))}
    problems = []
    for quote in FACT_QUOTE_RE.findall(re.sub(r"<[^>]+>", " ", body or "")):
        said = _quote_norm(quote)
        if said in known or not originals:
            continue
        best = max(originals, key=lambda original: difflib.SequenceMatcher(None, said, original).ratio())
        if difflib.SequenceMatcher(None, said, best).ratio() >= QUOTE_LIKENESS:
            problems.append(f"цитата не слово в слово: «{quote[:100]}» — в фактах «{originals[best][:100]}»")
    return problems


# Имя из кода: слова через подчёркивание («find_person», «person_detections»). Читателю оно ничего не говорит.
# Адрес канала («@robbox_project») и ссылка («github.com/…/rob_box_project») — не имена из кода.
CODE_NAME_RE = re.compile(r"(?<![@/.\w-])[A-Za-z][A-Za-z0-9]*(?:_[A-Za-z0-9]+)+(?![\w/])")
CODE_SPAN_RE = re.compile(r"<(code|pre)\b[^>]*>.*?</\1>", re.S | re.I)


def code_name_problems(body: str) -> list:
    """Имена из кода в тексте поста: вне ``<code>`` им не место, а в заголовке — и в ``<code>`` тоже.

    Заготовка дневника 20.12 вышла с тезисом «Find_person v2: робот умеет подъехать к человеку…»: модель взяла
    имя навыка из заголовка PR. Задание и раньше просило ставить имена узлов и параметров в ``<code>``, только
    если без них не понять, — теперь это проверяет код, и не прошедший текст получает повтор с причиной.
    """
    headline = (body or "").strip().split("\n", 1)[0]
    in_headline = sorted(set(CODE_NAME_RE.findall(re.sub(r"<[^>]+>", " ", headline))))
    problems = [f"в заголовке имя из кода «{name}» — заголовок пишется словами" for name in in_headline]
    outside = CODE_SPAN_RE.sub(" ", body or "")
    for name in sorted(set(CODE_NAME_RE.findall(re.sub(r"<[^>]+>", " ", outside))) - set(in_headline)):
        problems.append(f"в тексте имя из кода «{name}» — назови по-человечески или поставь в <code>")
    return problems


# Пост по файлу Шифу (studio_file_post): что код проверяет сверх обычного. Разбор 20.12, ролик с рэпом: модель
# написала «химрой» вместо «химерой», «живую проверку на настоящем роботе пока не делали» под видео с настоящим
# роботом и <code>chimera_perform</code> — оговорку и имя она взяла из справки по старой правке.
FILE_CHECK_RE = re.compile(r"(?i)провер|прогон|испыт|тестир")
WORD_RE = re.compile(r"[A-Za-zА-Яа-яЁё]+")
DISTORT_MIN = 5  # букв: короче слова не сверяем — «реп» и «рэп» пусть остаются, как написал Шифу
SENTENCE_RE = re.compile(r"(?<=[.!?…])\s+")


def _norm(word: str) -> str:
    return word.lower().replace("ё", "е")


def _distance(first: str, second: str) -> int:
    """Расстояние Левенштейна: сколько букв вставить, убрать или заменить."""
    previous = list(range(len(second) + 1))
    for row, char in enumerate(first, 1):
        current = [row]
        for column, other in enumerate(second, 1):
            current.append(min(previous[column] + 1, current[column - 1] + 1, previous[column - 1] + (char != other)))
        previous = current
    return previous[-1]


def _same_word(first: str, second: str) -> bool:
    """Одно слово в разных формах: общее начало от четырёх букв, различие только в окончании (до трёх букв)."""
    common = 0
    for char, other in zip(first, second):
        if char != other:
            break
        common += 1
    return common >= 4 and len(first) - common <= 3 and len(second) - common <= 3


def distorted_words(body: str, notes: list, facts: list) -> list:
    """Слова Шифу, которые модель исказила: «химрой» вместо «химерой».

    Форма слова («Химеры» при «химерой») — не искажение; слово, которое есть в фактах в любой форме, тоже: Шифу
    мог опечататься («гипрожаба»), а модель — поправить его по справке («Гипножаба»).
    """
    source = {_norm(word) for word in WORD_RE.findall(" ".join(notes or [])) if len(word) >= DISTORT_MIN}
    parts = [part for fact in facts for part in [fact.get("claim") or "", *(fact.get("evidence") or [])]]
    known = {_norm(word) for word in WORD_RE.findall(" ".join(parts)) if len(word) >= DISTORT_MIN} | source
    problems = []
    for word in dict.fromkeys(_norm(word) for word in WORD_RE.findall(re.sub(r"<[^>]+>", " ", body or ""))):
        if len(word) < DISTORT_MIN or word in known or any(_same_word(word, other) for other in known):
            continue
        close = sorted(other for other in source if other[:2] == word[:2] and _distance(word, other) <= 2)
        if close:
            problems.append(f"слово «{word}» искажено — у Шифу «{close[0]}»: напиши его, как у него")
    return problems


# Строка факта о файле с распознанной речью (studio_file_look.evidence): речь в посте только пересказом.
SPEECH_LINE = "Речь в ролике (распознано автоматически"
QUOTE_RE = re.compile(r"«([^»]{12,})»")


def quoted_speech(body: str, facts: list) -> list:
    """Распознанную речь процитировали: живая проба 20.12 — «только что разучился» вместо «только что проснулся».

    Whisper ошибается в словах, а цитата в посте — это «робот сказал ровно так». Пересказ («робот здоровается и
    говорит, что готов к приключениям») — можно. Короткие кавычки — названия («Гипножаба», «бр-р-р») — не цитаты.
    """
    lines = [line for fact in facts for line in fact.get("evidence") or [] if line.startswith(SPEECH_LINE)]
    spoken = [quote for line in lines for quote in re.findall(r"«([^»]+)»", line)]
    heard = {_norm(word) for quote in spoken for word in WORD_RE.findall(quote) if len(word) >= 4}
    if not heard:
        return []
    for quote in QUOTE_RE.findall(re.sub(r"<[^>]+>", " ", body or "")):
        words = [_norm(word) for word in WORD_RE.findall(quote) if len(word) >= 4]
        matched = [word for word in words if word in heard or any(_same_word(word, other) for other in heard)]
        if len(words) >= 3 and 2 * len(matched) >= len(words):
            return [f"речь из ролика не цитируй — распознавание ошибается в словах; перескажи смысл: «{quote[:60]}»"]
    return []


def file_post_problems(body: str, notes: list, facts: list) -> list:
    """Проверки поста по файлу Шифу: искажённые его слова, оговорки о проверках, имена из кода даже в ``<code>``,
    цитаты распознанной речи."""
    problems = distorted_words(body, notes, facts) + quoted_speech(body, facts)
    if not FILE_CHECK_RE.search(" ".join(notes or [])):
        plain = " ".join(re.sub(r"<[^>]+>", " ", body or "").split())
        said = [sentence for sentence in SENTENCE_RE.split(plain) if FILE_CHECK_RE.search(sentence)]
        if said:
            problems.append(
                f"про проверки в посте по присланному файлу не пиши — файл сам показывает, что есть: «{said[0][:90]}»"
            )
    names = sorted(set(CODE_NAME_RE.findall(re.sub(r"<[^>]+>", " ", body or ""))))
    if names:
        problems.append(f"в посте по присланному файлу имён из кода нет совсем, даже в <code>: «{names[0]}»")
    return problems


def build_post_prompt(idea: dict, facts: list, rules: str, instruction: str = "") -> str:
    """Промпт производства: пишем ТЕКСТ поста по уже согласованной идее.

    instruction — не «новый пост», а правка существующего текста: так
    просит Шифу кнопками «короче», «проще», «подача» (решение 06.11).
    """
    head = (
        "Ты пишешь текст поста для Telegram-канала проекта робота. Ничего, "
        "что не сказано в идее, добавлять нельзя — пиши только то, на что она "
        "и факты, на которые она опирается. НИЧЕГО, чего нет в идее или в фактах.\n"
        f"ПРАВИЛА КАНАЛА:\n{rules}\n\n"
        f"{studio_rules.prompt_block(idea.get('shifu_rules') or [])}"
        f"ИДЕЯ: {idea.get('title', '')}\n"
        f"ЧТО ПОКАЗАТЬ: {idea.get('show', '')}\n"
        f"СРОК: {idea.get('deadline', '')}\n"
        f"МЕДИА: {media_line(idea)}\n\n"
        # Особое задание поста (пост по файлу Шифу, studio_file_post): о чём писать и чего не утверждать.
        + (f"ОСОБОЕ В ЭТОМ ПОСТЕ: {idea['brief']}\n\n" if idea.get("brief") else "")
        + f"ФАКТЫ:\n{extract_fact_text(facts)}\n\n"
    )
    if instruction:
        current = idea.get("current_body") or ""
        if current:
            head += f"ТЕКУЩИЙ ТЕКСТ ПОСТА:\n{current}\n\n"
        head += f"ПРАВКА ТЕКСТА (это правка того же поста, а не новый пост): {instruction}\n\n"
    tail = (
        "Верни СТРОГО JSON:\n"
        '{"body_html": "текст поста", "tags": ["#роббокс"], "why": "почему такая подача"}\n\n'
        "Требования к body_html: Telegram HTML разрешает только теги "
        "b, strong, i, em, u, ins, s, strike, del, a, code, pre, blockquote, tg-spoiler, tg-emoji. "
        "Других тегов быть не должно: ни <br>, ни <ul>, ни <li>, ни <ol>, ни <p>, ни <h1>. "
        "Абзацы разделяй переводом строки, список — строками с «-». "
        "Оформление (rich text там, где уместно): первая строка — <b>короткий тезис</b>; "
        "имена параметров и узлов, если без них не понять, — в <code>; детали и «как проверяли» — в одной "
        "<blockquote expandable>…</blockquote> (раскрывающаяся цитата; цитаты не вкладываются). "
        "Канал — про поведение робота: пиши, что изменилось для робота и для читателя. Номеров и ссылок "
        "PR и issue, имён веток, типов коммитов вроде fix(...) и файлов репозитория в тексте НЕТ — "
        "такой текст отбивает проверка кодом. "
        "Если в фактах сказано, где проверено и где ещё нет (симулятор, шлем, настоящий робот), так и напиши: "
        "проверку в симуляторе не выдавай за работу на роботе. Пустых фраз вроде «подробности пока не выносим "
        "в пост» не пиши: сказать нечего — пиши короче. "
        "Без эмодзи-цепочек и восклицаний. "
        f"Весь текст вместе с хештегами — не больше {CAPTION_TARGET} знаков: пост уходит подписью к "
        "картинке (лимит Telegram 1024). Хештеги — 2–4, только из словаря канала, последней строкой. "
        "Никаких внутренних IP, лиц людей и ключей.\n"
        f"why — до {WHY_LIMIT} знаков обычного текста без разметки: какую подачу выбрал и на какие "
        "факты опирался. В why тоже только числа и имена из фактов."
    )
    return head + tail


def produce_post(
    idea: dict,
    facts: list,
    model: str = DEFAULT_MODEL,
    repo_root: Path = REPO_ROOT,
    instruction: str = "",
    has_media: Optional[bool] = None,
) -> dict:
    """Произвести пост по согласованной идее: модель пишет, код проверяет.

    has_media=None — по media_ref идеи. Студия шлёт черновик всегда с картинкой
    (решение Шифу 06.11) и передаёт True: тогда лимит — подпись 1024 знака.
    """
    if has_media is None:
        has_media = bool(idea.get("media_ref"))
    prompt = build_post_prompt(idea, facts, load_rules(repo_root), instruction=instruction)
    result = call_minimax(prompt, model=model)
    if "error" in result:
        return {"error": result["error"]}
    body = (result.get("body_html") or "").strip()
    tags = result.get("tags") or []
    if isinstance(tags, str):
        tags = tags.split()
    tags = [tag for tag in tags if isinstance(tag, str)]
    if not tags:
        tags = lib.extract_tags(body)
    body = with_tags(body, tags)
    own = facts if idea.get("fact_keys") else None
    problems = validate_post(body, tags, facts, has_media=has_media, own_facts=own)
    if idea.get("file_notes"):
        problems += file_post_problems(body, idea["file_notes"], facts)
    raw_why = result.get("why")
    why = raw_why.strip() if isinstance(raw_why, str) else ""
    why_problems = check_why(why, facts, own_facts=own)
    return {
        "body_html": body,
        "tags": tags,
        "problems": problems,
        "ok": not problems,
        # Поле why уходит Шифу только проверенным кодом; не прошло — выкидываем и говорим почему.
        "why": "" if why_problems else why,
        "why_problems": why_problems,
        "checks": fact_checks(body, problems),
        "model": model,
    }


def fact_checks(body: str, problems: list) -> dict:
    """Счёт проверки для индикатора: сколько чисел в тексте и сколько из них по фактам.

    Счёт строит код из результата check_against_facts — модель его не пишет.
    """
    plain = re.sub(r"<[^>]+>", " ", body)
    numbers = len(NUMBER_RE.findall(plain))
    bad_numbers = sum(1 for p in problems if p.startswith(("число «", "идентификатор прогона")))
    bad_names = sum(1 for p in problems if p.startswith("имя «"))
    return {
        "numbers": numbers,
        "numbers_ok": max(numbers - bad_numbers, 0),
        "names_bad": bad_names,
        "length": lib.visible_length(body),
    }


def check_why(why: str, facts: list, own_facts: Optional[list] = None) -> list:
    """Проверка поля why: длина, без разметки, без ключей, числа и имена — по фактам."""
    if not why:
        return []
    problems = []
    if len(why) > WHY_LIMIT:
        problems.append(f"why {len(why)} знаков, лимит {WHY_LIMIT}")
    if re.search(r"<[^>]+>", why):
        problems.append("в why разметка")
    for pattern, what in lib.FORBIDDEN:
        if pattern.search(why):
            problems.append(f"в why {what}")
    problems += [f"why: {p}" for p in check_against_facts(why, facts, own_facts=own_facts)]
    return problems


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--facts", type=Path, required=True, help="JSON с фактами (вывод studio_facts.py)")
    ap.add_argument("--out", type=Path, help="куда записать идеи (JSON)")
    ap.add_argument("--model", default=DEFAULT_MODEL)
    ap.add_argument("--repo-root", type=Path, default=REPO_ROOT)
    ap.add_argument("--produce", type=Path, help="JSON с одной согласованной идеей: написать текст поста")
    ap.add_argument("--instruction", default="", help="правка текста (кнопки итерации)")
    args = ap.parse_args()

    data = json.loads(args.facts.read_text(encoding="utf-8"))
    facts = data.get("facts", data) if isinstance(data, dict) else data
    visible_facts = [f for f in facts if f.get("visible")]

    # Режим производства: пишем текст поста по согласованной идее.
    if args.produce:
        idea = json.loads(args.produce.read_text(encoding="utf-8"))
        if isinstance(idea, dict) and "idea" in idea:
            idea = idea["idea"]
        # Факты идеи — по её ключам, а не по всем: текст должен опираться на своё.
        keys = set(idea.get("fact_keys") or [])
        own = [f for f in facts if f.get("key") in keys] or visible_facts
        result = produce_post(idea, own, model=args.model, repo_root=args.repo_root)
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return 0 if result.get("ok") else 1

    if not visible_facts:
        payload = {"ideas": [], "reason": "нет видимых фактов — показывать нечего"}
        print(json.dumps(payload, ensure_ascii=False, indent=2))
        return 0

    prompt = build_prompt(visible_facts, load_rules(args.repo_root))
    result = call_minimax(prompt, model=args.model)
    if "error" in result:
        print(json.dumps({"ideas": [], "error": result["error"]}, ensure_ascii=False, indent=2))
        return 1

    ideas = result.get("ideas") or []
    # Идентификатор задаёт код: модель каждый раз начинает с «i1», и идеи разных сессий
    # слипались бы в одну. Префикс с датой сессии делает их разными и узнаваемыми.
    stamp = datetime.now(timezone.utc).strftime("%Y%m%d")
    checked = []
    for index, idea in enumerate(ideas, start=1):
        idea = dict(idea)
        idea["id"] = f"i{stamp}-{index}"
        # Ключи фактов: по ним студия поймёт, что событие уже показано.
        idea["fact_keys"] = match_fact_keys(idea, visible_facts)
        # Полные факты идеи: нужны, чтобы поставить событие в ожидание
        # (иначе оно предлагалось бы снова каждую сессию).
        idea["fact_dicts"] = [f for f in visible_facts if f.get("key") in set(idea["fact_keys"])]
        problems = validate_idea(idea, visible_facts)
        idea["problems"] = problems
        idea["ok"] = not problems
        checked.append(idea)
    payload = {"ideas": checked, "fact_count": len(visible_facts)}
    text = json.dumps(payload, ensure_ascii=False, indent=2)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(text, encoding="utf-8")
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
