"""Путь базы rtabmap на место (#4346).

Чистые функции: имя места → безопасный slug → ``/maps/place-<slug>.db``.
Файлов не открывает и не создаёт — только строки.

Путь плоский, без каталога на место. Каталог узел rtabmap не создаёт (замер
08.12.2026, RTAB-Map 0.25.2: «Directory … doesn't exist! Cannot load database»,
узел остаётся на прежней базе), а тулы живут на другой Pi и создать его не могут.

Имена файлов на томе карт:

* ``place-<slug>.db`` — карта с именем (:func:`place_db_path`);
* ``unnamed-<unix-время>.db`` — карта без имени или с именем, из которого не
  вышел slug (:func:`unnamed_db_path`): у каждой такой карты свой файл;
* ``rtabmap.db`` — наследие одной базы (#4392), :data:`LEGACY_DB_PATH`. Это не
  путь места: функции места его не строят. Приставки разводят базы мест с
  наследием, его копией ``rtabmap.db.back`` и файлом состояния ``.active_db``
  по построению, а не проверкой.

В реестре карт (``maps.db_path``) допустимы пути мест и путь наследия —
:func:`is_map_db_path`. Наследие там означает «эта карта лежит в старой общей
базе».
"""

from __future__ import annotations

import re
import unicodedata

#: Каталог баз на томе ``./maps:/maps``.
MAPS_ROOT = "/maps"
#: Приставка файла карты с именем.
PLACE_PREFIX = "place-"
#: Приставка файла карты без имени.
UNNAMED_PREFIX = "unnamed-"
#: Расширение базы: другое узел rtabmap не загружает.
DB_SUFFIX = ".db"

#: Наследие одной базы (#4392). Не путь места: :func:`place_db_path` его не строит.
LEGACY_DB_PATH = "/maps/rtabmap.db"

#: Что остаётся в slug после нормализации. ``.`` нет — иначе ``..`` пролезет.
_SLUG_ALPHABET = "abcdefghijklmnopqrstuvwxyz0123456789_-"
_SLUG_RE = re.compile(rf"[^{re.escape(_SLUG_ALPHABET)}]+")
_MULTI_DASH = re.compile(r"-{2,}")
_PLACE_FILE_RE = re.compile(
    rf"{re.escape(PLACE_PREFIX)}[{re.escape(_SLUG_ALPHABET)}]+{re.escape(DB_SUFFIX)}"
)
_UNNAMED_FILE_RE = re.compile(
    rf"{re.escape(UNNAMED_PREFIX)}[0-9]+{re.escape(DB_SUFFIX)}"
)

#: Кириллица → латиница, побуквенно и без регистра на входе (ниже casefold).
#: «х»/«Х» оба дают ``h``: путь места не должен зависеть от регистра имени.
_CYRILLIC_TO_LATIN = {
    "а": "a",
    "б": "b",
    "в": "v",
    "г": "g",
    "д": "d",
    "е": "e",
    "ё": "e",
    "ж": "zh",
    "з": "z",
    "и": "i",
    "й": "j",
    "к": "k",
    "л": "l",
    "м": "m",
    "н": "n",
    "о": "o",
    "п": "p",
    "р": "r",
    "с": "s",
    "т": "t",
    "у": "u",
    "ф": "f",
    "х": "h",
    "ц": "c",
    "ч": "ch",
    "ш": "sh",
    "щ": "sch",
    "ъ": "",
    "ы": "y",
    "ь": "",
    "э": "e",
    "ю": "ju",
    "я": "ja",
}


class PlacePathError(ValueError):
    """Имя места нельзя превратить в безопасный путь базы."""


def legacy_db_path() -> str:
    """Путь наследия одной базы. Не путь места и не кандидат на удаление."""
    return LEGACY_DB_PATH


def is_legacy_db_path(path: object) -> bool:
    """``True``, если ``path`` — корень наследия, а не база места."""
    return path == LEGACY_DB_PATH


def is_place_db_path(path: object) -> bool:
    """``True``, только если ``path`` — ``/maps/place-<slug>.db`` или ``/maps/unnamed-<число>.db``.

    Не-строка, корень наследия, ``..``, вложенный или чужой каталог и пустое
    имя — ``False``. Файл не открывает. Slug проверяется тем же алфавитом, что
    строит :func:`place_slug`: ``[a-z0-9_-]``, без точки.
    """
    if not isinstance(path, str):
        return False
    prefix = f"{MAPS_ROOT}/"
    if not path.startswith(prefix):
        return False
    file_name = path[len(prefix) :]
    return bool(
        _PLACE_FILE_RE.fullmatch(file_name) or _UNNAMED_FILE_RE.fullmatch(file_name)
    )


def is_map_db_path(path: object) -> bool:
    """``True`` для пути, который можно хранить в реестре карт и отдавать узлу rtabmap.

    Это путь места (:func:`is_place_db_path`) или наследие
    (:data:`LEGACY_DB_PATH`): карта, записанная до баз мест, лежит там.
    """
    return is_place_db_path(path) or is_legacy_db_path(path)


def same_place_path(name_a: object, name_b: object) -> bool:
    """Оба имени дают один slug. :class:`PlacePathError` у любого — ``False``."""
    try:
        return place_slug(name_a) == place_slug(name_b)
    except PlacePathError:
        return False


def place_slug(name: str) -> str:
    """Имя места → slug из ``[a-z0-9_-]``.

    Регистр снимается, пробелы становятся ``-``, кириллица транслитерируется
    побуквенно. Пустое имя, путь (``/``, ``\\``), ``..`` и всё, из чего после
    нормализации не осталось безопасных символов, — :class:`PlacePathError`.
    Файл не создаёт.
    """
    if not isinstance(name, str):
        raise PlacePathError("имя места должно быть строкой")
    stripped = name.strip()
    if not stripped:
        raise PlacePathError("пустое имя места")
    if "/" in stripped or "\\" in stripped or ".." in stripped:
        raise PlacePathError("имя места не путь: слэш и '..' запрещены")

    folded = stripped.casefold()
    transliterated = "".join(_CYRILLIC_TO_LATIN.get(ch, ch) for ch in folded)
    normalized = unicodedata.normalize("NFKD", transliterated)
    without_marks = "".join(ch for ch in normalized if not unicodedata.combining(ch))
    lowered = without_marks.lower().replace(" ", "-")
    slug = _SLUG_RE.sub("-", lowered)
    slug = _MULTI_DASH.sub("-", slug).strip("-_")
    if not slug or not all(ch in _SLUG_ALPHABET for ch in slug):
        raise PlacePathError("из имени места не получился безопасный slug")
    return slug


def place_db_path(name: str) -> str:
    """Путь базы места с именем: ``/maps/place-<slug>.db``. Наследие не возвращает."""
    return f"{MAPS_ROOT}/{PLACE_PREFIX}{place_slug(name)}{DB_SUFFIX}"


def unnamed_db_path(stamp: float) -> str:
    """Путь базы карты без имени: ``/maps/unnamed-<unix-время>.db``.

    ``stamp`` — время начала карты, секунды. Дробная часть отбрасывается.
    Отрицательное или нечисловое — :class:`PlacePathError`.
    """
    try:
        seconds = int(stamp)
    except (TypeError, ValueError, OverflowError) as error:
        raise PlacePathError("время начала карты должно быть числом") from error
    if seconds < 0:
        raise PlacePathError("время начала карты не может быть отрицательным")
    return f"{MAPS_ROOT}/{UNNAMED_PREFIX}{seconds}{DB_SUFFIX}"
