"""Входящие сообщения чата: одна стабильная строка лога на каждое (канал координатора, ADR-0150 PR-12a #3706).

Координатор читает сообщения Шифу «Клод …» из лога ``telegram-bot``
(``docker logs -f telegram-bot | grep 'tg-in'``, ``docs/process/claude-coordinator-robot-flow.md`` §5): формат строки —
контракт, его сверяет тест. «Клод …» решает та же таблица, что адресацию (``rob_box_dialog.address``).

Сессии координатора адресованы и сообщения без «Клод»: ответ реплаем на её сообщение, поручение на доску сессий
(:func:`for_session`) и продолжение разговора с ней (``session_talk``). Диалогу робота они не уходят, а в строке стоит
``coordinator=true``.

Строка: ``chat_id=<id> coordinator=<bool> [edited=true] [file=<путь>] [reply_to=<цитата>] text=<текст>``. ``text`` -
последним (в нём бывают пробелы), необязательные поля - перед ним и только когда они есть. ``edited=true`` - человек
поправил уже отправленное сообщение: ``text`` - новый текст целиком, он заменяет прежнюю строку этого сообщения (#5603).
``reply_to`` - текст сообщения, на которое человек ответил реплаем (до 200 знаков). ``file`` - вложение (фото, видео,
документ, голосовое) владельца, сохранённое в контейнере: координатор забирает его
``docker cp telegram-bot:<путь> .`` (токена бота в пути и в логе нет).

Ключи доступа прячет :func:`hide_secrets`: в логе и в диалоге от ключа остаётся начало и ``***``, а сообщение
владельца целиком лежит файлом (``file=``). 27.12.2026 ключ Tailscale из чата лёг открытым текстом в журналы трёх
контейнеров.
"""

from __future__ import annotations

import asyncio
import functools
import logging
import os
import re
import time
from typing import Any, FrozenSet, Optional

from rob_box_dialog import phrases
from rob_box_dialog.address import is_coordinator_call

#: Метка строки — по ней grep координатора.
TG_IN_MARK = "📨 [tg-in]"

_LOG = logging.getLogger(__name__)

#: Чаты, чьи вложения сохраняются в файл (владелец; вложения чужих чатов в диск контейнера не пишем).
SAVE_ATTACHMENTS_FOR = frozenset({495039871})
#: Папка вложений в контейнере и сколько последних файлов и байтов в ней держим (диск контейнера не резиновый).
INBOX_DIR = "/tmp/tg_inbox"
KEEP_FILES = 50
KEEP_BYTES = 2 * 1024 ** 3
#: Предел размера вложения (лимит скачивания Bot API - 20 МБ); что больше - ``big_files``.
MAX_FILE_BYTES = 20 * 1024 * 1024
#: Интернет робота пропадает на секунды: паузы перед новыми попытками скачать файл и срок одной попытки, с.
RETRY_PAUSES_S = (2.0, 5.0)
DOWNLOAD_TIMEOUT_S = 30.0
#: Длина цитаты реплая в строке.
QUOTE_MAX = 200

#: Ключи, которые видно по началу: Tailscale, GitHub, Slack, Yandex Cloud, Google, OpenAI и похожие; токен бота
#: Telegram и JWT. Пароль без такого начала код не узнает — его присылают файлом. Те же ключи в журнале, который
#: читает ТАРС, прячет ``rob_box_voice/utils/redact.py`` (в этом контейнере его нет); общий набор сверяет тест.
_SECRET_RE = re.compile(
    r"\b(?P<kind>tskey-(?:[a-z]+-)?|github_pat_|gh[opsur]_|xox[abprs]-|AQVN|AIza)[A-Za-z0-9_-]{12,}"
    r"|\b(?P<sk>sk-)(?=[A-Za-z_-]*\d)[A-Za-z0-9_-]{20,}"
    r"|\b\d{8,10}:[A-Za-z0-9_-]{30,}"
    r"|\beyJ[\w-]{10,}\.[\w-]{10,}\.[\w-]{10,}"
)


def hide_secrets(text: str) -> str:
    """Текст, где от каждого ключа осталось начало и ``***``: видно, что за ключ, а сам он не утёк."""
    return _SECRET_RE.sub(lambda found: f"{found['kind'] or found['sk'] or ''}***", text or "")


def _one_line(text: str) -> str:
    return " ⏎ ".join(part.strip() for part in (text or "").strip().splitlines())


def quote_of(message: Any) -> str:
    """Текст сообщения, на которое ответили реплаем (``reply_to_message``: текст или подпись), до ``QUOTE_MAX`` знаков."""
    target = getattr(message, "reply_to_message", None)
    if target is None:
        return ""
    raw = getattr(target, "text", None) or getattr(target, "caption", None) or ""
    return raw if isinstance(raw, str) else ""


#: Подпись сессии координатора в начале её сообщения: «Рентген: лампа учится движению…»
#: (``docs/process/claude-coordinator-robot-flow.md`` §5). Бот у сессий и у робота один, отличает их только подпись.
_SIGNED_RE = re.compile(r"\s*([А-ЯЁ][а-яё]+): ")
#: Поручение на доску сессий: «передай в пук, что…», «попроси в кеке…».
_BOARD_RE = re.compile(r"\bв (?:кек|пук)е?\b", re.IGNORECASE)


@functools.lru_cache(maxsize=1)
def _own_leads() -> FrozenSet[str]:
    """Слова, с которых через двоеточие начинает сам робот («Маршрут: …. Поехали?», «Отменил: …»): это не подпись сессии."""
    return frozenset(variant.partition(":")[0] for variants in phrases.catalog().values() for variant in variants)


def signed_by_session(text: str) -> bool:
    """Начинается ли текст с подписи сессии координатора, а не с фразы робота."""
    signed = _SIGNED_RE.match(text or "")
    return signed is not None and signed.group(1) not in _own_leads()


def from_bot(message: Any) -> bool:
    """Ответил ли человек реплаем на сообщение бота (сессии или робота), а не своё."""
    target = getattr(message, "reply_to_message", None)
    return getattr(getattr(target, "from_user", None), "is_bot", None) is True


def for_session(text: str, message: Any = None) -> bool:
    """Ждёт ли это сообщение сессию координатора, а не робота: «Клод …», ответ реплаем на её сообщение или поручение на
    доску сессий. 29.12.2026 робот ответил на четыре реплая сессиям и на «ещё передай в пук…», записал его в память и
    пообещал «передам», а владелец каждый раз писал заново - уже с «Клод Вектор». Продолжение разговора, где имени нет, -
    ``session_talk``."""
    signed = from_bot(message) and signed_by_session(quote_of(message))
    return is_coordinator_call(text) or signed or bool(_BOARD_RE.search(text))


def tg_in_line(chat_id: int, text: str, reply_to: str = "", file: str = "", edited: bool = False,
               session: bool = False) -> str:
    """``📨 [tg-in] chat_id=<id> coordinator=<true|false> [edited=true] [file=<путь>] [reply_to=<цитата>] text=<текст>``;
    переводы строк - `` ⏎ `` (одна строка). ``coordinator=true`` - «Клод …» в самом тексте или ``session``
    (``session_talk.SessionTalk.takes``: ответ на сообщение сессии, поручение на её доску, продолжение разговора)."""
    body = _one_line(hide_secrets(text))
    flag = "true" if session or is_coordinator_call(body) else "false"
    fields = f"chat_id={int(chat_id)} coordinator={flag}"
    if edited:
        fields += " edited=true"
    if file:
        fields += f" file={file}"
    # `text=` внутри цитаты сломал бы разбор строки
    quote = _one_line(hide_secrets(reply_to))[:QUOTE_MAX].replace("text=", "text:")
    if quote:
        fields += f" reply_to={quote}"
    return f"{TG_IN_MARK} {fields} text={body}"


def log_incoming(node: Any, chat_id: int, text: str, reply_to: str = "", file: str = "", edited: bool = False,
                 session: bool = False) -> None:
    """Строка в лог ноды (ROS-логгер, его видит ``docker logs``); без ноды - в логгер модуля."""
    line = tg_in_line(chat_id, text, reply_to, file, edited, session)
    get_logger = getattr(node, "get_logger", None)
    if callable(get_logger):
        get_logger().info(line)
    else:
        _LOG.info(line)


def prune(root: str) -> None:
    """Старое - долой: держим последние ``KEEP_FILES`` и не больше ``KEEP_BYTES``; самый новый остаётся всегда."""
    try:
        paths = [os.path.join(root, name) for name in sorted(os.listdir(root), reverse=True)]
    except OSError:
        return
    total = 0
    for number, path in enumerate(paths):
        try:
            total += os.path.getsize(path)
            if number and (number >= KEEP_FILES or total > KEEP_BYTES):
                os.remove(path)
        except OSError:
            pass


def inbox_path(root: str, message_id: int, ext: str, clock: Any = time.time) -> str:
    """``<root>/<ts>_<message_id>.<ext>``. Имя строит код из метки времени и номера сообщения: имя файла от отправителя
    в путь не попадает."""
    safe_ext = "".join(c for c in (ext or "bin").lower() if c.isalnum())[:5] or "bin"
    return os.path.join(root, f"{int(clock())}_{int(message_id)}.{safe_ext}")


def save_attachment(data: bytes, message_id: int, ext: str, root: str = INBOX_DIR,
                    clock: Any = time.time) -> Optional[str]:
    """Вложение -> :func:`inbox_path`; путь или ``None`` (слишком большое / диск не пишется)."""
    if not data or len(data) > MAX_FILE_BYTES:
        return None
    path = inbox_path(root, message_id, ext, clock)
    try:
        os.makedirs(root, exist_ok=True)
        with open(path, "wb") as handle:
            handle.write(data)
    except OSError as exc:
        _LOG.warning("вложение не сохранено (%s): %r", path, exc)
        return None
    prune(root)
    return path


def stash_secret(text: str, message_id: int, chat_id: int, root: str = INBOX_DIR) -> str:
    """Сообщение владельца с ключом — целиком в файл контейнера: ключ координатору нужен, а журналу нет.
    Путь или ``""`` (ключа нет, чат не владельца, диск не пишется)."""
    if int(chat_id) not in SAVE_ATTACHMENTS_FOR or hide_secrets(text) == text:
        return ""
    return save_attachment(text.encode("utf-8"), int(message_id), "txt", root) or ""


def attachment_of(message: Any) -> Optional[tuple]:
    """``(объект файла Bot API, расширение)`` вложения сообщения: фото (самый крупный размер), видео, кружок, gif,
    документ, голосовое, аудио; вложения нет - ``None``. gif Telegram дублирует документом - берём gif."""
    photos = getattr(message, "photo", None)
    if photos:
        return photos[-1], "jpg"
    kinds = (("voice", "ogg"), ("audio", "mp3"), ("video", "mp4"), ("video_note", "mp4"), ("animation", "mp4"),
             ("document", ""))
    for name, ext in kinds:
        obj = getattr(message, name, None)
        if obj is not None:
            if not ext:
                ext = os.path.splitext(getattr(obj, "file_name", "") or "")[1].lstrip(".") or "bin"
            return obj, ext
    return None


def _too_large(obj: Any) -> bool:
    size = getattr(obj, "file_size", None)
    return isinstance(size, int) and size > MAX_FILE_BYTES


def attachment_error(message: Any, chat_id: int) -> str:
    """Объяснение владельцу, если файла нет. В других чатах вложения по правилам не сохраняем."""
    if int(chat_id) not in SAVE_ATTACHMENTS_FOR:
        return ""
    found = attachment_of(message)
    if found is not None and _too_large(found[0]):
        return "Telegram не отдаёт боту файлы больше 20 МБ. Пришлите файл поменьше или разбейте его на части."
    return "Не удалось скачать или сохранить вложение. Пришлите его ещё раз, пожалуйста."


async def download_file(bot: Any, file_id: str) -> bytes:
    """Файл Bot API. Сеть моргнула - пробуем ещё, на другие отказы Telegram ответит то же самое."""
    for pause in RETRY_PAUSES_S:
        try:
            return bytes(await (await bot.get_file(file_id)).download_as_bytearray(read_timeout=DOWNLOAD_TIMEOUT_S))
        except Exception as exc:  # noqa: BLE001 - классы telegram.error модулю не нужны, хватает имени
            if type(exc).__name__ not in ("TimedOut", "NetworkError"):
                raise
            _LOG.warning("файл не скачался: %s, пробую ещё", type(exc).__name__)
            await asyncio.sleep(pause)
    return bytes(await (await bot.get_file(file_id)).download_as_bytearray(read_timeout=DOWNLOAD_TIMEOUT_S))


async def stash_attachment(bot: Any, message: Any, chat_id: int, root: str = INBOX_DIR) -> str:
    """Сохранить вложение владельца; путь файла или ``""`` (не владелец, вложения нет, не скачалось)."""
    if int(chat_id) not in SAVE_ATTACHMENTS_FOR:
        return ""
    found = attachment_of(message)
    if found is None:
        return ""
    obj, ext = found
    if _too_large(obj):
        _LOG.warning("вложение не скачано: боту Telegram отдаёт файлы до 20 МБ")
        return ""
    try:
        data = await download_file(bot, obj.file_id)
    except Exception as exc:  # noqa: BLE001 - токен в тексте ошибки не печатаем: тип исключения достаточно
        _LOG.warning("вложение не скачалось: %s", type(exc).__name__)
        return ""
    return save_attachment(data, int(message.message_id), ext, root) or ""
